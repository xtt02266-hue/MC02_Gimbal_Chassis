#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <math.h>

/* 发射机构实例: 两个摩擦轮 + 一个拨弹盘(均为 M3508, 挂在 hcan2 ID 1/2/3, 避开同总线 GM6020 反馈 ID 0x205/0x206) */
static DJIMotorInstance *friction_l, *friction_r, *loader;
// static servo_instance *lid; 需要增加弹舱盖

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 回传给cmd的发射状态信息

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;

/* 发射可在线调参/观测全局变量 (非 static + volatile, 供 EmberProbe 实时读写) */
volatile float shoot_fric_target_aps = 20000.0f;    // 摩擦轮目标转子角速度 (deg/s, 30000 = 5000rpm; 老车686rad/s ≈ 39300)
volatile float shoot_fric_ready_aps = 12000.0f;     // 摩擦轮起速就绪门限 (deg/s, 留足余量防止稳态误差卡死拨弹)
volatile float shoot_loader_reverse_aps = -3000.0f; // 卡弹退弹反转速度 (deg/s)
volatile float shoot_single_dead_time_ms = 220.0f;  // 单发位置环到位保护时间 (ms, 可在线调参)
volatile uint8_t shoot_fric_ready_check_en = 0;     // 0: 调试期旁路摩擦轮转速门限; 确认双轮反馈正常后改回 1
volatile uint8_t shoot_fric_ready = 0;              // 摩擦轮是否已达标就绪
volatile uint8_t shoot_jam_state = 0;               // 1: 正在卡弹反转退弹

static float shoot_fric_ramp_ref = 0.0f; // 摩擦轮软启动斜坡给定 (deg/s)
static uint16_t jam_block_cnt = 0;       // 堵转计数 (200Hz下 100 = 500ms)
static uint16_t jam_reverse_cnt = 0;     // 反转退弹计数 (200Hz下 50 = 250ms)

/* 兼容 dji_motor.c 中 motor_reverse_flag 对 ANGLE_LOOP pid_ref 整体取反的特性 */
static float LoaderAngleTargetRef(float delta_deg)
{
    if (loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
        return -loader->measure.total_angle + delta_deg;
    return loader->measure.total_angle + delta_deg;
}

void ShootInit()
{
    // 摩擦轮 (M3508 单速度环, 反馈单位为转子 deg/s, 迁移至 hcan2 并使用 ID 1~3 避免与 GM6020 冲突)
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 8.0f,
                .Ki = 2.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                .IntegralLimit = 3000.0f,
                .MaxOut = 12000.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };
    // 左摩擦轮: CAN2 ID 3 (0x200 槽2, rx_id=0x203), 与老车 FRIC_L_SPEED < 0 一致
    friction_config.can_init_config.tx_id = 3;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_l = DJIMotorInit(&friction_config);

    // 右摩擦轮: CAN2 ID 2 (0x200 槽1, rx_id=0x202), 与老车 FRIC_R_SPEED > 0 一致
    friction_config.can_init_config.tx_id = 2;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r = DJIMotorInit(&friction_config);

    // 拨弹盘电机: CAN2 ID 1 (0x200 槽0, rx_id=0x201), M3508
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 5.0f,
                .Ki = 0.3f,
                .Kd = 0.01f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 2000.0f,
                .MaxOut = 5000.0f,
            },
            .speed_PID = {
                .Kp = 5.0f,
                .Ki = 2.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit,
                .IntegralLimit = 8000.0f,
                .MaxOut = 12000.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE, // 拨弹正向
        },
        .motor_type = M3508,
    };
    loader = DJIMotorInit(&loader_config);

    // 上电默认停机无力, 等待遥控器使能
    DJIMotorStop(friction_l);
    DJIMotorStop(friction_r);
    DJIMotorStop(loader);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任务 (200Hz) */
void ShootTask()
{
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    // 无力/停机保护: 直接停止所有发射电机并清除堵转状态
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
        shoot_fric_ramp_ref = 0.0f;
        shoot_fric_ready = 0;
        shoot_jam_state = 0;
        jam_block_cnt = 0;
        jam_reverse_cnt = 0;
        hibernate_time = 0.0f;
        dead_time = 0.0f;
        PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
        return;
    }

    DJIMotorEnable(friction_l);
    DJIMotorEnable(friction_r);
    DJIMotorEnable(loader);

    // 1. 摩擦轮控制 (带斜坡软启动, 每 5ms 步进 250 deg/s, 约 0.6s 起满速减少启动电流冲击)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        if (shoot_fric_ramp_ref < shoot_fric_target_aps)
        {
            shoot_fric_ramp_ref += 500.0f;
            if (shoot_fric_ramp_ref > shoot_fric_target_aps)
                shoot_fric_ramp_ref = shoot_fric_target_aps;
        }
        else if (shoot_fric_ramp_ref > shoot_fric_target_aps)
        {
            shoot_fric_ramp_ref -= 500.0f;
            if (shoot_fric_ramp_ref < shoot_fric_target_aps)
                shoot_fric_ramp_ref = shoot_fric_target_aps;
        }

        DJIMotorSetRef(friction_l, shoot_fric_ramp_ref);
        DJIMotorSetRef(friction_r, shoot_fric_ramp_ref);

        // 双摩擦轮转速均达标才允许拨弹, 防止卡弹/炸膛 (可通过 shoot_fric_ready_check_en 调试旁路)
        if (!shoot_fric_ready_check_en ||
            (fabsf(friction_l->measure.speed_aps) >= shoot_fric_ready_aps &&
             fabsf(friction_r->measure.speed_aps) >= shoot_fric_ready_aps))
        {
            shoot_fric_ready = 1;
        }
        else
        {
            shoot_fric_ready = 0;
        }
    }
    else
    {
        shoot_fric_ramp_ref = 0.0f;
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
        shoot_fric_ready = 0;
    }

    // 2. 拨弹盘控制 (摩擦轮未就绪时强制禁止拨弹)
    if (!shoot_fric_ready)
    {
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
        shoot_jam_state = 0;
        jam_block_cnt = 0;
        jam_reverse_cnt = 0;
        hibernate_time = 0.0f;
        dead_time = 0.0f;
    }
    else if (shoot_jam_state)
    {
        // 卡弹自动反转退弹 (250ms)
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, shoot_loader_reverse_aps);
        if (++jam_reverse_cnt >= 50)
        {
            shoot_jam_state = 0;
            jam_reverse_cnt = 0;
            jam_block_cnt = 0;
        }
    }
    else
    {
        // 单发/三发不应期保护
        if (hibernate_time + dead_time > DWT_GetTimeline_ms())
        {
            PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
            return;
        }

        switch (shoot_cmd_recv.load_mode)
        {
        case LOAD_STOP:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0);
            jam_block_cnt = 0;
            break;

        case LOAD_1_BULLET:
            DJIMotorOuterLoop(loader, ANGLE_LOOP);
            DJIMotorSetRef(loader, LoaderAngleTargetRef(ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER));
            hibernate_time = DWT_GetTimeline_ms();
            dead_time = shoot_single_dead_time_ms;
            break;

        case LOAD_3_BULLET:
            DJIMotorOuterLoop(loader, ANGLE_LOOP);
            DJIMotorSetRef(loader, LoaderAngleTargetRef(3.0f * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER));
            hibernate_time = DWT_GetTimeline_ms();
            dead_time = 450.0f;
            break;

        case LOAD_BURSTFIRE:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360.0f * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE);
            // 堵转检测: 连发时转子转速持续低于 300 deg/s (50 rpm) 超过 500ms 触发反转退弹
            if (fabsf(loader->measure.speed_aps) < 300.0f)
            {
                if (++jam_block_cnt >= 100)
                {
                    shoot_jam_state = 1;
                    jam_reverse_cnt = 0;
                }
            }
            else
            {
                jam_block_cnt = 0;
            }
            break;

        case LOAD_REVERSE:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, shoot_loader_reverse_aps);
            jam_block_cnt = 0;
            break;

        default:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0);
            break;
        }
    }

    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }

    // 反馈数据
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}