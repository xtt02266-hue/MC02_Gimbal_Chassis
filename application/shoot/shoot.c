/**
 * @file shoot.c
 * @brief 42mm 六孔发射机构控制应用 (双 M3508 摩擦轮 + M3508 拨弹盘)
 *
 * @details
 *  整体分层职责:
 *   - 本任务运行在 200Hz (5ms) 的 StartROBOTTASK 中, 负责:
 *       1) 摩擦轮软启动斜坡、20ms 在线守护、满速稳态判定与空载电流基线自适应跟踪
 *       2) 无微动开关单发闭环状态机: 恒速供弹 -> 摩擦轮电流突变确认出弹 -> 急停 -> 预上膛 -> 冷却
 *       3) 供弹/连发堵转检测与 250ms 自动反转退弹保护
 *   - 底层 1000Hz 的 DJIMotorControl() 负责三台 M3508 的位置/速度环 PID 与 CAN1 发包
 *
 *  无微动开关单发状态流转:
 *   - SINGLE_IDLE     : 摩擦轮满速稳态下慢速低通跟踪空载基线电流 fric_curr_base
 *   - SINGLE_FEEDING  : 冻结基线并恒速推弹, 双轮平均电流增量 >= shoot_fire_curr_delta 连续 2 拍即确认出弹
 *   - SINGLE_BRAKE    : 出弹瞬间立刻切位置环原位锁死 60ms, 确保刚击发的弹丸完全离轮
 *   - SINGLE_PRELOAD  : 将下一发弹丸定角预推至摩擦轮入口前(默认 48° / 6孔每格 60°), 缩短下次击发延迟
 *   - SINGLE_COOLDOWN : 等待摩擦轮转速与电流回稳后回到 SINGLE_IDLE 准备下一发
 */

#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <math.h>

/* ==================== 42mm 六孔单发时序与防走火常量 ==================== */
#define SHOOT_SINGLE_TIMEOUT_MS    1100.0f // 空仓超时保护 (ms): 供弹超时未检测到出弹则自动停转
#define SHOOT_SINGLE_BRAKE_MS      60.0f   // 出弹急停保持时间 (ms): 等待本发弹丸完全离开摩擦轮
#define SHOOT_SINGLE_PRELOAD_MS    240.0f  // 预上膛最长允许时间 (ms): 提前到位会提前退出
#define SHOOT_SINGLE_COOLDOWN_MS   120.0f  // 单发冷却恢复时间 (ms): 防止摩擦轮未回稳时误触发下一发
#define SHOOT_FRIC_STABLE_MS       300.0f  // 摩擦轮满速稳态门槛 (ms): 屏蔽起速大电流阶段
#define SHOOT_PRELOAD_ABORT_DELTA  1800.0f // 预推防走火预警增量 (C620计数): 预推时若提前蹭轮立即刹停
#define SHOOT_FIRE_CONFIRM_CNT     2U      // 出弹电流连续确认拍数 (200Hz下 2 拍 = 10ms, 抗单拍毛刺)

/* 发射机构电机实例: 均挂载于 hcan1 (拨弹盘 ID=5, 右摩擦轮 ID=6, 左摩擦轮 ID=7) */
static DJIMotorInstance *friction_l, *friction_r, *loader;

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;         // 来自 robot_cmd 的发射控制指令
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 回传给 robot_cmd 的发射状态

/* 无微动开关单发闭环状态机 */
typedef enum
{
    SINGLE_IDLE = 0, // 待发: 摩擦轮稳态下追踪空载电流基线
    SINGLE_FEEDING,  // 供弹推进: 恒速供弹并监测出弹电流突变/超时/卡弹
    SINGLE_BRAKE,    // 检测到出弹急停: 位置环原位锁死
    SINGLE_PRELOAD,  // 预上膛: 定角前推下一发到摩擦轮入口前(带电流防走火)
    SINGLE_COOLDOWN, // 冷却恢复: 等待摩擦轮电流/转速回稳
} shoot_single_state_e;

/* ==================== 核心在线调参全局变量 (EmberProbe 实时读写) ==================== */
volatile float shoot_fric_target_aps = 20000.0f;    // 摩擦轮目标转子角速度 (deg/s, 除以 6 为 rpm)
volatile float shoot_fric_ready_aps = 12000.0f;     // 摩擦轮起速就绪门限 (deg/s)
volatile uint8_t shoot_fric_ready_check_en = 0;     // 0: 调试期旁路转速门限; 1: 强制双轮达标才允许拨弹
volatile float shoot_loader_reverse_aps = -3000.0f; // 卡弹退弹反转角速度 (deg/s)
volatile float shoot_single_feed_aps = 4500.0f;     // 单发供弹转子角速度 (deg/s)
volatile float shoot_single_preload_deg = 48.0f;    // 出弹后自动预推输出轴角度 (deg, 6孔满格 60°, 0=关闭预推)
volatile float shoot_fire_curr_delta = 5000.0f;     // 42mm 出弹判定阈值: 双轮平均绝对电流相对空载基线的增量

/* ==================== 核心观测量 (EmberProbe 实时监测) ==================== */
volatile float shoot_fric_l_curr = 0.0f; // 左摩擦轮实时电流 (C620 原始计数, 16384 ≈ 20A)
volatile float shoot_fric_r_curr = 0.0f; // 右摩擦轮实时电流 (C620 原始计数, 16384 ≈ 20A)
volatile float shoot_fric_l_rpm = 0.0f;  // 左摩擦轮实时转速 (rpm)
volatile float shoot_fric_r_rpm = 0.0f;  // 右摩擦轮实时转速 (rpm)
volatile uint32_t shoot_fired_cnt = 0;   // 累计成功检测到出弹的发数

/* ==================== 内部运行时状态 ==================== */
static float hibernate_time = 0.0f, dead_time = 0.0f; // 三发模式位置环不应期计时
static float fric_ramp_ref = 0.0f;                    // 摩擦轮斜坡软启动当前给定 (deg/s)
static float fric_curr_base = 0.0f;                   // 自适应空载稳态基线电流 (待发时低通追踪, 供弹时冻结)
static float fric_stable_start_ms = 0.0f;             // 摩擦轮斜坡到达目标转速的起始时刻 (ms)
static uint8_t fric_ready = 0;                        // 1: 双摩擦轮在线且达到最低就绪转速
static uint8_t fric_ramp_reached = 0;                 // 1: 斜坡给定已到达 shoot_fric_target_aps
static uint8_t fric_stable = 0;                       // 1: 已满速稳定超过 SHOOT_FRIC_STABLE_MS, 允许电流单发

static uint8_t jam_state = 0;                         // 1: 当前处于卡弹自动反转退弹中
static uint16_t jam_block_cnt = 0;                    // 拨弹盘低速堵转连续计数 (200Hz)
static uint16_t jam_reverse_cnt = 0;                  // 反转退弹持续计数 (200Hz, 50 = 250ms)

static shoot_single_state_e single_state = SINGLE_IDLE;
static float single_state_start_ms = 0.0f;            // 当前单发阶段进入时刻 (ms)
static uint8_t fire_detect_cnt = 0;                   // 出弹电流超阈值连续确认计数
static uint8_t preload_curr_armed = 0;                // 1: 上一发电流拖尾已回落, 预推防走火检测已武装
static float single_brake_target_ref = 0.0f;          // 出弹急停锁死的位置环给定
static float single_preload_target_ref = 0.0f;        // 预上膛阶段位置环给定 (已适配反转标志)
static float single_preload_target_raw = 0.0f;        // 预上膛目标的原始编码器累计角 (用于到位判断)

/**
 * @brief 将相对拨弹增量角度换算为传给 DJIMotorSetRef() 的位置环给定
 * @note  dji_motor.c 在 ANGLE_LOOP 前会对 MOTOR_DIRECTION_REVERSE 的 pid_ref 整体乘 -1,
 *        此处反向时传 (-total_angle + delta_deg), 经取反后恰好为 (total_angle - delta_deg),
 *        保证正负增量与速度环供弹方向完全一致, 防止暴转
 * @param delta_deg 期望前进的转子角度增量 (deg, 正值=供弹方向, 0=原位锁死)
 */
static float LoaderAngleTargetRef(float delta_deg)
{
    if (loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
        return -loader->measure.total_angle + delta_deg;
    return loader->measure.total_angle + delta_deg;
}

/**
 * @brief 复位无微动开关单发状态机及防抖/武装计数
 */
static void ShootResetSingleFSM(void)
{
    single_state = SINGLE_IDLE;
    fire_detect_cnt = 0;
    preload_curr_armed = 0;
    single_state_start_ms = 0.0f;
}

/**
 * @brief 初始化双摩擦轮与拨弹盘电机实例, 上电默认全部停机无力
 */
void ShootInit()
{
    // 摩擦轮通用配置 (M3508 单速度环, 反馈单位为转子 deg/s)
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 5.0f,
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
    // 左摩擦轮: CAN1 ID 7 (与右轮反向旋转向外推弹)
    friction_config.can_init_config.tx_id = 7;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_l = DJIMotorInit(&friction_config);

    // 右摩擦轮: CAN1 ID 6
    friction_config.can_init_config.tx_id = 6;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r = DJIMotorInit(&friction_config);

    // 拨弹盘电机: CAN1 ID 5, M3508 (位置-速度串级, 支持急停/预上膛位置环与供弹/连发速度环切换)
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 5,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.3f,
                .Ki = 0.00f,
                .Kd = 0.00f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 2000.0f,
                .MaxOut = 5000.0f,
            },
            .speed_PID = {
                .Kp = 3.0f,
                .Ki = 7.0f,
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

    // 上电默认停机无力, 等待遥控器解锁后再使能
    DJIMotorStop(friction_l);
    DJIMotorStop(friction_r);
    DJIMotorStop(loader);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/**
 * @brief 发射机构核心控制任务 (200Hz)
 * @note  执行顺序: 刷新双轮在线/电流观测 -> 停机保护 -> 摩擦轮斜坡与稳态基线 -> 拨弹盘单发/退弹/连发控制
 */
void ShootTask()
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    float now_ms = DWT_GetTimeline_ms();
    // 20ms 守护在线判定: 任一摩擦轮断帧时禁止闭环供弹, 防止旧电流值掩盖出弹导致扫射
    uint8_t fric_online = (DaemonIsOnline(friction_l->daemon) && DaemonIsOnline(friction_r->daemon)) ? 1U : 0U;

    // 刷新左右轮核心观测量, 并计算双轮平均绝对电流及其相对空载基线的增量
    shoot_fric_l_curr = (float)friction_l->measure.real_current;
    shoot_fric_r_curr = (float)friction_r->measure.real_current;
    shoot_fric_l_rpm = friction_l->measure.speed_aps / 6.0f;
    shoot_fric_r_rpm = friction_r->measure.speed_aps / 6.0f;

    float curr_avg = 0.5f * (fabsf(shoot_fric_l_curr) + fabsf(shoot_fric_r_curr));
    float curr_delta = curr_avg - fric_curr_base;

    // 无力/急停保护: 立即停止三台发射电机并清空所有内部状态
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
        fric_ramp_ref = 0.0f;
        fric_ready = 0;
        fric_stable = 0;
        fric_ramp_reached = 0;
        jam_state = 0;
        jam_block_cnt = 0;
        jam_reverse_cnt = 0;
        hibernate_time = 0.0f;
        dead_time = 0.0f;
        ShootResetSingleFSM();
        PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
        return;
    }

    DJIMotorEnable(loader);

    /* -------------------- 1. 摩擦轮控制与稳态基线判定 -------------------- */
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);

        // 斜坡软启动 (每 5ms 步进 500 deg/s), 降低起步电流冲击
        if (fric_ramp_ref < shoot_fric_target_aps)
        {
            fric_ramp_ref += 500.0f;
            if (fric_ramp_ref > shoot_fric_target_aps)
                fric_ramp_ref = shoot_fric_target_aps;
        }
        else if (fric_ramp_ref > shoot_fric_target_aps)
        {
            fric_ramp_ref -= 500.0f;
            if (fric_ramp_ref < shoot_fric_target_aps)
                fric_ramp_ref = shoot_fric_target_aps;
        }

        DJIMotorSetRef(friction_l, fric_ramp_ref);
        DJIMotorSetRef(friction_r, fric_ramp_ref);

        // 双轮在线且达到就绪转速才置 fric_ready
        fric_ready = (fric_online &&
                      (!shoot_fric_ready_check_en ||
                       (fabsf(friction_l->measure.speed_aps) >= shoot_fric_ready_aps &&
                        fabsf(friction_r->measure.speed_aps) >= shoot_fric_ready_aps))) ? 1U : 0U;

        // 稳态判定: 斜坡到达目标并保持就绪超过 SHOOT_FRIC_STABLE_MS 才开放单发检测;
        // 单发进行中(single_state != SINGLE_IDLE)允许大弹丸出膛引起的短暂掉速, 不打断稳态标志
        if (fric_online && fabsf(fric_ramp_ref - shoot_fric_target_aps) < 1.0f &&
            (fric_ready || single_state != SINGLE_IDLE))
        {
            if (!fric_ramp_reached)
            {
                fric_ramp_reached = 1;
                fric_stable_start_ms = now_ms;
                fric_stable = 0;
            }
            else if (!fric_stable && fric_ready && (now_ms - fric_stable_start_ms) >= SHOOT_FRIC_STABLE_MS)
            {
                fric_stable = 1;
                fric_curr_base = curr_avg; // 刚进入稳态立即对齐基线, 防止基线从 0 爬升导致误判
                curr_delta = 0.0f;
            }
        }
        else
        {
            fric_ramp_reached = 0;
            fric_stable = 0;
        }
    }
    else
    {
        // 关闭摩擦轮档: 真正下发零电流停机(DJIMotorStop), 避免闭环微抖
        fric_ramp_ref = 0.0f;
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        fric_ready = 0;
        fric_stable = 0;
        fric_ramp_reached = 0;
    }

    // 仅在待发稳态时慢速低通跟踪空载电流基线 (时间常数 ~250ms); 供弹期间自动冻结基线
    if (fric_stable && single_state == SINGLE_IDLE && shoot_cmd_recv.load_mode != LOAD_BURSTFIRE)
    {
        fric_curr_base += 0.02f * (curr_avg - fric_curr_base);
        curr_delta = curr_avg - fric_curr_base;
    }

    /* -------------------- 2. 拨弹盘控制 -------------------- */
    // 摩擦轮关闭、任一摩擦轮离线, 或(未在单发中且转速未就绪)时强制禁拨弹
    uint8_t fric_active = (shoot_cmd_recv.friction_mode == FRICTION_ON && fric_online) ? 1U : 0U;
    if (!fric_active || (!fric_ready && single_state == SINGLE_IDLE))
    {
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
        jam_state = 0;
        jam_block_cnt = 0;
        jam_reverse_cnt = 0;
        hibernate_time = 0.0f;
        dead_time = 0.0f;
        ShootResetSingleFSM();
    }
    else if (jam_state)
    {
        // 卡弹自动反转退弹 (持续 50 拍 = 250ms 后恢复)
        ShootResetSingleFSM();
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, shoot_loader_reverse_aps);
        if (++jam_reverse_cnt >= 50)
        {
            jam_state = 0;
            jam_reverse_cnt = 0;
            jam_block_cnt = 0;
        }
    }
    else if ((single_state != SINGLE_IDLE || shoot_cmd_recv.load_mode == LOAD_1_BULLET) &&
             shoot_cmd_recv.load_mode != LOAD_BURSTFIRE &&
             shoot_cmd_recv.load_mode != LOAD_REVERSE)
    {
        /* --- 无微动开关单发状态机 (收到单发上升沿后锁存执行完整周期) --- */
        if (single_state == SINGLE_IDLE && shoot_cmd_recv.load_mode == LOAD_1_BULLET)
        {
            if (fric_stable)
            {
                single_state = SINGLE_FEEDING;
                single_state_start_ms = now_ms;
                fire_detect_cnt = 0;
                jam_block_cnt = 0;
            }
            else
            {
                // 摩擦轮刚开启尚未稳速, 拒绝本次触发防止起速电流误判
                DJIMotorOuterLoop(loader, SPEED_LOOP);
                DJIMotorSetRef(loader, 0);
            }
        }

        if (single_state == SINGLE_FEEDING)
        {
            // 阶段 1: 恒速推弹并监测摩擦轮电流突变
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, shoot_single_feed_aps);

            if (curr_delta >= shoot_fire_curr_delta)
            {
                if (++fire_detect_cnt >= SHOOT_FIRE_CONFIRM_CNT)
                {
                    // 连续确认出弹 -> 立刻切位置环原位刹停, 防止惯性溜车顶出第二发
                    shoot_fired_cnt++;
                    single_brake_target_ref = LoaderAngleTargetRef(0.0f);
                    DJIMotorOuterLoop(loader, ANGLE_LOOP);
                    DJIMotorSetRef(loader, single_brake_target_ref);
                    single_state = SINGLE_BRAKE;
                    single_state_start_ms = now_ms;
                    fire_detect_cnt = 0;
                    jam_block_cnt = 0;
                }
            }
            else
            {
                fire_detect_cnt = 0;
            }

            // 供弹堵转保护: 连续 400ms (80 拍) 转速低于 300 deg/s 触发反转退弹
            if (single_state == SINGLE_FEEDING)
            {
                if (fabsf(loader->measure.speed_aps) < 300.0f)
                {
                    if (++jam_block_cnt >= 80)
                    {
                        jam_state = 1;
                        jam_reverse_cnt = 0;
                        ShootResetSingleFSM();
                    }
                }
                else
                {
                    jam_block_cnt = 0;
                }
            }

            // 空仓超时保护: 供弹超限仍未检测到出弹则停转进入冷却, 不执行预上膛
            if (single_state == SINGLE_FEEDING && (now_ms - single_state_start_ms) >= SHOOT_SINGLE_TIMEOUT_MS)
            {
                DJIMotorOuterLoop(loader, SPEED_LOOP);
                DJIMotorSetRef(loader, 0);
                single_state = SINGLE_COOLDOWN;
                single_state_start_ms = now_ms;
                jam_block_cnt = 0;
            }
        }
        else if (single_state == SINGLE_BRAKE)
        {
            // 阶段 2: 原位锁死保持 SHOOT_SINGLE_BRAKE_MS, 确保刚打出的弹丸完全离轮
            DJIMotorOuterLoop(loader, ANGLE_LOOP);
            DJIMotorSetRef(loader, single_brake_target_ref);

            if ((now_ms - single_state_start_ms) >= SHOOT_SINGLE_BRAKE_MS)
            {
                if (shoot_single_preload_deg > 0.5f)
                {
                    // 切入预上膛: 将下一发定角向前预推, 硬限幅保留至少 8° 安全余量
                    float preload_deg = shoot_single_preload_deg;
                    LIMIT_MIN_MAX(preload_deg, 0.0f, ONE_BULLET_DELTA_ANGLE - 8.0f);
                    float preload_rotor = preload_deg * REDUCTION_RATIO_LOADER;
                    single_preload_target_ref = LoaderAngleTargetRef(preload_rotor);
                    single_preload_target_raw = (loader->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
                                                    ? (loader->measure.total_angle - preload_rotor)
                                                    : (loader->measure.total_angle + preload_rotor);
                    preload_curr_armed = 0;
                    DJIMotorOuterLoop(loader, ANGLE_LOOP);
                    DJIMotorSetRef(loader, single_preload_target_ref);
                    single_state = SINGLE_PRELOAD;
                    single_state_start_ms = now_ms;
                }
                else
                {
                    DJIMotorOuterLoop(loader, SPEED_LOOP);
                    DJIMotorSetRef(loader, 0);
                    single_state = SINGLE_COOLDOWN;
                    single_state_start_ms = now_ms;
                }
            }
        }
        else if (single_state == SINGLE_PRELOAD)
        {
            // 阶段 3: 预上膛 (先等上一发电流拖尾回落再武装防走火检测, 防止误中止预推)
            if (!preload_curr_armed && curr_delta < 0.6f * SHOOT_PRELOAD_ABORT_DELTA)
                preload_curr_armed = 1;

            uint8_t touch_abort = (preload_curr_armed && curr_delta >= SHOOT_PRELOAD_ABORT_DELTA) ? 1U : 0U;
            uint8_t reached = (fabsf(loader->measure.total_angle - single_preload_target_raw) <= 30.0f) ? 1U : 0U;
            uint8_t timeout = ((now_ms - single_state_start_ms) >= SHOOT_SINGLE_PRELOAD_MS) ? 1U : 0U;

            // 提前蹭轮、到达目标角(误差 <= 1.6°输出轴)或超时, 均立即停转切入冷却
            if (touch_abort || reached || timeout)
            {
                DJIMotorOuterLoop(loader, SPEED_LOOP);
                DJIMotorSetRef(loader, 0);
                single_state = SINGLE_COOLDOWN;
                single_state_start_ms = now_ms;
            }
            else
            {
                DJIMotorOuterLoop(loader, ANGLE_LOOP);
                DJIMotorSetRef(loader, single_preload_target_ref);
            }
        }
        else if (single_state == SINGLE_COOLDOWN)
        {
            // 阶段 4: 冷却等待摩擦轮转速就绪且电流回落至阈值一半以下 (带 +300ms 兜底防卡死)
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0);
            float cool_elapsed = now_ms - single_state_start_ms;
            if ((cool_elapsed >= SHOOT_SINGLE_COOLDOWN_MS &&
                 fric_ready &&
                 curr_delta < 0.5f * shoot_fire_curr_delta) ||
                cool_elapsed >= (SHOOT_SINGLE_COOLDOWN_MS + 300.0f))
            {
                single_state = SINGLE_IDLE;
            }
        }
    }
    else
    {
        /* --- 非单发模式: 停转 / 三发 / 连发 / 手动反转 --- */
        ShootResetSingleFSM();

        if (!fric_ready)
        {
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, 0);
            PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
            return;
        }

        // 三发模式位置环不应期保护
        if (hibernate_time + dead_time > now_ms)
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

        case LOAD_3_BULLET:
            DJIMotorOuterLoop(loader, ANGLE_LOOP);
            DJIMotorSetRef(loader, LoaderAngleTargetRef(3.0f * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER));
            hibernate_time = now_ms;
            dead_time = 450.0f;
            break;

        case LOAD_BURSTFIRE:
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360.0f * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE);
            // 连发堵转检测: 连续 500ms (100 拍) 转速低于 300 deg/s 触发反转退弹
            if (fabsf(loader->measure.speed_aps) < 300.0f)
            {
                if (++jam_block_cnt >= 100)
                {
                    jam_state = 1;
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

    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}
