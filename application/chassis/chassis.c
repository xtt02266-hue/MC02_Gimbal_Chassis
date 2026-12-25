/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "chassis_climb.h"
#include "robot_def.h"
#include "dmmotor.h"
// #include "super_cap.h"
#include "message_center.h"
// #include "referee_task.h"

#include "general_def.h"
#include "bsp_dwt.h"
// #include "referee_UI.h"
#include "arm_math.h"
#include <math.h>

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

/* 原 M3508 麦轮解算输出(转子 deg/s) -> DM-S3519-1EC 输出轴角速度(rad/s) 换算系数 */
#define CHASSIS_WHEEL_ROTOR_DPS_TO_OUT_RAD_S (DEGREE_2_RAD / DM3519_REDUCTION_RATIO)
#define CHASSIS_WHEEL_MAX_RAD_S              40.0f // DM-S3519-1EC 额定 395rpm (41.4 rad/s), 留安全余量

/* 底盘轮毂 MIT 纯力控在线调参变量 (供 EmberProbe 实时读写) */
volatile float chassis_wheel_max_torque = 5.0f; // 单轮最大输出力矩限幅 (N·m, 额定 3.5 / 峰值 7.8)
volatile float chassis_wheel_kd_damp    = 0.1f; // MIT 纯力控附加硬件阻尼 Kd (0 为严格纯力控)

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

// static referee_info_t* referee_data; // 用于获取裁判系统的数据(暂未接裁判系统)
// static Referee_Interactive_info_t ui_data; // UI数据

// static SuperCapInstance *cap;                                       // 超级电容(暂未接超电)
static DMMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back (DM-S3519-1EC MIT)
static uint8_t chassis_wheel_was_stopped = 1;                      // 停机边沿标志, 切无力档时触发一次故障清除

/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;     // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb; // 底盘速度解算后的临时输出,待进行限幅

void ChassisInit()
{
    // 四个轮子使用 DM-S3519-1EC (DM3520-1EC 驱动器), 独占 hcan1, 500Hz 错峰 MIT 纯力控速度环
    // 反馈速度单位为输出轴 rad/s, 速度环输出为输出轴力矩 N·m (经 MIT t_ff 下发)
    DMMotor_Init_Config_s chassis_motor_config = {
        .base = {
            .can_init_config = {
                .can_handle = &CHASSIS_WHEEL_CAN,
            },
            .controller_param_init_config = {
                .speed_PID = {
                    .Kp = 0.5f,
                    .Ki = 0.8f,
                    .Kd = 0.0f,
                    .IntegralLimit = 1.0f,
                    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                    .MaxOut = 3.5f,
                },
            },
            .controller_setting_init_config = {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type = SPEED_LOOP,
                .close_loop_type = SPEED_LOOP,
            },
            .motor_type = DM3519,
        },
        .range = {
            .p_max  = DM3519_P_MAX,
            .v_max  = DM3519_V_MAX,
            .t_max  = DM3519_T_MAX,
            .kp_max = DM3519_KP_MAX,
            .kd_max = DM3519_KD_MAX,
        },
        .ctrl_mode  = DM_CTRL_CASCADE_TORQUE,
        .max_torque = chassis_wheel_max_torque,
        .kd_damp    = chassis_wheel_kd_damp,
        .tx_div     = 2, // 500Hz 错峰发送, CAN1 峰值固定 2发2收 = 4帧/ms
        .tx_phase   = 0,
    };

    // 实车电机 ID (hcan1)
    // 左侧正转前进, 右侧反转前进 (与原麦轮运动学方向保持一致)
    chassis_motor_config.base.can_init_config.tx_id = CHASSIS_WHEEL_LB_TX_ID;
    chassis_motor_config.base.can_init_config.rx_id = CHASSIS_WHEEL_LB_RX_ID;
    chassis_motor_config.base.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.tx_phase = 0;
    motor_lb = DMMotorInit(&chassis_motor_config);

    chassis_motor_config.base.can_init_config.tx_id = CHASSIS_WHEEL_RB_TX_ID;
    chassis_motor_config.base.can_init_config.rx_id = CHASSIS_WHEEL_RB_RX_ID;
    chassis_motor_config.base.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    chassis_motor_config.tx_phase = 0;
    motor_rb = DMMotorInit(&chassis_motor_config);

    chassis_motor_config.base.can_init_config.tx_id = CHASSIS_WHEEL_RF_TX_ID;
    chassis_motor_config.base.can_init_config.rx_id = CHASSIS_WHEEL_RF_RX_ID;
    chassis_motor_config.base.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    chassis_motor_config.tx_phase = 1;
    motor_rf = DMMotorInit(&chassis_motor_config);

    chassis_motor_config.base.can_init_config.tx_id = CHASSIS_WHEEL_LF_TX_ID;
    chassis_motor_config.base.can_init_config.rx_id = CHASSIS_WHEEL_LF_RX_ID;
    chassis_motor_config.base.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    chassis_motor_config.tx_phase = 1;
    motor_lf = DMMotorInit(&chassis_motor_config);

    // 上电默认停机无力,等待遥控器进入工作模式再使能
    DMMotorStop(motor_lf);
    DMMotorStop(motor_rf);
    DMMotorStop(motor_lb);
    DMMotorStop(motor_rb);

    // 初始化登阶双关节电机 (DM8009P on hcan3, 默认停机无力)
    ChassisClimbInit();

    // 暂未接裁判系统与超级电容,先注释掉避免占用串口/CAN2
    // referee_data = UITaskInit(&huart1,&ui_data);

    // SuperCap_Init_Config_s cap_conf = {
    //     .can_config = {
    //         .can_handle = &hcan2,
    //         .tx_id = 0x302,
    //         .rx_id = 0x301,
    //     }};
    // cap = SuperCapInit(&cap_conf);

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,O型麦轮(俯视O型)正运动学解算
 *        标准右手系: chassis_vx 前进为正, chassis_vy 左移为正, wz 逆时针为正
 *        四轮 motor_reverse_flag 已处理左右对称, 正值统一代表该轮向前滚动
 */
static void MecanumCalculate()
{
    vt_lf = chassis_vx + chassis_vy - chassis_cmd_recv.wz * LF_CENTER;
    vt_lb = chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER;
    vt_rf = chassis_vx - chassis_vy + chassis_cmd_recv.wz * RF_CENTER;
    vt_rb = chassis_vx + chassis_vy + chassis_cmd_recv.wz * RB_CENTER;
}

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 功率限制待添加 (后续可直接利用 motor->measure.torque * motor->measure.velocity 做力矩-功率模型)
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.chassis_power_buffer;

    float t_limit = chassis_wheel_max_torque;
    LIMIT_MIN_MAX(t_limit, 0.0f, DM3519_T_MAX);
    float kd_damp = chassis_wheel_kd_damp;
    LIMIT_MIN_MAX(kd_damp, 0.0f, DM3519_KD_MAX);

    DMMotorSetTorqueLimit(motor_lf, t_limit);
    DMMotorSetTorqueLimit(motor_rf, t_limit);
    DMMotorSetTorqueLimit(motor_lb, t_limit);
    DMMotorSetTorqueLimit(motor_rb, t_limit);

    DMMotorSetKdDamp(motor_lf, kd_damp);
    DMMotorSetKdDamp(motor_rf, kd_damp);
    DMMotorSetKdDamp(motor_lb, kd_damp);
    DMMotorSetKdDamp(motor_rb, kd_damp);

    // 将麦轮解算目标(原 M3508 转子 deg/s)换算为 DM-S3519-1EC 输出轴角速度 (rad/s)
    float w_lf = vt_lf * CHASSIS_WHEEL_ROTOR_DPS_TO_OUT_RAD_S;
    float w_rf = vt_rf * CHASSIS_WHEEL_ROTOR_DPS_TO_OUT_RAD_S;
    float w_lb = vt_lb * CHASSIS_WHEEL_ROTOR_DPS_TO_OUT_RAD_S;
    float w_rb = vt_rb * CHASSIS_WHEEL_ROTOR_DPS_TO_OUT_RAD_S;

    LIMIT_MIN_MAX(w_lf, -CHASSIS_WHEEL_MAX_RAD_S, CHASSIS_WHEEL_MAX_RAD_S);
    LIMIT_MIN_MAX(w_rf, -CHASSIS_WHEEL_MAX_RAD_S, CHASSIS_WHEEL_MAX_RAD_S);
    LIMIT_MIN_MAX(w_lb, -CHASSIS_WHEEL_MAX_RAD_S, CHASSIS_WHEEL_MAX_RAD_S);
    LIMIT_MIN_MAX(w_rb, -CHASSIS_WHEEL_MAX_RAD_S, CHASSIS_WHEEL_MAX_RAD_S);

    DMMotorSetRef(motor_lf, w_lf);
    DMMotorSetRef(motor_rf, w_rf);
    DMMotorSetRef(motor_lb, w_lb);
    DMMotorSetRef(motor_rb, w_rb);
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    // 后续增加没收到消息的处理(双板的情况)
    // 获取新的控制信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        DMMotorStop(motor_lf);
        DMMotorStop(motor_rf);
        DMMotorStop(motor_lb);
        DMMotorStop(motor_rb);
        if (!chassis_wheel_was_stopped)
        {
            if (DMMotorHasFault(motor_lf)) DMMotorClearError(motor_lf);
            if (DMMotorHasFault(motor_rf)) DMMotorClearError(motor_rf);
            if (DMMotorHasFault(motor_lb)) DMMotorClearError(motor_lb);
            if (DMMotorHasFault(motor_rb)) DMMotorClearError(motor_rb);
            chassis_wheel_was_stopped = 1;
        }
        ChassisClimbStop(&chassis_feedback_data);
    }
    else
    { // 正常工作
        chassis_wheel_was_stopped = 0;
        DMMotorEnable(motor_lf);
        DMMotorEnable(motor_rf);
        DMMotorEnable(motor_lb);
        DMMotorEnable(motor_rb);
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW: // 不跟随云台: 透传 robot_cmd 下发的 wz (有云台为0, 无云台为左摇杆开环转向)
        LIMIT_MIN_MAX(chassis_cmd_recv.wz, -6000.0f, 6000.0f);
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台(offset_angle逆时针为正,底盘逆时针追随wz为正)
        if (fabsf(chassis_cmd_recv.offset_angle) < 1.5f)
            chassis_cmd_recv.wz = 0;
        else
        {
            chassis_cmd_recv.wz = 58.0f * chassis_cmd_recv.offset_angle;
            LIMIT_MIN_MAX(chassis_cmd_recv.wz, -6000.0f, 6000.0f);
        }
        break;
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动;先给较低调试转速,稳定后可调高
        chassis_cmd_recv.wz = 2200.0f;
        break;
    case CHASSIS_CLIMB: // 登阶模式下 wz 由 ChassisClimbUpdate() 统一对正/锁零
        chassis_cmd_recv.wz = 0;
        break;
    default:
        break;
    }

    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;

    // 登阶双关节电机控制 (与四轮速度同周期同步协同)
    if (chassis_cmd_recv.chassis_mode == CHASSIS_CLIMB)
    {
        ChassisClimbUpdate(&chassis_cmd_recv, &chassis_vx, &chassis_vy, &chassis_cmd_recv.wz, &chassis_feedback_data);
    }
    else if (chassis_cmd_recv.chassis_mode != CHASSIS_ZERO_FORCE)
    {
        ChassisClimbHold(&chassis_feedback_data);
    }

    // 根据控制模式进行正运动学解算,计算底盘输出
    MecanumCalculate();

    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}