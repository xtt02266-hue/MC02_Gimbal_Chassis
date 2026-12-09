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
#include "robot_def.h"
#include "dji_motor.h"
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
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;     // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb; // 底盘速度解算后的临时输出,待进行限幅

/* 底盘跟随云台 PD 控制器 (不加I防静摩擦/甩头积分饱和, 微分先行+低通滤波+滞回防边界抖动) */
static PIDInstance chassis_follow_pid;
static uint8_t chassis_follow_active = 0; // 滞回标志: >2.5°启动跟随, <1.0°停止跟随
volatile float chassis_follow_kp = 58.0f; // 底盘跟随 P 增益 (EmberProbe 可在线调)
volatile float chassis_follow_kd = 2.0f;  // 底盘跟随 D 阻尼 (EmberProbe 可在线调, 建议 1.0~8.0)

void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可 (M3508 单速度环, 反馈单位为转子 deg/s)
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 3.5f,
                .Ki = 7.9f,
                .Kd = 0.0f,
                .IntegralLimit = 5000.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 12000.0f,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
        },
        .motor_type = M3508,
    };
    // 实车电机 ID: 左后=1, 右后=2, 右前=3, 左前=4; 左侧正转前进, 右侧反转前进
    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lf = DJIMotorInit(&chassis_motor_config);

    // 上电默认停机无力,等待遥控器进入工作模式再使能
    DJIMotorStop(motor_lf);
    DJIMotorStop(motor_rf);
    DJIMotorStop(motor_lb);
    DJIMotorStop(motor_rb);

    // 初始化底盘跟随 PD 控制器 (微分先行 + 微分低通滤波; 死区改由滞回+连续减死区处理, 避免边界硬跳变)
    PID_Init_Config_s follow_pid_cfg = {
        .Kp = chassis_follow_kp,
        .Ki = 0.0f,
        .Kd = chassis_follow_kd,
        .DeadBand = 0.0f,
        .Improve = PID_Derivative_On_Measurement | PID_DerivativeFilter,
        .Derivative_LPF_RC = 0.02f, // ~8Hz 微分低通滤波, 抑制编码器量化毛刺
        .MaxOut = 6000.0f,
    };
    PIDInit(&chassis_follow_pid, &follow_pid_cfg);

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
 * @brief 计算每个轮毂电机的输出,X型麦轮正运动学解算
 *        标准右手系: chassis_vx 前进为正, chassis_vy 左移为正, wz 逆时针为正
 *        四轮 motor_reverse_flag 已处理左右对称, 正值统一代表该轮向前滚动
 */
static void MecanumCalculate()
{
    vt_lf = chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER;
    vt_lb = chassis_vx + chassis_vy - chassis_cmd_recv.wz * LB_CENTER;
    vt_rf = chassis_vx + chassis_vy + chassis_cmd_recv.wz * RF_CENTER;
    vt_rb = chassis_vx - chassis_vy + chassis_cmd_recv.wz * RB_CENTER;
}

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 功率限制待添加
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.chassis_power_buffer;

    // 静止完全停稳静音保护: 四轮目标均为 0 且转速 < 60 deg/s 时直接停机发 0 电流, 消除零速内耗与齿轮异响
    if (chassis_cmd_recv.chassis_mode != CHASSIS_ZERO_FORCE)
    {
        if (vt_lf == 0.0f && vt_rf == 0.0f && vt_lb == 0.0f && vt_rb == 0.0f &&
            fabsf(motor_lf->measure.speed_aps) < 60.0f &&
            fabsf(motor_rf->measure.speed_aps) < 60.0f &&
            fabsf(motor_lb->measure.speed_aps) < 60.0f &&
            fabsf(motor_rb->measure.speed_aps) < 60.0f)
        {
            motor_lf->motor_controller.speed_PID.Iout = 0.0f;
            motor_rf->motor_controller.speed_PID.Iout = 0.0f;
            motor_lb->motor_controller.speed_PID.Iout = 0.0f;
            motor_rb->motor_controller.speed_PID.Iout = 0.0f;
            DJIMotorStop(motor_lf);
            DJIMotorStop(motor_rf);
            DJIMotorStop(motor_lb);
            DJIMotorStop(motor_rb);
        }
        else
        {
            DJIMotorEnable(motor_lf);
            DJIMotorEnable(motor_rf);
            DJIMotorEnable(motor_lb);
            DJIMotorEnable(motor_rb);
        }
    }

    // 完成功率限制后进行电机参考输入设定
    DJIMotorSetRef(motor_lf, vt_lf);
    DJIMotorSetRef(motor_rf, vt_rf);
    DJIMotorSetRef(motor_lb, vt_lb);
    DJIMotorSetRef(motor_rb, vt_rb);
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
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
    }
    else
    { // 正常工作
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
        chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台(滞回: >2.5°启动跟随, <1.0°停止; 减去1.0°连续死区消除边界阶跃)
    {
        float abs_off = fabsf(chassis_cmd_recv.offset_angle);
        if (!chassis_follow_active && abs_off > 2.5f)
            chassis_follow_active = 1;
        else if (chassis_follow_active && abs_off < 1.0f)
            chassis_follow_active = 0;

        float eff_off = 0.0f;
        if (chassis_cmd_recv.offset_angle > 1.0f)
            eff_off = chassis_cmd_recv.offset_angle - 1.0f;
        else if (chassis_cmd_recv.offset_angle < -1.0f)
            eff_off = chassis_cmd_recv.offset_angle + 1.0f;

        if (!chassis_follow_active)
        {
            chassis_cmd_recv.wz = 0.0f;
            chassis_follow_pid.Last_Measure = -eff_off;
            chassis_follow_pid.Last_Err = eff_off;
            chassis_follow_pid.Last_Dout = 0.0f;
            chassis_follow_pid.Output = 0.0f;
            DWT_GetDeltaT(&chassis_follow_pid.DWT_CNT);
        }
        else
        {
            chassis_follow_pid.Kp = chassis_follow_kp;
            chassis_follow_pid.Kd = chassis_follow_kd;
            chassis_cmd_recv.wz = PIDCalculate(&chassis_follow_pid, -eff_off, 0.0f);
        }
        break;
    }
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动;先给较低调试转速,稳定后可调高
        chassis_cmd_recv.wz = 2400.0f;
        break;
    default:
        break;
    }

    // 非跟随模式下复位滞回与微分历史值, 避免从自旋/无力切回跟随时第一拍产生 D 项突刺
    if (chassis_cmd_recv.chassis_mode != CHASSIS_FOLLOW_GIMBAL_YAW)
    {
        chassis_follow_active = 0;
        chassis_follow_pid.Last_Measure = -chassis_cmd_recv.offset_angle;
        chassis_follow_pid.Last_Err = chassis_cmd_recv.offset_angle;
        chassis_follow_pid.Last_Dout = 0.0f;
        chassis_follow_pid.Output = 0.0f;
        DWT_GetDeltaT(&chassis_follow_pid.DWT_CNT);
    }

    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;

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