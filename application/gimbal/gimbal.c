#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "arm_math.h"
#include "bsp_dwt.h"

#define GM6020_NM_TO_CURRENT_CNT (16384.0f / (3.0f * 0.741f)) // GM6020 0x1FE电流模式: 1 N·m ≈ 7370.2 counts

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *yaw_motor, *pitch_motor;

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

/* Yaw 一阶速度型扰动观测器 (DOB) 参数与状态, 非 static volatile 供 EmberProbe 实时读写 */
volatile uint8_t yaw_dob_enable = 1;     // 1: 注入前馈补偿, 0: 仅观测不注入(便于对比效果)
volatile float yaw_dob_j_kg_m2 = 0.022f; // 名义转动惯量 J (kg·m^2), 保守初值防止过估发散
volatile float yaw_dob_b_nms = 0.01f;    // 名义粘性阻尼 B (N·m·s/rad)
volatile float yaw_dob_wc = 35.0f;       // 观测器低通截止角频率 wc (rad/s, 35 ≈ 5.6Hz)
volatile float yaw_dob_gain = 0.7f;      // 补偿系数 [0, 1.0]
volatile float yaw_dob_limit = 4000.0f;  // DOB 前馈电流限幅 (GM6020 电流计数)
volatile float yaw_dob_p = 0.0f;         // DOB 内部滤波状态
volatile float yaw_dob_d_hat = 0.0f;     // 实时观测到的总扰动 (电流计数, 正方向同 Gyro[2])
float yaw_dob_ff = 0.0f;                 // 实际注入的 Yaw 扰动补偿电流前馈 (-gain * d_hat, 供指针绑定)
static uint32_t yaw_dob_dwt_cnt = 0;     // DOB 采样周期 DWT 计数

volatile float pitch_gravity_k = 3600.0f;          // Pitch重力补偿电流前馈系数(可在EmberProbe实时微调或取反)
volatile float pitch_gravity_angle_offset = 87.0f; // 重心偏置角(度): 0°为K*sin(Roll), 90°等效K*cos(Roll)
float pitch_gravity_ff = 0.0f;                     // 实时计算的Pitch重力补偿电流前馈值(GM6020电流计数)

/* Pitch 一阶速度型扰动观测器 (DOB), 仅观测并抵消重力前馈外的残余扰动/摩擦/后坐力 */
volatile uint8_t pitch_dob_enable = 1;             // 1: 注入Pitch DOB补偿; 0: 仅观测不注入(便于对比效果)
volatile float pitch_dob_j_kg_m2 = 0.0125f;         // Pitch名义转动惯量 J (kg·m^2), 保守初值防过估发散
volatile float pitch_dob_b_nms = 0.008f;           // Pitch名义粘性阻尼 B (N·m·s/rad)
volatile float pitch_dob_wc = 28.0f;               // 观测器低通截止角频率 wc (rad/s, 25 ≈ 4.0Hz)
volatile float pitch_dob_gain = 0.8f;              // 补偿系数 [0, 0.9] (严格 <1 保证稳定)
volatile float pitch_dob_limit = 4000.0f;          // Pitch DOB前馈电流限幅 (GM6020电流计数)
volatile float pitch_dob_p = 0.0f;                 // DOB内部滤波状态
volatile float pitch_dob_d_hat = 0.0f;             // 实时观测到的残余扰动 (扣除重力前馈后的未知扰动)
volatile float pitch_dob_ff = 0.0f;                // 实际注入的Pitch DOB前馈 (-gain * d_hat)
static uint32_t pitch_dob_dwt_cnt = 0;             // Pitch DOB采样周期DWT计数

float pitch_total_ff = 0.0f;                       // Pitch总电流前馈 = pitch_gravity_ff + pitch_dob_ff (供指针绑定)
volatile float pitch_pid_out = 0.0f;               // 扣除总前馈后的Pitch速度环PID总输出电流
volatile float pitch_pid_iout = 0.0f;              // 扣除总前馈后的Pitch速度环积分电流(稳态看补偿最直观)
volatile float pitch_real_curr = 0.0f;             // Pitch电机实际反馈电流(GM6020原始计数)

/* Yaw 角度环(外环)在线调参参数, 非 static volatile 供 EmberProbe 实时读写 (输出为期望角速度 rad/s) */
volatile float yaw_manual_angle_kp = 0.21f;      // 手动模式 Yaw 外环 Kp (rad/s per deg, 与线上 09c47d4 调参保持一致)
volatile float yaw_manual_angle_kd = 0.007f;     // 手动模式 Yaw 外环 Kd
volatile float yaw_manual_angle_maxout = 10.0f;  // 手动模式 Yaw 最大角速度限幅 (rad/s)

volatile float yaw_vision_angle_kp = 0.32f;      // 自瞄模式 Yaw 外环 Kp (提升约60%加快跟瞄响应)
volatile float yaw_vision_angle_kd = 0.010f;     // 自瞄模式 Yaw 外环 Kd (匹配Kp提升抑制超调)
volatile float yaw_vision_angle_maxout = 14.0f;  // 自瞄模式 Yaw 最大角速度限幅 (rad/s, 约800 deg/s)

static BMI088Instance *bmi088; // 云台IMU
void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.21f,
                .Ki = 0.0f,
                .Kd = 0.007f,
                .DeadBand = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2.0f,
                .MaxOut = 10.0f,
            },
            .speed_PID = {
                .Kp = 5800.0f,
                .Ki = 10000.0f,
                .Kd = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .Output_LPF_RC = 0.002f,
                .IntegralLimit = 5000.0f,
                .MaxOut = 16000.0f, // GM6020 0x1FE 电流控制上限 [-16384, 16384]
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            // 使用 1kHz 一阶低通滤波后的 Gyro[Z], 抑制高频噪声经高 Kp 放大导致的云台微颤
            .other_speed_feedback_ptr = &ins_gyro_lpf[Z],
            .current_feedforward_ptr = &yaw_dob_ff,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
            .feedforward_flag = CURRENT_FEEDFORWARD,
        },
        .motor_type = GM6020};
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 0.33, // 10
                .Ki = 0,
                .Kd = 0.006,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2,
                .MaxOut = 8,
            },
            .speed_PID = {
                .Kp = 3666,  // 50
                .Ki = 2000, // 350
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .Output_LPF_RC = 0.002f,
                .IntegralLimit = 2200,
                .MaxOut = 16000, // GM6020 0x1FE 电流控制上限 [-16384, 16384]
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->Roll,
            // 实际安装朝向下陀螺仪Roll对应云台Pitch，使用 1kHz 低通滤波后的 Gyro[Y]
            .other_speed_feedback_ptr = &ins_gyro_lpf[Y],
            .current_feedforward_ptr = &pitch_total_ff,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
            .feedforward_flag = CURRENT_FEEDFORWARD,
        },
        .motor_type = GM6020,
    };
    // 电机对total_angle闭环,上电时默认先停机无力,等待遥控器进入工作模式再使能
    yaw_motor = DJIMotorInit(&yaw_config);
    pitch_motor = DJIMotorInit(&pitch_config);
    DJIMotorStop(yaw_motor);
    DJIMotorStop(pitch_motor);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    DWT_GetDeltaT(&yaw_dob_dwt_cnt);
    DWT_GetDeltaT(&pitch_dob_dwt_cnt);
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    // 根据手动/自瞄状态动态切换 Yaw 外环参数 (支持 EmberProbe 在线调参, 并加安全限幅)
    float yaw_kp = gimbal_cmd_recv.vision_aim_active ? yaw_vision_angle_kp : yaw_manual_angle_kp;
    float yaw_kd = gimbal_cmd_recv.vision_aim_active ? yaw_vision_angle_kd : yaw_manual_angle_kd;
    float yaw_maxout = gimbal_cmd_recv.vision_aim_active ? yaw_vision_angle_maxout : yaw_manual_angle_maxout;
    LIMIT_MIN_MAX(yaw_kp, 0.05f, 1.0f);
    LIMIT_MIN_MAX(yaw_kd, 0.0f, 0.05f);
    LIMIT_MIN_MAX(yaw_maxout, 2.0f, 20.0f);
    yaw_motor->motor_controller.angle_PID.Kp = yaw_kp;
    yaw_motor->motor_controller.angle_PID.Kd = yaw_kd;
    yaw_motor->motor_controller.angle_PID.MaxOut = yaw_maxout;

    // 根据pitch电机编码器[PITCH_MIN_ECD, PITCH_MAX_ECD]动态限制IMU目标角
    // IMU Roll与pitch_motor->measure.ecd极性相反: ecd减小->Roll增大, ecd增大->Roll减小
    float pitch_ref = gimbal_cmd_recv.pitch;
    if (pitch_motor->measure.ecd != 0)
    {
        float pitch_max = gimba_IMU_data->Roll + ((float)pitch_motor->measure.ecd - PITCH_MIN_ECD) * ECD_ANGLE_COEF_DJI;
        float pitch_min = gimba_IMU_data->Roll - (PITCH_MAX_ECD - (float)pitch_motor->measure.ecd) * ECD_ANGLE_COEF_DJI;
        LIMIT_MIN_MAX(pitch_ref, pitch_min, pitch_max);
    }

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DJIMotorStop(yaw_motor);
        DJIMotorStop(pitch_motor);
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, pitch_ref);
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, pitch_ref);
        break;
    default:
        break;
    }

    // Yaw 一阶速度型 DOB (无微分形式): d_hat = Q(s)*(J*s*w + B*w - u)
    // 正方向与 Gyro[2] 一致, 叠加在速度环输出之后、feedback_reverse_flag 之前
    float dob_dt = DWT_GetDeltaT(&yaw_dob_dwt_cnt);
    LIMIT_MIN_MAX(dob_dt, 0.0005f, 0.02f);
    float j_cnt = yaw_dob_j_kg_m2 * GM6020_NM_TO_CURRENT_CNT;
    float b_cnt = yaw_dob_b_nms * GM6020_NM_TO_CURRENT_CNT;
    float omega = ins_gyro_lpf[Z];

    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        yaw_dob_p = j_cnt * yaw_dob_wc * omega;
        yaw_dob_d_hat = 0.0f;
        yaw_dob_ff = 0.0f;
    }
    else
    {
        float u_applied = yaw_motor->motor_controller.speed_PID.Output + yaw_dob_ff;
        LIMIT_MIN_MAX(u_applied, -16384.0f, 16384.0f);
        float alpha = (yaw_dob_wc * dob_dt) / (1.0f + yaw_dob_wc * dob_dt);
        yaw_dob_p += alpha * (u_applied + (j_cnt * yaw_dob_wc - b_cnt) * omega - yaw_dob_p);
        yaw_dob_d_hat = j_cnt * yaw_dob_wc * omega - yaw_dob_p;

        if (yaw_dob_enable)
        {
            float ff = -yaw_dob_gain * yaw_dob_d_hat;
            LIMIT_MIN_MAX(ff, -yaw_dob_limit, yaw_dob_limit);
            yaw_dob_ff = ff;
        }
        else
        {
            yaw_dob_ff = 0.0f;
        }
    }

    // Pitch 重力补偿电流前馈 + 一阶速度型 DOB (叠加在速度环电流输出之后、feedback_reverse_flag 之前)
    float p_dob_dt = DWT_GetDeltaT(&pitch_dob_dwt_cnt);
    LIMIT_MIN_MAX(p_dob_dt, 0.0005f, 0.02f);
    float p_j_cnt = pitch_dob_j_kg_m2 * GM6020_NM_TO_CURRENT_CNT;
    float p_b_cnt = pitch_dob_b_nms * GM6020_NM_TO_CURRENT_CNT;
    float p_omega = ins_gyro_lpf[Y];

    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        pitch_gravity_ff = 0.0f;
        pitch_dob_p = p_j_cnt * pitch_dob_wc * p_omega;
        pitch_dob_d_hat = 0.0f;
        pitch_dob_ff = 0.0f;
        pitch_total_ff = 0.0f;
    }
    else
    {
        pitch_gravity_ff = pitch_gravity_k * arm_sin_f32((gimba_IMU_data->Roll + pitch_gravity_angle_offset) * DEGREE_2_RAD);

        // u_eff 不含 pitch_gravity_ff, 故 d_hat 仅估计重力前馈未抵消的残余扰动, 避免双重叠加
        float p_u_eff = pitch_motor->motor_controller.speed_PID.Output + pitch_dob_ff;
        LIMIT_MIN_MAX(p_u_eff, -16384.0f, 16384.0f);
        float p_alpha = (pitch_dob_wc * p_dob_dt) / (1.0f + pitch_dob_wc * p_dob_dt);
        pitch_dob_p += p_alpha * (p_u_eff + (p_j_cnt * pitch_dob_wc - p_b_cnt) * p_omega - pitch_dob_p);
        pitch_dob_d_hat = p_j_cnt * pitch_dob_wc * p_omega - pitch_dob_p;

        if (pitch_dob_enable)
        {
            float gain = pitch_dob_gain;
            LIMIT_MIN_MAX(gain, 0.0f, 0.9f); // 严格小于 1 保证代数环稳定
            float p_ff = -gain * pitch_dob_d_hat;
            LIMIT_MIN_MAX(p_ff, -pitch_dob_limit, pitch_dob_limit);
            pitch_dob_ff = p_ff;
        }
        else
        {
            pitch_dob_ff = 0.0f;
        }

        float total_ff = pitch_gravity_ff + pitch_dob_ff;
        LIMIT_MIN_MAX(total_ff, -12000.0f, 12000.0f);
        pitch_total_ff = total_ff;
    }

    // 刷新 Pitch 电流观测量 (供 EmberProbe 标定重力补偿前馈)
    pitch_pid_out = pitch_motor->motor_controller.speed_PID.Output;
    pitch_pid_iout = pitch_motor->motor_controller.speed_PID.Iout;
    pitch_real_curr = (float)pitch_motor->measure.real_current;

    // 设置反馈数据,主要是imu和yaw/pitch的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;
    gimbal_feedback_data.pitch_motor_ecd = pitch_motor->measure.ecd;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}