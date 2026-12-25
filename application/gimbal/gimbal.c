#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "daemon.h"
#include <math.h>

static attitude_t *gimba_IMU_data;          // 板载 IMU 数据指针 (保留姿态回传兼容)
static DJIMotorInstance *yaw_motor;         // Yaw 轴: GM6020 自身编码器串级闭环
static DMMotorInstance *pitch_motor;        // Pitch 轴: DM4310 驱动器内部 MIT 位置闭环
static uint8_t gimbal_pitch_was_stopped = 1;// 停机边沿标志, 切入无力档时单次清除达妙故障码

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者 (云台反馈给 cmd)
static Subscriber_t *gimbal_sub;                  // cmd 控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给 cmd 的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自 cmd 的控制信息

/* ==================== 云台在线调参与观测全局变量 (供 EmberProbe 实时读写) ==================== */
/* Pitch 轴 DM4310 MIT 内部位置环参数: T = kp * (p_des - p) + kd * (0 - v), t_ff = 0 */
volatile float gimbal_pitch_mit_kp     = 25.0f; // MIT 位置刚度 Kp (范围 0 ~ 500, 觉得软可逐步加到 35~60)
volatile float gimbal_pitch_mit_kd     = 1.0f;  // MIT 速度阻尼 Kd (范围 0 ~ 5, 抑制到位超调与抖动)
volatile float gimbal_pitch_max_torque = 6.0f;  // Pitch 最大力矩保护上限 (N·m, DM4310 TMAX=10)

/* 实时观测变量 (统一为度 deg, 便于调参核对目标跟随与机械限位角度) */
volatile float gimbal_yaw_ref_deg      = 0.0f;
volatile float gimbal_yaw_meas_deg     = 0.0f;
volatile float gimbal_pitch_ref_deg    = 0.0f;
volatile float gimbal_pitch_meas_deg   = 0.0f;
volatile uint8_t gimbal_pitch_state    = 0;

void GimbalInit()
{
    gimba_IMU_data = INS_Init();

    /* Yaw 轴: GM6020 (hcan2, ID=2 -> 控制帧 0x1FE, 反馈帧 0x206)
     * 纯自身编码器闭环 (MOTOR_FEED):
     *   - 位置环反馈为 measure.total_angle (deg), 输出目标角速度 (deg/s)
     *   - 速度环反馈为 measure.speed_aps (deg/s), 输出 GM6020 电流指令 [-16384, 16384]
     *   - 自身编码器正方向与正电流方向一致, motor_reverse_flag 与 feedback_reverse_flag 均保持 NORMAL */
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &GIMBAL_YAW_CAN,
            .tx_id = GIMBAL_YAW_GM6020_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 15.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .DeadBand = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 60.0f,
                .MaxOut = 360.0f, // 最大旋转角速度限幅 (deg/s)
            },
            .speed_PID = {
                .Kp = 25.0f,
                .Ki = 40.0f,
                .Kd = 0.0f,
                .DeadBand = 0.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_OutputFilter,
                .Output_LPF_RC = 0.003f,
                .IntegralLimit = 4000.0f,
                .MaxOut = 12000.0f, // GM6020 0x1FE 电流上限 [-16384, 16384], 留安全余量
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .motor_type = GM6020,
    };

    /* Pitch 轴: DM4310 MIT 直接位置模式 (DM_CTRL_MIT_RAW, 200Hz 下发, t_ff = 0) */
    DMMotor_Init_Config_s pitch_config = {
        .base = {
            .can_init_config = {
                .can_handle = &GIMBAL_PITCH_CAN,
                .tx_id = GIMBAL_PITCH_DM_TX_ID,
                .rx_id = GIMBAL_PITCH_DM_RX_ID,
            },
            .controller_setting_init_config = {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type = ANGLE_LOOP,
                .close_loop_type = ANGLE_LOOP,
                .motor_reverse_flag = GIMBAL_PITCH_REVERSE,
                .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
                .feedforward_flag = FEEDFORWARD_NONE,
            },
            .motor_type = DM4310,
        },
        .range = {
            .p_max  = DM4310_P_MAX,
            .v_max  = DM4310_V_MAX,
            .t_max  = DM4310_T_MAX,
            .kp_max = DM4310_KP_MAX,
            .kd_max = DM4310_KD_MAX,
        },
        .ctrl_mode  = DM_CTRL_MIT_RAW,
        .max_torque = gimbal_pitch_max_torque,
        .kd_damp    = 0.0f,
        .tx_div     = GIMBAL_PITCH_DM_TX_DIV, // 1000Hz / 5 = 200Hz
        .tx_phase   = 0,
    };

    yaw_motor = DJIMotorInit(&yaw_config);
    pitch_motor = DMMotorInit(&pitch_config);

    // 上电默认停机无力, 等待遥控器解锁使能
    DJIMotorStop(yaw_motor);
    DMMotorStop(pitch_motor);

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务 (200Hz) */
void GimbalTask()
{
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    uint8_t yaw_online = (yaw_motor != NULL && yaw_motor->feed_cnt != 0U && DaemonIsOnline(yaw_motor->daemon)) ? 1U : 0U;
    uint8_t pitch_online = (pitch_motor != NULL && DMMotorIsOnline(pitch_motor) && pitch_motor->measure.seen) ? 1U : 0U;

    float yaw_meas_deg = (yaw_motor != NULL) ? yaw_motor->measure.total_angle : 0.0f;
    float pitch_meas_rad = (pitch_motor != NULL) ? pitch_motor->measure.position : 0.0f;
    float pitch_meas_deg = pitch_meas_rad * RAD_2_DEGREE;

    gimbal_yaw_meas_deg = yaw_meas_deg;
    gimbal_pitch_meas_deg = pitch_meas_deg;
    gimbal_pitch_state = (pitch_motor != NULL) ? pitch_motor->measure.state : 0U;

    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        DJIMotorStop(yaw_motor);
        DMMotorStop(pitch_motor);
        DMMotorSetMIT(pitch_motor, pitch_meas_rad, 0.0f, 0.0f, 0.0f, 0.0f);

        if (!gimbal_pitch_was_stopped)
        {
            if (DMMotorHasFault(pitch_motor))
                DMMotorClearError(pitch_motor);
            gimbal_pitch_was_stopped = 1;
        }

        gimbal_yaw_ref_deg = yaw_meas_deg;
        gimbal_pitch_ref_deg = pitch_meas_deg;
    }
    else
    {
        gimbal_pitch_was_stopped = 0;

        /* Yaw GM6020: 确认已收到首帧编码器数据后再闭环使能, 防止未上电期间对 0° 积攒误差 */
        if (yaw_online)
        {
            DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, MOTOR_FEED);
            DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, MOTOR_FEED);
            DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
            DJIMotorEnable(yaw_motor);
            gimbal_yaw_ref_deg = gimbal_cmd_recv.yaw;
        }
        else
        {
            DJIMotorStop(yaw_motor);
            gimbal_yaw_ref_deg = yaw_meas_deg;
        }

        /* Pitch DM4310: MIT 内部位置控制 (p_des, v_des=0, kp, kd, t_ff=0)
         * DMMotorEnable 后若电机尚未应答上线, DMMotorControl 内部会自动发 0xFC 使能帧与全零探活帧 */
        float kp = gimbal_pitch_mit_kp;
        LIMIT_MIN_MAX(kp, 0.0f, DM4310_KP_MAX);
        float kd = gimbal_pitch_mit_kd;
        LIMIT_MIN_MAX(kd, 0.0f, DM4310_KD_MAX);
        float t_limit = gimbal_pitch_max_torque;
        LIMIT_MIN_MAX(t_limit, 0.0f, DM4310_T_MAX);

        DMMotorSetTorqueLimit(pitch_motor, t_limit);
        DMMotorEnable(pitch_motor);

        if (pitch_online)
        {
            float pitch_ref_rad = gimbal_cmd_recv.pitch * DEGREE_2_RAD;
            LIMIT_MIN_MAX(pitch_ref_rad, -DM4310_P_MAX, DM4310_P_MAX);
            DMMotorSetMIT(pitch_motor, pitch_ref_rad, 0.0f, kp, kd, 0.0f);
            gimbal_pitch_ref_deg = pitch_ref_rad * RAD_2_DEGREE;
        }
        else
        {
            DMMotorSetMIT(pitch_motor, pitch_meas_rad, 0.0f, 0.0f, 0.0f, 0.0f);
            gimbal_pitch_ref_deg = pitch_meas_deg;
        }
    }

    /* 回传云台编码器与在线状态供 robot_cmd 同步目标角与限位 */
    if (gimba_IMU_data != NULL)
        gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = (yaw_motor != NULL) ? yaw_motor->measure.angle_single_round : 0.0f;
    gimbal_feedback_data.yaw_enc_total_deg = yaw_meas_deg;
    gimbal_feedback_data.pitch_enc_deg = pitch_meas_deg;
    gimbal_feedback_data.yaw_online = yaw_online;
    gimbal_feedback_data.pitch_online = pitch_online;

    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
