#ifndef DMMOTOR_H
#define DMMOTOR_H

#include <stdint.h>
#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "daemon.h"

#define DM_MOTOR_CNT 8

/* DM4310 (DM-J4310-2EC) 出厂默认 MIT 量程 (须与达妙上位机烧录到电机内的 PMAX/VMAX/TMAX 严格一致) */
#define DM4310_P_MAX  12.5f
#define DM4310_V_MAX  30.0f
#define DM4310_T_MAX  10.0f
#define DM4310_KP_MAX 500.0f
#define DM4310_KD_MAX 5.0f

/* DM8009P 出厂默认 MIT 量程 (须与达妙上位机烧录到电机内的 PMAX/VMAX/TMAX 严格一致) */
#define DM8009P_P_MAX  12.5f
#define DM8009P_V_MAX  45.0f
#define DM8009P_T_MAX  54.0f
#define DM8009P_KP_MAX 500.0f
#define DM8009P_KD_MAX 5.0f

/* DM-S3519-1EC (DM3520-1EC驱动器) MIT 量程 (须与达妙上位机读取值严格一致) */
#define DM3519_P_MAX  12.5f
#define DM3519_V_MAX  50.0f
#define DM3519_T_MAX  10.0f
#define DM3519_KP_MAX 500.0f
#define DM3519_KD_MAX 5.0f
#define DM3519_REDUCTION_RATIO (3591.0f / 187.0f) /* 1:19.2032 */

/* 达妙反馈状态码 (rxbuff[0] 高4位) */
typedef enum
{
    DM_STATE_DISABLED        = 0x0,
    DM_STATE_ENABLED         = 0x1,
    DM_STATE_SENSOR_ERR      = 0x5,
    DM_STATE_PARAM_ERR       = 0x6,
    DM_STATE_OVER_VOLTAGE    = 0x8,
    DM_STATE_UNDER_VOLTAGE   = 0x9,
    DM_STATE_OVER_CURRENT    = 0xA,
    DM_STATE_MOS_OVER_TEMP   = 0xB,
    DM_STATE_ROTOR_OVER_TEMP = 0xC,
    DM_STATE_COMM_LOST       = 0xD,
    DM_STATE_OVERLOAD        = 0xE,
} DM_Motor_State_e;

typedef enum
{
    DM_CMD_MOTOR_MODE    = 0xFC, // 使能电机
    DM_CMD_RESET_MODE    = 0xFD, // 失能电机
    DM_CMD_ZERO_POSITION = 0xFE, // 写当前位置为零位(仅手动标定时使用,禁止上电自动调!)
    DM_CMD_CLEAR_ERROR   = 0xFB, // 清除电机故障码
} DMMotor_Mode_e;

typedef enum
{
    DM_CTRL_CASCADE_TORQUE = 0, // 主控串级 PID(角环->速环+前馈->力矩限幅)输出 MIT t_ff + 可调 kd_damp
    DM_CTRL_MIT_RAW        = 1, // 直发 MIT 五参数 (p_des, v_des, kp, kd, t_ff)
} DM_Ctrl_Mode_e;

/* 按电机实例配置的 MIT 编解码量程 */
typedef struct
{
    float p_max;
    float v_max;
    float t_max;
    float kp_max;
    float kd_max;
} DM_Motor_Range_s;

typedef struct
{
    uint8_t id;
    uint8_t state;       // DM_Motor_State_e
    float last_position; // 上一帧位置 (rad, 已按 motor_reverse_flag 统一方向)
    float position;      // 当前单圈/编码器位置 (rad, 已按 motor_reverse_flag 统一方向)
    float velocity;      // 当前角速度 (rad/s, 已按 motor_reverse_flag 统一方向)
    float torque;        // 当前反馈力矩 (N·m, 已按 motor_reverse_flag 统一方向)
    float T_Mos;         // MOS 温度 (℃)
    float T_Rotor;       // 线圈温度 (℃)
    int32_t total_round; // 跨越 ±p_max 的圈数计数
    float total_angle;   // 连续累计角度 (rad)
    uint8_t seen;        // 是否已收到过有效反馈帧
} DM_Motor_Measure_s;

typedef struct
{
    float p_des;
    float v_des;
    float kp;
    float kd;
    float t_ff;
} DMMotor_MIT_Cmd_s;

typedef struct
{
    Motor_Init_Config_s base; // 通用电机配置 (CAN、三环 PID、反转标志、电机类型)
    DM_Motor_Range_s range;   // 达妙 MIT 量程参数
    DM_Ctrl_Mode_e ctrl_mode; // 默认控制模式
    float max_torque;         // 动态力矩限幅初值 (N·m, >0)
    float kd_damp;            // 纯力控串级附加的微小硬件阻尼 Kd (默认 0.0f)
    uint8_t tx_div;           // 1000Hz发送分频 (0或1=1000Hz, 2=500Hz, 便于多电机错峰降总线负载)
    uint8_t tx_phase;         // 错峰发送相位 [0, tx_div-1]
} DMMotor_Init_Config_s;

typedef struct
{
    Motor_Type_e motor_type;
    DM_Motor_Measure_s measure;
    DM_Motor_Range_s range;
    Motor_Control_Setting_s motor_settings;
    PIDInstance current_PID;
    PIDInstance speed_PID;
    PIDInstance angle_PID;
    float *other_angle_feedback_ptr;
    float *other_speed_feedback_ptr;
    float *speed_feedforward_ptr;
    float *current_feedforward_ptr;

    DM_Ctrl_Mode_e ctrl_mode;
    float pid_ref;           // 串级目标 (外环为 ANGLE_LOOP 时为 rad, SPEED_LOOP 时为 rad/s, OPEN_LOOP 时为 N·m)
    float torque_ff;         // 外部前馈力矩 (N·m, 叠加于速度环输出后、力矩限幅前)
    float max_torque;        // 动态力矩上限 (N·m)
    float kd_damp;           // 纯力控串级模式附加的 MIT 硬件阻尼 Kd
    float cmd_torque;        // 实际下发的力矩命令 (N·m, 统一坐标系下, 供观测)
    uint8_t pos_limit_en;    // 1: 启用软件限位单向外推力矩拦截
    float pos_min;           // 软件限位下界 (rad)
    float pos_max;           // 软件限位上界 (rad)
    DMMotor_MIT_Cmd_s mit_cmd;

    Motor_Working_Type_e stop_flag;
    uint8_t online_flag;
    uint8_t clear_err_req;
    uint8_t tx_div;
    uint8_t tx_phase;
    uint16_t enable_retry_cnt;
    uint16_t disable_retry_cnt;

    CANInstance *motor_can_instace;
    DaemonInstance *motor_daemon;
    uint32_t lost_cnt;
} DMMotorInstance;

DMMotorInstance *DMMotorInit(DMMotor_Init_Config_s *config);

void DMMotorSetRef(DMMotorInstance *motor, float ref);
void DMMotorSetTorqueLimit(DMMotorInstance *motor, float max_torque);
void DMMotorSetTorqueFF(DMMotorInstance *motor, float t_ff);
void DMMotorSetKdDamp(DMMotorInstance *motor, float kd_damp);
void DMMotorSetPosLimit(DMMotorInstance *motor, float pos_min, float pos_max, uint8_t enable);
void DMMotorSetMIT(DMMotorInstance *motor, float p_des, float v_des, float kp, float kd, float t_ff);
void DMMotorSetCtrlMode(DMMotorInstance *motor, DM_Ctrl_Mode_e mode);
void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e closeloop_type);

void DMMotorEnable(DMMotorInstance *motor);
void DMMotorStop(DMMotorInstance *motor);
void DMMotorClearError(DMMotorInstance *motor);
void DMMotorCaliEncoder(DMMotorInstance *motor);
uint8_t DMMotorIsOnline(DMMotorInstance *motor);
uint8_t DMMotorHasFault(DMMotorInstance *motor);

/* 在 MotorControlTask() 中 1000Hz 统一调用 */
void DMMotorControl(void);

#endif /* DMMOTOR_H */
