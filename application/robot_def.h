/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
#define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
// #define GIMBAL_BOARD  //云台板

/* 调试与模块使能开关 */
#define CHASSIS_APP_ENABLE           0 // 1: 启用底盘任务; 0: 暂时屏蔽底盘初始化与控制任务(单独调云台/发射)
#define CLIMB_DEBUG_BRANCH           0 // 1: 启用登阶遥控器调试映射(暂禁发射); 0: 恢复常态映射
#define CLIMB_DEBUG_ENABLE_GIMBAL    1 // 1: 启用云台任务; 0: 屏蔽云台任务
#define CHASSIS_FOLLOW_GIMBAL_ENABLE 0 // 1: 底盘跟随云台; 0: 底盘不追云台(纯编码器锁云台时必须置0防互追自转)

/* 云台双轴电机配置 (Yaw: GM6020 编码器闭环; Pitch: DM4310 MIT内部位置闭环) */
#define GIMBAL_YAW_CAN               hcan2
#define GIMBAL_YAW_GM6020_ID         2     // GM6020 电调拨码 ID=2 (控制帧 0x1FE, 反馈帧 0x206)
#define GIMBAL_PITCH_CAN             hcan2 // 若 DM4310 挂在其他 CAN 口可改为 hcan1 / hcan3
#define GIMBAL_PITCH_DM_TX_ID        0x01  // DM4310 CAN_ID (占位初值, 实机核对上位机后修改)
#define GIMBAL_PITCH_DM_RX_ID        0x11  // DM4310 Master_ID (占位初值, 实机核对上位机后修改)
#define GIMBAL_PITCH_DM_TX_DIV       5     // 1000Hz / 5 = 200Hz MIT 发送频率 (改10即为100Hz)
#define GIMBAL_PITCH_REVERSE         MOTOR_DIRECTION_NORMAL // 若 Pitch 转向相反可改 MOTOR_DIRECTION_REVERSE

/* 底盘四轮电机配置 (DM-S3519-1EC MIT 纯力控模式, 独占 hcan1, 500Hz 错峰发送) */
#define CHASSIS_WHEEL_CAN         hcan1
#define CHASSIS_WHEEL_LB_TX_ID    0x23 // 左后轮 ESC_ID
#define CHASSIS_WHEEL_LB_RX_ID    0x33 // 左后轮 Master_ID
#define CHASSIS_WHEEL_RB_TX_ID    0x20 // 右后轮 ESC_ID
#define CHASSIS_WHEEL_RB_RX_ID    0x30 // 右后轮 Master_ID
#define CHASSIS_WHEEL_RF_TX_ID    0x22 // 右前轮 ESC_ID
#define CHASSIS_WHEEL_RF_RX_ID    0x32 // 右前轮 Master_ID
#define CHASSIS_WHEEL_LF_TX_ID    0x21 // 左前轮 ESC_ID
#define CHASSIS_WHEEL_LF_RX_ID    0x31 // 左前轮 Master_ID

/* 登阶双关节电机配置 (DM8009P on hcan3) */
#define CLIMB_LEG_CAN             hcan3
#define CLIMB_LEG_L_TX_ID         0x50
#define CLIMB_LEG_L_RX_ID         0x40
#define CLIMB_LEG_R_TX_ID         0x51
#define CLIMB_LEG_R_RX_ID         0x41
#define CLIMB_LEG_L_REVERSE       MOTOR_DIRECTION_NORMAL
#define CLIMB_LEG_R_REVERSE       MOTOR_DIRECTION_REVERSE // 左右镜像安装, 实车手推核对同号后按需对调

#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
// #define VISION_USE_UART // 使用串口发送视觉数据

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 7710  // 云台和底盘对齐指向相同方向时的电机编码器值(实测正前约7710,往左减小)
#define YAW_ECD_GREATER_THAN_4096 1 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MIN_ECD 6400          // Pitch电机编码器下限
#define PITCH_MAX_ECD 7900          // Pitch电机编码器上限
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 45.0f // 发射一发弹丸拨盘输出轴转动的角度(度): 8孔=45°, 6孔=60°
#define REDUCTION_RATIO_LOADER 19.0f // 拨盘电机的减速比(M3508为19.0f, M2006为36.0f)
#define NUM_PER_CIRCLE 8             // 拨盘一圈的装载量
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 410              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 410             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换

#define GYRO2GIMBAL_DIR_YAW 1   // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
    CHASSIS_CLIMB,             // 三连杆登阶模式(双DM8009P + 四轮协同)
} chassis_mode_e;

// 登阶控制指令 (由 robot_cmd 下发给底盘登阶模块)
typedef enum
{
    CLIMB_CMD_STOW = 0,     // 收纳归位 / 平地保持
    CLIMB_CMD_PRE_DEFORM,   // 前变形 d->e (前轮内收、后轮外撑; 手动给油门推前轮上台阶 e->f)
    CLIMB_CMD_JUMP_RETRACT, // 反向快速变形起跳 f->g (前轮外撑、后轮急收)
    CLIMB_CMD_AUTO_STEP,    // 预留: 双测距自动登阶状态机
} climb_cmd_e;

// 登阶状态机状态 (底盘回传给 cmd / UI 观测)
typedef enum
{
    CLIMB_STATE_IDLE = 0,     // 停机无力
    CLIMB_STATE_STOWED,       // 平地收纳保持
    CLIMB_STATE_ALIGN,        // 对正云台/台阶(预留机械限位互锁)
    CLIMB_STATE_PRE_DEFORM,   // 正在前变形 d->e
    CLIMB_STATE_DRIVE_ON,     // 前变形到位, 推进前轮上台阶 e->f
    CLIMB_STATE_JUMP_RETRACT, // 正在反向快速收回起跳 f->g
    CLIMB_STATE_SETTLE,       // 落地缓冲稳定 h
    CLIMB_STATE_FAULT,        // 双腿异常保护(离线/硬件故障/左右不同步)
} climb_state_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台自由运动模式,即与底盘分离(底盘此时应为NO_FOLLOW)反馈值为电机total_angle;似乎可以改为全部用IMU数据?
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进方向速度
    float vy;           // 横移方向速度
    float wz;           // 旋转速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    climb_cmd_e climb_cmd; // 登阶模式下的动作指令
    int chassis_speed_buff;
    // UI部分
    //  ...

} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw;
    float pitch;
    float chassis_rotate_wz;

    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    // float real_wz;

    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red
    climb_state_e climb_state;   // 登阶模块当前状态
    uint8_t leg_deformed;        // 1: 腿部离开收纳位(用于云台/限位互锁)

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    float yaw_motor_single_round_angle;
    float yaw_enc_total_deg; // Yaw GM6020 多圈连续编码器角度 (deg)
    float pitch_enc_deg;     // Pitch DM4310 编码器角度 (deg)
    uint8_t yaw_online;      // 1: Yaw 电机已收到反馈且在线
    uint8_t pitch_online;    // 1: Pitch 电机已收到反馈且在线
} Gimbal_Upload_Data_s;

typedef struct
{
    // code to go here
    // ...
} Shoot_Upload_Data_s;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H