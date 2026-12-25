// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
static Vision_Send_s vision_send_data;  // 视觉发送数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态
static uint8_t vision_aim_en __attribute__((unused)) = 0; // 纯编码器云台模式下暂不接管视觉自瞄
volatile uint16_t rc_burst_hold_ms = 0; // 左拨杆打[上]单发控制: 0=纯单发(拨一次打一发); >0(如350)=长按超时转连发
static uint8_t last_switch_left = RC_SW_UP;
#if !CLIMB_DEBUG_BRANCH
static float switch_left_up_start_ms = 0.0f;
#endif
#if !CLIMB_DEBUG_ENABLE_GIMBAL
volatile float rc_openloop_wz_gain = 6.0f; // 无云台左摇杆直控底盘 wz 增益 (满幅 660*6=3960, 限幅 ±6000)
#endif

/* 云台遥控器灵敏度与纯编码器防甩/限位参数 (供 EmberProbe 在线热调) */
volatile float rc_gimbal_yaw_gain             = -0.0015f; // 左摇杆水平 -> Yaw 增量系数(deg/周期, 若方向反直接改符号)
volatile float rc_gimbal_pitch_gain           = 0.0012f;  // 左摇杆竖直 -> Pitch 增量系数(deg/周期, 若方向反直接改符号)
volatile float gimbal_yaw_max_track_err_deg   = 35.0f;    // Yaw 目标与实测最大跟随偏差钳幅(deg, 防顶死机械限位积分失控)
volatile float gimbal_pitch_max_track_err_deg = 15.0f;    // Pitch 目标与实测最大跟随偏差钳幅(deg, 防顶死机械限位持续大扭矩)
volatile uint8_t gimbal_pitch_limit_en        = 0;        // 1: 启用 Pitch 绝对编码器角度软限位(读出实车上下限后置1)
volatile float gimbal_pitch_min_deg           = -25.0f;   // Pitch 编码器下限角 (deg, 待实机标定)
volatile float gimbal_pitch_max_deg           = 25.0f;    // Pitch 编码器上限角 (deg, 待实机标定)

static uint8_t yaw_online_synced   = 0; // Yaw 首次上线边沿同步标志(防 24V 晚于主控上电时猛甩回 0°)
static uint8_t pitch_online_synced = 0; // Pitch 首次上线边沿同步标志

/**
 * @brief 将视觉目标角(Yaw -180~180, Pitch 度)应用到云台目标值(支持Yaw多圈最短路径过零)
 */
static void __attribute__((unused)) ApplyVisionGimbalTarget(void)
{
    float yaw_err = vision_recv_data->yaw - gimbal_fetch_data.gimbal_imu_data.Yaw;
    while (yaw_err > 180.0f)
        yaw_err -= 360.0f;
    while (yaw_err < -180.0f)
        yaw_err += 360.0f;

    gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle + yaw_err;
    gimbal_cmd_send.pitch = vision_recv_data->pitch; // 与INS.Roll同向(抬头为正), 后续仍会走6400~7900限位
}

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
void RobotCMDInit()
{
    rc_data = RemoteControlInit(&huart5);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    vision_recv_data = VisionInit(&huart9); // 视觉通信串口

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算云台相对底盘的偏角 (-180, 180]
 *        实测: 正对车头 ecd=7710, 往左(逆时针)转 ecd 减小
 *        统一为右手系: 云台相对底盘逆时针(往左)偏转为正
 */
static void CalcOffsetAngle()
{
    float diff = YAW_ALIGN_ANGLE - gimbal_fetch_data.yaw_motor_single_round_angle;
    while (diff > 180.0f)
        diff -= 360.0f;
    while (diff <= -180.0f)
        diff += 360.0f;
    chassis_cmd_send.offset_angle = diff;
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
#if CLIMB_DEBUG_BRANCH
    /* 登阶调试分支遥控器映射:
     * 右侧开关: [下]全局无力, [中]平地行驶(腿保持收纳), [上]登阶模式
     * 左侧开关(仅在登阶模式生效): [下]收纳归位, [中]前变形(d->e), [上]反向起跳收回(f->g)
     * 右摇杆: 前后/左右速度给定(登阶模式中可手动推进上台阶); 发射机构在本分支强制关闭
     */
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关[上]: 登阶模式
    {
        chassis_cmd_send.chassis_mode = CHASSIS_CLIMB;
        gimbal_cmd_send.gimbal_mode = CLIMB_DEBUG_ENABLE_GIMBAL ? GIMBAL_FREE_MODE : GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;

        if (switch_is_up(rc_data[TEMP].rc.switch_left))
            chassis_cmd_send.climb_cmd = CLIMB_CMD_JUMP_RETRACT;
        else if (switch_is_mid(rc_data[TEMP].rc.switch_left))
            chassis_cmd_send.climb_cmd = CLIMB_CMD_PRE_DEFORM;
        else
            chassis_cmd_send.climb_cmd = CLIMB_CMD_STOW;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关[中]: 平地行驶(腿保持收纳)
    {
        chassis_cmd_send.chassis_mode = (CLIMB_DEBUG_ENABLE_GIMBAL && CHASSIS_FOLLOW_GIMBAL_ENABLE)
                                            ? CHASSIS_FOLLOW_GIMBAL_YAW
                                            : CHASSIS_NO_FOLLOW;
        chassis_cmd_send.climb_cmd = CLIMB_CMD_STOW;
        gimbal_cmd_send.gimbal_mode = CLIMB_DEBUG_ENABLE_GIMBAL ? GIMBAL_FREE_MODE : GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
    }
    else // 右侧开关[下]或无效值: 全局无力
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.wz = 0.0f;
        chassis_cmd_send.climb_cmd = CLIMB_CMD_STOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
    }

    // 云台纯编码器控制: 左摇杆控制头朝向, ±15 死区保证松手原地锁死不漂移
    if (CLIMB_DEBUG_ENABLE_GIMBAL && gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE)
    {
        int16_t rc_lx = rc_data[TEMP].rc.rocker_l_;
        int16_t rc_ly = rc_data[TEMP].rc.rocker_l1;
        int16_t rc_yaw = (rc_lx > -15 && rc_lx < 15) ? 0 : rc_lx;
        int16_t rc_pitch = (rc_ly > -15 && rc_ly < 15) ? 0 : rc_ly;
        gimbal_cmd_send.yaw += rc_gimbal_yaw_gain * (float)rc_yaw;
        gimbal_cmd_send.pitch += rc_gimbal_pitch_gain * (float)rc_pitch;
    }

    // 底盘速度: 右摇杆竖直 -> 前进为正, 水平取反 -> 左移为正 (加 ±15 回中死区防静止零漂)
    int16_t rc_r1 = rc_data[TEMP].rc.rocker_r1;
    int16_t rc_r_ = rc_data[TEMP].rc.rocker_r_;
    int16_t rc_vx = (rc_r1 > -15 && rc_r1 < 15) ? 0 : rc_r1;
    int16_t rc_vy = (rc_r_ > -15 && rc_r_ < 15) ? 0 : rc_r_;
    chassis_cmd_send.vx = 20.0f * (float)rc_vx;
    chassis_cmd_send.vy = -20.0f * (float)rc_vy;
#if !CLIMB_DEBUG_ENABLE_GIMBAL
    // 无云台调试: 左摇杆水平直接开环控制底盘 wz (向左推 rocker_l_<0 -> 逆时针 wz>0, 加 ±15 死区)
    int16_t rc_l = rc_data[TEMP].rc.rocker_l_;
    int16_t rc_wz = (rc_l > -15 && rc_l < 15) ? 0 : rc_l;
    chassis_cmd_send.wz = -rc_openloop_wz_gain * (float)rc_wz;
    LIMIT_MIN_MAX(chassis_cmd_send.wz, -6000.0f, 6000.0f);
#else
    chassis_cmd_send.wz = 0.0f;
#endif

    // 本分支暂禁发射机构
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.shoot_rate = 0.0f;
#else
    // 右侧开关: [下]全局无力, [中]云台编码器锁头 + 允许发射(底盘按开关决定是否跟随), [上]云台编码器锁头 + 允许发射
    if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关[上]
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        chassis_cmd_send.climb_cmd = CLIMB_CMD_STOW;
        gimbal_cmd_send.gimbal_mode = CLIMB_DEBUG_ENABLE_GIMBAL ? GIMBAL_FREE_MODE : GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关[中]
    {
        chassis_cmd_send.chassis_mode = (CLIMB_DEBUG_ENABLE_GIMBAL && CHASSIS_FOLLOW_GIMBAL_ENABLE)
                                            ? CHASSIS_FOLLOW_GIMBAL_YAW
                                            : CHASSIS_NO_FOLLOW;
        chassis_cmd_send.climb_cmd = CLIMB_CMD_STOW;
        gimbal_cmd_send.gimbal_mode = CLIMB_DEBUG_ENABLE_GIMBAL ? GIMBAL_FREE_MODE : GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
    }
    else // 右侧开关[下]或无效值: 全局无力
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.wz = 0.0f;
        chassis_cmd_send.climb_cmd = CLIMB_CMD_STOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
    }

    // 云台纯编码器控制: 左摇杆控制头朝向, ±15 死区保证松手原地锁死不漂移
    if (CLIMB_DEBUG_ENABLE_GIMBAL && gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE)
    {
        int16_t rc_lx = rc_data[TEMP].rc.rocker_l_;
        int16_t rc_ly = rc_data[TEMP].rc.rocker_l1;
        int16_t rc_yaw = (rc_lx > -15 && rc_lx < 15) ? 0 : rc_lx;
        int16_t rc_pitch = (rc_ly > -15 && rc_ly < 15) ? 0 : rc_ly;
        gimbal_cmd_send.yaw += rc_gimbal_yaw_gain * (float)rc_yaw;
        gimbal_cmd_send.pitch += rc_gimbal_pitch_gain * (float)rc_pitch;
    }

    // 底盘参数: 标准右手系 vx 前进为正(右摇杆竖直), vy 左移为正(右摇杆水平取反), 加 ±15 回中死区
    int16_t rc_r1 = rc_data[TEMP].rc.rocker_r1;
    int16_t rc_r_ = rc_data[TEMP].rc.rocker_r_;
    int16_t rc_vx = (rc_r1 > -15 && rc_r1 < 15) ? 0 : rc_r1;
    int16_t rc_vy = (rc_r_ > -15 && rc_r_ < 15) ? 0 : rc_r_;
    chassis_cmd_send.vx = 10.0f * (float)rc_vx;  // 竖直方向 -> 前进为正
    chassis_cmd_send.vy = -10.0f * (float)rc_vy; // 水平方向 -> 左移为正
#if !CLIMB_DEBUG_ENABLE_GIMBAL
    // 无云台调试: 左摇杆水平直接开环控制底盘 wz (向左推 rocker_l_<0 -> 逆时针 wz>0, 加 ±15 死区)
    int16_t rc_l = rc_data[TEMP].rc.rocker_l_;
    int16_t rc_wz = (rc_l > -15 && rc_l < 15) ? 0 : rc_l;
    chassis_cmd_send.wz = -rc_openloop_wz_gain * (float)rc_wz;
    LIMIT_MIN_MAX(chassis_cmd_send.wz, -6000.0f, 6000.0f);
#else
    chassis_cmd_send.wz = 0.0f;
#endif

    // 发射参数(由左侧开关控制, 仅在非全局无力档生效):
    // 左[下]: 摩擦轮、拨弹轮均不转; 左[中]: 只转摩擦轮; 左[中]->[上]: 拨一次打一发(rc_burst_hold_ms>0时长按转连发)
    if (shoot_cmd_send.shoot_mode == SHOOT_ON)
    {
        if (switch_is_up(rc_data[TEMP].rc.switch_left))
        {
            shoot_cmd_send.friction_mode = FRICTION_ON;
            if (!switch_is_up(last_switch_left))
            {
                shoot_cmd_send.load_mode = LOAD_1_BULLET;
                switch_left_up_start_ms = DWT_GetTimeline_ms();
            }
            else if (rc_burst_hold_ms > 0 &&
                     (DWT_GetTimeline_ms() - switch_left_up_start_ms) >= (float)rc_burst_hold_ms)
            {
                shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            }
            else
            {
                shoot_cmd_send.load_mode = LOAD_STOP;
            }
        }
        else if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 左侧开关[中]: 只转摩擦轮
        {
            shoot_cmd_send.friction_mode = FRICTION_ON;
            shoot_cmd_send.load_mode = LOAD_STOP;
        }
        else // 左侧开关[下]或无效值: 摩擦轮、拨弹轮均不转
        {
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.load_mode = LOAD_STOP;
        }
        last_switch_left = rc_data[TEMP].rc.switch_left;
    }
    else
    {
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        last_switch_left = RC_SW_UP; // 防止解锁瞬间左拨杆本就在[上]档而误打一发
    }
    // 射频控制 (发/秒), 初次调试先给保守值 4 发/秒
    shoot_cmd_send.shoot_rate = 1.0f;
#endif
}

/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void __attribute__((unused)) MouseKeySet()
{
    chassis_cmd_send.vx = (rc_data[TEMP].key[KEY_PRESS].w - rc_data[TEMP].key[KEY_PRESS].s) * 6000.0f;
    chassis_cmd_send.vy = (rc_data[TEMP].key[KEY_PRESS].a - rc_data[TEMP].key[KEY_PRESS].d) * 6000.0f;

    if (rc_data[TEMP].mouse.press_r && VisionIsOnline() && vision_recv_data->state == 2)
    {
        ApplyVisionGimbalTarget();
    }
    else
    {
        gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
        gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;
    }

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = 30;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    case 1:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    case 2:
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开关弹舱
    {
    case 0:
        shoot_cmd_send.lid_mode = LID_OPEN;
        break;
    default:
        shoot_cmd_send.lid_mode = LID_CLOSE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    {
    case 0:
        chassis_cmd_send.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send.chassis_speed_buff = 100;
        break;
    }
    switch (rc_data[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
    {
    case 1:

        break;

    default:

        break;
    }
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
    if (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.wz = 0.0f;
        chassis_cmd_send.climb_cmd = CLIMB_CMD_STOW;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        last_switch_left = RC_SW_UP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 遥控器在线、右侧开关打到[下](全局无力档)且拨轮未触发急停时，才允许恢复正常运行标志
    if (RemoteControlIsOnline() && switch_is_down(rc_data[TEMP].rc.switch_right) && rc_data[TEMP].rc.dial <= 300)
    {
        robot_state = ROBOT_READY;
        LOGINFO("[CMD] reinstate, robot ready");
    }
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
#if !CLIMB_DEBUG_ENABLE_GIMBAL || !CHASSIS_FOLLOW_GIMBAL_ENABLE
    chassis_cmd_send.offset_angle = 0.0f;
#else
    CalcOffsetAngle();
#endif
    // 遥控器离线保护: 未连接或关机时锁存 ROBOT_STOP 并强制全部无力，重连后须先拨右[下]重新解锁
    if (!RemoteControlIsOnline())
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.wz = 0.0f;
        chassis_cmd_send.climb_cmd = CLIMB_CMD_STOW;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        last_switch_left = RC_SW_UP;
    }
    else
    {
        RemoteControlSet();
    }

    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    /* 电机未上线或刚上线首帧时自动对齐当前编码器实测角, 防止 24V 动力电晚于主控上电时猛甩回 0° */
    if (!gimbal_fetch_data.yaw_online)
    {
        yaw_online_synced = 0;
        gimbal_cmd_send.yaw = gimbal_fetch_data.yaw_enc_total_deg;
    }
    else if (!yaw_online_synced)
    {
        gimbal_cmd_send.yaw = gimbal_fetch_data.yaw_enc_total_deg;
        yaw_online_synced = 1;
    }

    if (!gimbal_fetch_data.pitch_online)
    {
        pitch_online_synced = 0;
        gimbal_cmd_send.pitch = gimbal_fetch_data.pitch_enc_deg;
    }
    else if (!pitch_online_synced)
    {
        gimbal_cmd_send.pitch = gimbal_fetch_data.pitch_enc_deg;
        pitch_online_synced = 1;
    }

    /* 无力模式下实时同步两轴当前编码器角, 使能瞬间零误差原地锁住; 工作模式下施加软限位与防顶死偏差钳幅 */
    if (gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        gimbal_cmd_send.yaw = gimbal_fetch_data.yaw_enc_total_deg;
        gimbal_cmd_send.pitch = gimbal_fetch_data.pitch_enc_deg;
    }
    else
    {
        if (gimbal_fetch_data.yaw_online && gimbal_yaw_max_track_err_deg > 0.0f)
        {
            LIMIT_MIN_MAX(gimbal_cmd_send.yaw,
                          gimbal_fetch_data.yaw_enc_total_deg - gimbal_yaw_max_track_err_deg,
                          gimbal_fetch_data.yaw_enc_total_deg + gimbal_yaw_max_track_err_deg);
        }
        if (gimbal_pitch_limit_en && gimbal_pitch_min_deg < gimbal_pitch_max_deg)
        {
            LIMIT_MIN_MAX(gimbal_cmd_send.pitch, gimbal_pitch_min_deg, gimbal_pitch_max_deg);
        }
        if (gimbal_fetch_data.pitch_online && gimbal_pitch_max_track_err_deg > 0.0f)
        {
            LIMIT_MIN_MAX(gimbal_cmd_send.pitch,
                          gimbal_fetch_data.pitch_enc_deg - gimbal_pitch_max_track_err_deg,
                          gimbal_fetch_data.pitch_enc_deg + gimbal_pitch_max_track_err_deg);
        }
    }

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
    // VisionSend() 已统一在 StartINSTASK 中按 500Hz 发送, 避免双任务并发写 USB 端点
}
