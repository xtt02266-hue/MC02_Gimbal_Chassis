/**
 * @file chassis_climb.c
 * @brief 三连杆登阶机构控制子模块 (双 DM8009P MIT 纯力控串级 + 四轮协同)
 *
 * @details
 *  整体分层职责:
 *   - 本模块运行在 200Hz 的 ChassisTask() 中, 负责:
 *       1) 安全监测与故障锁存(离线 / 驱动器报错 / 左右腿角度差超限)
 *       2) 斜坡轨迹规划(限速平滑推进目标角 climb_pos_ref, 避免阶跃冲击)
 *       3) 轮-腿协同(抑制横移、底盘对正、起跳可选前冲辅助轮速)
 *       4) 左右交叉同步力矩补偿, 并关中断原子写入双电机设定值
 *   - 底层 1000Hz 的 DMMotorControl() 负责:
 *       位置环 -> 速度环 + 前馈 -> 阶段力矩限幅 -> 软限位单向拦截 -> MIT 纯力控发包
 *
 *  登阶典型动作阶段 (d -> e -> f -> g -> h):
 *   - STOW (平地收纳): 腿部收在机械零位附近, 低力矩维持
 *   - PRE_DEFORM (d->e 前变形): 前轮内收、后轮外撑, 抬高车头/重心
 *   - DRIVE_ON (e->f 推上台阶): 前变形到位后保持刚度, 靠油门推动前轮搭上台阶
 *   - JUMP_RETRACT (f->g 反向起跳收回): 高速大扭矩收腿, 带动后轮跃上台阶
 *   - SETTLE (h 落地缓冲): 收回到位后短暂高刚度稳住车身, 再切回低力矩收纳
 */

#include "chassis_climb.h"
#include "dmmotor.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <math.h>
#include <stddef.h>

/* 故障位掩码定义 (供 climb_fault_code 观测定位) */
#define CLIMB_FAULT_NONE       0x00U
#define CLIMB_FAULT_L_OFFLINE  0x01U
#define CLIMB_FAULT_R_OFFLINE  0x02U
#define CLIMB_FAULT_L_DRV_ERR  0x04U
#define CLIMB_FAULT_R_DRV_ERR  0x08U
#define CLIMB_FAULT_SYNC_DIFF  0x10U

/* 内部运行时状态 (仅本模块使用) */
static DMMotorInstance *leg_l = NULL;            // 左腿 DM8009P 电机实例 (hcan3, tx 0x50 / rx 0x40)
static DMMotorInstance *leg_r = NULL;            // 右腿 DM8009P 电机实例 (hcan3, tx 0x51 / rx 0x41)

static uint32_t climb_dwt_cnt = 0;               // DWT 计时戳, 用于计算本模块实际运行周期 dt
static float climb_settle_timer = 0.0f;          // 起跳收回到位后的落地缓冲计时器 (s)
static uint8_t climb_fault_latched = 0;          // 故障锁存标志: 1 表示登阶期间触发过异常, 必须切右拨杆[下]停机档复位
static uint8_t climb_was_stopped = 1;            // 停机边沿检测标志: 防止停机档内以 200Hz 重复发送清错指令 0xFB
static Climb_Range_Data_s climb_range = {0};     // 预留: 双路 ToF 测距缓存 (当前未接入传感器)

/* ==================== 在线调参全局变量 (非 static + volatile, 供 EmberProbe 实时读写) ==================== */
/* 1. 关节角度目标与软限位 (rad, 统一正向坐标系: 0 为机械收纳位, 正方向为前变形 d->e) */
volatile float climb_pos_stow_rad   = 0.0f;  // 收纳保持目标角 (rad)
volatile float climb_pos_deform_rad = 1.5f;  // 前变形目标角 (rad, 上车前先小角度测, 按实测行程修改)
volatile float climb_pos_min_rad    = -0.3f; // 软件下限位 (rad)
volatile float climb_pos_max_rad    = 4.5f;  // 软件上限位 (rad)
volatile float climb_pos_reach_tol  = 0.08f; // 到位判定容差 (rad)

/* 2. 斜坡轨迹规划速度上限 (rad/s, 严禁直接阶跃给目标位置防冲击/欠压重启) */
volatile float climb_vel_stow_rad_s   = 3.0f;  // 平地收纳归位速度
volatile float climb_vel_deform_rad_s = 4.0f;  // 前变形 d->e 速度
volatile float climb_vel_jump_rad_s   = 10.0f; // 反向起跳收回 f->g 速度

/* 3. 分阶段最大力矩限幅 (N·m, 首次上电给保守值, 确认方向与行程后再逐步放开至 30~40 N·m) */
volatile float climb_tmax_stow   = 5.0f;  // 平地收纳保持最大力矩
volatile float climb_tmax_deform = 8.0f; // 前变形/支撑阶段最大力矩
volatile float climb_tmax_jump   = 12.0f; // 反向起跳爆发阶段最大力矩

/* 4. 阻尼、前馈(氮气弹簧补偿)与左右交叉同步参数 */
volatile float climb_kd_damp            = 0.1f;  // MIT 附加微小硬件阻尼 Kd (0 为严格纯力控, 抖动时可给 0.2~0.5)
volatile float climb_ff_stow            = 0.0f;  // 收纳保持前馈力矩 (N·m)
volatile float climb_ff_deform          = 0.0f;  // 前变形抵抗氮气弹簧的前馈力矩 (N·m)
volatile float climb_ff_jump            = 0.0f;  // 起跳阶段前馈力矩 (N·m)
volatile float climb_sync_kp            = 4.0f;  // 左右位置差交叉同步力矩增益 (N·m/rad)
volatile float climb_sync_t_limit       = 4.0f;  // 同步力矩限幅 (N·m)
volatile float climb_sync_err_limit_rad = 0.35f; // 左右位置差故障保护阈值 (rad, ~20°)
volatile uint8_t climb_online_check_en  = 1;     // 1: 启用双腿离线/故障/不同步保护; 0: 仅单电机台架调试临时旁路

/* 5. 轮-腿协同与对正参数 */
volatile float climb_vy_scale        = 0.0f;  // 登阶模式横移缩放 (0 禁止横移防掰腿)
volatile float climb_jump_vx_assist  = 0.0f;  // 起跳阶段自动叠加的前进轮速 (默认 0, 完全由右摇杆控制)
volatile uint8_t climb_align_req_en  = 0;     // 1: 若装有 D 形限位盘, 必须先等 offset_angle 回正再变形
volatile float climb_align_err_deg   = 5.0f;  // 云台-底盘对正容差 (deg)
volatile float climb_align_kp        = 58.0f; // 登阶对正 P 增益

/* 6. 预留自动登阶(双测距)触发阈值 */
volatile float climb_range_deform_mm = 320.0f; // 触发前变形的台阶前距 (mm, 待实测)
volatile float climb_range_jump_mm   = 120.0f; // 触发反向起跳的台阶前距 (mm, 待实测)
volatile float climb_auto_drive_vx   = 2500.0f;// 自动推进阶段轮速给定
volatile float climb_settle_time_s   = 0.25f;  // 落地缓冲时间 (s)

/* 7. 实时观测变量 (EmberProbe 曲线录制用) */
volatile float climb_pos_ref           = 0.0f;
volatile float climb_pos_l             = 0.0f;
volatile float climb_pos_r             = 0.0f;
volatile float climb_vel_l             = 0.0f;
volatile float climb_vel_r             = 0.0f;
volatile float climb_torque_l          = 0.0f;
volatile float climb_torque_r          = 0.0f;
volatile float climb_pos_err_lr        = 0.0f;
volatile uint8_t climb_state_dbg       = CLIMB_STATE_IDLE;
volatile uint8_t climb_fault_code      = CLIMB_FAULT_NONE;
volatile uint8_t climb_motor_state_l   = 0;
volatile uint8_t climb_motor_state_r   = 0;

/* ==================== 内部辅助函数 ==================== */

/**
 * @brief 刷新双腿实时反馈到全局观测变量 (供上位机/调试器录波形)
 */
static void ClimbRefreshTelemetry(void)
{
    if (leg_l != NULL)
    {
        climb_pos_l = leg_l->measure.total_angle;
        climb_vel_l = leg_l->measure.velocity;
        climb_torque_l = leg_l->measure.torque;
        climb_motor_state_l = leg_l->measure.state;
    }
    if (leg_r != NULL)
    {
        climb_pos_r = leg_r->measure.total_angle;
        climb_vel_r = leg_r->measure.velocity;
        climb_torque_r = leg_r->measure.torque;
        climb_motor_state_r = leg_r->measure.state;
    }
    climb_pos_err_lr = climb_pos_l - climb_pos_r;
}

/**
 * @brief 获取双腿当前平均角度 (rad)
 * @note  双腿均收到反馈时取均值; 单腿在线(台架单测)时取在线侧; 均未上线则回退收纳角
 */
static float ClimbGetCurrentAvgPos(void)
{
    uint8_t l_seen = (leg_l != NULL && leg_l->measure.seen);
    uint8_t r_seen = (leg_r != NULL && leg_r->measure.seen);
    if (l_seen && r_seen)
        return 0.5f * (leg_l->measure.total_angle + leg_r->measure.total_angle);
    if (l_seen)
        return leg_l->measure.total_angle;
    if (r_seen)
        return leg_r->measure.total_angle;
    return climb_pos_stow_rad;
}

/**
 * @brief 将规划目标角 climb_pos_ref 同步到当前实测位置
 * @note  用于停机或故障保护时消除目标与实测偏差, 防止下次重新使能瞬间猛甩
 */
static void ClimbSyncRefToMeasure(void)
{
    float avg = ClimbGetCurrentAvgPos();
    LIMIT_MIN_MAX(avg, climb_pos_min_rad, climb_pos_max_rad);
    climb_pos_ref = avg;
}

/**
 * @brief 检查双腿安全状态, 返回故障位掩码 (0 表示正常)
 * @note  检查项: 左右离线 / 驱动器硬件报错(过流过温欠压等) / 左右角度差超过 climb_sync_err_limit_rad
 */
static uint8_t ClimbCheckSafety(void)
{
    uint8_t fault = CLIMB_FAULT_NONE;
    if (!climb_online_check_en)
    {
        climb_fault_code = CLIMB_FAULT_NONE;
        return CLIMB_FAULT_NONE;
    }

    if (!DMMotorIsOnline(leg_l))
        fault |= CLIMB_FAULT_L_OFFLINE;
    if (!DMMotorIsOnline(leg_r))
        fault |= CLIMB_FAULT_R_OFFLINE;
    if (DMMotorHasFault(leg_l))
        fault |= CLIMB_FAULT_L_DRV_ERR;
    if (DMMotorHasFault(leg_r))
        fault |= CLIMB_FAULT_R_DRV_ERR;

    /* 双腿机械耦合, 若左右角度差过大立即保护, 防止单腿发力掰弯连杆 */
    if (leg_l != NULL && leg_r != NULL && leg_l->measure.seen && leg_r->measure.seen)
    {
        if (fabsf(leg_l->measure.total_angle - leg_r->measure.total_angle) > climb_sync_err_limit_rad)
            fault |= CLIMB_FAULT_SYNC_DIFF;
    }

    climb_fault_code = fault;
    return fault;
}

/**
 * @brief 匀速斜坡轨迹规划: 让 climb_pos_ref 以不超过 max_vel_rad_s 的速度平滑逼近 target_pos
 * @note  全程限制在 [climb_pos_min_rad, climb_pos_max_rad] 软限位区间内
 */
static void ClimbStepRamp(float target_pos, float max_vel_rad_s, float dt)
{
    LIMIT_MIN_MAX(target_pos, climb_pos_min_rad, climb_pos_max_rad);
    if (max_vel_rad_s < 0.1f)
        max_vel_rad_s = 0.1f;

    float max_step = max_vel_rad_s * dt;
    float diff = target_pos - climb_pos_ref;
    if (diff > max_step)
        climb_pos_ref += max_step;
    else if (diff < -max_step)
        climb_pos_ref -= max_step;
    else
        climb_pos_ref = target_pos;

    LIMIT_MIN_MAX(climb_pos_ref, climb_pos_min_rad, climb_pos_max_rad);
}

/**
 * @brief 统一下发双腿目标角、阶段力矩上限与前馈, 并叠加左右交叉同步补偿
 * @param target_ref   本周期斜坡规划后的统一目标角 (rad)
 * @param torque_limit 本阶段允许的最大输出力矩 (N·m)
 * @param base_ff      本阶段基础前馈力矩 (N·m, 如抵抗氮气弹簧)
 */
static void ClimbApplyDualOutput(float target_ref, float torque_limit, float base_ff)
{
    /* 交叉同步力矩: 若右腿超前(pos_r > pos_l), sync_t > 0 -> 左腿加力追赶, 右腿减力等待 */
    float sync_t = 0.0f;
    if (leg_l != NULL && leg_r != NULL && leg_l->measure.seen && leg_r->measure.seen)
    {
        sync_t = climb_sync_kp * (leg_r->measure.total_angle - leg_l->measure.total_angle);
        LIMIT_MIN_MAX(sync_t, -climb_sync_t_limit, climb_sync_t_limit);
    }

    /* 原子发布双腿全部设定值后再使能，防止 1000Hz 任务抢占时沿用上一阶段的旧目标或旧力矩上限 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    DMMotorSetPosLimit(leg_l, climb_pos_min_rad, climb_pos_max_rad, 1);
    DMMotorSetPosLimit(leg_r, climb_pos_min_rad, climb_pos_max_rad, 1);
    DMMotorSetTorqueLimit(leg_l, torque_limit);
    DMMotorSetTorqueLimit(leg_r, torque_limit);
    DMMotorSetKdDamp(leg_l, climb_kd_damp);
    DMMotorSetKdDamp(leg_r, climb_kd_damp);
    DMMotorSetTorqueFF(leg_l, base_ff + sync_t);
    DMMotorSetTorqueFF(leg_r, base_ff - sync_t);
    DMMotorSetRef(leg_l, target_ref);
    DMMotorSetRef(leg_r, target_ref);
    DMMotorEnable(leg_l);
    DMMotorEnable(leg_r);
    __set_PRIMASK(primask);
}

/**
 * @brief 更新回传给 robot_cmd 的登阶状态与离位标志 (leg_deformed)
 */
static void ClimbFillFeedback(Chassis_Upload_Data_s *feedback, climb_state_e state)
{
    climb_state_dbg = (uint8_t)state;
    if (feedback == NULL)
        return;

    feedback->climb_state = state;
    float avg_pos = ClimbGetCurrentAvgPos();
    feedback->leg_deformed = (fabsf(avg_pos - climb_pos_stow_rad) > climb_pos_reach_tol) ? 1U : 0U;
}

/* ==================== 对外接口 ==================== */

void ChassisClimbInit(void)
{
    /* 双 DM8009P 主控 1000Hz 串级纯力控(角环输出 rad/s -> 速环输出 N·m -> 力矩限幅 -> MIT t_ff) */
    DMMotor_Init_Config_s leg_cfg = {
        .base = {
            .can_init_config = {
                .can_handle = &CLIMB_LEG_CAN,
            },
            .controller_param_init_config = {
                .angle_PID = {
                    .Kp = 14.0f,
                    .Ki = 0.0f,
                    .Kd = 0.0f,
                    .Improve = PID_Integral_Limit,
                    .IntegralLimit = 2.0f,
                    .MaxOut = 12.0f, // 位置环最大目标角速度 (rad/s)
                },
                .speed_PID = {
                    .Kp = 2.5f,
                    .Ki = 1.5f,
                    .Kd = 0.0f,
                    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                    .IntegralLimit = 6.0f,
                    .MaxOut = 40.0f, // 实际最终输出还会被 DMMotorSetTorqueLimit() 按阶段动态钳幅
                },
            },
            .controller_setting_init_config = {
                .angle_feedback_source = MOTOR_FEED,
                .speed_feedback_source = MOTOR_FEED,
                .outer_loop_type = ANGLE_LOOP,
                .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                .motor_reverse_flag = CLIMB_LEG_L_REVERSE,
                .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            },
            .motor_type = DM8009P,
        },
        .range = {
            .p_max  = DM8009P_P_MAX,
            .v_max  = DM8009P_V_MAX,
            .t_max  = DM8009P_T_MAX,
            .kp_max = DM8009P_KP_MAX,
            .kd_max = DM8009P_KD_MAX,
        },
        .ctrl_mode = DM_CTRL_CASCADE_TORQUE,
        .max_torque = climb_tmax_stow,
        .kd_damp = climb_kd_damp,
    };

    /* 左腿: hcan3 tx=0x50, rx=0x40 */
    leg_cfg.base.can_init_config.tx_id = CLIMB_LEG_L_TX_ID;
    leg_cfg.base.can_init_config.rx_id = CLIMB_LEG_L_RX_ID;
    leg_cfg.base.controller_setting_init_config.motor_reverse_flag = CLIMB_LEG_L_REVERSE;
    leg_l = DMMotorInit(&leg_cfg);

    /* 右腿: hcan3 tx=0x51, rx=0x41 */
    leg_cfg.base.can_init_config.tx_id = CLIMB_LEG_R_TX_ID;
    leg_cfg.base.can_init_config.rx_id = CLIMB_LEG_R_RX_ID;
    leg_cfg.base.controller_setting_init_config.motor_reverse_flag = CLIMB_LEG_R_REVERSE;
    leg_r = DMMotorInit(&leg_cfg);

    DMMotorStop(leg_l);
    DMMotorStop(leg_r);

    climb_pos_ref = climb_pos_stow_rad;
    climb_fault_latched = 0;
    climb_fault_code = CLIMB_FAULT_NONE;
    DWT_GetDeltaT(&climb_dwt_cnt);
}

/**
 * @brief 停机无力处理 (ChassisTask 在 CHASSIS_ZERO_FORCE 档调用)
 * @note  职责: 1) 下使能双腿并同步目标角到当前位置; 2) 切入停机边沿单次清错; 3) 解除故障锁存
 */
void ChassisClimbStop(Chassis_Upload_Data_s *feedback)
{
    DWT_GetDeltaT(&climb_dwt_cnt);
    ClimbRefreshTelemetry();
    ClimbSyncRefToMeasure();

    /* 停机时同步刷新安全初值，避免下次使能前残留上一阶段的目标角与大限幅 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    DMMotorStop(leg_l);
    DMMotorStop(leg_r);
    DMMotorSetPosLimit(leg_l, climb_pos_min_rad, climb_pos_max_rad, 1);
    DMMotorSetPosLimit(leg_r, climb_pos_min_rad, climb_pos_max_rad, 1);
    DMMotorSetTorqueLimit(leg_l, climb_tmax_stow);
    DMMotorSetTorqueLimit(leg_r, climb_tmax_stow);
    DMMotorSetKdDamp(leg_l, 0.0f);
    DMMotorSetKdDamp(leg_r, 0.0f);
    DMMotorSetTorqueFF(leg_l, 0.0f);
    DMMotorSetTorqueFF(leg_r, 0.0f);
    DMMotorSetRef(leg_l, climb_pos_ref);
    DMMotorSetRef(leg_r, climb_pos_ref);
    __set_PRIMASK(primask);

    /* 仅在刚切入停机档的边沿单次清错(且要求电机在线)，避免 200Hz 持续刷 0xFB */
    if (!climb_was_stopped)
    {
        if (DMMotorHasFault(leg_l))
            DMMotorClearError(leg_l);
        if (DMMotorHasFault(leg_r))
            DMMotorClearError(leg_r);
        climb_was_stopped = 1;
    }

    climb_fault_latched = 0;
    climb_fault_code = CLIMB_FAULT_NONE;
    climb_settle_timer = 0.0f;
    ClimbFillFeedback(feedback, CLIMB_STATE_IDLE);
}

/**
 * @brief 平地行驶腿部维持 (ChassisTask 在非登阶且非无力模式下调用)
 * @note  双腿正常时以低速/低力矩保持在收纳位; 双腿异常时只停双腿(不锁存全局故障), 不影响四轮平地开
 */
void ChassisClimbHold(Chassis_Upload_Data_s *feedback)
{
    float dt = DWT_GetDeltaT(&climb_dwt_cnt);
    LIMIT_MIN_MAX(dt, 0.001f, 0.05f);
    ClimbRefreshTelemetry();
    climb_was_stopped = 0;

    /* 平地行驶时若双腿未上线或处于故障锁存, 仅停止双腿电机, 不影响四轮平地调试 */
    if (climb_fault_latched || ClimbCheckSafety() != CLIMB_FAULT_NONE)
    {
        DMMotorStop(leg_l);
        DMMotorStop(leg_r);
        ClimbSyncRefToMeasure();
        ClimbFillFeedback(feedback, CLIMB_STATE_FAULT);
        return;
    }

    ClimbStepRamp(climb_pos_stow_rad, climb_vel_stow_rad_s, dt);
    ClimbApplyDualOutput(climb_pos_ref, climb_tmax_stow, climb_ff_stow);
    ClimbFillFeedback(feedback, CLIMB_STATE_STOWED);
}

/**
 * @brief 登阶模式核心控制 (ChassisTask 在 CHASSIS_CLIMB 模式下 200Hz 调用)
 * @note  执行顺序: 1) 安全检查与故障锁存 -> 2) 四轮横移抑制与云台对正 -> 3) 按 climb_cmd 执行轨迹与双腿下发
 */
void ChassisClimbUpdate(const Chassis_Ctrl_Cmd_s *cmd,
                        float *vx,
                        float *vy,
                        float *wz,
                        Chassis_Upload_Data_s *feedback)
{
    float dt = DWT_GetDeltaT(&climb_dwt_cnt);
    LIMIT_MIN_MAX(dt, 0.001f, 0.05f);
    ClimbRefreshTelemetry();
    climb_was_stopped = 0;

    if (cmd == NULL)
        return;

    /* 1. 登阶模式安全检查: 离线/驱动故障/左右位置差超限立即锁存停机, 需右拨杆打下无力档复位 */
    if (climb_fault_latched || ClimbCheckSafety() != CLIMB_FAULT_NONE)
    {
        climb_fault_latched = 1;
        DMMotorStop(leg_l);
        DMMotorStop(leg_r);
        ClimbSyncRefToMeasure();
        if (vy != NULL)
            *vy = 0.0f;
        if (wz != NULL)
            *wz = 0.0f;
        ClimbFillFeedback(feedback, CLIMB_STATE_FAULT);
        return;
    }

    /* 2. 抑制横移, 防止腿部受力时斜向滑移掰弯连杆 */
    if (vy != NULL)
        *vy *= climb_vy_scale;

    /* 3. 底盘旋转控制: 开启云台时默认按 offset_angle 自动对正(死区 1.5°), 屏蔽云台时直接锁零
     *    注意: 即使 climb_align_req_en == 0, 开启云台时进入登阶模式底盘也会自动往云台方向转正 */
    if (wz != NULL)
    {
#if CLIMB_DEBUG_ENABLE_GIMBAL && CHASSIS_FOLLOW_GIMBAL_ENABLE
        if (fabsf(cmd->offset_angle) < 1.5f)
            *wz = 0.0f;
        else
        {
            *wz = climb_align_kp * cmd->offset_angle;
            LIMIT_MIN_MAX(*wz, -4000.0f, 4000.0f);
        }
#else
        *wz = 0.0f;
#endif
    }

    if (climb_align_req_en && cmd->climb_cmd != CLIMB_CMD_STOW && fabsf(cmd->offset_angle) > climb_align_err_deg)
    {
        /* 尚未对正前禁止变形, 先维持当前腿部位置 */
        ClimbApplyDualOutput(climb_pos_ref, climb_tmax_stow, climb_ff_stow);
        ClimbFillFeedback(feedback, CLIMB_STATE_ALIGN);
        return;
    }

    /* 4. 登阶动作执行 (当前支持遥控器分步手动调试 + 预留双测距自动骨架) */
    climb_state_e state = CLIMB_STATE_STOWED;
    float avg_pos = ClimbGetCurrentAvgPos();

    switch (cmd->climb_cmd)
    {
    case CLIMB_CMD_STOW:
        ClimbStepRamp(climb_pos_stow_rad, climb_vel_stow_rad_s, dt);
        ClimbApplyDualOutput(climb_pos_ref, climb_tmax_stow, climb_ff_stow);
        climb_settle_timer = 0.0f;
        state = CLIMB_STATE_STOWED;
        break;

    case CLIMB_CMD_PRE_DEFORM:
        /* d->e 前变形(前轮内收、后轮外撑); 到位后保持高刚度, 操作手用右摇杆给 vx 推前轮上台阶(e->f) */
        ClimbStepRamp(climb_pos_deform_rad, climb_vel_deform_rad_s, dt);
        ClimbApplyDualOutput(climb_pos_ref, climb_tmax_deform, climb_ff_deform);
        climb_settle_timer = 0.0f;
        if (fabsf(avg_pos - climb_pos_deform_rad) <= climb_pos_reach_tol)
            state = CLIMB_STATE_DRIVE_ON;
        else
            state = CLIMB_STATE_PRE_DEFORM;
        break;

    case CLIMB_CMD_JUMP_RETRACT:
        /* f->g 反向高速收回起跳(前轮外撑、后轮急收) + 可选前冲辅助轮速 */
        ClimbStepRamp(climb_pos_stow_rad, climb_vel_jump_rad_s, dt);
        if (fabsf(avg_pos - climb_pos_stow_rad) > climb_pos_reach_tol)
        {
            ClimbApplyDualOutput(climb_pos_ref, climb_tmax_jump, climb_ff_jump);
            if (vx != NULL && climb_jump_vx_assist != 0.0f)
                *vx += climb_jump_vx_assist;
            climb_settle_timer = 0.0f;
            state = CLIMB_STATE_JUMP_RETRACT;
        }
        else
        {
            /* 到位后进入短暂落地缓冲(可利用高阻尼/收敛力矩稳住车身) */
            climb_settle_timer += dt;
            float settle_tmax = (climb_settle_timer < climb_settle_time_s) ? climb_tmax_deform : climb_tmax_stow;
            ClimbApplyDualOutput(climb_pos_ref, settle_tmax, climb_ff_stow);
            state = (climb_settle_timer < climb_settle_time_s) ? CLIMB_STATE_SETTLE : CLIMB_STATE_STOWED;
        }
        break;

    case CLIMB_CMD_AUTO_STEP:
        /* 预留: 后续接入双测距模块后, 按 climb_range.left_mm / right_mm 自动推进 d->e->f->g->h */
        if (climb_range.left_valid && climb_range.right_valid)
        {
            float dist_mm = 0.5f * (climb_range.left_mm + climb_range.right_mm);
            if (dist_mm <= climb_range_jump_mm)
            {
                ClimbStepRamp(climb_pos_stow_rad, climb_vel_jump_rad_s, dt);
                ClimbApplyDualOutput(climb_pos_ref, climb_tmax_jump, climb_ff_jump);
                if (vx != NULL)
                    *vx = climb_auto_drive_vx;
                state = CLIMB_STATE_JUMP_RETRACT;
            }
            else if (dist_mm <= climb_range_deform_mm)
            {
                ClimbStepRamp(climb_pos_deform_rad, climb_vel_deform_rad_s, dt);
                ClimbApplyDualOutput(climb_pos_ref, climb_tmax_deform, climb_ff_deform);
                if (vx != NULL && fabsf(avg_pos - climb_pos_deform_rad) <= climb_pos_reach_tol)
                    *vx = climb_auto_drive_vx;
                state = (fabsf(avg_pos - climb_pos_deform_rad) <= climb_pos_reach_tol) ? CLIMB_STATE_DRIVE_ON : CLIMB_STATE_PRE_DEFORM;
            }
            else
            {
                ClimbStepRamp(climb_pos_stow_rad, climb_vel_stow_rad_s, dt);
                ClimbApplyDualOutput(climb_pos_ref, climb_tmax_stow, climb_ff_stow);
                state = CLIMB_STATE_STOWED;
            }
        }
        else
        {
            /* 测距数据未就绪时安全回退收纳保持 */
            ClimbStepRamp(climb_pos_stow_rad, climb_vel_stow_rad_s, dt);
            ClimbApplyDualOutput(climb_pos_ref, climb_tmax_stow, climb_ff_stow);
            state = CLIMB_STATE_STOWED;
        }
        break;

    default:
        ClimbStepRamp(climb_pos_stow_rad, climb_vel_stow_rad_s, dt);
        ClimbApplyDualOutput(climb_pos_ref, climb_tmax_stow, climb_ff_stow);
        state = CLIMB_STATE_STOWED;
        break;
    }

    ClimbFillFeedback(feedback, state);
}

void ChassisClimbFeedRange(float left_mm, float right_mm, uint8_t left_valid, uint8_t right_valid)
{
    climb_range.left_mm = left_mm;
    climb_range.right_mm = right_mm;
    climb_range.left_valid = left_valid;
    climb_range.right_valid = right_valid;
    climb_range.update_ms = DWT_GetTimeline_ms();
}
