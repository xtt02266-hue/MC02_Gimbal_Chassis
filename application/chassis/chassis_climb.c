/**
 * @file chassis_climb.c
 * @brief 三连杆登阶机构控制子模块 (双 DM8009P MIT 纯力控串级 + 四轮协同)
 * @note  由 ChassisTask() 在 200Hz 周期内同步调用; 电机底层 1000Hz 串级 PID 与 MIT 打包在 DMMotorControl() 执行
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

static DMMotorInstance *leg_l = NULL;
static DMMotorInstance *leg_r = NULL;

static uint32_t climb_dwt_cnt = 0;
static float climb_settle_timer = 0.0f;
static uint8_t climb_fault_latched = 0;
static uint8_t climb_was_stopped = 1;
static Climb_Range_Data_s climb_range = {0};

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
volatile float climb_tmax_stow   = 6.0f;  // 平地收纳保持最大力矩
volatile float climb_tmax_deform = 12.0f; // 前变形/支撑阶段最大力矩
volatile float climb_tmax_jump   = 18.0f; // 反向起跳爆发阶段最大力矩

/* 4. 阻尼、前馈(氮气弹簧补偿)与左右交叉同步参数 */
volatile float climb_kd_damp            = 0.0f;  // MIT 附加微小硬件阻尼 Kd (0 为严格纯力控, 抖动时可给 0.2~0.5)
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

static void ClimbSyncRefToMeasure(void)
{
    float avg = ClimbGetCurrentAvgPos();
    LIMIT_MIN_MAX(avg, climb_pos_min_rad, climb_pos_max_rad);
    climb_pos_ref = avg;
}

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

    if (leg_l != NULL && leg_r != NULL && leg_l->measure.seen && leg_r->measure.seen)
    {
        if (fabsf(leg_l->measure.total_angle - leg_r->measure.total_angle) > climb_sync_err_limit_rad)
            fault |= CLIMB_FAULT_SYNC_DIFF;
    }

    climb_fault_code = fault;
    return fault;
}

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

static void ClimbApplyDualOutput(float target_ref, float torque_limit, float base_ff)
{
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

    /* 3. 可选云台-底盘对正 (装有 D 形机械限位盘时将 climb_align_req_en 置 1) */
    if (wz != NULL)
    {
#if CLIMB_DEBUG_ENABLE_GIMBAL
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
