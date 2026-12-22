#include "dmmotor.h"
#include "memory.h"
#include "general_def.h"
#include "user_lib.h"
#include "string.h"
#include "daemon.h"
#include "stdlib.h"
#include "bsp_log.h"
#include <math.h>

static uint8_t idx = 0;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT] = {NULL};

/* 带范围钳位的标量量化，避免浮点越界导致无符号整数回卷 */
static uint16_t encode_scalar(float x, float x_min, float x_max, uint8_t bits)
{
    if (!isfinite(x))
        x = 0.0f;
    if (x < x_min)
        x = x_min;
    if (x > x_max)
        x = x_max;
    float span = x_max - x_min;
    return (uint16_t)((x - x_min) * (float)((1U << bits) - 1U) / span);
}

static float decode_scalar(uint16_t x_int, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    return ((float)x_int) * span / (float)((1U << bits) - 1U) + x_min;
}

static void DMPIDReset(PIDInstance *pid)
{
    pid->Measure = 0.0f;
    pid->Last_Measure = 0.0f;
    pid->Err = 0.0f;
    pid->Last_Err = 0.0f;
    pid->ITerm = 0.0f;
    pid->Last_ITerm = 0.0f;
    pid->Pout = 0.0f;
    pid->Iout = 0.0f;
    pid->Dout = 0.0f;
    pid->Last_Dout = 0.0f;
    pid->Output = 0.0f;
    pid->Last_Output = 0.0f;
    DWT_GetDeltaT(&pid->DWT_CNT);
}

static void DMMotorResetAllPID(DMMotorInstance *motor)
{
    DMPIDReset(&motor->angle_PID);
    DMPIDReset(&motor->speed_PID);
    DMPIDReset(&motor->current_PID);
}

static void DMMotorSendSpecialCmd(DMMotor_Mode_e cmd, DMMotorInstance *motor)
{
    memset(motor->motor_can_instace->tx_buff, 0xFF, 7);
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd;
    CANTransmit(motor->motor_can_instace, 1);
}

static void DMMotorPackAndSendMIT(DMMotorInstance *motor, float p_des, float v_des, float kp, float kd, float t_ff)
{
    if (!isfinite(p_des) || !isfinite(v_des) || !isfinite(kp) || !isfinite(kd) || !isfinite(t_ff))
    {
        p_des = 0.0f;
        v_des = 0.0f;
        kp = 0.0f;
        kd = 0.0f;
        t_ff = 0.0f;
    }

    uint16_t p_int  = encode_scalar(p_des, -motor->range.p_max, motor->range.p_max, 16);
    uint16_t v_int  = encode_scalar(v_des, -motor->range.v_max, motor->range.v_max, 12);
    uint16_t kp_int = encode_scalar(kp, 0.0f, motor->range.kp_max, 12);
    uint16_t kd_int = encode_scalar(kd, 0.0f, motor->range.kd_max, 12);
    uint16_t t_int  = encode_scalar(t_ff, -motor->range.t_max, motor->range.t_max, 12);

    uint8_t *tx = motor->motor_can_instace->tx_buff;
    tx[0] = (uint8_t)(p_int >> 8);
    tx[1] = (uint8_t)(p_int & 0xFFU);
    tx[2] = (uint8_t)(v_int >> 4);
    tx[3] = (uint8_t)(((v_int & 0x0FU) << 4) | (kp_int >> 8));
    tx[4] = (uint8_t)(kp_int & 0xFFU);
    tx[5] = (uint8_t)(kd_int >> 4);
    tx[6] = (uint8_t)(((kd_int & 0x0FU) << 4) | (t_int >> 8));
    tx[7] = (uint8_t)(t_int & 0xFFU);

    CANTransmit(motor->motor_can_instace, 1);
}

static void DMMotorDecode(CANInstance *motor_can)
{
    if (motor_can == NULL || motor_can->rx_len != 8U)
        return;

    uint8_t *rxbuff = motor_can->rx_buff;
    /* 校验达妙协议帧内低4位ID与发送CAN ID低4位一致，过滤异常短帧/串帧 */
    if ((rxbuff[0] & 0x0FU) != (motor_can->tx_id & 0x0FU))
        return;

    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;
    DM_Motor_Measure_s *measure = &motor->measure;

    DaemonReload(motor->motor_daemon);
    motor->online_flag = 1;

    measure->id = rxbuff[0] & 0x0FU;
    measure->state = (rxbuff[0] >> 4) & 0x0FU;

    uint16_t p_raw = (uint16_t)(((uint16_t)rxbuff[1] << 8) | rxbuff[2]);
    uint16_t v_raw = (uint16_t)(((uint16_t)rxbuff[3] << 4) | (rxbuff[4] >> 4));
    uint16_t t_raw = (uint16_t)(((uint16_t)(rxbuff[4] & 0x0FU) << 8) | rxbuff[5]);

    float pos = decode_scalar(p_raw, -motor->range.p_max, motor->range.p_max, 16);
    float vel = decode_scalar(v_raw, -motor->range.v_max, motor->range.v_max, 12);
    float trq = decode_scalar(t_raw, -motor->range.t_max, motor->range.t_max, 12);

    /* 12-bit 线性映射无整数中点(2047/4095 存在半格量化零偏, 如 VMAX=200 时为 -0.04884 rad/s),
       滤除 <= 1 LSB 的静止零点偏置, 防止速度环积分器 Ki 静态漂移导致轮子缓转 */
    float vel_lsb = (2.0f * motor->range.v_max) / 4095.0f;
    if (fabsf(vel) <= vel_lsb)
        vel = 0.0f;

    /* 反馈与输出统一按 motor_reverse_flag 对齐到关节正向坐标系，避免位置环出现正负号陷阱 */
    if (motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
    {
        pos = -pos;
        vel = -vel;
        trq = -trq;
    }

    if (!measure->seen)
    {
        measure->last_position = pos;
        measure->total_round = 0;
        measure->seen = 1;
    }
    else
    {
        measure->last_position = measure->position;
        float delta = pos - measure->last_position;
        if (delta > motor->range.p_max)
            measure->total_round--;
        else if (delta < -motor->range.p_max)
            measure->total_round++;
    }

    measure->position = pos;
    measure->velocity = vel;
    measure->torque = trq;
    measure->total_angle = (float)measure->total_round * (2.0f * motor->range.p_max) + measure->position;
    measure->T_Mos = (float)rxbuff[6];
    measure->T_Rotor = (float)rxbuff[7];
}

static void DMMotorLostCallback(void *motor_ptr)
{
    DMMotorInstance *motor = (DMMotorInstance *)motor_ptr;
    motor->online_flag = 0;
    motor->lost_cnt++;
    LOGWARNING("[dm_motor] Motor lost, tx_id [0x%X], rx_id [0x%X]",
               motor->motor_can_instace->tx_id, motor->motor_can_instace->rx_id);
}

/* 仅用于人工标定零位；严禁在 DMMotorInit() 自动调用 */
void DMMotorCaliEncoder(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    DMMotorSendSpecialCmd(DM_CMD_ZERO_POSITION, motor);
}

DMMotorInstance *DMMotorInit(DMMotor_Init_Config_s *config)
{
    if (config == NULL || idx >= DM_MOTOR_CNT)
        return NULL;

    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    if (motor == NULL)
        return NULL;
    memset(motor, 0, sizeof(DMMotorInstance));

    motor->motor_type = config->base.motor_type;
    motor->motor_settings = config->base.controller_setting_init_config;
    motor->ctrl_mode = config->ctrl_mode;

    /* 量程兜底为 DM8009P 出厂默认 */
    motor->range.p_max  = (config->range.p_max  > 0.0f) ? config->range.p_max  : DM8009P_P_MAX;
    motor->range.v_max  = (config->range.v_max  > 0.0f) ? config->range.v_max  : DM8009P_V_MAX;
    motor->range.t_max  = (config->range.t_max  > 0.0f) ? config->range.t_max  : DM8009P_T_MAX;
    motor->range.kp_max = (config->range.kp_max > 0.0f) ? config->range.kp_max : DM8009P_KP_MAX;
    motor->range.kd_max = (config->range.kd_max > 0.0f) ? config->range.kd_max : DM8009P_KD_MAX;

    motor->max_torque = (config->max_torque > 0.0f) ? config->max_torque : motor->range.t_max;
    if (motor->max_torque > motor->range.t_max)
        motor->max_torque = motor->range.t_max;
    motor->kd_damp = config->kd_damp;
    LIMIT_MIN_MAX(motor->kd_damp, 0.0f, motor->range.kd_max);

    PIDInit(&motor->current_PID, &config->base.controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->base.controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->base.controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->base.controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->base.controller_param_init_config.other_speed_feedback_ptr;
    motor->speed_feedforward_ptr = config->base.controller_param_init_config.speed_feedforward_ptr;
    motor->current_feedforward_ptr = config->base.controller_param_init_config.current_feedforward_ptr;

    config->base.can_init_config.can_module_callback = DMMotorDecode;
    config->base.can_init_config.id = motor;
    motor->motor_can_instace = CANRegister(&config->base.can_init_config);

    Daemon_Init_Config_s conf = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10, // 100Hz DaemonTask 下 100ms 未收到反馈判离线
    };
    motor->motor_daemon = DaemonRegister(&conf);

    /* 上电默认停机无力，不在初始化关中断期间发 0xFC/0xFE；使能交由运行期 DMMotorControl 自动完成 */
    motor->stop_flag = MOTOR_STOP;
    motor->online_flag = 0;
    motor->tx_div = (config->tx_div > 1U) ? config->tx_div : 1U;
    motor->tx_phase = (uint8_t)(config->tx_phase % motor->tx_div);

    dm_motor_instance[idx++] = motor;
    return motor;
}

void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    if (motor == NULL)
        return;
    motor->pid_ref = ref;
}

void DMMotorSetTorqueLimit(DMMotorInstance *motor, float max_torque)
{
    if (motor == NULL)
        return;
    if (!isfinite(max_torque) || max_torque < 0.0f)
        max_torque = 0.0f;
    if (max_torque > motor->range.t_max)
        max_torque = motor->range.t_max;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    motor->max_torque = max_torque;
    motor->speed_PID.MaxOut = max_torque;
    if (motor->speed_PID.Iout > max_torque)
        motor->speed_PID.Iout = max_torque;
    else if (motor->speed_PID.Iout < -max_torque)
        motor->speed_PID.Iout = -max_torque;
    __set_PRIMASK(primask);
}

void DMMotorSetTorqueFF(DMMotorInstance *motor, float t_ff)
{
    if (motor == NULL)
        return;
    motor->torque_ff = isfinite(t_ff) ? t_ff : 0.0f;
}

void DMMotorSetKdDamp(DMMotorInstance *motor, float kd_damp)
{
    if (motor == NULL)
        return;
    if (!isfinite(kd_damp))
        kd_damp = 0.0f;
    LIMIT_MIN_MAX(kd_damp, 0.0f, motor->range.kd_max);
    motor->kd_damp = kd_damp;
}

void DMMotorSetPosLimit(DMMotorInstance *motor, float pos_min, float pos_max, uint8_t enable)
{
    if (motor == NULL)
        return;
    if (!isfinite(pos_min) || !isfinite(pos_max) || pos_min >= pos_max)
    {
        motor->pos_limit_en = 0;
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    motor->pos_min = pos_min;
    motor->pos_max = pos_max;
    motor->pos_limit_en = enable ? 1U : 0U;
    __set_PRIMASK(primask);
}

void DMMotorSetMIT(DMMotorInstance *motor, float p_des, float v_des, float kp, float kd, float t_ff)
{
    if (motor == NULL)
        return;
    motor->mit_cmd.p_des = p_des;
    motor->mit_cmd.v_des = v_des;
    motor->mit_cmd.kp = kp;
    motor->mit_cmd.kd = kd;
    motor->mit_cmd.t_ff = t_ff;
}

void DMMotorSetCtrlMode(DMMotorInstance *motor, DM_Ctrl_Mode_e mode)
{
    if (motor == NULL)
        return;
    motor->ctrl_mode = mode;
}

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    if (motor == NULL)
        return;
    motor->motor_settings.outer_loop_type = type;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->stop_flag = MOTOR_ENALBED;
}

void DMMotorStop(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->stop_flag = MOTOR_STOP;
}

void DMMotorClearError(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->clear_err_req = 1;
}

uint8_t DMMotorIsOnline(DMMotorInstance *motor)
{
    if (motor == NULL)
        return 0;
    return motor->online_flag;
}

/* 兼容 DM8009P(0:失能,1:使能) 与 DM3520-1EC 6620固件(4:失能,5:使能), 0x8~0xE 为硬件故障码 */
static inline uint8_t DMMotorStateIsEnabled(uint8_t state)
{
    return (state < DM_STATE_OVER_VOLTAGE && (state & 0x01U) != 0U) ? 1U : 0U;
}

uint8_t DMMotorHasFault(DMMotorInstance *motor)
{
    if (motor == NULL)
        return 0;
    return (motor->online_flag && motor->measure.seen && motor->measure.state >= DM_STATE_OVER_VOLTAGE) ? 1 : 0;
}

/* 1000Hz 统一控制与下发入口，在 MotorControlTask() 中调用 */
void DMMotorControl(void)
{
    static uint32_t dm_ctrl_tick = 0;
    uint32_t tick = dm_ctrl_tick++;

    for (uint8_t i = 0; i < idx; ++i)
    {
        DMMotorInstance *motor = dm_motor_instance[i];
        if (motor == NULL)
            continue;

        if (motor->tx_div > 1U && (tick % motor->tx_div) != motor->tx_phase)
            continue;

        Motor_Control_Setting_s *setting = &motor->motor_settings;

        /* 原子快照反馈与设定值，消除 200Hz/1000Hz/CAN中断之间的跨字段撕裂 */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        Motor_Working_Type_e stop_flag = motor->stop_flag;
        uint8_t online_flag            = motor->online_flag;
        uint8_t clear_err_req          = motor->clear_err_req;
        motor->clear_err_req           = 0;
        uint8_t seen                   = motor->measure.seen;
        uint8_t state                  = motor->measure.state;
        float pos_snap                 = motor->measure.total_angle;
        float vel_snap                 = motor->measure.velocity;
        DM_Ctrl_Mode_e ctrl_mode       = motor->ctrl_mode;
        float pid_ref                  = motor->pid_ref;
        float torque_ff                = motor->torque_ff;
        float max_torque               = motor->max_torque;
        float kd_damp                  = motor->kd_damp;
        uint8_t pos_limit_en           = motor->pos_limit_en;
        float pos_min                  = motor->pos_min;
        float pos_max                  = motor->pos_max;
        DMMotor_MIT_Cmd_s mit_cmd      = motor->mit_cmd;
        __set_PRIMASK(primask);

        /* 显式清错请求仅在电机在线时执行一次 0xFB，避免离线后凭缓存错误码刷总线 */
        if (clear_err_req && online_flag)
        {
            DMMotorResetAllPID(motor);
            motor->cmd_torque = 0.0f;
            DMMotorSendSpecialCmd(DM_CMD_CLEAR_ERROR, motor);
            continue;
        }

        /* 停机状态：清 PID；若驱动器仍处于使能态则节流发 0xFD 真正下使能，其余周期发全零 MIT 帧保持反馈在线 */
        if (stop_flag == MOTOR_STOP)
        {
            DMMotorResetAllPID(motor);
            motor->cmd_torque = 0.0f;
            motor->enable_retry_cnt = 0;
            if (online_flag && seen && DMMotorStateIsEnabled(state))
            {
                if (motor->disable_retry_cnt == 0)
                    DMMotorSendSpecialCmd(DM_CMD_RESET_MODE, motor);
                else
                    DMMotorPackAndSendMIT(motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
                if (++motor->disable_retry_cnt >= 10)
                    motor->disable_retry_cnt = 0;
            }
            else
            {
                motor->disable_retry_cnt = 0;
                DMMotorPackAndSendMIT(motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
            continue;
        }

        motor->disable_retry_cnt = 0;

        /* 电机硬件故障码(8~E:超压/欠压/过流/过温/通讯丢失/过载)：强制零力矩保护，不盲目清错重使能 */
        if (online_flag && seen && state >= DM_STATE_OVER_VOLTAGE)
        {
            DMMotorResetAllPID(motor);
            motor->cmd_torque = 0.0f;
            DMMotorPackAndSendMIT(motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            continue;
        }

        /* 电机未在线或未使能(上电初态/掉线/裁判系统底盘断电恢复)：严禁沿用旧反馈算力矩，每 10ms 补发 0xFC，其余发全零探活 */
        if (!online_flag || !seen || !DMMotorStateIsEnabled(state))
        {
            DMMotorResetAllPID(motor);
            motor->cmd_torque = 0.0f;
            if (motor->enable_retry_cnt == 0)
            {
                DMMotorSendSpecialCmd(DM_CMD_MOTOR_MODE, motor);
            }
            else
            {
                DMMotorPackAndSendMIT(motor, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
            if (++motor->enable_retry_cnt >= 10)
                motor->enable_retry_cnt = 0;
            continue;
        }

        motor->enable_retry_cnt = 0;

        float sign = (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE) ? -1.0f : 1.0f;
        float t_limit = (max_torque < motor->range.t_max) ? max_torque : motor->range.t_max;

        if (ctrl_mode == DM_CTRL_MIT_RAW)
        {
            float p_tx  = sign * mit_cmd.p_des;
            float v_tx  = sign * mit_cmd.v_des;
            float kp_tx = mit_cmd.kp;
            float kd_tx = mit_cmd.kd;
            float t_cmd = mit_cmd.t_ff;
            LIMIT_MIN_MAX(t_cmd, -t_limit, t_limit);
            if (pos_limit_en)
            {
                if (pos_snap >= pos_max && t_cmd > 0.0f)
                    t_cmd = 0.0f;
                else if (pos_snap <= pos_min && t_cmd < 0.0f)
                    t_cmd = 0.0f;
            }
            motor->cmd_torque = t_cmd;
            DMMotorPackAndSendMIT(motor, p_tx, v_tx, kp_tx, kd_tx, sign * t_cmd);
            continue;
        }

        /* DM_CTRL_CASCADE_TORQUE: 主控 1000Hz 串级 PID(位置->速度+前馈->力矩限幅)输出到 MIT t_ff */
        float pid_measure = 0.0f;

        if ((setting->close_loop_type & ANGLE_LOOP) && setting->outer_loop_type == ANGLE_LOOP)
        {
            if (setting->angle_feedback_source == OTHER_FEED && motor->other_angle_feedback_ptr != NULL)
                pid_measure = *motor->other_angle_feedback_ptr;
            else
                pid_measure = pos_snap;
            pid_ref = PIDCalculate(&motor->angle_PID, pid_measure, pid_ref);
        }

        if ((setting->close_loop_type & SPEED_LOOP) && (setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            if ((setting->feedforward_flag & SPEED_FEEDFORWARD) && motor->speed_feedforward_ptr != NULL)
                pid_ref += *motor->speed_feedforward_ptr;

            if (setting->speed_feedback_source == OTHER_FEED && motor->other_speed_feedback_ptr != NULL)
                pid_measure = *motor->other_speed_feedback_ptr;
            else
                pid_measure = vel_snap;

            /* 同步速度环 MaxOut 与阶段力矩上限，使内部抗积分饱和与阶段限幅联动 */
            motor->speed_PID.MaxOut = t_limit;
            pid_ref = PIDCalculate(&motor->speed_PID, pid_measure, pid_ref);
        }

        if ((setting->feedforward_flag & CURRENT_FEEDFORWARD) && motor->current_feedforward_ptr != NULL)
            pid_ref += *motor->current_feedforward_ptr;

        pid_ref += torque_ff;

        if (setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            pid_ref = -pid_ref;

        LIMIT_MIN_MAX(pid_ref, -t_limit, t_limit);

        /* 软限位单向外推力矩拦截: 实测已越过软件限位时，禁止 PID/前馈继续向限位外施力 */
        if (pos_limit_en)
        {
            if (pos_snap >= pos_max && pid_ref > 0.0f)
                pid_ref = 0.0f;
            else if (pos_snap <= pos_min && pid_ref < 0.0f)
                pid_ref = 0.0f;
        }

        motor->cmd_torque = pid_ref;

        /* 下发纯力控 MIT (kp=0, p=0, v=0)，附带可调微小硬件阻尼 kd_damp(默认 0; 非 0 时驱动内部附加 -kd_damp*v 阻尼项) */
        DMMotorPackAndSendMIT(motor, 0.0f, 0.0f, 0.0f, kd_damp, sign * pid_ref);
    }
}
