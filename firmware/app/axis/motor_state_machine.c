#include "motor_state_machine.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "application_config.h"
#include "axis_config.h"
#include "bsp_system.h"
#include "encoder_calibration.h"
#include "foc.h"
#include "motor_control.h"
#include "motor_fault.h"
#include "motor_sensing.h"
#include "parameter_values.h"
#include "phase_resistance.h"
#include "yg_protocol_common.h"

/*
 * 统一精简单轴状态机（单文件扁平实现，唯一拥有主状态与功率许可）：
 *   1. 纯状态迁移表与公共准入守卫（NextState / 采样新鲜度 / 模式资格）
 *   2. 会话收尾与不安全兜底（end_session / stop_on_unsafe）
 *   3. 20 kHz 快环生命周期（BeginFastTick 启相复核 / FinishFastTick 结果发布）
 *   4. 外环与监督节拍（BeginOuterTick / FinishOuterTick / SupervisorTick）
 *   5. 前台运动控制与故障清除（RequestStop / RequestStart / SetTarget / RequestFaultClear）
 *   6. 标定准入与发布交接（RequestCalibration / CompleteCalibrationPublication）
 *   7. 运行期/启动健康与输出坐标读取（ReadRuntimeHealth / ReadBootHealth / ReadOutputCoordinates）
 */

/* ---------- 1. 纯状态迁移表与公共准入守卫 ---------- */

/* AT32F456 链接脚本将这个纯函数单独放入快环 SRAM。 */
__attribute__((noinline)) MotorState MotorStateMachine_NextState(MotorState state,
                                                                 MotorStateEvent event)
{
    if ((unsigned)state > MOTOR_STATE_FAULT)
    {
        return MOTOR_STATE_FAULT;
    }
    switch (event)
    {
    case MOTOR_STATE_EVENT_RUN:
        return state == MOTOR_STATE_IDLE ? MOTOR_STATE_RUNNING : state;
    case MOTOR_STATE_EVENT_CALIBRATE:
        return state == MOTOR_STATE_IDLE ? MOTOR_STATE_CALIBRATION : state;
    case MOTOR_STATE_EVENT_STOP:
    case MOTOR_STATE_EVENT_COMPLETE:
        return state == MOTOR_STATE_RUNNING || state == MOTOR_STATE_CALIBRATION ? MOTOR_STATE_IDLE
                                                                                : state;
    case MOTOR_STATE_EVENT_CLEAR:
        return state == MOTOR_STATE_FAULT ? MOTOR_STATE_IDLE : state;
    case MOTOR_STATE_EVENT_FAULT:
    default:
        return MOTOR_STATE_FAULT;
    }
}

static bool calib_requires_power(MotorCalibrationType kind)
{
    return kind != MOTOR_CALIBRATION_NONE && kind != MOTOR_CALIBRATION_MECHANICAL_ZERO;
}

/* 递增会话代际：跳过 0（未授权占位）与 1（保留），自然绕回至 2U。 */
static void advance_epoch(MotorStateMachine *m)
{
    if (++m->epoch == 0U)
    {
        m->epoch = 2U;
    }
}

bool MotorStateMachine_ControlSampleIsFinite(const FocState *foc)
{
    return isfinite(foc->bus_voltage_filtered_v) && isfinite(foc->phase_current_a.a) &&
           isfinite(foc->phase_current_a.b) && isfinite(foc->phase_current_a.c);
}

bool MotorStateMachine_MotorTemperatureIsFresh(const MotorStateMachine *m, uint32_t now_ms)
{
    const MotorTemperatureTelemetry *ntc = m->drive.motor_temperature;
    return ntc != NULL && ntc->valid && isfinite(ntc->celsius) &&
           (uint32_t)(now_ms - ntc->sample_ms) <= 30U;
}

static bool has_valid_samples(const MotorStateMachine *m)
{
    const FocState *foc = m->drive.foc;
    if (!m->fast_samples_fresh || !MotorCurrentOffsets_IsValid(m->drive.configuration) ||
        !MotorStateMachine_ControlSampleIsFinite(foc))
    {
        return false;
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    return isfinite(foc->bus_current_a);
#else
    return isfinite(foc->bus_voltage_v);
#endif
}

#if !MOTOR_FIVE_PROTECTIONS_ENABLED
static bool bus_voltage_within_operating_limits(const FocState *foc)
{
    float filtered_v = foc->bus_voltage_filtered_v;
    return filtered_v >= BUS_VOLTAGE_ENABLE_MIN_V && filtered_v <= BUS_VOLTAGE_ENABLE_MAX_V &&
           foc->bus_voltage_v < BUS_VOLTAGE_HARD_OVERVOLTAGE_V;
}
#endif

static bool measurements_allow_enable(const MotorStateMachine *m)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    return has_valid_samples(m) && MotorFault_ElectricalCanStart(m->drive.foc) &&
           MotorStateMachine_MotorTemperatureIsFresh(m, BspSystem_TimeMs()) &&
           m->drive.motor_temperature->celsius <= MOTOR_PROTECTION_TEMPERATURE_TRIP_C;
#else
    return has_valid_samples(m) && bus_voltage_within_operating_limits(m->drive.foc);
#endif
}

static bool mode_qualified(const MotorStateMachine *m, MotorControlMode mode)
{
    const MotorStateMachineBindings *d = &m->drive;
    bool sensorless = mode == MOTOR_CONTROL_CURRENT && d->motor->uses_sensorless_feedback;
    return MotorControlMode_IsValid(mode) && d->configuration->application.axis_profile_valid &&
           d->configuration->configuration_confirmed &&
           (sensorless || Encoder_IsOnline(d->rotor_encoder)) &&
           (sensorless || MotorControlMode_IsOpenLoop(mode) ||
            (Encoder_GetCalibrationFlag(&d->configuration->device.encoder) & ENC_CALIB_ALL) ==
                ENC_CALIB_ALL);
}

static bool calib_qualified(const MotorStateMachine *m, MotorCalibrationType kind)
{
    const MotorConfiguration *cfg = m->drive.configuration;
    if (!cfg->application.axis_profile_valid || !Encoder_IsOnline(m->drive.rotor_encoder))
    {
        return false;
    }
    if (!calib_requires_power(kind))
    {
        return true;
    }
    if (kind == MOTOR_CALIBRATION_PHASE_RESISTANCE &&
        (m->drive.power->select_phases == NULL ||
         cfg->application.current_limit_a < PHASE_RESISTANCE_HIGH_CURRENT_A ||
         !(cfg->model.motor_phase_resistance_ohm > 0.0f) ||
         !(cfg->model.motor_d_inductance_h > 0.0f)))
    {
        return false;
    }
    return cfg->configuration_confirmed &&
           ((kind != MOTOR_CALIBRATION_ELECTRICAL_ZERO &&
             kind != MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO) ||
            (Encoder_GetCalibrationFlag(&cfg->device.encoder) & ENC_CALIB_LINEARIZED) != 0U);
}

static bool position_allowed(const MotorConfiguration *cfg, bool unlimited, float cur, float target)
{
    return unlimited ? (cfg->application.axis_profile_valid && isfinite(cur) && isfinite(target))
                     : MotorAxisProfile_AllowsPosition(&cfg->application.axis_profile,
                                                       cfg->application.axis_profile_valid,
                                                       cur,
                                                       target);
}

/* ---------- 2. 会话收尾与不安全兜底 ---------- */

static void reset_controllers(MotorStateMachine *m)
{
    MotorControlState *motor = m->drive.motor;
    motor->id_target_a = motor->iq_target_a = 0.0f;
    motor->vq_target_v = motor->vd_target_v = 0.0f;
    motor->open_loop_frequency_hz = motor->open_loop_angle_rad = 0.0f;
    motor->speed_target_rad_s = motor->speed_ramped_rad_s = 0.0f;
    motor->position_reference_rad = motor->position_velocity_filtered_rad_s = 0.0f;
    motor->position_target_reached = false;
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    motor->roll_phase_overlimit_ticks = 0U;
#endif
    m->drive.foc->current_dq_a.d = m->drive.foc->current_dq_a.q = 0.0f;
    Foc_ResetCurrent(m->drive.foc);
    PiController_Reset(m->drive.speed_pi);
    SensorlessStartup_Reset(m->drive.sensorless_startup);
    MotorOuterLoop_RequestReset(m->drive.outer);
}

static void disable_on_fault(MotorStateMachine *m)
{
    if (m->drive.motor->fault_code != MOTOR_FAULT_NONE &&
        ((MOTOR_FIVE_PROTECTIONS_ENABLED && m->state != MOTOR_STATE_FAULT) ||
         !m->drive.power->phases_disabled()))
    {
        m->drive.power->disable();
    }
}

static void clear_mode(MotorStateMachine *m)
{
    m->drive.motor->control_mode = MOTOR_CONTROL_NONE;
    m->drive.motor->host_position_unlimited = false;
    m->host_feedback_ms = 0U;
}

static void revoke_and_stop(MotorStateMachine *m)
{
    m->stop_pending = true;
    m->phase_enable_epoch = 0U;
    m->start_pending = false;
    BspSystem_MemoryBarrier();
    clear_mode(m);
}

/* 统一会话收尾：先撤许可并执行硬关相，再清模式/控制器并推进 epoch，最后在临界区内原子提交终态。 */
static __attribute__((noinline)) void
end_session(MotorStateMachine *m, MotorStateEvent event, MotorCalibrationResult cal_result)
{
    const MotorStateMachineBindings *d = &m->drive;
    if (event == MOTOR_STATE_EVENT_FAULT && m->state == MOTOR_STATE_FAULT)
    {
        if (!d->power->phases_disabled())
        {
            d->power->disable();
        }
        return;
    }
    if (event == MOTOR_STATE_EVENT_COMPLETE &&
        (m->state != MOTOR_STATE_CALIBRATION || m->stop_pending ||
         d->motor->fault_code != MOTOR_FAULT_NONE))
    {
        return;
    }
    bool cal_active = m->calibration_type != MOTOR_CALIBRATION_NONE;
    m->motion_lease_active = false;
    m->phase_enable_epoch = 0U;
    m->start_pending = false;
    m->calibration_type = MOTOR_CALIBRATION_NONE;
    m->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
    BspSystem_MemoryBarrier();
    d->power->disable();
    if (cal_active)
    {
        EncoderCalibration_Cancel(d->calibration);
    }
    clear_mode(m);
    reset_controllers(m);
    advance_epoch(m);

    uint32_t mask = BspSystem_EnterCritical();
    MotorFaultCode fault = (MotorFaultCode)d->motor->fault_code;
    m->state = MotorStateMachine_NextState(
        m->state, fault == MOTOR_FAULT_NONE ? event : MOTOR_STATE_EVENT_FAULT);
    if (cal_active)
    {
        if (fault != MOTOR_FAULT_NONE ||
            (!MOTOR_FIVE_PROTECTIONS_ENABLED && event == MOTOR_STATE_EVENT_COMPLETE &&
             !d->power->phases_disabled()))
        {
            cal_result = MOTOR_CALIBRATION_RESULT_FAILED;
        }
        m->calibration_failure = fault;
        BspSystem_MemoryBarrier();
        m->calibration_result = cal_result;
    }
    if (event == MOTOR_STATE_EVENT_STOP)
    {
        m->stop_pending = false;
    }
    BspSystem_ExitCritical(mask);
}

static void stop_on_unsafe(MotorStateMachine *m)
{
    if (m->drive.motor->fault_code != MOTOR_FAULT_NONE)
    {
        end_session(m, MOTOR_STATE_EVENT_FAULT, MOTOR_CALIBRATION_RESULT_FAILED);
        return;
    }
    if (m->state == MOTOR_STATE_RUNNING || m->start_pending)
    {
        if (!mode_qualified(m, m->drive.motor->control_mode) ||
            (!MOTOR_FIVE_PROTECTIONS_ENABLED &&
             (!measurements_allow_enable(m) ||
              (m->state == MOTOR_STATE_RUNNING && m->drive.power->phases_disabled()))))
        {
            end_session(m, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
        return;
    }
    if (m->state == MOTOR_STATE_CALIBRATION)
    {
        MotorCalibrationType kind = m->calibration_type;
        bool ok = calib_qualified(m, kind);
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
        bool pwr = calib_requires_power(kind)
                       ? (m->phase_enable_epoch != 0U || !m->drive.power->phases_disabled())
                       : m->drive.power->phases_disabled();
        bool meas =
            calib_requires_power(kind) ? measurements_allow_enable(m) : has_valid_samples(m);
        ok = ok && meas && pwr;
#endif
        if (!ok && m->calibration_handoff == MOTOR_CALIBRATION_NO_HANDOFF &&
            m->calibration_type == kind)
        {
            end_session(m, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
        return;
    }
    if (!MOTOR_FIVE_PROTECTIONS_ENABLED && m->state == MOTOR_STATE_IDLE &&
        !m->drive.power->phases_disabled())
    {
        m->drive.power->disable();
    }
}

/* ---------- 3. 20 kHz 快环生命周期（ADC ISR 调用） ---------- */

void MotorStateMachine_Init(MotorStateMachine *m, const MotorStateMachineBindings *bindings)
{
    memset(m, 0, sizeof(*m));
    m->drive = *bindings;
    m->state = MOTOR_STATE_IDLE;
    m->epoch = 2U;
    bindings->motor->control_mode = MOTOR_CONTROL_NONE;
    bindings->motor->host_position_unlimited = false;
}

void MotorStateMachine_BeginFastTick(MotorStateMachine *m)
{
    MotorControlState *motor = m->drive.motor;
    const MotorPowerOutput *power = m->drive.power;
    if (!MOTOR_FIVE_PROTECTIONS_ENABLED && motor->control_mode == MOTOR_CONTROL_NONE &&
        isfinite(m->drive.foc->bus_voltage_v) &&
        m->drive.foc->bus_voltage_v >= BUS_VOLTAGE_HARD_OVERVOLTAGE_V)
    {
        MotorFault_Report(motor, MOTOR_FAULT_OVERVOLTAGE);
    }
    if (!m->drive.configuration->application.axis_profile_valid &&
        (!power->phases_disabled() || motor->control_mode != MOTOR_CONTROL_NONE))
    {
        MotorFault_Report(motor, MOTOR_FAULT_INVALID_PARAMETERS);
    }
    if (m->stop_pending || motor->fault_code != MOTOR_FAULT_NONE)
    {
        m->phase_enable_epoch = 0U;
        if (m->stop_pending || (MOTOR_FIVE_PROTECTIONS_ENABLED && m->state != MOTOR_STATE_FAULT) ||
            !power->phases_disabled())
        {
            power->disable();
        }
        return;
    }
    if (m->phase_enable_epoch == 0U)
    {
        return;
    }
    bool permitted = false, meas_ok = false;
    if (m->phase_enable_epoch == m->epoch && !m->starts_locked && !m->parameters_updating)
    {
        if (m->state == MOTOR_STATE_IDLE && m->start_pending)
        {
            MotorControlMode mode = motor->control_mode;
            bool outer = mode == MOTOR_CONTROL_SPEED || mode == MOTOR_CONTROL_POSITION;
            permitted =
                mode_qualified(m, mode) && (!outer || MotorOuterLoop_IsReady(m->drive.outer));
            meas_ok = measurements_allow_enable(m);
        }
        else if (m->state == MOTOR_STATE_CALIBRATION)
        {
            MotorCalibrationType kind = m->calibration_type;
            permitted = calib_requires_power(kind) &&
                        m->calibration_handoff == MOTOR_CALIBRATION_NO_HANDOFF &&
                        calib_qualified(m, kind);
            meas_ok = measurements_allow_enable(m);
        }
    }
    /* AT32 开启五项保护时，若瞬态电气/温度未达启相窗但资格有效，保留许可等待后续拍重试。 */
    if (MOTOR_FIVE_PROTECTIONS_ENABLED && permitted && !meas_ok)
    {
        return;
    }
    m->phase_enable_epoch = 0U;
    if (permitted && meas_ok)
    {
        power->enable();
        if (MOTOR_FIVE_PROTECTIONS_ENABLED || !power->phases_disabled())
        {
            if (m->state == MOTOR_STATE_IDLE)
            {
                m->state = MotorStateMachine_NextState(m->state, MOTOR_STATE_EVENT_RUN);
                m->start_pending = false;
            }
            return;
        }
    }
    end_session(m, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
}

void MotorStateMachine_FinishFastTick(MotorStateMachine *m, MotorTaskResult outcome, uint32_t epoch)
{
    ++m->fast_sample_ticks;
    if (epoch != m->epoch || m->stop_pending)
    {
        if (MOTOR_FIVE_PROTECTIONS_ENABLED && m->stop_pending)
        {
            m->drive.power->disable();
        }
        else
        {
            disable_on_fault(m);
        }
        return;
    }
    if (outcome.result == MOTOR_TASK_FAILED)
    {
        if (outcome.error == MOTOR_FAULT_NONE)
        {
            end_session(m, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
        else
        {
            MotorFault_Report(m->drive.motor, outcome.error);
        }
    }
    else if (outcome.result == MOTOR_TASK_STOP_REQUESTED)
    {
        revoke_and_stop(m);
        if (MOTOR_FIVE_PROTECTIONS_ENABLED)
        {
            m->drive.power->disable();
        }
    }
    else if (outcome.result == MOTOR_TASK_COMPLETED &&
             m->calibration_type == MOTOR_CALIBRATION_PHASE_RESISTANCE)
    {
        end_session(m, MOTOR_STATE_EVENT_COMPLETE, MOTOR_CALIBRATION_RESULT_COMPLETED);
    }
    else if ((outcome.result == MOTOR_TASK_COMPLETED ||
              (outcome.result == MOTOR_TASK_FINALIZE &&
               m->calibration_type == MOTOR_CALIBRATION_ENCODER_LINEARIZATION)) &&
             m->state == MOTOR_STATE_CALIBRATION && m->calibration_type != MOTOR_CALIBRATION_NONE)
    {
        m->phase_enable_epoch = 0U;
        m->drive.power->disable();
        BspSystem_MemoryBarrier();
        if (MOTOR_FIVE_PROTECTIONS_ENABLED || m->drive.power->phases_disabled())
        {
            m->calibration_handoff = MOTOR_CALIBRATION_AWAITING_PUBLICATION;
        }
        else
        {
            end_session(m, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
    }
    disable_on_fault(m);
}

/* ---------- 4. 外环与监督节拍（PendSV / 2 kHz 监督中断调用） ---------- */

bool MotorStateMachine_BeginOuterTick(const MotorStateMachine *m, uint32_t *epoch_out)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    *epoch_out = m->epoch;
    bool ok = (m->state == MOTOR_STATE_RUNNING || m->start_pending) &&
              m->drive.motor->control_mode != MOTOR_CONTROL_NONE &&
              m->drive.motor->fault_code == MOTOR_FAULT_NONE && !m->stop_pending &&
              !m->starts_locked;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    ok = ok && m->fast_samples_fresh && MotorStateMachine_ControlSampleIsFinite(m->drive.foc);
#endif
    BspSystem_ExitControlCritical(mask);
    return ok;
}

void MotorStateMachine_FinishOuterTick(MotorStateMachine *m, bool allowed, uint32_t epoch)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    if (m->stop_pending)
    {
        end_session(m, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_CANCELLED);
    }
    stop_on_unsafe(m);
    MotorControlMode mode = m->drive.motor->control_mode;
    bool uses_outer = mode == MOTOR_CONTROL_SPEED || mode == MOTOR_CONTROL_POSITION;
    bool can_commit = allowed && epoch == m->epoch &&
                      m->drive.motor->fault_code == MOTOR_FAULT_NONE && !m->stop_pending &&
                      !m->starts_locked && (!uses_outer || MotorOuterLoop_IsReady(m->drive.outer));
    if (can_commit)
    {
        if (m->phase_enable_epoch == 0U && m->state == MOTOR_STATE_IDLE && m->start_pending)
        {
            BspSystem_MemoryBarrier();
            m->phase_enable_epoch = epoch;
        }
    }
    else if (allowed)
    {
        m->drive.motor->id_target_a = m->drive.motor->iq_target_a = 0.0f;
        MotorOuterLoop_RequestReset(m->drive.outer);
    }
    ++m->outer_ticks;
    BspSystem_ExitControlCritical(mask);
}

void MotorStateMachine_SupervisorTick(MotorStateMachine *m)
{
    uint32_t now_ms = BspSystem_TimeMs();
    if ((m->motion_lease_active &&
         (uint32_t)(now_ms - m->motion_renewed_ms) >= PROTOCOL_MOTION_LEASE_MS) ||
        (m->drive.motor->host_position_unlimited &&
         (uint32_t)(now_ms - m->host_feedback_ms) >= PROTOCOL_MOTION_LEASE_MS))
    {
        m->motion_lease_active = false;
        MotorFault_Report(m->drive.motor, MOTOR_FAULT_CAN_DISCONNECTED);
        MotorStateMachine_RequestStop(m);
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    uint32_t pmask = BspSystem_EnterCritical();
#endif
    uint32_t ticks = m->fast_sample_ticks;
    m->fast_samples_fresh = ticks != m->observed_fast_sample_ticks;
    m->observed_fast_sample_ticks = ticks;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    if (!m->fast_samples_fresh)
    {
        MotorFault_BreakElectricalContinuity(&m->recovery);
    }
    BspSystem_ExitCritical(pmask);
#endif
    if (m->stop_pending)
    {
        end_session(m, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_CANCELLED);
    }
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    MotorFault_UpdateRecovery(
        &m->recovery, m->drive.foc, (MotorFaultCode)m->drive.motor->fault_code);
#endif
    uint32_t mask = BspSystem_EnterControlCritical();
    if (m->calibration_handoff == MOTOR_CALIBRATION_AWAITING_COMPLETION)
    {
        end_session(m, MOTOR_STATE_EVENT_COMPLETE, MOTOR_CALIBRATION_RESULT_COMPLETED);
    }
    stop_on_unsafe(m);
    ++m->supervisor_ticks;
    BspSystem_ExitControlCritical(mask);
}

/* ---------- 5. 前台运动控制与故障清除 ---------- */

void MotorStateMachine_RequestStop(MotorStateMachine *m)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    revoke_and_stop(m);
    BspSystem_ExitControlCritical(mask);
}

bool MotorStateMachine_LockStartsAndRequestStop(MotorStateMachine *m)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    m->starts_locked = true;
    revoke_and_stop(m);
    BspSystem_ExitControlCritical(mask);
    return true;
}

static MotorControlResult
request_start(MotorStateMachine *m, MotorControlMode mode, bool host_unlimited)
{
    if (!MotorControlMode_IsValid(mode))
    {
        return MOTOR_CONTROL_INVALID;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
    MotorControlState *motor = m->drive.motor;
    const MotorConfiguration *cfg = m->drive.configuration;
    MotorControlResult res = MOTOR_CONTROL_DENIED;
    if (motor->fault_code != MOTOR_FAULT_NONE)
    {
        res = MOTOR_CONTROL_FAULT;
    }
    else if (m->parameters_updating || m->start_pending || m->starts_locked)
    {
        res = MOTOR_CONTROL_BUSY;
    }
    else if (m->state == MOTOR_STATE_IDLE && !m->stop_pending &&
             motor->control_mode == MOTOR_CONTROL_NONE && m->drive.power->phases_disabled() &&
             !motor->uses_sensorless_feedback && ParameterValue_ConfigurationValid(cfg) &&
             mode_qualified(m, mode) && measurements_allow_enable(m))
    {
        float pos =
            mode == MOTOR_CONTROL_POSITION ? Encoder_GetMechPos(m->drive.rotor_encoder) : 0.0f;
        if (mode != MOTOR_CONTROL_POSITION || position_allowed(cfg, host_unlimited, pos, pos))
        {
            advance_epoch(m);
            reset_controllers(m);
            motor->host_position_unlimited = host_unlimited;
            m->host_feedback_ms = BspSystem_TimeMs();
            if (mode == MOTOR_CONTROL_POSITION)
            {
                motor->position_target_rad = motor->position_reference_rad = pos;
            }
            motor->control_mode = mode;
            m->start_pending = true;
            res = MOTOR_CONTROL_ACCEPTED;
        }
    }
    BspSystem_ExitControlCritical(mask);
    return res;
}

MotorControlResult MotorStateMachine_RequestStart(MotorStateMachine *m, MotorControlMode mode)
{
    return request_start(m, mode, false);
}

MotorControlResult MotorStateMachine_RequestHostPosition(MotorStateMachine *m)
{
    return request_start(m, MOTOR_CONTROL_POSITION, true);
}

void MotorStateMachine_KeepHostPositionAlive(MotorStateMachine *m)
{
    if (m->drive.motor->host_position_unlimited)
    {
        m->host_feedback_ms = BspSystem_TimeMs();
    }
}

static bool dq_ok(float d, float q, float lim)
{
    return isfinite(d) && isfinite(q) && lim > 0.0f && d * d + q * q <= lim * lim;
}

/* 7 字段允许掩码（依次对应 position/speed/Id/Iq/Vd/Vq/frequency），拒绝模式外非零字段与 NaN。 */
static bool target_fields_valid(const MotorTarget *t)
{
    static const uint8_t kAllowed[7] = {
        [MOTOR_CONTROL_CURRENT] = 1U << 3,
        [MOTOR_CONTROL_SPEED] = 1U << 1,
        [MOTOR_CONTROL_POSITION] = 1U << 0,
        [MOTOR_CONTROL_VQ] = 1U << 5,
        [MOTOR_CONTROL_NONE] = 0U,
        [MOTOR_CONTROL_OPEN_VOLTAGE] = (1U << 4) | (1U << 5) | (1U << 6),
        [MOTOR_CONTROL_OPEN_CURRENT] = (1U << 2) | (1U << 3) | (1U << 6),
    };
    const float vals[7] = {
        t->position_rad, t->speed_rad_s, t->id_a, t->iq_a, t->vd_v, t->vq_v, t->frequency_hz};
    uint8_t allow = kAllowed[t->mode];
    for (unsigned i = 0U; i < 7U; ++i)
    {
        if (!isfinite(vals[i]) || ((allow & (1U << i)) == 0U && vals[i] != 0.0f))
        {
            return false;
        }
    }
    return true;
}

MotorControlResult MotorStateMachine_SetTarget(MotorStateMachine *m, const MotorTarget *t)
{
    if (t == NULL || !MotorControlMode_IsValid((MotorControlMode)t->mode) ||
        !target_fields_valid(t))
    {
        return MOTOR_CONTROL_INVALID;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
    const MotorStateMachineBindings *d = &m->drive;
    const MotorConfiguration *cfg = d->configuration;
    MotorControlState *motor = d->motor;
    MotorControlResult res = MOTOR_CONTROL_DENIED;
    MotorControlMode mode = (MotorControlMode)t->mode;
    if (motor->fault_code != MOTOR_FAULT_NONE)
    {
        res = MOTOR_CONTROL_FAULT;
    }
    else if (m->state == MOTOR_STATE_RUNNING && !m->stop_pending && !m->starts_locked &&
             mode == motor->control_mode)
    {
        bool open_ok = isfinite(t->frequency_hz) &&
                       fabsf(t->frequency_hz) <= MotorConfiguration_OpenLoopLimitHz(
                                                     cfg, MOTOR_OPEN_LOOP_MAX_ELECTRICAL_HZ);
        res = MOTOR_CONTROL_OUT_OF_RANGE;
        if (mode == MOTOR_CONTROL_CURRENT || mode == MOTOR_CONTROL_OPEN_CURRENT)
        {
            if ((mode == MOTOR_CONTROL_CURRENT || open_ok) &&
                dq_ok(t->id_a, t->iq_a, cfg->application.current_limit_a))
            {
                motor->id_target_a = t->id_a;
                motor->iq_target_a = t->iq_a;
                if (mode == MOTOR_CONTROL_OPEN_CURRENT)
                {
                    motor->open_loop_frequency_hz = t->frequency_hz;
                }
                res = MOTOR_CONTROL_ACCEPTED;
            }
        }
        else if (mode == MOTOR_CONTROL_VQ || mode == MOTOR_CONTROL_OPEN_VOLTAGE)
        {
            if ((mode == MOTOR_CONTROL_VQ || open_ok) &&
                dq_ok(t->vd_v, t->vq_v, Foc_MaxVoltage(d->foc->bus_voltage_filtered_v)))
            {
                motor->vd_target_v = t->vd_v;
                motor->vq_target_v = t->vq_v;
                if (mode == MOTOR_CONTROL_OPEN_VOLTAGE)
                {
                    motor->open_loop_frequency_hz = t->frequency_hz;
                }
                res = MOTOR_CONTROL_ACCEPTED;
            }
        }
        else if (mode == MOTOR_CONTROL_SPEED)
        {
            if (isfinite(t->speed_rad_s) &&
                fabsf(t->speed_rad_s) <= cfg->application.speed_limit_rad_s)
            {
                motor->speed_target_rad_s = t->speed_rad_s;
                res = MOTOR_CONTROL_ACCEPTED;
            }
        }
        else if (position_allowed(cfg,
                                  motor->host_position_unlimited,
                                  Encoder_GetMechPos(d->rotor_encoder),
                                  t->position_rad))
        {
            motor->position_target_rad = t->position_rad;
            res = MOTOR_CONTROL_ACCEPTED;
        }
    }
    BspSystem_ExitControlCritical(mask);
    return res;
}

MotorControlResult MotorStateMachine_RequestFaultClear(MotorStateMachine *m)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    const MotorStateMachineBindings *d = &m->drive;
    MotorControlResult res = MOTOR_CONTROL_DENIED;
    if (m->parameters_updating || m->start_pending || m->stop_pending || m->starts_locked)
    {
        res = MOTOR_CONTROL_BUSY;
    }
    else if (m->state == MOTOR_STATE_IDLE && d->motor->fault_code == MOTOR_FAULT_NONE &&
             d->power->phases_disabled())
    {
        res = MOTOR_CONTROL_ACCEPTED;
    }
    else if (m->state == MOTOR_STATE_FAULT && d->power->phases_disabled() && has_valid_samples(m) &&
             EncoderCalibration_IsIdle(d->calibration) &&
             ParameterValue_ConfigurationValid(d->configuration))
    {
        MotorFaultCode fault = (MotorFaultCode)d->motor->fault_code;
        if (fault == MOTOR_FAULT_NONE || MotorFault_SourceRecovered(d->configuration,
                                                                    &m->recovery,
                                                                    d->foc,
                                                                    d->rotor_encoder,
                                                                    fault,
                                                                    m->fast_samples_fresh,
                                                                    true))
        {
#if MOTOR_FIVE_PROTECTIONS_ENABLED
            uint32_t cmask = BspSystem_EnterCritical();
            uint32_t now_ms = BspSystem_TimeMs();
            bool ok = d->motor->fault_code == fault &&
                      MotorStateMachine_MotorTemperatureIsFresh(m, now_ms) &&
                      MotorFault_ProtectionsRecovered(&m->recovery, BspSystem_CycleCount(), now_ms);
            if (ok)
#endif
            {
                d->motor->control_mode = MOTOR_CONTROL_NONE;
                m->state = MOTOR_STATE_IDLE;
                if (BspSystem_CompareExchange32(&d->motor->fault_code, fault, MOTOR_FAULT_NONE))
                {
#if MOTOR_FIVE_PROTECTIONS_ENABLED
                    MotorFault_ClearProtections(&m->recovery);
#endif
                    res = MOTOR_CONTROL_ACCEPTED;
                }
                else
                {
                    m->state = MOTOR_STATE_FAULT;
                }
            }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
            BspSystem_ExitCritical(cmask);
#endif
        }
    }
    BspSystem_ExitControlCritical(mask);
    return res;
}

/* ---------- 6. 标定准入与发布交接 ---------- */

MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *m,
                                                        MotorCalibrationType kind)
{
    if (kind <= MOTOR_CALIBRATION_NONE ||
        (kind > MOTOR_CALIBRATION_MECHANICAL_ZERO && kind != MOTOR_CALIBRATION_PHASE_RESISTANCE))
    {
        return MOTOR_CONTROL_INVALID;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
    MotorControlResult res = MOTOR_CONTROL_DENIED;
    if (m->drive.motor->fault_code != MOTOR_FAULT_NONE)
    {
        res = MOTOR_CONTROL_FAULT;
    }
    else if ((m->maintenance_capture && kind != MOTOR_CALIBRATION_PHASE_RESISTANCE) ||
             m->parameters_updating || m->start_pending || m->stop_pending || m->starts_locked ||
             !EncoderCalibration_IsIdle(m->drive.calibration))
    {
        res = MOTOR_CONTROL_BUSY;
    }
    else if (m->state == MOTOR_STATE_IDLE && m->drive.power->phases_disabled() &&
             ParameterValue_ConfigurationValid(m->drive.configuration) &&
             calib_qualified(m, kind) &&
             (calib_requires_power(kind) ? measurements_allow_enable(m) : has_valid_samples(m)))
    {
        advance_epoch(m);
        reset_controllers(m);
        m->drive.motor->control_mode = MOTOR_CONTROL_NONE;
        m->calibration_result_epoch = m->epoch;
        m->calibration_failure = MOTOR_FAULT_NONE;
        m->calibration_result = MOTOR_CALIBRATION_RESULT_RUNNING;
        m->calibration_type = kind;
        m->state = MotorStateMachine_NextState(m->state, MOTOR_STATE_EVENT_CALIBRATE);
        if (calib_requires_power(kind))
        {
            BspSystem_MemoryBarrier();
            m->phase_enable_epoch = m->epoch;
        }
        res = MOTOR_CONTROL_ACCEPTED;
    }
    BspSystem_ExitControlCritical(mask);
    return res;
}

MotorCalibrationType MotorStateMachine_GetCalibrationType(const MotorStateMachine *m)
{
    return m->state == MOTOR_STATE_CALIBRATION ? m->calibration_type : MOTOR_CALIBRATION_NONE;
}

bool MotorStateMachine_IsCalibrationRunnable(const MotorStateMachine *m)
{
    if (m->state != MOTOR_STATE_CALIBRATION || m->calibration_type == MOTOR_CALIBRATION_NONE ||
        m->stop_pending || m->drive.motor->fault_code != MOTOR_FAULT_NONE ||
        m->calibration_handoff != MOTOR_CALIBRATION_NO_HANDOFF || m->starts_locked)
    {
        return false;
    }
    return calib_requires_power(m->calibration_type)
               ? (MOTOR_FIVE_PROTECTIONS_ENABLED ? m->phase_enable_epoch == 0U
                                                 : !m->drive.power->phases_disabled())
               : m->drive.power->phases_disabled();
}

bool MotorStateMachine_ReadPendingCalibrationPublication(const MotorStateMachine *m,
                                                         uint32_t *calibration_epoch)
{
    if (m->calibration_handoff != MOTOR_CALIBRATION_AWAITING_PUBLICATION ||
        m->state != MOTOR_STATE_CALIBRATION || m->stop_pending ||
        m->drive.motor->fault_code != MOTOR_FAULT_NONE ||
        (!MOTOR_FIVE_PROTECTIONS_ENABLED && !m->drive.power->phases_disabled()))
    {
        return false;
    }
    *calibration_epoch = m->epoch;
    return true;
}

void MotorStateMachine_ContinueElectricalZero(MotorStateMachine *m)
{
    m->calibration_type = MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO;
    m->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
    BspSystem_MemoryBarrier();
    m->phase_enable_epoch = m->epoch;
}

void MotorStateMachine_CompleteCalibrationPublication(MotorStateMachine *m,
                                                      uint32_t calibration_epoch,
                                                      bool succeeded)
{
    uint32_t cur_epoch;
    if (!MotorStateMachine_ReadPendingCalibrationPublication(m, &cur_epoch) ||
        cur_epoch != calibration_epoch)
    {
        return;
    }
    if (succeeded)
    {
        m->calibration_saved_epoch = calibration_epoch;
        BspSystem_MemoryBarrier();
        m->calibration_handoff = MOTOR_CALIBRATION_AWAITING_COMPLETION;
    }
    else
    {
        m->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
        MotorFault_Report(m->drive.motor, MOTOR_FAULT_ENCODER);
        disable_on_fault(m);
    }
}

/* ---------- 7. 运行期/启动健康与输出坐标读取 ---------- */

bool MotorStateMachine_ArePhasesDisabled(const MotorStateMachine *m)
{
    return m->drive.power->phases_disabled();
}

bool MotorStateMachine_IsStopped(const MotorStateMachine *m)
{
    return (m->state == MOTOR_STATE_IDLE || m->state == MOTOR_STATE_FAULT) && !m->stop_pending &&
           !m->start_pending && m->drive.motor->control_mode == MOTOR_CONTROL_NONE &&
           m->drive.power->phases_disabled();
}

bool MotorStateMachine_ReadRuntimeHealth(const MotorStateMachine *m, MotorRuntimeProgress *progress)
{
    if (progress == NULL)
    {
        return false;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
    *progress = (MotorRuntimeProgress){m->fast_sample_ticks, m->supervisor_ticks, m->outer_ticks};
    bool ok = (unsigned)m->state <= MOTOR_STATE_FAULT;
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    if (ok)
    {
        ok = (m->drive.motor->fault_code != MOTOR_FAULT_NONE ||
              (m->state != MOTOR_STATE_RUNNING && m->state != MOTOR_STATE_CALIBRATION))
                 ? m->drive.power->phases_disabled()
                 : has_valid_samples(m);
    }
#endif
    BspSystem_ExitControlCritical(mask);
    return ok;
}

bool MotorStateMachine_ReadBootHealth(MotorStateMachine *m, uint32_t *progress)
{
    if (progress == NULL)
    {
        return false;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
    *progress = m->supervisor_ticks;
    bool ok = has_valid_samples(m) && (unsigned)m->state < MOTOR_STATE_FAULT &&
              m->drive.motor->fault_code == MOTOR_FAULT_NONE;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    ok = ok && MotorStateMachine_MotorTemperatureIsFresh(m, BspSystem_TimeMs()) &&
         m->outer_warnings == 0U;
#endif
    BspSystem_ExitControlCritical(mask);
    return ok;
}

bool MotorStateMachine_ReadOutputCoordinates(const MotorStateMachine *m,
                                             MotorOutputCoordinates *coords)
{
    const MotorOutputTelemetry *o = m->drive.output;
    if (o == NULL || !m->fast_samples_fresh || (o->flags & 2U) == 0U || o->sample_counter == 0U ||
        (uint32_t)(BspSystem_TimeMs() - o->sample_ms) > 10U)
    {
        return false;
    }
    const EncoderState *enc = m->drive.rotor_encoder;
    *coords = (MotorOutputCoordinates){
        .motor_position_rad = Encoder_IsOnline(enc) ? enc->mechanical_position_rad : NAN,
        .output_position_rad = o->tracked_position_rad,
        .gear_ratio = o->gear_ratio,
        .direction = o->direction};
    return true;
}
