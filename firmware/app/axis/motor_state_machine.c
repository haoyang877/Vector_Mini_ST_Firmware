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

static bool calibration_requires_power(MotorCalibrationType calibration_type)
{
    return calibration_type != MOTOR_CALIBRATION_NONE &&
           calibration_type != MOTOR_CALIBRATION_MECHANICAL_ZERO;
}

/* 递增会话代际：跳过 0（未授权占位）与 1（保留），自然绕回至 2U。 */
static void advance_epoch(MotorStateMachine *machine)
{
    if (++machine->epoch == 0U)
    {
        machine->epoch = 2U;
    }
}

bool MotorStateMachine_ControlSampleIsFinite(const FocState *foc)
{
    return isfinite(foc->bus_voltage_filtered_v) && isfinite(foc->phase_current_a.a) &&
           isfinite(foc->phase_current_a.b) && isfinite(foc->phase_current_a.c);
}

bool MotorStateMachine_MotorTemperatureIsFresh(const MotorStateMachine *machine, uint32_t now_ms)
{
    const MotorTemperatureTelemetry *temperature = machine->drive.motor_temperature;
    return temperature != NULL && temperature->valid && isfinite(temperature->celsius) &&
           (uint32_t)(now_ms - temperature->sample_ms) <= 30U;
}

static bool has_valid_samples(const MotorStateMachine *machine)
{
    const FocState *foc = machine->drive.foc;
    if (!machine->fast_samples_fresh ||
        !MotorCurrentOffsets_IsValid(machine->drive.configuration) ||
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
    float filtered_voltage_v = foc->bus_voltage_filtered_v;
    return filtered_voltage_v >= BUS_VOLTAGE_ENABLE_MIN_V &&
           filtered_voltage_v <= BUS_VOLTAGE_ENABLE_MAX_V &&
           foc->bus_voltage_v < BUS_VOLTAGE_HARD_OVERVOLTAGE_V;
}
#endif

static bool measurements_allow_enable(const MotorStateMachine *machine)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    return has_valid_samples(machine) && MotorFault_ElectricalCanStart(machine->drive.foc) &&
           MotorStateMachine_MotorTemperatureIsFresh(machine, BspSystem_TimeMs()) &&
           machine->drive.motor_temperature->celsius <= MOTOR_PROTECTION_TEMPERATURE_TRIP_C;
#else
    return has_valid_samples(machine) && bus_voltage_within_operating_limits(machine->drive.foc);
#endif
}

static bool mode_qualified(const MotorStateMachine *machine, MotorControlMode mode)
{
    const MotorStateMachineBindings *bindings = &machine->drive;
    bool sensorless = mode == MOTOR_CONTROL_CURRENT && bindings->motor->uses_sensorless_feedback;
    return MotorControlMode_IsValid(mode) &&
           bindings->configuration->application.axis_profile_valid &&
           bindings->configuration->configuration_confirmed &&
           (sensorless || Encoder_IsOnline(bindings->rotor_encoder)) &&
           (sensorless || MotorControlMode_IsOpenLoop(mode) ||
            (Encoder_GetCalibrationFlag(&bindings->configuration->device.encoder) &
             ENC_CALIB_ALL) == ENC_CALIB_ALL);
}

static bool calibration_qualified(const MotorStateMachine *machine,
                                  MotorCalibrationType calibration_type)
{
    const MotorConfiguration *configuration = machine->drive.configuration;
    if (!configuration->application.axis_profile_valid ||
        !Encoder_IsOnline(machine->drive.rotor_encoder))
    {
        return false;
    }
    if (!calibration_requires_power(calibration_type))
    {
        return true;
    }
    if (calibration_type == MOTOR_CALIBRATION_PHASE_RESISTANCE &&
        (machine->drive.power->select_phases == NULL ||
         configuration->application.current_limit_a < PHASE_RESISTANCE_HIGH_CURRENT_A ||
         !(configuration->model.motor_phase_resistance_ohm > 0.0f) ||
         !(configuration->model.motor_d_inductance_h > 0.0f)))
    {
        return false;
    }
    return configuration->configuration_confirmed &&
           ((calibration_type != MOTOR_CALIBRATION_ELECTRICAL_ZERO &&
             calibration_type != MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO) ||
            (Encoder_GetCalibrationFlag(&configuration->device.encoder) & ENC_CALIB_LINEARIZED) !=
                0U);
}

static bool position_allowed(const MotorConfiguration *configuration,
                             bool host_unlimited,
                             float current_position_rad,
                             float target_position_rad)
{
    return host_unlimited
               ? (configuration->application.axis_profile_valid && isfinite(current_position_rad) &&
                  isfinite(target_position_rad))
               : MotorAxisProfile_AllowsPosition(&configuration->application.axis_profile,
                                                 configuration->application.axis_profile_valid,
                                                 current_position_rad,
                                                 target_position_rad);
}

/* ---------- 2. 会话收尾与不安全兜底 ---------- */

static void reset_controllers(MotorStateMachine *machine)
{
    MotorControlState *motor = machine->drive.motor;
    motor->id_target_a = 0.0f;
    motor->iq_target_a = 0.0f;
    motor->vq_target_v = 0.0f;
    motor->vd_target_v = 0.0f;
    motor->open_loop_frequency_hz = 0.0f;
    motor->open_loop_angle_rad = 0.0f;
    motor->speed_target_rad_s = 0.0f;
    motor->speed_ramped_rad_s = 0.0f;
    motor->position_reference_rad = 0.0f;
    motor->position_velocity_filtered_rad_s = 0.0f;
    motor->position_target_reached = false;
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    motor->roll_phase_overlimit_ticks = 0U;
#endif
    machine->drive.foc->current_dq_a.d = 0.0f;
    machine->drive.foc->current_dq_a.q = 0.0f;
    Foc_ResetCurrent(machine->drive.foc);
    PiController_Reset(machine->drive.speed_pi);
    SensorlessStartup_Reset(machine->drive.sensorless_startup);
    MotorOuterLoop_RequestReset(machine->drive.outer);
}

static void disable_on_fault(MotorStateMachine *machine)
{
    if (machine->drive.motor->fault_code != MOTOR_FAULT_NONE &&
        ((MOTOR_FIVE_PROTECTIONS_ENABLED && machine->state != MOTOR_STATE_FAULT) ||
         !machine->drive.power->phases_disabled()))
    {
        machine->drive.power->disable();
    }
}

static void clear_mode(MotorStateMachine *machine)
{
    machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
    machine->drive.motor->host_position_unlimited = false;
    machine->host_feedback_ms = 0U;
}

static void revoke_and_stop(MotorStateMachine *machine)
{
    machine->stop_pending = true;
    machine->phase_enable_epoch = 0U;
    machine->start_pending = false;
    BspSystem_MemoryBarrier();
    clear_mode(machine);
}

/* 统一会话收尾：先撤许可并执行硬关相，再清模式/控制器并推进 epoch，最后在临界区内原子提交终态。 */
static __attribute__((noinline)) void end_session(MotorStateMachine *machine,
                                                  MotorStateEvent event,
                                                  MotorCalibrationResult calibration_result)
{
    const MotorStateMachineBindings *bindings = &machine->drive;
    if (event == MOTOR_STATE_EVENT_FAULT && machine->state == MOTOR_STATE_FAULT)
    {
        if (!bindings->power->phases_disabled())
        {
            bindings->power->disable();
        }
        return;
    }
    if (event == MOTOR_STATE_EVENT_COMPLETE &&
        (machine->state != MOTOR_STATE_CALIBRATION || machine->stop_pending ||
         bindings->motor->fault_code != MOTOR_FAULT_NONE))
    {
        return;
    }
    bool calibration_active = machine->calibration_type != MOTOR_CALIBRATION_NONE;
    machine->motion_lease_active = false;
    machine->phase_enable_epoch = 0U;
    machine->start_pending = false;
    machine->calibration_type = MOTOR_CALIBRATION_NONE;
    machine->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
    BspSystem_MemoryBarrier();
    bindings->power->disable();
    if (calibration_active)
    {
        EncoderCalibration_Cancel(bindings->calibration);
    }
    clear_mode(machine);
    reset_controllers(machine);
    advance_epoch(machine);

    uint32_t critical_mask = BspSystem_EnterCritical();
    MotorFaultCode fault = (MotorFaultCode)bindings->motor->fault_code;
    machine->state = MotorStateMachine_NextState(
        machine->state, fault == MOTOR_FAULT_NONE ? event : MOTOR_STATE_EVENT_FAULT);
    if (calibration_active)
    {
        if (fault != MOTOR_FAULT_NONE ||
            (!MOTOR_FIVE_PROTECTIONS_ENABLED && event == MOTOR_STATE_EVENT_COMPLETE &&
             !bindings->power->phases_disabled()))
        {
            calibration_result = MOTOR_CALIBRATION_RESULT_FAILED;
        }
        machine->calibration_failure = fault;
        BspSystem_MemoryBarrier();
        machine->calibration_result = calibration_result;
    }
    if (event == MOTOR_STATE_EVENT_STOP)
    {
        machine->stop_pending = false;
    }
    BspSystem_ExitCritical(critical_mask);
}

static void stop_on_unsafe(MotorStateMachine *machine)
{
    if (machine->drive.motor->fault_code != MOTOR_FAULT_NONE)
    {
        end_session(machine, MOTOR_STATE_EVENT_FAULT, MOTOR_CALIBRATION_RESULT_FAILED);
        return;
    }
    if (machine->state == MOTOR_STATE_RUNNING || machine->start_pending)
    {
        if (!mode_qualified(machine, machine->drive.motor->control_mode) ||
            (!MOTOR_FIVE_PROTECTIONS_ENABLED &&
             (!measurements_allow_enable(machine) ||
              (machine->state == MOTOR_STATE_RUNNING && machine->drive.power->phases_disabled()))))
        {
            end_session(machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
        return;
    }
    if (machine->state == MOTOR_STATE_CALIBRATION)
    {
        MotorCalibrationType calibration_type = machine->calibration_type;
        bool condition_valid = calibration_qualified(machine, calibration_type);
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
        bool power_state_valid =
            calibration_requires_power(calibration_type)
                ? (machine->phase_enable_epoch != 0U || !machine->drive.power->phases_disabled())
                : machine->drive.power->phases_disabled();
        bool measurements_valid = calibration_requires_power(calibration_type)
                                      ? measurements_allow_enable(machine)
                                      : has_valid_samples(machine);
        condition_valid = condition_valid && measurements_valid && power_state_valid;
#endif
        if (!condition_valid && machine->calibration_handoff == MOTOR_CALIBRATION_NO_HANDOFF &&
            machine->calibration_type == calibration_type)
        {
            end_session(machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
        return;
    }
    if (!MOTOR_FIVE_PROTECTIONS_ENABLED && machine->state == MOTOR_STATE_IDLE &&
        !machine->drive.power->phases_disabled())
    {
        machine->drive.power->disable();
    }
}

/* ---------- 3. 20 kHz 快环生命周期（ADC ISR 调用） ---------- */

void MotorStateMachine_Init(MotorStateMachine *machine, const MotorStateMachineBindings *bindings)
{
    memset(machine, 0, sizeof(*machine));
    machine->drive = *bindings;
    machine->state = MOTOR_STATE_IDLE;
    machine->epoch = 2U;
    bindings->motor->control_mode = MOTOR_CONTROL_NONE;
    bindings->motor->host_position_unlimited = false;
}

void MotorStateMachine_BeginFastTick(MotorStateMachine *machine)
{
    MotorControlState *motor = machine->drive.motor;
    const MotorPowerOutput *power = machine->drive.power;
    if (!MOTOR_FIVE_PROTECTIONS_ENABLED && motor->control_mode == MOTOR_CONTROL_NONE &&
        isfinite(machine->drive.foc->bus_voltage_v) &&
        machine->drive.foc->bus_voltage_v >= BUS_VOLTAGE_HARD_OVERVOLTAGE_V)
    {
        MotorFault_Report(motor, MOTOR_FAULT_OVERVOLTAGE);
    }
    if (!machine->drive.configuration->application.axis_profile_valid &&
        (!power->phases_disabled() || motor->control_mode != MOTOR_CONTROL_NONE))
    {
        MotorFault_Report(motor, MOTOR_FAULT_INVALID_PARAMETERS);
    }
    if (machine->stop_pending || motor->fault_code != MOTOR_FAULT_NONE)
    {
        machine->phase_enable_epoch = 0U;
        if (machine->stop_pending ||
            (MOTOR_FIVE_PROTECTIONS_ENABLED && machine->state != MOTOR_STATE_FAULT) ||
            !power->phases_disabled())
        {
            power->disable();
        }
        return;
    }
    if (machine->phase_enable_epoch == 0U)
    {
        return;
    }
    bool permitted = false;
    bool measurements_valid = false;
    if (machine->phase_enable_epoch == machine->epoch && !machine->starts_locked &&
        !machine->parameters_updating)
    {
        if (machine->state == MOTOR_STATE_IDLE && machine->start_pending)
        {
            MotorControlMode mode = motor->control_mode;
            bool uses_outer_loop = mode == MOTOR_CONTROL_SPEED || mode == MOTOR_CONTROL_POSITION;
            permitted = mode_qualified(machine, mode) &&
                        (!uses_outer_loop || MotorOuterLoop_IsReady(machine->drive.outer));
            measurements_valid = measurements_allow_enable(machine);
        }
        else if (machine->state == MOTOR_STATE_CALIBRATION)
        {
            MotorCalibrationType calibration_type = machine->calibration_type;
            permitted = calibration_requires_power(calibration_type) &&
                        machine->calibration_handoff == MOTOR_CALIBRATION_NO_HANDOFF &&
                        calibration_qualified(machine, calibration_type);
            measurements_valid = measurements_allow_enable(machine);
        }
    }
    /* AT32 开启五项保护时，若瞬态电气/温度未达启相窗但资格有效，保留许可等待后续拍重试。 */
    if (MOTOR_FIVE_PROTECTIONS_ENABLED && permitted && !measurements_valid)
    {
        return;
    }
    machine->phase_enable_epoch = 0U;
    if (permitted && measurements_valid)
    {
        power->enable();
        if (MOTOR_FIVE_PROTECTIONS_ENABLED || !power->phases_disabled())
        {
            if (machine->state == MOTOR_STATE_IDLE)
            {
                machine->state = MotorStateMachine_NextState(machine->state, MOTOR_STATE_EVENT_RUN);
                machine->start_pending = false;
            }
            return;
        }
    }
    end_session(machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
}

void MotorStateMachine_FinishFastTick(MotorStateMachine *machine,
                                      MotorTaskResult outcome,
                                      uint32_t epoch)
{
    ++machine->fast_sample_ticks;
    if (epoch != machine->epoch || machine->stop_pending)
    {
        if (MOTOR_FIVE_PROTECTIONS_ENABLED && machine->stop_pending)
        {
            machine->drive.power->disable();
        }
        else
        {
            disable_on_fault(machine);
        }
        return;
    }
    if (outcome.result == MOTOR_TASK_FAILED)
    {
        if (outcome.error == MOTOR_FAULT_NONE)
        {
            end_session(machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
        else
        {
            MotorFault_Report(machine->drive.motor, outcome.error);
        }
    }
    else if (outcome.result == MOTOR_TASK_STOP_REQUESTED)
    {
        revoke_and_stop(machine);
        if (MOTOR_FIVE_PROTECTIONS_ENABLED)
        {
            machine->drive.power->disable();
        }
    }
    else if (outcome.result == MOTOR_TASK_COMPLETED &&
             machine->calibration_type == MOTOR_CALIBRATION_PHASE_RESISTANCE)
    {
        end_session(machine, MOTOR_STATE_EVENT_COMPLETE, MOTOR_CALIBRATION_RESULT_COMPLETED);
    }
    else if ((outcome.result == MOTOR_TASK_COMPLETED ||
              (outcome.result == MOTOR_TASK_FINALIZE &&
               machine->calibration_type == MOTOR_CALIBRATION_ENCODER_LINEARIZATION)) &&
             machine->state == MOTOR_STATE_CALIBRATION &&
             machine->calibration_type != MOTOR_CALIBRATION_NONE)
    {
        machine->phase_enable_epoch = 0U;
        machine->drive.power->disable();
        BspSystem_MemoryBarrier();
        if (MOTOR_FIVE_PROTECTIONS_ENABLED || machine->drive.power->phases_disabled())
        {
            machine->calibration_handoff = MOTOR_CALIBRATION_AWAITING_PUBLICATION;
        }
        else
        {
            end_session(machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
    }
    disable_on_fault(machine);
}

/* ---------- 4. 外环与监督节拍（PendSV / 2 kHz 监督中断调用） ---------- */

bool MotorStateMachine_BeginOuterTick(const MotorStateMachine *machine, uint32_t *epoch_out)
{
    uint32_t control_mask = BspSystem_EnterControlCritical();
    *epoch_out = machine->epoch;
    bool allowed = (machine->state == MOTOR_STATE_RUNNING || machine->start_pending) &&
                   machine->drive.motor->control_mode != MOTOR_CONTROL_NONE &&
                   machine->drive.motor->fault_code == MOTOR_FAULT_NONE && !machine->stop_pending &&
                   !machine->starts_locked;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    allowed = allowed && machine->fast_samples_fresh &&
              MotorStateMachine_ControlSampleIsFinite(machine->drive.foc);
#endif
    BspSystem_ExitControlCritical(control_mask);
    return allowed;
}

void MotorStateMachine_FinishOuterTick(MotorStateMachine *machine, bool allowed, uint32_t epoch)
{
    uint32_t control_mask = BspSystem_EnterControlCritical();
    if (machine->stop_pending)
    {
        end_session(machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_CANCELLED);
    }
    stop_on_unsafe(machine);
    MotorControlMode mode = machine->drive.motor->control_mode;
    bool uses_outer_loop = mode == MOTOR_CONTROL_SPEED || mode == MOTOR_CONTROL_POSITION;
    bool can_commit = allowed && epoch == machine->epoch &&
                      machine->drive.motor->fault_code == MOTOR_FAULT_NONE &&
                      !machine->stop_pending && !machine->starts_locked &&
                      (!uses_outer_loop || MotorOuterLoop_IsReady(machine->drive.outer));
    if (can_commit)
    {
        if (machine->phase_enable_epoch == 0U && machine->state == MOTOR_STATE_IDLE &&
            machine->start_pending)
        {
            BspSystem_MemoryBarrier();
            machine->phase_enable_epoch = epoch;
        }
    }
    else if (allowed)
    {
        machine->drive.motor->id_target_a = 0.0f;
        machine->drive.motor->iq_target_a = 0.0f;
        MotorOuterLoop_RequestReset(machine->drive.outer);
    }
    ++machine->outer_ticks;
    BspSystem_ExitControlCritical(control_mask);
}

void MotorStateMachine_SupervisorTick(MotorStateMachine *machine)
{
    uint32_t now_ms = BspSystem_TimeMs();
    if ((machine->motion_lease_active &&
         (uint32_t)(now_ms - machine->motion_renewed_ms) >= PROTOCOL_MOTION_LEASE_MS) ||
        (machine->drive.motor->host_position_unlimited &&
         (uint32_t)(now_ms - machine->host_feedback_ms) >= PROTOCOL_MOTION_LEASE_MS))
    {
        machine->motion_lease_active = false;
        MotorFault_Report(machine->drive.motor, MOTOR_FAULT_CAN_DISCONNECTED);
        MotorStateMachine_RequestStop(machine);
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    uint32_t protection_mask = BspSystem_EnterCritical();
#endif
    uint32_t fast_ticks = machine->fast_sample_ticks;
    machine->fast_samples_fresh = fast_ticks != machine->observed_fast_sample_ticks;
    machine->observed_fast_sample_ticks = fast_ticks;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    if (!machine->fast_samples_fresh)
    {
        MotorFault_BreakElectricalContinuity(&machine->recovery);
    }
    BspSystem_ExitCritical(protection_mask);
#endif
    if (machine->stop_pending)
    {
        end_session(machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_CANCELLED);
    }
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    MotorFault_UpdateRecovery(
        &machine->recovery, machine->drive.foc, (MotorFaultCode)machine->drive.motor->fault_code);
#endif
    uint32_t control_mask = BspSystem_EnterControlCritical();
    if (machine->calibration_handoff == MOTOR_CALIBRATION_AWAITING_COMPLETION)
    {
        end_session(machine, MOTOR_STATE_EVENT_COMPLETE, MOTOR_CALIBRATION_RESULT_COMPLETED);
    }
    stop_on_unsafe(machine);
    ++machine->supervisor_ticks;
    BspSystem_ExitControlCritical(control_mask);
}

/* ---------- 5. 前台运动控制与故障清除 ---------- */

void MotorStateMachine_RequestStop(MotorStateMachine *machine)
{
    uint32_t control_mask = BspSystem_EnterControlCritical();
    revoke_and_stop(machine);
    BspSystem_ExitControlCritical(control_mask);
}

bool MotorStateMachine_LockStartsAndRequestStop(MotorStateMachine *machine)
{
    uint32_t control_mask = BspSystem_EnterControlCritical();
    machine->starts_locked = true;
    revoke_and_stop(machine);
    BspSystem_ExitControlCritical(control_mask);
    return true;
}

static MotorControlResult
request_start(MotorStateMachine *machine, MotorControlMode mode, bool host_unlimited)
{
    if (!MotorControlMode_IsValid(mode))
    {
        return MOTOR_CONTROL_INVALID;
    }
    uint32_t control_mask = BspSystem_EnterControlCritical();
    MotorControlState *motor = machine->drive.motor;
    const MotorConfiguration *configuration = machine->drive.configuration;
    MotorControlResult result = MOTOR_CONTROL_DENIED;
    if (motor->fault_code != MOTOR_FAULT_NONE)
    {
        result = MOTOR_CONTROL_FAULT;
    }
    else if (machine->parameters_updating || machine->start_pending || machine->starts_locked)
    {
        result = MOTOR_CONTROL_BUSY;
    }
    else if (machine->state == MOTOR_STATE_IDLE && !machine->stop_pending &&
             motor->control_mode == MOTOR_CONTROL_NONE && machine->drive.power->phases_disabled() &&
             !motor->uses_sensorless_feedback && ParameterValue_ConfigurationValid(configuration) &&
             mode_qualified(machine, mode) && measurements_allow_enable(machine))
    {
        float initial_position_rad = mode == MOTOR_CONTROL_POSITION
                                         ? Encoder_GetMechPos(machine->drive.rotor_encoder)
                                         : 0.0f;
        if (mode != MOTOR_CONTROL_POSITION ||
            position_allowed(
                configuration, host_unlimited, initial_position_rad, initial_position_rad))
        {
            advance_epoch(machine);
            reset_controllers(machine);
            motor->host_position_unlimited = host_unlimited;
            machine->host_feedback_ms = BspSystem_TimeMs();
            if (mode == MOTOR_CONTROL_POSITION)
            {
                motor->position_target_rad = initial_position_rad;
                motor->position_reference_rad = initial_position_rad;
            }
            motor->control_mode = mode;
            machine->start_pending = true;
            result = MOTOR_CONTROL_ACCEPTED;
        }
    }
    BspSystem_ExitControlCritical(control_mask);
    return result;
}

MotorControlResult MotorStateMachine_RequestStart(MotorStateMachine *machine, MotorControlMode mode)
{
    return request_start(machine, mode, false);
}

MotorControlResult MotorStateMachine_RequestHostPosition(MotorStateMachine *machine)
{
    return request_start(machine, MOTOR_CONTROL_POSITION, true);
}

void MotorStateMachine_KeepHostPositionAlive(MotorStateMachine *machine)
{
    if (machine->drive.motor->host_position_unlimited)
    {
        machine->host_feedback_ms = BspSystem_TimeMs();
    }
}

static bool dq_within_limit(float d_axis_value, float q_axis_value, float limit_magnitude)
{
    return isfinite(d_axis_value) && isfinite(q_axis_value) && limit_magnitude > 0.0f &&
           d_axis_value * d_axis_value + q_axis_value * q_axis_value <=
               limit_magnitude * limit_magnitude;
}

/* 7 字段允许掩码（依次对应 position/speed/Id/Iq/Vd/Vq/frequency），拒绝模式外非零字段与 NaN。 */
static bool target_fields_valid(const MotorTarget *target)
{
    static const uint8_t s_allowed_field_masks[7] = {
        [MOTOR_CONTROL_CURRENT] = 1U << 3,
        [MOTOR_CONTROL_SPEED] = 1U << 1,
        [MOTOR_CONTROL_POSITION] = 1U << 0,
        [MOTOR_CONTROL_VQ] = 1U << 5,
        [MOTOR_CONTROL_NONE] = 0U,
        [MOTOR_CONTROL_OPEN_VOLTAGE] = (1U << 4) | (1U << 5) | (1U << 6),
        [MOTOR_CONTROL_OPEN_CURRENT] = (1U << 2) | (1U << 3) | (1U << 6),
    };
    const float field_values[7] = {target->position_rad,
                                   target->speed_rad_s,
                                   target->id_a,
                                   target->iq_a,
                                   target->vd_v,
                                   target->vq_v,
                                   target->frequency_hz};
    uint8_t allowed_mask = s_allowed_field_masks[target->mode];
    for (unsigned index = 0U; index < 7U; ++index)
    {
        if (!isfinite(field_values[index]) ||
            ((allowed_mask & (1U << index)) == 0U && field_values[index] != 0.0f))
        {
            return false;
        }
    }
    return true;
}

MotorControlResult MotorStateMachine_SetTarget(MotorStateMachine *machine,
                                               const MotorTarget *target)
{
    if (target == NULL || !MotorControlMode_IsValid((MotorControlMode)target->mode) ||
        !target_fields_valid(target))
    {
        return MOTOR_CONTROL_INVALID;
    }
    uint32_t control_mask = BspSystem_EnterControlCritical();
    const MotorStateMachineBindings *bindings = &machine->drive;
    const MotorConfiguration *configuration = bindings->configuration;
    MotorControlState *motor = bindings->motor;
    MotorControlResult result = MOTOR_CONTROL_DENIED;
    MotorControlMode mode = (MotorControlMode)target->mode;
    if (motor->fault_code != MOTOR_FAULT_NONE)
    {
        result = MOTOR_CONTROL_FAULT;
    }
    else if (machine->state == MOTOR_STATE_RUNNING && !machine->stop_pending &&
             !machine->starts_locked && mode == motor->control_mode)
    {
        bool open_loop_frequency_valid =
            isfinite(target->frequency_hz) &&
            fabsf(target->frequency_hz) <= MotorConfiguration_OpenLoopLimitHz(
                                               configuration, MOTOR_OPEN_LOOP_MAX_ELECTRICAL_HZ);
        result = MOTOR_CONTROL_OUT_OF_RANGE;
        if (mode == MOTOR_CONTROL_CURRENT || mode == MOTOR_CONTROL_OPEN_CURRENT)
        {
            if ((mode == MOTOR_CONTROL_CURRENT || open_loop_frequency_valid) &&
                dq_within_limit(
                    target->id_a, target->iq_a, configuration->application.current_limit_a))
            {
                motor->id_target_a = target->id_a;
                motor->iq_target_a = target->iq_a;
                if (mode == MOTOR_CONTROL_OPEN_CURRENT)
                {
                    motor->open_loop_frequency_hz = target->frequency_hz;
                }
                result = MOTOR_CONTROL_ACCEPTED;
            }
        }
        else if (mode == MOTOR_CONTROL_VQ || mode == MOTOR_CONTROL_OPEN_VOLTAGE)
        {
            if ((mode == MOTOR_CONTROL_VQ || open_loop_frequency_valid) &&
                dq_within_limit(target->vd_v,
                                target->vq_v,
                                Foc_MaxVoltage(bindings->foc->bus_voltage_filtered_v)))
            {
                motor->vd_target_v = target->vd_v;
                motor->vq_target_v = target->vq_v;
                if (mode == MOTOR_CONTROL_OPEN_VOLTAGE)
                {
                    motor->open_loop_frequency_hz = target->frequency_hz;
                }
                result = MOTOR_CONTROL_ACCEPTED;
            }
        }
        else if (mode == MOTOR_CONTROL_SPEED)
        {
            if (isfinite(target->speed_rad_s) &&
                fabsf(target->speed_rad_s) <= configuration->application.speed_limit_rad_s)
            {
                motor->speed_target_rad_s = target->speed_rad_s;
                result = MOTOR_CONTROL_ACCEPTED;
            }
        }
        else if (position_allowed(configuration,
                                  motor->host_position_unlimited,
                                  Encoder_GetMechPos(bindings->rotor_encoder),
                                  target->position_rad))
        {
            motor->position_target_rad = target->position_rad;
            result = MOTOR_CONTROL_ACCEPTED;
        }
    }
    BspSystem_ExitControlCritical(control_mask);
    return result;
}

MotorControlResult MotorStateMachine_RequestFaultClear(MotorStateMachine *machine)
{
    uint32_t control_mask = BspSystem_EnterControlCritical();
    const MotorStateMachineBindings *bindings = &machine->drive;
    MotorControlResult result = MOTOR_CONTROL_DENIED;
    if (machine->parameters_updating || machine->start_pending || machine->stop_pending ||
        machine->starts_locked)
    {
        result = MOTOR_CONTROL_BUSY;
    }
    else if (machine->state == MOTOR_STATE_IDLE &&
             bindings->motor->fault_code == MOTOR_FAULT_NONE && bindings->power->phases_disabled())
    {
        result = MOTOR_CONTROL_ACCEPTED;
    }
    else if (machine->state == MOTOR_STATE_FAULT && bindings->power->phases_disabled() &&
             has_valid_samples(machine) && EncoderCalibration_IsIdle(bindings->calibration) &&
             ParameterValue_ConfigurationValid(bindings->configuration))
    {
        MotorFaultCode fault = (MotorFaultCode)bindings->motor->fault_code;
        if (fault == MOTOR_FAULT_NONE || MotorFault_SourceRecovered(bindings->configuration,
                                                                    &machine->recovery,
                                                                    bindings->foc,
                                                                    bindings->rotor_encoder,
                                                                    fault,
                                                                    machine->fast_samples_fresh,
                                                                    true))
        {
#if MOTOR_FIVE_PROTECTIONS_ENABLED
            uint32_t critical_mask = BspSystem_EnterCritical();
            uint32_t now_ms = BspSystem_TimeMs();
            bool protections_recovered =
                bindings->motor->fault_code == fault &&
                MotorStateMachine_MotorTemperatureIsFresh(machine, now_ms) &&
                MotorFault_ProtectionsRecovered(&machine->recovery, BspSystem_CycleCount(), now_ms);
            if (protections_recovered)
#endif
            {
                bindings->motor->control_mode = MOTOR_CONTROL_NONE;
                machine->state = MOTOR_STATE_IDLE;
                if (BspSystem_CompareExchange32(
                        &bindings->motor->fault_code, fault, MOTOR_FAULT_NONE))
                {
#if MOTOR_FIVE_PROTECTIONS_ENABLED
                    MotorFault_ClearProtections(&machine->recovery);
#endif
                    result = MOTOR_CONTROL_ACCEPTED;
                }
                else
                {
                    machine->state = MOTOR_STATE_FAULT;
                }
            }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
            BspSystem_ExitCritical(critical_mask);
#endif
        }
    }
    BspSystem_ExitControlCritical(control_mask);
    return result;
}

/* ---------- 6. 标定准入与发布交接 ---------- */

MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *machine,
                                                        MotorCalibrationType calibration_type)
{
    if (calibration_type <= MOTOR_CALIBRATION_NONE ||
        (calibration_type > MOTOR_CALIBRATION_MECHANICAL_ZERO &&
         calibration_type != MOTOR_CALIBRATION_PHASE_RESISTANCE))
    {
        return MOTOR_CONTROL_INVALID;
    }
    uint32_t control_mask = BspSystem_EnterControlCritical();
    MotorControlResult result = MOTOR_CONTROL_DENIED;
    if (machine->drive.motor->fault_code != MOTOR_FAULT_NONE)
    {
        result = MOTOR_CONTROL_FAULT;
    }
    else if ((machine->maintenance_capture &&
              calibration_type != MOTOR_CALIBRATION_PHASE_RESISTANCE) ||
             machine->parameters_updating || machine->start_pending || machine->stop_pending ||
             machine->starts_locked || !EncoderCalibration_IsIdle(machine->drive.calibration))
    {
        result = MOTOR_CONTROL_BUSY;
    }
    else if (machine->state == MOTOR_STATE_IDLE && machine->drive.power->phases_disabled() &&
             ParameterValue_ConfigurationValid(machine->drive.configuration) &&
             calibration_qualified(machine, calibration_type) &&
             (calibration_requires_power(calibration_type) ? measurements_allow_enable(machine)
                                                           : has_valid_samples(machine)))
    {
        advance_epoch(machine);
        reset_controllers(machine);
        machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
        machine->calibration_result_epoch = machine->epoch;
        machine->calibration_failure = MOTOR_FAULT_NONE;
        machine->calibration_result = MOTOR_CALIBRATION_RESULT_RUNNING;
        machine->calibration_type = calibration_type;
        machine->state = MotorStateMachine_NextState(machine->state, MOTOR_STATE_EVENT_CALIBRATE);
        if (calibration_requires_power(calibration_type))
        {
            BspSystem_MemoryBarrier();
            machine->phase_enable_epoch = machine->epoch;
        }
        result = MOTOR_CONTROL_ACCEPTED;
    }
    BspSystem_ExitControlCritical(control_mask);
    return result;
}

MotorCalibrationType MotorStateMachine_GetCalibrationType(const MotorStateMachine *machine)
{
    return machine->state == MOTOR_STATE_CALIBRATION ? machine->calibration_type
                                                     : MOTOR_CALIBRATION_NONE;
}

bool MotorStateMachine_IsCalibrationRunnable(const MotorStateMachine *machine)
{
    if (machine->state != MOTOR_STATE_CALIBRATION ||
        machine->calibration_type == MOTOR_CALIBRATION_NONE || machine->stop_pending ||
        machine->drive.motor->fault_code != MOTOR_FAULT_NONE ||
        machine->calibration_handoff != MOTOR_CALIBRATION_NO_HANDOFF || machine->starts_locked)
    {
        return false;
    }
    return calibration_requires_power(machine->calibration_type)
               ? (MOTOR_FIVE_PROTECTIONS_ENABLED ? machine->phase_enable_epoch == 0U
                                                 : !machine->drive.power->phases_disabled())
               : machine->drive.power->phases_disabled();
}

bool MotorStateMachine_ReadPendingCalibrationPublication(const MotorStateMachine *machine,
                                                         uint32_t *calibration_epoch)
{
    if (machine->calibration_handoff != MOTOR_CALIBRATION_AWAITING_PUBLICATION ||
        machine->state != MOTOR_STATE_CALIBRATION || machine->stop_pending ||
        machine->drive.motor->fault_code != MOTOR_FAULT_NONE ||
        (!MOTOR_FIVE_PROTECTIONS_ENABLED && !machine->drive.power->phases_disabled()))
    {
        return false;
    }
    *calibration_epoch = machine->epoch;
    return true;
}

void MotorStateMachine_ContinueElectricalZero(MotorStateMachine *machine)
{
    machine->calibration_type = MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO;
    machine->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
    BspSystem_MemoryBarrier();
    machine->phase_enable_epoch = machine->epoch;
}

void MotorStateMachine_CompleteCalibrationPublication(MotorStateMachine *machine,
                                                      uint32_t calibration_epoch,
                                                      bool publication_succeeded)
{
    uint32_t current_epoch;
    if (!MotorStateMachine_ReadPendingCalibrationPublication(machine, &current_epoch) ||
        current_epoch != calibration_epoch)
    {
        return;
    }
    if (publication_succeeded)
    {
        machine->calibration_saved_epoch = calibration_epoch;
        BspSystem_MemoryBarrier();
        machine->calibration_handoff = MOTOR_CALIBRATION_AWAITING_COMPLETION;
    }
    else
    {
        machine->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
        MotorFault_Report(machine->drive.motor, MOTOR_FAULT_ENCODER);
        disable_on_fault(machine);
    }
}

/* ---------- 7. 运行期/启动健康与输出坐标读取 ---------- */

bool MotorStateMachine_ArePhasesDisabled(const MotorStateMachine *machine)
{
    return machine->drive.power->phases_disabled();
}

bool MotorStateMachine_IsStopped(const MotorStateMachine *machine)
{
    return (machine->state == MOTOR_STATE_IDLE || machine->state == MOTOR_STATE_FAULT) &&
           !machine->stop_pending && !machine->start_pending &&
           machine->drive.motor->control_mode == MOTOR_CONTROL_NONE &&
           machine->drive.power->phases_disabled();
}

bool MotorStateMachine_ReadRuntimeHealth(const MotorStateMachine *machine,
                                         MotorRuntimeProgress *progress)
{
    if (progress == NULL)
    {
        return false;
    }
    uint32_t control_mask = BspSystem_EnterControlCritical();
    *progress = (MotorRuntimeProgress){
        machine->fast_sample_ticks, machine->supervisor_ticks, machine->outer_ticks};
    bool healthy = (unsigned)machine->state <= MOTOR_STATE_FAULT;
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    if (healthy)
    {
        healthy =
            (machine->drive.motor->fault_code != MOTOR_FAULT_NONE ||
             (machine->state != MOTOR_STATE_RUNNING && machine->state != MOTOR_STATE_CALIBRATION))
                ? machine->drive.power->phases_disabled()
                : has_valid_samples(machine);
    }
#endif
    BspSystem_ExitControlCritical(control_mask);
    return healthy;
}

bool MotorStateMachine_ReadBootHealth(MotorStateMachine *machine, uint32_t *progress)
{
    if (progress == NULL)
    {
        return false;
    }
    uint32_t control_mask = BspSystem_EnterControlCritical();
    *progress = machine->supervisor_ticks;
    bool healthy = has_valid_samples(machine) && (unsigned)machine->state < MOTOR_STATE_FAULT &&
                   machine->drive.motor->fault_code == MOTOR_FAULT_NONE;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    healthy = healthy && MotorStateMachine_MotorTemperatureIsFresh(machine, BspSystem_TimeMs()) &&
              machine->outer_warnings == 0U;
#endif
    BspSystem_ExitControlCritical(control_mask);
    return healthy;
}

bool MotorStateMachine_ReadOutputCoordinates(const MotorStateMachine *machine,
                                             MotorOutputCoordinates *coordinates)
{
    const MotorOutputTelemetry *output_telemetry = machine->drive.output;
    if (output_telemetry == NULL || !machine->fast_samples_fresh ||
        (output_telemetry->flags & 2U) == 0U || output_telemetry->sample_counter == 0U ||
        (uint32_t)(BspSystem_TimeMs() - output_telemetry->sample_ms) > 10U)
    {
        return false;
    }
    const EncoderState *encoder = machine->drive.rotor_encoder;
    *coordinates = (MotorOutputCoordinates){
        .motor_position_rad = Encoder_IsOnline(encoder) ? encoder->mechanical_position_rad : NAN,
        .output_position_rad = output_telemetry->tracked_position_rad,
        .gear_ratio = output_telemetry->gear_ratio,
        .direction = output_telemetry->direction};
    return true;
}
