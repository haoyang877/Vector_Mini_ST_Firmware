#include "motor_state_machine.h"

#include <math.h>
#include <string.h>
#include "application_config.h"
#include "axis_config.h"
#include "bsp_system.h"
#include "encoder_calibration.h"
#include "phase_resistance.h"
#include "motor_control.h"
#include "motor_fault.h"
#include "motor_sensing.h"
#include "parameter_values.h"
#include "yg_protocol_common.h"

/* AT32F456 的链接脚本将这个纯函数单独放入快环 SRAM。 */
__attribute__((noinline)) MotorState MotorStateMachine_NextState(MotorState state,
                                                                 MotorStateEvent event)
{
    /* 故障事件优先于任何状态的正常出口。无法识别的状态或事件也进入故障。 */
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

typedef enum
{
    PHASE_ENABLE_WAITING,
    PHASE_ENABLE_COMPLETED,
    PHASE_ENABLE_REJECTED
} PhaseEnableResult;

static PhaseEnableResult try_enable_permitted_phases(MotorStateMachine *machine);
static bool calibration_requires_power(MotorCalibrationType calibration_type);
static bool has_valid_axis_samples(const MotorStateMachine *machine);
static bool motor_temperature_is_fresh(const MotorStateMachine *machine, uint32_t now_ms);
static void disable_phases_and_end_session(MotorStateMachine *machine);

static bool fault_source_recovered(const MotorStateMachine *machine, MotorFaultCode fault)
{
    return fault == MOTOR_FAULT_NONE || MotorFault_SourceRecovered(machine->drive.configuration,
                                                                   &machine->recovery,
                                                                   machine->drive.foc,
                                                                   machine->drive.rotor_encoder,
                                                                   fault,
                                                                   machine->fast_samples_fresh,
                                                                   true);
}

/* 前台、ADC 和慢拍在原调用点提交事件。状态及转换所需的功率动作在此决定。 */
static bool transition_motor_state(MotorStateMachine *machine,
                                   MotorStateEvent event,
                                   MotorCalibrationResult calibration_result)
{
    switch (event)
    {
    case MOTOR_STATE_EVENT_RUN:
    {
        PhaseEnableResult enable = try_enable_permitted_phases(machine);
        if (enable == PHASE_ENABLE_WAITING)
        {
            return false;
        }
        if (enable == PHASE_ENABLE_REJECTED)
        {
            event = MOTOR_STATE_EVENT_STOP;
            calibration_result = MOTOR_CALIBRATION_RESULT_FAILED;
            break;
        }
        if (machine->state == MOTOR_STATE_IDLE)
        {
            machine->state = MotorStateMachine_NextState(machine->state, event);
            machine->start_pending = false;
        }
        return true;
    }

    case MOTOR_STATE_EVENT_CALIBRATE:
        machine->state = MotorStateMachine_NextState(machine->state, event);
        if (calibration_requires_power(machine->calibration_type))
        {
            BspSystem_MemoryBarrier();
            machine->phase_enable_epoch = machine->epoch;
        }
        return true;

    case MOTOR_STATE_EVENT_CLEAR:
    {
        MotorFaultCode fault = (MotorFaultCode)machine->drive.motor->fault_code;
        if (machine->state != MOTOR_STATE_FAULT || !machine->drive.power->phases_disabled() ||
            !has_valid_axis_samples(machine) ||
            !EncoderCalibration_IsIdle(machine->drive.calibration) ||
            !ParameterValue_ConfigurationValid(machine->drive.configuration))
        {
            return false;
        }
        if (!fault_source_recovered(machine, fault))
        {
            return false;
        }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        /* 恢复驻留与故障字同一次提交，防止 ADC 或 NTC 插入新的锁存。 */
        uint32_t mask = BspSystem_EnterCritical();
        uint32_t now_ms = BspSystem_TimeMs();
        if (machine->drive.motor->fault_code != fault || !machine->drive.power->phases_disabled() ||
            !has_valid_axis_samples(machine) || !motor_temperature_is_fresh(machine, now_ms) ||
            !fault_source_recovered(machine, fault) ||
            !MotorFault_ProtectionsRecovered(&machine->recovery, BspSystem_CycleCount(), now_ms))
        {
            BspSystem_ExitCritical(mask);
            return false;
        }
#endif
        /* 先准备空闲状态，再原子释放快环故障门禁；遇到新故障仍保持锁存。 */
        machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
        machine->state = MotorStateMachine_NextState(machine->state, event);
        if (!BspSystem_CompareExchange32(
                &machine->drive.motor->fault_code, fault, MOTOR_FAULT_NONE))
        {
            machine->state = MOTOR_STATE_FAULT;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
            BspSystem_ExitCritical(mask);
#endif
            return false;
        }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        MotorFault_ClearProtections(&machine->recovery);
        BspSystem_ExitCritical(mask);
#endif
        return true;
    }

    case MOTOR_STATE_EVENT_COMPLETE:
        if (machine->state != MOTOR_STATE_CALIBRATION || machine->stop_pending ||
            machine->drive.motor->fault_code != MOTOR_FAULT_NONE)
        {
            return false;
        }
        break;
    case MOTOR_STATE_EVENT_STOP:
        break;
    case MOTOR_STATE_EVENT_FAULT:
        if (machine->state == MOTOR_STATE_FAULT)
        {
            if (!machine->drive.power->phases_disabled())
            {
                machine->drive.power->disable();
            }
            return true;
        }
        break;
    default:
        return false;
    }

    bool calibration_was_active = machine->calibration_type != MOTOR_CALIBRATION_NONE;
    disable_phases_and_end_session(machine);

    /* 快拍可能在关相和归还工作区期间锁存真实故障，结算时优先保留该故障。 */
    uint32_t mask = BspSystem_EnterCritical();
    MotorFaultCode fault = (MotorFaultCode)machine->drive.motor->fault_code;
    machine->state = MotorStateMachine_NextState(
        machine->state, fault == MOTOR_FAULT_NONE ? event : MOTOR_STATE_EVENT_FAULT);
    if (calibration_was_active)
    {
        if (fault != MOTOR_FAULT_NONE ||
            (!MOTOR_FIVE_PROTECTIONS_ENABLED && event == MOTOR_STATE_EVENT_COMPLETE &&
             !machine->drive.power->phases_disabled()))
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
    BspSystem_ExitCritical(mask);
    return true;
}

void MotorStateMachine_Init(MotorStateMachine *machine, const MotorStateMachineBindings *bindings)
{
    memset(machine, 0, sizeof(*machine));
    machine->drive = *bindings;
    machine->state = MOTOR_STATE_IDLE;
    machine->epoch = 2U;
    bindings->motor->control_mode = MOTOR_CONTROL_NONE;
    bindings->motor->host_position_unlimited = false;
}

#if MOTOR_FIVE_PROTECTIONS_ENABLED
static bool control_sample_is_finite(const FocState *foc)
{
    return isfinite(foc->bus_voltage_filtered_v) && isfinite(foc->phase_current_a.a) &&
           isfinite(foc->phase_current_a.b) && isfinite(foc->phase_current_a.c);
}
#endif

static bool motor_temperature_is_fresh(const MotorStateMachine *machine, uint32_t now_ms)
{
    const MotorTemperatureTelemetry *ntc = machine->drive.motor_temperature;
    return ntc != NULL && ntc->valid && isfinite(ntc->celsius) &&
           (uint32_t)(now_ms - ntc->sample_ms) <= 30U;
}

/* 启动和标定准入都读取本轴的实测输入。启相前由 ADC 再次复核。 */
static bool has_valid_axis_samples(const MotorStateMachine *machine)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    return machine->fast_samples_fresh &&
           MotorCurrentOffsets_IsValid(machine->drive.configuration) &&
           control_sample_is_finite(machine->drive.foc) &&
           isfinite(machine->drive.foc->bus_current_a);
#else
    return machine->fast_samples_fresh &&
           MotorCurrentOffsets_IsValid(machine->drive.configuration) &&
           isfinite(machine->drive.foc->bus_voltage_v) &&
           isfinite(machine->drive.foc->bus_voltage_filtered_v) &&
           isfinite(machine->drive.foc->phase_current_a.a) &&
           isfinite(machine->drive.foc->phase_current_a.b) &&
           isfinite(machine->drive.foc->phase_current_a.c);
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

static bool measurements_allow_enable(const MotorStateMachine *machine)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    return machine->fast_samples_fresh &&
           MotorCurrentOffsets_IsValid(machine->drive.configuration) &&
           MotorFault_ElectricalCanStart(machine->drive.foc) &&
           motor_temperature_is_fresh(machine, BspSystem_TimeMs()) &&
           machine->drive.motor_temperature->celsius <= MOTOR_PROTECTION_TEMPERATURE_TRIP_C;
#else
    return has_valid_axis_samples(machine) &&
           bus_voltage_within_operating_limits(machine->drive.foc);
#endif
}

static bool control_mode_qualified(const MotorStateMachine *machine, MotorControlMode mode)
{
    bool sensorless =
        mode == MOTOR_CONTROL_CURRENT && machine->drive.motor->uses_sensorless_feedback;
    return MotorControlMode_IsValid(mode) &&
           machine->drive.configuration->application.axis_profile_valid &&
           machine->drive.configuration->configuration_confirmed &&
           (sensorless || Encoder_IsOnline(machine->drive.rotor_encoder)) &&
           (sensorless || MotorControlMode_IsOpenLoop(mode) ||
            (Encoder_GetCalibrationFlag(&machine->drive.configuration->device.encoder) &
             ENC_CALIB_ALL) == ENC_CALIB_ALL);
}

static bool calibration_requires_power(MotorCalibrationType calibration_type)
{
    return calibration_type == MOTOR_CALIBRATION_ENCODER_LINEARIZATION ||
           calibration_type == MOTOR_CALIBRATION_ELECTRICAL_ZERO ||
           calibration_type == MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO ||
           calibration_type == MOTOR_CALIBRATION_PHASE_RESISTANCE;
}

static bool calibration_qualified(const MotorStateMachine *machine, MotorCalibrationType kind)
{
    if (!machine->drive.configuration->application.axis_profile_valid ||
        !Encoder_IsOnline(machine->drive.rotor_encoder))
    {
        return false;
    }
    if (!calibration_requires_power(kind))
    {
        return true;
    }
    const MotorConfiguration *config = machine->drive.configuration;
    if (kind == MOTOR_CALIBRATION_PHASE_RESISTANCE &&
        (machine->drive.power->select_phases == NULL ||
         config->application.current_limit_a < PHASE_RESISTANCE_HIGH_CURRENT_A ||
         !(config->model.motor_phase_resistance_ohm > 0.0f) ||
         !(config->model.motor_d_inductance_h > 0.0f)))
    {
        return false;
    }
    if (kind == MOTOR_CALIBRATION_ENCODER_LINEARIZATION && config->preset != NULL)
    {
        const SensorlessStartupConfig *startup = config->preset->startup;
        float budget =
            fminf(config->model.calibration_current_a, config->application.current_limit_a);
        float motor_limit_rad_s =
            MOTOR_CALIBRATION_OUTPUT_SPEED_LIMIT_RAD_S * config->preset->gear_ratio;
        if (!(fabsf(config->preset->calibration_speed_rad_s) <= motor_limit_rad_s) ||
            !(fabsf(startup->target_electrical_velocity_rad_s) <=
              motor_limit_rad_s * (float)config->model.motor_pole_pairs) ||
            budget < startup->align_current_a ||
            budget * budget < startup->startup_iq_a * startup->startup_iq_a +
                                  startup->startup_id_a * startup->startup_id_a)
        {
            return false;
        }
    }
    return config->configuration_confirmed &&
           ((kind != MOTOR_CALIBRATION_ELECTRICAL_ZERO &&
             kind != MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO) ||
            (Encoder_GetCalibrationFlag(&machine->drive.configuration->device.encoder) &
             ENC_CALIB_LINEARIZED) != 0U);
}

static bool measurements_allow_calibration(const MotorStateMachine *machine,
                                           MotorCalibrationType kind)
{
    return calibration_requires_power(kind) ? measurements_allow_enable(machine)
                                            : has_valid_axis_samples(machine);
}

static bool advance_session_epoch(MotorStateMachine *machine)
{
    if (machine->epoch == UINT32_MAX)
    {
        machine->epoch_exhausted = true;
        return false;
    }
    ++machine->epoch;
    return true;
}

static void reset_targets_and_controllers(MotorStateMachine *machine)
{
    MotorControlState *motor = machine->drive.motor;
    motor->id_target_a = 0.0f;
    motor->iq_target_a = 0.0f;
    motor->vq_target_v = 0.0f;
    motor->vd_target_v = 0.0f;
    motor->open_loop_frequency_hz = 0.0f;
    motor->open_loop_angle_rad = 0.0f;
    motor->speed_target_rad_s = 0.0f;
#if WHEEL_DOB_PERCENT
    machine->pending_accel_centi = 0;
    motor->plan_accel_rad_s2 = 0.0f;
#endif
    motor->speed_ramped_rad_s = 0.0f;
    motor->position_reference_rad = 0.0f;
    motor->position_target_reached = false;
    motor->position_velocity_filtered_rad_s = 0.0f;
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

static void disable_phases_on_fault(MotorStateMachine *machine)
{
    if (machine->drive.motor->fault_code != MOTOR_FAULT_NONE &&
        ((MOTOR_FIVE_PROTECTIONS_ENABLED && machine->state != MOTOR_STATE_FAULT) ||
         !machine->drive.power->phases_disabled()))
    {
        machine->drive.power->disable();
    }
}

/* IDLE → RUNNING：前台登记，外环发布许可，ADC 确认实际启相。 */
static void stop_on_unsafe_conditions(MotorStateMachine *machine, bool configuration_valid);
static MotorControlResult
request_start(MotorStateMachine *machine, MotorControlMode mode, bool host_position_unlimited)
{
    if (!MotorControlMode_IsValid(mode))
    {
        return MOTOR_CONTROL_INVALID;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
    MotorControlState *motor = machine->drive.motor;
    const MotorConfiguration *config = machine->drive.configuration;
    MotorControlResult result = MOTOR_CONTROL_DENIED;
    if (motor->fault_code != MOTOR_FAULT_NONE)
    {
        result = MOTOR_CONTROL_FAULT;
    }
    else if (machine->parameters_updating || machine->start_pending || machine->starts_locked)
    {
        result = MOTOR_CONTROL_BUSY;
    }
    else if (machine->state == MOTOR_STATE_IDLE && !machine->epoch_exhausted &&
             !machine->stop_pending && motor->control_mode == MOTOR_CONTROL_NONE &&
             machine->drive.power->phases_disabled() && !motor->uses_sensorless_feedback &&
             ParameterValue_ConfigurationValid(config) && control_mode_qualified(machine, mode) &&
             measurements_allow_enable(machine))
    {
        float position_rad = mode == MOTOR_CONTROL_POSITION
                                 ? Encoder_GetMechPos(machine->drive.rotor_encoder)
                                 : 0.0f;
        if (mode == MOTOR_CONTROL_POSITION &&
            !(host_position_unlimited
                  ? config->application.axis_profile_valid && isfinite(position_rad)
                  : MotorAxisProfile_AllowsPosition(&config->application.axis_profile,
                                                    config->application.axis_profile_valid,
                                                    position_rad,
                                                    position_rad)))
        {
            result =
                motor->fault_code == MOTOR_FAULT_NONE ? MOTOR_CONTROL_DENIED : MOTOR_CONTROL_FAULT;
        }
        else if (advance_session_epoch(machine))
        {
            reset_targets_and_controllers(machine);
            motor->host_position_unlimited = host_position_unlimited;
            machine->host_feedback_ms = BspSystem_TimeMs();
            if (mode == MOTOR_CONTROL_POSITION)
            {
                motor->position_target_rad = position_rad;
                motor->position_reference_rad = position_rad;
            }
            motor->control_mode = mode;
            machine->start_pending = true;
            result = MOTOR_CONTROL_ACCEPTED;
        }
    }
    BspSystem_ExitControlCritical(mask);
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

/* 先检查该模式的全部字段和限值，拒绝时保留原目标。 */
static bool dq_magnitude_within_limit(float d, float q, float limit)
{
    return isfinite(limit) && limit > 0.0f && d * d + q * q <= limit * limit;
}

static MotorControlResult validate_and_set_mode_target(MotorStateMachine *machine,
                                                       const MotorTarget *target)
{
    const MotorStateMachineBindings *drive = &machine->drive;
    const MotorConfiguration *configuration = drive->configuration;
    MotorControlState *motor = drive->motor;

    switch ((MotorControlMode)target->mode)
    {
    case MOTOR_CONTROL_CURRENT:
    {
        if (target->position_rad != 0.0f || target->speed_rad_s != 0.0f || target->vd_v != 0.0f ||
            target->vq_v != 0.0f || target->frequency_hz != 0.0f || target->id_a != 0.0f)
        {
            return MOTOR_CONTROL_INVALID;
        }
        if (!dq_magnitude_within_limit(
                target->id_a, target->iq_a, configuration->application.current_limit_a))
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->id_target_a = target->id_a;
        motor->iq_target_a = target->iq_a;
        break;
    }
    case MOTOR_CONTROL_SPEED:
    {
        if (target->position_rad != 0.0f || target->id_a != 0.0f || target->iq_a != 0.0f ||
            target->vd_v != 0.0f || target->vq_v != 0.0f || target->frequency_hz != 0.0f)
        {
            return MOTOR_CONTROL_INVALID;
        }
        float limit_rad_s = configuration->application.speed_limit_rad_s;
        if (!isfinite(limit_rad_s) || fabsf(target->speed_rad_s) > limit_rad_s)
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->speed_target_rad_s = target->speed_rad_s;
#if WHEEL_DOB_PERCENT
        /* 仅已受理的同轮非零速度目标可配对，未配对立即撤销上次加速度。 */
        motor->plan_accel_rad_s2 = 0.0f;
        if (machine->pending_accel_centi && machine->pending_speed_centi &&
            (uint32_t)(BspSystem_TimeMs() - machine->pending_plan_ms) < 9U &&
            fabsf(target->speed_rad_s - 0.01f * machine->pending_speed_centi) < 0.0051f)
        {
            machine->plan_tick = machine->fast_sample_ticks;
            motor->plan_accel_rad_s2 = 0.01f * machine->pending_accel_centi;
        }
#endif
        return MOTOR_CONTROL_ACCEPTED;
    }
    case MOTOR_CONTROL_POSITION:
        if (target->speed_rad_s != 0.0f || target->id_a != 0.0f || target->iq_a != 0.0f ||
            target->vd_v != 0.0f || target->vq_v != 0.0f || target->frequency_hz != 0.0f)
        {
            return MOTOR_CONTROL_INVALID;
        }
        if (!(motor->host_position_unlimited
                  ? configuration->application.axis_profile_valid &&
                        isfinite(Encoder_GetMechPos(drive->rotor_encoder)) &&
                        isfinite(target->position_rad)
                  : MotorAxisProfile_AllowsPosition(&configuration->application.axis_profile,
                                                    configuration->application.axis_profile_valid,
                                                    Encoder_GetMechPos(drive->rotor_encoder),
                                                    target->position_rad)))
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->position_target_rad = target->position_rad;
        return MOTOR_CONTROL_ACCEPTED;
    case MOTOR_CONTROL_VQ:
        if (target->position_rad != 0.0f || target->speed_rad_s != 0.0f || target->id_a != 0.0f ||
            target->iq_a != 0.0f || target->vd_v != 0.0f || target->frequency_hz != 0.0f)
        {
            return MOTOR_CONTROL_INVALID;
        }
        if (!dq_magnitude_within_limit(
                target->vd_v, target->vq_v, Foc_MaxVoltage(drive->foc->bus_voltage_filtered_v)))
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->vd_target_v = target->vd_v;
        motor->vq_target_v = target->vq_v;
        break;
    case MOTOR_CONTROL_OPEN_VOLTAGE:
        if (target->position_rad != 0.0f || target->speed_rad_s != 0.0f || target->id_a != 0.0f ||
            target->iq_a != 0.0f)
        {
            return MOTOR_CONTROL_INVALID;
        }
        if (!(fabsf(target->frequency_hz) <=
              MotorConfiguration_OpenLoopLimitHz(configuration,
                                                 MOTOR_OPEN_LOOP_MAX_ELECTRICAL_HZ)) ||
            !dq_magnitude_within_limit(
                target->vd_v, target->vq_v, Foc_MaxVoltage(drive->foc->bus_voltage_filtered_v)))
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->vd_target_v = target->vd_v;
        motor->vq_target_v = target->vq_v;
        motor->open_loop_frequency_hz = target->frequency_hz;
        break;
    case MOTOR_CONTROL_OPEN_CURRENT:
    {
        if (target->position_rad != 0.0f || target->speed_rad_s != 0.0f || target->vd_v != 0.0f ||
            target->vq_v != 0.0f)
        {
            return MOTOR_CONTROL_INVALID;
        }
        if (!(fabsf(target->frequency_hz) <=
              MotorConfiguration_OpenLoopLimitHz(configuration,
                                                 MOTOR_OPEN_LOOP_MAX_ELECTRICAL_HZ)) ||
            !dq_magnitude_within_limit(
                target->id_a, target->iq_a, configuration->application.current_limit_a))
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->id_target_a = target->id_a;
        motor->iq_target_a = target->iq_a;
        motor->open_loop_frequency_hz = target->frequency_hz;
        break;
    }
    default:
        return MOTOR_CONTROL_INVALID;
    }

    return MOTOR_CONTROL_ACCEPTED;
}

MotorControlResult MotorStateMachine_SetTarget(MotorStateMachine *machine,
                                               const MotorTarget *target)
{
    if (target == NULL || !MotorControlMode_IsValid((MotorControlMode)target->mode) ||
        !isfinite(target->position_rad) || !isfinite(target->speed_rad_s) ||
        !isfinite(target->iq_a) || !isfinite(target->vq_v) || !isfinite(target->frequency_hz) ||
        !isfinite(target->id_a) || !isfinite(target->vd_v))
    {
        return MOTOR_CONTROL_INVALID;
    }

    uint32_t mask = BspSystem_EnterControlCritical();
    MotorControlResult result = MOTOR_CONTROL_DENIED;
    if (machine->drive.motor->fault_code != MOTOR_FAULT_NONE)
    {
        result = MOTOR_CONTROL_FAULT;
    }
    else if (machine->state == MOTOR_STATE_RUNNING && !machine->stop_pending &&
             !machine->starts_locked && target->mode == machine->drive.motor->control_mode)
    {
        result = validate_and_set_mode_target(machine, target);
    }
    BspSystem_ExitControlCritical(mask);
    return result;
}

void MotorStateMachine_ReadOuterInputs(MotorStateMachine *machine, MotorOuterWork *work)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    work->owner = machine;
    work->allowed = false;
    for (unsigned attempt = 0U; attempt < 2U; ++attempt)
    {
        uint32_t fast = machine->fast_sample_ticks;
        BspSystem_MemoryBarrier();
        work->epoch = machine->epoch;
#if WHEEL_DOB_PERCENT
        /* 已配对的规划加速度最多保留 20 ms（20 kHz ADC），与速度目标一起取快照。 */
        if ((uint32_t)(fast - machine->plan_tick) >= 400U)
        {
            machine->drive.motor->plan_accel_rad_s2 = 0.0f;
        }
#endif
        work->motor = *machine->drive.motor;
        work->speed_pi = *machine->drive.speed_pi;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        bool measurements_allow_outer =
            control_sample_is_finite(machine->drive.foc) && machine->fast_samples_fresh;
#else
        bool measurements_allow_outer = true;
#endif
        BspSystem_MemoryBarrier();
        if (fast == machine->fast_sample_ticks)
        {
            work->allowed = (machine->state == MOTOR_STATE_RUNNING || machine->start_pending) &&
                            work->motor.control_mode != MOTOR_CONTROL_NONE &&
                            work->motor.fault_code == MOTOR_FAULT_NONE && !machine->stop_pending &&
                            !machine->starts_locked && measurements_allow_outer;
            break;
        }
    }
    BspSystem_ExitControlCritical(mask);
}

/* 空闲且没有启动请求时，监督逻辑无需扫描整套电机参数。 */
static bool active_configuration_valid(const MotorStateMachine *machine)
{
    return (!machine->start_pending && machine->state != MOTOR_STATE_RUNNING &&
            machine->state != MOTOR_STATE_CALIBRATION) ||
           ParameterValue_ConfigurationValid(machine->drive.configuration);
}

void MotorStateMachine_CommitOuterResult(MotorStateMachine *machine, const MotorOuterWork *work)
{
    if (work->owner != machine)
    {
        return;
    }
    bool configuration_valid = machine->parameters_updating || active_configuration_valid(machine);
    uint32_t mask = BspSystem_EnterControlCritical();
    if (machine->stop_pending)
    {
        (void)transition_motor_state(
            machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_CANCELLED);
    }
    bool current_work = work->allowed && !machine->epoch_exhausted &&
                        work->epoch == machine->epoch &&
                        work->motor.control_mode == machine->drive.motor->control_mode;
    if (current_work && work->motor.fault_code != MOTOR_FAULT_NONE)
    {
        MotorFault_Report(machine->drive.motor, (MotorFaultCode)work->motor.fault_code);
    }
    stop_on_unsafe_conditions(machine, configuration_valid);
    bool uses_outer_loop = machine->drive.motor->control_mode == MOTOR_CONTROL_SPEED ||
                           machine->drive.motor->control_mode == MOTOR_CONTROL_POSITION;
    bool outer_ready = !uses_outer_loop || MotorOuterLoop_IsReady(machine->drive.outer);
    bool can_commit = current_work && machine->drive.motor->fault_code == MOTOR_FAULT_NONE &&
                      !machine->stop_pending && !machine->starts_locked;
    if (can_commit && outer_ready)
    {
        if (uses_outer_loop)
        {
            MotorControlState *motor = machine->drive.motor;
            motor->id_target_a = work->motor.id_target_a;
            motor->iq_target_a = work->motor.iq_target_a;
            motor->uses_speed_ramp = work->motor.uses_speed_ramp;
            motor->speed_ramped_rad_s = work->motor.speed_ramped_rad_s;
            motor->position_reference_rad = work->motor.position_reference_rad;
            motor->position_target_reached = work->motor.position_target_reached;
            motor->position_velocity_filtered_rad_s = work->motor.position_velocity_filtered_rad_s;
            motor->position_trajectory_speed_rad_s = work->motor.position_trajectory_speed_rad_s;
            motor->position_trajectory_acceleration_rad_s2 =
                work->motor.position_trajectory_acceleration_rad_s2;
            *machine->drive.speed_pi = work->speed_pi;
        }
        /* ADC 可随时确认已有许可。只给仍待启动的轴登记一次。 */
        if (machine->phase_enable_epoch == 0U && machine->state == MOTOR_STATE_IDLE &&
            machine->start_pending)
        {
            BspSystem_MemoryBarrier();
            machine->phase_enable_epoch = work->epoch;
        }
    }
    else if (!can_commit && work->allowed)
    {
        MotorOuterLoop_RequestReset(machine->drive.outer);
    }
    ++machine->outer_ticks;
    BspSystem_ExitControlCritical(mask);
}

static PhaseEnableResult try_enable_permitted_phases(MotorStateMachine *machine)
{
    uint32_t epoch = machine->phase_enable_epoch;
    bool permitted = false;
    bool measurements_allowed = false;
    if (epoch == machine->epoch && !machine->epoch_exhausted && !machine->starts_locked &&
        !machine->parameters_updating)
    {
        if (machine->state == MOTOR_STATE_IDLE && machine->start_pending)
        {
            MotorControlMode mode = machine->drive.motor->control_mode;
            bool uses_outer = mode == MOTOR_CONTROL_SPEED || mode == MOTOR_CONTROL_POSITION;
            permitted = control_mode_qualified(machine, mode) &&
                        (!uses_outer || MotorOuterLoop_IsReady(machine->drive.outer));
            measurements_allowed = measurements_allow_enable(machine);
        }
        else if (machine->state == MOTOR_STATE_CALIBRATION)
        {
            permitted = calibration_requires_power(machine->calibration_type) &&
                        machine->calibration_handoff == MOTOR_CALIBRATION_NO_HANDOFF &&
                        calibration_qualified(machine, machine->calibration_type);
            measurements_allowed =
                measurements_allow_calibration(machine, machine->calibration_type);
        }
    }
    /* 已受理且仍合法的 AT32 会话等待有效数据或越限驻留。 */
    if (MOTOR_FIVE_PROTECTIONS_ENABLED && permitted && !measurements_allowed)
    {
        return PHASE_ENABLE_WAITING;
    }
    machine->phase_enable_epoch = 0U;
    if (permitted && measurements_allowed)
    {
        machine->drive.power->enable();
        if (MOTOR_FIVE_PROTECTIONS_ENABLED || !machine->drive.power->phases_disabled())
        {
            return PHASE_ENABLE_COMPLETED;
        }
    }
    return PHASE_ENABLE_REJECTED;
}

void MotorStateMachine_BeginFastTick(MotorStateMachine *machine)
{
    if (!MOTOR_FIVE_PROTECTIONS_ENABLED &&
        machine->drive.motor->control_mode == MOTOR_CONTROL_NONE &&
        isfinite(machine->drive.foc->bus_voltage_v) &&
        machine->drive.foc->bus_voltage_v >= BUS_VOLTAGE_HARD_OVERVOLTAGE_V)
    {
        MotorFault_Report(machine->drive.motor, MOTOR_FAULT_OVERVOLTAGE);
    }
    if (!machine->drive.configuration->application.axis_profile_valid &&
        (!machine->drive.power->phases_disabled() ||
         machine->drive.motor->control_mode != MOTOR_CONTROL_NONE))
    {
        MotorFault_Report(machine->drive.motor, MOTOR_FAULT_INVALID_PARAMETERS);
    }
    MotorFaultCode fault = (MotorFaultCode)machine->drive.motor->fault_code;
    if (machine->stop_pending || fault != MOTOR_FAULT_NONE)
    {
        const MotorPowerOutput *power = machine->drive.power;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        machine->phase_enable_epoch = 0U;
        if (machine->stop_pending || machine->state != MOTOR_STATE_FAULT ||
            !power->phases_disabled())
        {
            power->disable();
        }
#else
        bool outputs_active = !power->phases_disabled();
        if (outputs_active && fault != MOTOR_FAULT_NONE)
        {
            power->disable();
            outputs_active = !power->phases_disabled();
        }
        machine->phase_enable_epoch = 0U;
        if (outputs_active)
        {
            power->disable();
        }
#endif
        return;
    }
    if (machine->phase_enable_epoch != 0U)
    {
        (void)transition_motor_state(machine, MOTOR_STATE_EVENT_RUN, MOTOR_CALIBRATION_RESULT_NONE);
    }
}

/* STOP 先撤销启相许可。慢拍关相并结束会话，已有故障优先回到 FAULT。 */
static void revoke_enable_and_request_stop(MotorStateMachine *machine)
{
    machine->stop_pending = true;
    machine->phase_enable_epoch = 0U;
    machine->start_pending = false;
    BspSystem_MemoryBarrier();
    machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
    machine->drive.motor->host_position_unlimited = false;
    machine->host_feedback_ms = 0U;
}

void MotorStateMachine_RequestStop(MotorStateMachine *machine)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    revoke_enable_and_request_stop(machine);
    BspSystem_ExitControlCritical(mask);
}

static void disable_phases_and_end_session(MotorStateMachine *machine)
{
    machine->motion_lease_active = false;
    bool calibration_was_active = machine->calibration_type != MOTOR_CALIBRATION_NONE;
    machine->phase_enable_epoch = 0U;
    machine->start_pending = false;
    machine->calibration_type = MOTOR_CALIBRATION_NONE;
    machine->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
    BspSystem_MemoryBarrier();
    machine->drive.power->disable();
    if (calibration_was_active)
    {
        EncoderCalibration_Cancel(machine->drive.calibration);
    }
    machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
    reset_targets_and_controllers(machine);
    machine->drive.motor->host_position_unlimited = false;
    machine->host_feedback_ms = 0U;
    (void)advance_session_epoch(machine);
    machine->epoch_exhausted = machine->epoch == UINT32_MAX;
}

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

bool MotorStateMachine_LockStartsAndRequestStop(MotorStateMachine *machine)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    bool accepted = !machine->epoch_exhausted;
    if (accepted)
    {
        machine->starts_locked = true;
        revoke_enable_and_request_stop(machine);
    }
    BspSystem_ExitControlCritical(mask);
    return accepted;
}

/* IDLE → CALIBRATION：完成算法、关相、发布和保存后，监督拍才结束标定。 */
MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *machine,
                                                        MotorCalibrationType calibration_type)
{
    if (machine->drive.parameter_revision != NULL &&
        *machine->drive.parameter_revision == UINT32_MAX)
    {
        return MOTOR_CONTROL_OUT_OF_RANGE;
    }
    if (calibration_type <= MOTOR_CALIBRATION_NONE ||
        (calibration_type > MOTOR_CALIBRATION_MECHANICAL_ZERO &&
         calibration_type != MOTOR_CALIBRATION_PHASE_RESISTANCE))
    {
        return MOTOR_CONTROL_INVALID;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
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
    else if (machine->state == MOTOR_STATE_IDLE && !machine->epoch_exhausted &&
             machine->drive.power->phases_disabled() &&
             ParameterValue_ConfigurationValid(machine->drive.configuration) &&
             calibration_qualified(machine, calibration_type) &&
             measurements_allow_calibration(machine, calibration_type) &&
             advance_session_epoch(machine))
    {
        reset_targets_and_controllers(machine);
        machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
        machine->calibration_result_epoch = machine->epoch;
        machine->calibration_failure = MOTOR_FAULT_NONE;
        machine->calibration_result = MOTOR_CALIBRATION_RESULT_RUNNING;
        machine->calibration_type = calibration_type;
        (void)transition_motor_state(
            machine, MOTOR_STATE_EVENT_CALIBRATE, MOTOR_CALIBRATION_RESULT_NONE);
        result = MOTOR_CONTROL_ACCEPTED;
    }
    BspSystem_ExitControlCritical(mask);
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

void MotorStateMachine_FinishFastTick(MotorStateMachine *machine,
                                      MotorTaskResult outcome,
                                      uint32_t epoch)
{
    ++machine->fast_sample_ticks;
    if (epoch != machine->epoch || machine->epoch_exhausted || machine->stop_pending)
    {
        if (MOTOR_FIVE_PROTECTIONS_ENABLED && machine->stop_pending)
        {
            machine->drive.power->disable();
        }
        else
        {
            disable_phases_on_fault(machine);
        }
        return;
    }
    switch (outcome.result)
    {
    case MOTOR_TASK_FAILED:
        if (outcome.error == MOTOR_FAULT_NONE)
        {
            (void)transition_motor_state(
                machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
        else
        {
            MotorFault_Report(machine->drive.motor, outcome.error);
        }
        break;
    case MOTOR_TASK_STOP_REQUESTED:
        revoke_enable_and_request_stop(machine);
        if (MOTOR_FIVE_PROTECTIONS_ENABLED)
        {
            machine->drive.power->disable();
        }
        break;
    case MOTOR_TASK_COMPLETED:
        if (machine->calibration_type == MOTOR_CALIBRATION_PHASE_RESISTANCE)
        {
            (void)transition_motor_state(
                machine, MOTOR_STATE_EVENT_COMPLETE, MOTOR_CALIBRATION_RESULT_COMPLETED);
            break;
        }
        /* 其他标定仍需发布和保存。 */
        /* fall through */
    case MOTOR_TASK_FINALIZE:
        if (machine->state == MOTOR_STATE_CALIBRATION &&
            machine->calibration_type != MOTOR_CALIBRATION_NONE &&
            (outcome.result == MOTOR_TASK_COMPLETED ||
             machine->calibration_type == MOTOR_CALIBRATION_ENCODER_LINEARIZATION))
        {
            /* AT32 执行关相后发布；实际关相由安装与 Flash 入口检查。 */
            machine->phase_enable_epoch = 0U;
            machine->drive.power->disable();
            BspSystem_MemoryBarrier();
            if (MOTOR_FIVE_PROTECTIONS_ENABLED || machine->drive.power->phases_disabled())
            {
                machine->calibration_handoff = MOTOR_CALIBRATION_AWAITING_PUBLICATION;
            }
            else
            {
                (void)transition_motor_state(
                    machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
            }
        }
        break;
    default:
        break;
    }
    disable_phases_on_fault(machine);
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
    uint32_t current_calibration_epoch;
    if (!MotorStateMachine_ReadPendingCalibrationPublication(machine, &current_calibration_epoch) ||
        current_calibration_epoch != calibration_epoch)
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
        disable_phases_on_fault(machine);
    }
}

MotorControlResult MotorStateMachine_RequestFaultClear(MotorStateMachine *machine)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    MotorControlResult result = MOTOR_CONTROL_DENIED;
    if (machine->parameters_updating || machine->start_pending || machine->stop_pending ||
        machine->starts_locked)
    {
        result = MOTOR_CONTROL_BUSY;
    }
    else if ((machine->state == MOTOR_STATE_IDLE &&
              machine->drive.motor->fault_code == MOTOR_FAULT_NONE &&
              machine->drive.power->phases_disabled()) ||
             transition_motor_state(
                 machine, MOTOR_STATE_EVENT_CLEAR, MOTOR_CALIBRATION_RESULT_NONE))
    {
        result = MOTOR_CONTROL_ACCEPTED;
    }
    BspSystem_ExitControlCritical(mask);
    return result;
}

/* 监督拍处理 STOP、标定完成和故障，Loader 仅读取健康进展。 */
static void stop_on_unsafe_conditions(MotorStateMachine *machine, bool configuration_valid)
{
    if (machine->drive.motor->fault_code == MOTOR_FAULT_NONE)
    {
        if (machine->state == MOTOR_STATE_RUNNING || machine->start_pending)
        {
            if (configuration_valid &&
                control_mode_qualified(machine, machine->drive.motor->control_mode) &&
                (MOTOR_FIVE_PROTECTIONS_ENABLED || (measurements_allow_enable(machine) &&
                                                    (machine->state != MOTOR_STATE_RUNNING ||
                                                     !machine->drive.power->phases_disabled()))))
            {
                return;
            }
        }
        else if (machine->state == MOTOR_STATE_CALIBRATION)
        {
            MotorCalibrationType kind = machine->calibration_type;
            bool running_valid = configuration_valid && calibration_qualified(machine, kind);
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
            bool power_valid =
                calibration_requires_power(kind)
                    ? machine->phase_enable_epoch != 0U || !machine->drive.power->phases_disabled()
                    : machine->drive.power->phases_disabled();
            running_valid =
                running_valid && measurements_allow_calibration(machine, kind) && power_valid;
#endif
            /* ADC 可在监督检查期间关相并发布交接；只对同一运行阶段锁存故障。 */
            if (running_valid || machine->calibration_handoff != MOTOR_CALIBRATION_NO_HANDOFF ||
                machine->calibration_type != kind)
            {
                return;
            }
        }
        else
        {
            if (!MOTOR_FIVE_PROTECTIONS_ENABLED && machine->state == MOTOR_STATE_IDLE &&
                !machine->drive.power->phases_disabled())
            {
                machine->drive.power->disable();
            }
            return;
        }
        (void)transition_motor_state(
            machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        return;
    }
    (void)transition_motor_state(machine, MOTOR_STATE_EVENT_FAULT, MOTOR_CALIBRATION_RESULT_FAILED);
}

void MotorStateMachine_SupervisorTick(MotorStateMachine *machine)
{
    if ((machine->motion_lease_active &&
         (uint32_t)(BspSystem_TimeMs() - machine->motion_renewed_ms) >= PROTOCOL_MOTION_LEASE_MS) ||
        (machine->drive.motor->host_position_unlimited &&
         (uint32_t)(BspSystem_TimeMs() - machine->host_feedback_ms) >= PROTOCOL_MOTION_LEASE_MS))
    {
        machine->motion_lease_active = false;
        MotorFault_Report(machine->drive.motor, MOTOR_FAULT_CAN_DISCONNECTED);
        MotorStateMachine_RequestStop(machine);
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    /* 采样资格、窗口与故障提交共用快拍快照，避免恢复 ADC 插入旧的失效判断。 */
    uint32_t protection_mask = BspSystem_EnterCritical();
#endif
    uint32_t sample_ticks = machine->fast_sample_ticks;
    machine->fast_samples_fresh = sample_ticks != machine->observed_fast_sample_ticks;
    machine->observed_fast_sample_ticks = sample_ticks;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    if (!machine->fast_samples_fresh)
    {
        /* 无 IRQ 也撤销连续性，防止 DWT 整圈停采后把旧窗口误当作连续采样。 */
        MotorFault_BreakElectricalContinuity(&machine->recovery);
    }
    BspSystem_ExitCritical(protection_mask);
#endif
    if (machine->stop_pending)
    {
        (void)transition_motor_state(
            machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_CANCELLED);
    }
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    MotorFault_UpdateRecovery(
        &machine->recovery, machine->drive.foc, (MotorFaultCode)machine->drive.motor->fault_code);
#endif
    bool configuration_valid = machine->parameters_updating || active_configuration_valid(machine);
    uint32_t mask = BspSystem_EnterControlCritical();
    if (machine->calibration_handoff == MOTOR_CALIBRATION_AWAITING_COMPLETION)
    {
        (void)transition_motor_state(
            machine, MOTOR_STATE_EVENT_COMPLETE, MOTOR_CALIBRATION_RESULT_COMPLETED);
    }
    stop_on_unsafe_conditions(machine, configuration_valid);
    ++machine->supervisor_ticks;
    BspSystem_ExitControlCritical(mask);
}

bool MotorStateMachine_ReadRuntimeHealth(const MotorStateMachine *machine,
                                         MotorRuntimeProgress *progress)
{
    if (progress == NULL)
    {
        return false;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
    *progress = (MotorRuntimeProgress){
        machine->fast_sample_ticks, machine->supervisor_ticks, machine->outer_ticks};
    bool healthy = !machine->epoch_exhausted && (unsigned)machine->state <= MOTOR_STATE_FAULT;
    if (!MOTOR_FIVE_PROTECTIONS_ENABLED && healthy)
    {
        if (machine->drive.motor->fault_code != MOTOR_FAULT_NONE ||
            (machine->state != MOTOR_STATE_RUNNING && machine->state != MOTOR_STATE_CALIBRATION))
        {
            healthy = machine->drive.power->phases_disabled();
        }
        else
        {
            healthy = has_valid_axis_samples(machine);
        }
    }
    BspSystem_ExitControlCritical(mask);
    return healthy;
}

bool MotorStateMachine_ReadBootHealth(MotorStateMachine *machine, uint32_t *progress)
{
    if (progress == NULL)
    {
        return false;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
    *progress = machine->supervisor_ticks;
    bool healthy = has_valid_axis_samples(machine) && !machine->epoch_exhausted &&
                   (unsigned)machine->state < MOTOR_STATE_FAULT &&
                   machine->drive.motor->fault_code == MOTOR_FAULT_NONE;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    healthy = healthy && motor_temperature_is_fresh(machine, BspSystem_TimeMs()) &&
              machine->outer_warnings == 0U && !machine->drive.outer->plan.missed_deadline;
#endif
    BspSystem_ExitControlCritical(mask);
    return healthy;
}

static uint32_t output_feedback_age_ms(uint32_t sample_counter, uint32_t sample_ms, uint32_t now_ms)
{
    return sample_counter != 0U ? (uint32_t)(now_ms - sample_ms) : UINT32_MAX;
}

bool MotorStateMachine_ReadOutputCoordinates(const MotorStateMachine *machine,
                                             MotorOutputCoordinates *coordinates)
{
    const volatile MotorOutputTelemetry *output = machine->drive.output;
    if (output == NULL || !machine->fast_samples_fresh || (output->flags & 2U) == 0U)
    {
        return false;
    }

    uint32_t sample_counter = output->sample_counter;
    uint32_t sample_ms = output->sample_ms;
    if (output_feedback_age_ms(sample_counter, sample_ms, BspSystem_TimeMs()) > 10U)
    {
        return false;
    }

    const volatile EncoderState *encoder = machine->drive.rotor_encoder;
    *coordinates = (MotorOutputCoordinates){
        .motor_position_rad =
            Encoder_IsOnline(machine->drive.rotor_encoder) ? encoder->mechanical_position_rad : NAN,
        .output_position_rad = output->tracked_position_rad,
        .gear_ratio = output->gear_ratio,
        .direction = output->direction,
    };
    return true;
}

/* 输出反馈由外环发布，温度和快采样新鲜度由监督拍发布。 */
static void read_slow_feedback(const MotorStateMachine *machine, MotorStatus *sample)
{
    const MotorOutputTelemetry *output = machine->drive.output;
    sample->output = output != NULL ? *output : (MotorOutputTelemetry){0};
    uint32_t now_ms = BspSystem_TimeMs();
    sample->output_age_ms =
        output_feedback_age_ms(sample->output.sample_counter, sample->output.sample_ms, now_ms);
    if (sample->output_age_ms > 10U)
    {
        sample->output.flags &= (uint16_t)~3U;
    }
    sample->motor_temperature_valid = motor_temperature_is_fresh(machine, now_ms);
    sample->motor_temperature_c =
        sample->motor_temperature_valid ? machine->drive.motor_temperature->celsius : NAN;
    sample->measurements_valid = machine->fast_samples_fresh;
}

static void read_status_metadata(const MotorStateMachine *machine, MotorStatus *status)
{
    const volatile MotorStateMachine *source = machine;
    const volatile MotorControlState *motor = machine->drive.motor;
    status->state = source->state;
    status->mode = (uint16_t)motor->control_mode;
    status->fault = motor->fault_code;
    status->warnings = 0U;
    status->latched_faults = 0U;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    status->warnings = source->outer_warnings;
    const volatile MotorOuterLoop *outer = source->drive.outer;
    if (status->mode == MOTOR_CONTROL_POSITION && !outer->reset_requested &&
        outer->plan.missed_deadline)
    {
        status->warnings |= MOTOR_WARNING_OUTER_DELAY;
    }
    status->latched_faults = MotorFault_GetProtectionBits(&machine->recovery);
#endif
}

void MotorStateMachine_ReadStatusMetadata(const MotorStateMachine *machine, MotorStatus *status)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    /* 完整快照争用时也要原子观察首因与全部保护来源。 */
    uint32_t mask = BspSystem_EnterCritical();
#endif
    read_status_metadata(machine, status);
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    BspSystem_ExitCritical(mask);
#endif
}

bool MotorStateMachine_ReadStatus(const MotorStateMachine *machine, MotorStatus *status)
{
    const MotorControlState *motor = machine->drive.motor;
    const FocState *foc = machine->drive.foc;
    const EncoderState *encoder = machine->drive.rotor_encoder;
    MotorStatus sample;
    for (unsigned attempt = 0U; attempt < 3U; ++attempt)
    {
        uint32_t outer = machine->outer_ticks;
        uint32_t supervisor = machine->supervisor_ticks;
        BspSystem_MemoryBarrier();
        read_slow_feedback(machine, &sample);

        /* 慢域覆盖整个读取。ADC 只需在快域字段复制期间稳定，允许其抢占慢域读取。 */
        uint32_t fast = machine->fast_sample_ticks;
        BspSystem_MemoryBarrier();
        read_status_metadata(machine, &sample);
        bool encoder_valid = Encoder_IsOnline(encoder);
        sample.position_reference_rad = motor->position_reference_rad;
        sample.position_rad = encoder->mechanical_position_rad;
        sample.speed_reference_rad_s = sample.mode == MOTOR_CONTROL_SPEED
                                           ? motor->speed_target_rad_s
                                           : motor->speed_ramped_rad_s;
        sample.speed_rad_s = encoder->mechanical_velocity_continuous_rad_s;
        sample.bus_voltage_v = foc->bus_voltage_filtered_v;
        sample.bus_current_a = foc->bus_current_filtered_a;
        sample.iq_reference_a = motor->iq_target_a;
        sample.iq_a = foc->current_dq_a.q;
        sample.vq_v = foc->voltage_dq_v.q;
        sample.vd_v = foc->voltage_dq_v.d;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        bool control_sample_valid = control_sample_is_finite(foc);
        if (!isfinite(foc->bus_current_a))
        {
            sample.bus_current_a = NAN;
        }
#else
        bool control_sample_valid = true;
#endif
        BspSystem_MemoryBarrier();
        if (fast != machine->fast_sample_ticks || outer != machine->outer_ticks ||
            supervisor != machine->supervisor_ticks)
        {
            continue;
        }

        bool active = sample.state == MOTOR_STATE_RUNNING && sample.mode != MOTOR_CONTROL_NONE;
        bool position = active && sample.mode == MOTOR_CONTROL_POSITION;
        if (!encoder_valid)
        {
            sample.position_rad = NAN;
            sample.speed_rad_s = NAN;
        }
        if (!position)
        {
            sample.position_reference_rad = NAN;
        }
        if (!position && !(active && sample.mode == MOTOR_CONTROL_SPEED))
        {
            sample.speed_reference_rad_s = NAN;
        }
        if (!active || !control_sample_valid || sample.mode == MOTOR_CONTROL_OPEN_VOLTAGE ||
            sample.mode == MOTOR_CONTROL_VQ)
        {
            sample.iq_reference_a = NAN;
        }
        if (!active || !control_sample_valid)
        {
            sample.iq_a = NAN;
            sample.vq_v = NAN;
            sample.vd_v = NAN;
        }
        *status = sample;
        return true;
    }
    return false;
}
