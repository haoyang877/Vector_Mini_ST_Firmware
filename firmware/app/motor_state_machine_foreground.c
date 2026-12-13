#include "motor_state_machine_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "application_config.h"
#include "axis_config.h"
#include "bsp_system.h"
#include "foc.h"
#include "motor_fault.h"
#include "parameter_values.h"

/* 前台启停/清错请求、目标校验与只读状态/健康快照查询，与实时五态主循环物理分离。 */

enum
{
    TARGET_FIELD_POS = 1U << 0U,
    TARGET_FIELD_SPEED = 1U << 1U,
    TARGET_FIELD_ID = 1U << 2U,
    TARGET_FIELD_IQ = 1U << 3U,
    TARGET_FIELD_VD = 1U << 4U,
    TARGET_FIELD_VQ = 1U << 5U,
    TARGET_FIELD_FREQ = 1U << 6U,
};

static bool dq_magnitude_within_limit(float d, float q, float limit)
{
    return isfinite(limit) && limit > 0.0f && d * d + q * q <= limit * limit;
}

static bool open_loop_frequency_allowed(const MotorConfiguration *configuration, float frequency_hz)
{
    return fabsf(frequency_hz) <=
           MotorConfiguration_OpenLoopLimitHz(configuration, MOTOR_OPEN_LOOP_MAX_ELECTRICAL_HZ);
}

static bool position_target_allowed(const MotorConfiguration *configuration,
                                    bool host_position_unlimited,
                                    float current_rad,
                                    float target_rad)
{
    if (host_position_unlimited)
    {
        return configuration->application.axis_profile_valid && isfinite(current_rad) &&
               isfinite(target_rad);
    }
    return MotorAxisProfile_AllowsPosition(&configuration->application.axis_profile,
                                           configuration->application.axis_profile_valid,
                                           current_rad,
                                           target_rad);
}

/* IDLE → RUNNING：前台登记，外环发布许可，ADC 确认实际启相。 */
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
             ParameterValue_ConfigurationValid(config) &&
             MotorStateMachine_ControlModeQualified(machine, mode) &&
             MotorStateMachine_MeasurementsAllowEnable(machine))
    {
        float position_rad = mode == MOTOR_CONTROL_POSITION
                                 ? Encoder_GetMechPos(machine->drive.rotor_encoder)
                                 : 0.0f;
        if (mode == MOTOR_CONTROL_POSITION &&
            !position_target_allowed(config, host_position_unlimited, position_rad, position_rad))
        {
            result =
                motor->fault_code == MOTOR_FAULT_NONE ? MOTOR_CONTROL_DENIED : MOTOR_CONTROL_FAULT;
        }
        else if (MotorStateMachine_AdvanceSessionEpoch(machine))
        {
            MotorStateMachine_ResetTargetsAndControllers(machine);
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
             MotorStateMachine_Transition(
                 machine, MOTOR_STATE_EVENT_CLEAR, MOTOR_CALIBRATION_RESULT_NONE))
    {
        result = MOTOR_CONTROL_ACCEPTED;
    }
    BspSystem_ExitControlCritical(mask);
    return result;
}

static uint8_t target_nonzero_mask(const MotorTarget *target)
{
    static const uint16_t s_field_offsets[] = {
        offsetof(MotorTarget, position_rad),
        offsetof(MotorTarget, speed_rad_s),
        offsetof(MotorTarget, id_a),
        offsetof(MotorTarget, iq_a),
        offsetof(MotorTarget, vd_v),
        offsetof(MotorTarget, vq_v),
        offsetof(MotorTarget, frequency_hz),
    };
    uint8_t mask = 0U;
    for (unsigned i = 0U; i < sizeof(s_field_offsets) / sizeof(s_field_offsets[0]); ++i)
    {
        float value;
        memcpy(&value, (const uint8_t *)target + s_field_offsets[i], sizeof(value));
        if (value != 0.0f)
        {
            mask |= (uint8_t)(1U << i);
        }
    }
    return mask;
}

static MotorControlResult validate_and_set_mode_target(MotorStateMachine *machine,
                                                       const MotorTarget *target)
{
    static const uint8_t s_allowed_fields[] = {
        [MOTOR_CONTROL_CURRENT] = TARGET_FIELD_IQ,
        [MOTOR_CONTROL_SPEED] = TARGET_FIELD_SPEED,
        [MOTOR_CONTROL_POSITION] = TARGET_FIELD_POS,
        [MOTOR_CONTROL_VQ] = TARGET_FIELD_VQ,
        [MOTOR_CONTROL_OPEN_VOLTAGE] = TARGET_FIELD_VD | TARGET_FIELD_VQ | TARGET_FIELD_FREQ,
        [MOTOR_CONTROL_OPEN_CURRENT] = TARGET_FIELD_ID | TARGET_FIELD_IQ | TARGET_FIELD_FREQ,
    };
    const MotorStateMachineBindings *drive = &machine->drive;
    const MotorConfiguration *configuration = drive->configuration;
    MotorControlState *motor = drive->motor;
    MotorControlMode mode = (MotorControlMode)target->mode;
    uint8_t allowed = (unsigned)mode < sizeof(s_allowed_fields) ? s_allowed_fields[mode] : 0U;
    if (allowed == 0U || (target_nonzero_mask(target) & ~allowed) != 0U)
    {
        return MOTOR_CONTROL_INVALID;
    }

    switch (mode)
    {
    case MOTOR_CONTROL_CURRENT:
    case MOTOR_CONTROL_OPEN_CURRENT:
        if ((mode == MOTOR_CONTROL_OPEN_CURRENT &&
             !open_loop_frequency_allowed(configuration, target->frequency_hz)) ||
            !dq_magnitude_within_limit(
                target->id_a, target->iq_a, configuration->application.current_limit_a))
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->id_target_a = target->id_a;
        motor->iq_target_a = target->iq_a;
        if (mode == MOTOR_CONTROL_OPEN_CURRENT)
        {
            motor->open_loop_frequency_hz = target->frequency_hz;
        }
        return MOTOR_CONTROL_ACCEPTED;

    case MOTOR_CONTROL_VQ:
    case MOTOR_CONTROL_OPEN_VOLTAGE:
        if ((mode == MOTOR_CONTROL_OPEN_VOLTAGE &&
             !open_loop_frequency_allowed(configuration, target->frequency_hz)) ||
            !dq_magnitude_within_limit(
                target->vd_v, target->vq_v, Foc_MaxVoltage(drive->foc->bus_voltage_filtered_v)))
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->vd_target_v = target->vd_v;
        motor->vq_target_v = target->vq_v;
        if (mode == MOTOR_CONTROL_OPEN_VOLTAGE)
        {
            motor->open_loop_frequency_hz = target->frequency_hz;
        }
        return MOTOR_CONTROL_ACCEPTED;

    case MOTOR_CONTROL_SPEED:
    {
        float limit_rad_s = configuration->application.speed_limit_rad_s;
        if (!isfinite(limit_rad_s) || fabsf(target->speed_rad_s) > limit_rad_s)
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->speed_target_rad_s = target->speed_rad_s;
        return MOTOR_CONTROL_ACCEPTED;
    }

    case MOTOR_CONTROL_POSITION:
        if (!position_target_allowed(configuration,
                                     motor->host_position_unlimited,
                                     Encoder_GetMechPos(drive->rotor_encoder),
                                     target->position_rad))
        {
            return MOTOR_CONTROL_OUT_OF_RANGE;
        }
        motor->position_target_rad = target->position_rad;
        return MOTOR_CONTROL_ACCEPTED;

    default:
        return MOTOR_CONTROL_INVALID;
    }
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

static bool motor_temperature_is_fresh(const MotorStateMachine *machine, uint32_t now_ms)
{
    const MotorTemperatureTelemetry *ntc = machine->drive.motor_temperature;
    return ntc != NULL && ntc->valid && isfinite(ntc->celsius) &&
           (uint32_t)(now_ms - ntc->sample_ms) <= 30U;
}

bool MotorStateMachine_MotorTemperatureIsFresh(const MotorStateMachine *machine, uint32_t now_ms)
{
    return motor_temperature_is_fresh(machine, now_ms);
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
            healthy = MotorStateMachine_HasValidAxisSamples(machine);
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
    bool healthy = MotorStateMachine_HasValidAxisSamples(machine) && !machine->epoch_exhausted &&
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
        bool control_sample_valid = MotorStateMachine_ControlSampleIsFinite(foc);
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
