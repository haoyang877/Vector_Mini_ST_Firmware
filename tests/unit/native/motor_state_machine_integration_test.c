/* 五态运行集成：生产状态/请求/维护代码，硬件和叶任务使用有界替身。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "motor_state_machine.h"
#include "motor_control.h"
#include "application_config.h"
#include "motor_fault.h"
#include "motor_sensing.h"
#include "bsp_pwm.h"
#include "bsp_system.h"
#include "control_math.h"
#include "encoder_calibration.h"
#include "motor_axis.h"
#include "app_protocol.h"
#include "../../../firmware/communication/yg_protocol.c"
#include "../../../firmware/communication/yg_protocol_boot.c"

static MotorAxis s_test_axis;
static MotorStateMachine machine;
static MotorOuterLoop outer;
static EncoderCalibrationSession session;
static MotorTemperatureTelemetry motor_temperature;
static ProtocolEndpoint endpoint;
static AppProtocol adapter;
static MotorConfiguration configuration;
static MotorControlState motor;
static FocState foc;
static PiController pi;
static EncoderState encoder;
static SensorlessStartupState startup;
static bool phases_disabled, start_fails, stop_fails, outer_ready;

typedef struct
{
    MotorState state;
    MotorControlMode mode;
    uint32_t fault;
    uint32_t latched_faults;
    uint16_t warnings;
    bool measurements_valid;
    bool motor_temperature_valid;
    float motor_temperature_c;
    float bus_voltage_v;
    float bus_current_a;
    float iq_reference_a;
    float iq_a;
    float vq_v;
    float vd_v;
    float position_rad;
    float speed_rad_s;
    float position_reference_rad;
    float speed_reference_rad_s;
} MotorStatus;

static bool test_read_status(const MotorStateMachine *m, MotorStatus *s)
{
    memset(s, 0, sizeof(*s));
    s->state = m->state;
    s->mode = m->drive.motor->control_mode;
    s->fault = m->drive.motor->fault_code;
    s->measurements_valid = m->fast_samples_fresh;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    s->warnings = m->outer_warnings;
    s->latched_faults = MotorFault_GetProtectionBits(&m->recovery);
#endif
    bool ntc_ok = MotorStateMachine_MotorTemperatureIsFresh(m, BspSystem_TimeMs());
    s->motor_temperature_valid = ntc_ok;
    s->motor_temperature_c = ntc_ok ? m->drive.motor_temperature->celsius : NAN;
    bool ctrl_ok =
        !MOTOR_FIVE_PROTECTIONS_ENABLED || MotorStateMachine_ControlSampleIsFinite(m->drive.foc);
    bool active = s->state == MOTOR_STATE_RUNNING && s->mode != MOTOR_CONTROL_NONE;
    s->bus_voltage_v = m->fast_samples_fresh ? m->drive.foc->bus_voltage_filtered_v : NAN;
    s->bus_current_a = m->fast_samples_fresh && (!MOTOR_FIVE_PROTECTIONS_ENABLED ||
                                                 isfinite(m->drive.foc->bus_current_a))
                           ? m->drive.foc->bus_current_filtered_a
                           : NAN;
    s->iq_reference_a =
        active && ctrl_ok && s->mode != MOTOR_CONTROL_OPEN_VOLTAGE && s->mode != MOTOR_CONTROL_VQ
            ? m->drive.motor->iq_target_a
            : NAN;
    s->iq_a = active && ctrl_ok ? m->drive.foc->current_dq_a.q : NAN;
    s->vq_v = active && ctrl_ok ? m->drive.foc->voltage_dq_v.q : NAN;
    s->vd_v = active && ctrl_ok ? m->drive.foc->voltage_dq_v.d : NAN;
    bool enc_ok = Encoder_IsOnline(m->drive.rotor_encoder);
    s->position_rad =
        m->fast_samples_fresh && enc_ok ? m->drive.rotor_encoder->mechanical_position_rad : NAN;
    s->speed_rad_s = m->fast_samples_fresh && enc_ok
                         ? m->drive.rotor_encoder->mechanical_velocity_continuous_rad_s
                         : NAN;
    return true;
}

static void test_read_status_metadata(const MotorStateMachine *m, MotorStatus *s)
{
    (void)test_read_status(m, s);
}

#define MotorStateMachine_ReadStatus test_read_status
#define MotorStateMachine_ReadStatusMetadata test_read_status_metadata

ParameterStatus MotorAxis_ReadParameter(MotorAxis *a, uint8_t id, uint8_t *vt, uint32_t *v)
{
    (void)a;
    (void)id;
    (void)vt;
    (void)v;
    return PARAMETER_UNSUPPORTED;
}
ParameterStatus MotorAxis_WriteParameter(MotorAxis *a, uint8_t id, uint8_t vt, uint32_t v)
{
    (void)a;
    (void)id;
    (void)vt;
    (void)v;
    return PARAMETER_UNSUPPORTED;
}
ParameterStatus MotorAxis_SaveParameters(MotorAxis *a)
{
    (void)a;
    return PARAMETER_UNSUPPORTED;
}
ParameterStatus MotorAxis_RestoreControlDefaults(MotorAxis *a)
{
    (void)a;
    return PARAMETER_UNSUPPORTED;
}
static unsigned critical_depth, critical_calls, fault_on_enter;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
static unsigned latch_temperature_on_enter, recover_sample_on_enter;
#endif
static unsigned calibration_cancel_count, config_validation_calls, disable_calls;
static bool calibration_resources_released;
static bool complete_calibration_on_power_read;
static uint32_t s_now_ms;

uint32_t BspSystem_TimeMs(void)
{
    return s_now_ms;
}

#if MOTOR_FIVE_PROTECTIONS_ENABLED
static uint32_t s_submillisecond_cycles;

uint32_t BspSystem_CycleCount(void)
{
    return s_now_ms * 180000U + s_submillisecond_cycles;
}
#endif

void EncoderCalibration_Cancel(EncoderCalibrationSession *instance)
{
    (void)instance;
    ++calibration_cancel_count;
    calibration_resources_released = true;
}

bool EncoderCalibration_IsIdle(const EncoderCalibrationSession *instance)
{
    (void)instance;
    return calibration_resources_released;
}

uint32_t BspSystem_EnterCritical(void)
{
    ++critical_calls;
    if (fault_on_enter == critical_calls)
    {
        motor.fault_code = MOTOR_FAULT_OVERCURRENT;
        phases_disabled = true;
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    if (recover_sample_on_enter == critical_calls)
    {
        ++machine.fast_sample_ticks;
    }
    if (latch_temperature_on_enter == critical_calls)
    {
        machine.recovery.dwell[MOTOR_PROTECTION_MOTOR_OVERTEMPERATURE].latched = true;
        machine.recovery.has_temperature_sample = true;
        machine.recovery.last_temperature_ms = s_now_ms;
        MotorFault_Report(&motor, MOTOR_FAULT_MOTOR_OVERTEMPERATURE);
    }
#endif
    return critical_depth++;
}
void BspSystem_ExitCritical(uint32_t saved)
{
    assert(critical_depth == saved + 1U);
    critical_depth = saved;
}
uint32_t BspSystem_EnterControlCritical(void)
{
    return BspSystem_EnterCritical();
}
void BspSystem_ExitControlCritical(uint32_t saved)
{
    BspSystem_ExitCritical(saved);
}
void BspSystem_MemoryBarrier(void)
{
}
bool BspSystem_CompareExchange32(volatile uint32_t *address, uint32_t expected, uint32_t desired)
{
    if (*address != expected)
    {
        return false;
    }
    *address = desired;
    return true;
}
void BspPwm_Enable(void)
{
    if (!start_fails)
    {
        phases_disabled = false;
    }
}
void BspPwm_Disable(void)
{
    ++disable_calls;
    if (!stop_fails)
    {
        phases_disabled = true;
    }
}
bool BspPwm_ArePhasesDisabled(void)
{
    if (complete_calibration_on_power_read)
    {
        complete_calibration_on_power_read = false;
        MotorStateMachine_FinishFastTick(
            &machine, (MotorTaskResult){MOTOR_TASK_COMPLETED, MOTOR_FAULT_NONE}, machine.epoch);
    }
    return phases_disabled;
}
bool Encoder_IsOnline(const EncoderState *state)
{
    return state->has_valid_sample;
}
uint8_t Encoder_GetCalibrationFlag(const EncoderCalibration *calibration)
{
    return calibration->calib_flag;
}
float Encoder_GetMechPos(const EncoderState *state)
{
    return state->mechanical_position_rad;
}
float Encoder_GetMechVel(const EncoderState *state)
{
    return state->mechanical_velocity_rad_s;
}
bool MotorCurrentOffsets_IsValid(const MotorConfiguration *config)
{
    return config->device.phase_a_offset_counts == 2048.0f;
}
bool ParameterValue_ConfigurationValid(const MotorConfiguration *config)
{
    ++config_validation_calls;
    return config->application.axis_profile_valid && config->application.current_limit_a > 0.0f;
}

float Foc_MaxVoltage(float voltage)
{
    return voltage * 0.5f;
}
void Foc_ResetCurrent(FocState *state)
{
    state->current_dq_a.d = 0.0f;
    state->current_dq_a.q = 0.0f;
}
void PiController_Reset(PiController *controller)
{
    controller->integral_output = 0.0f;
}
void SensorlessStartup_Reset(SensorlessStartupState *state)
{
    (void)state;
}
bool MotorOuterLoop_IsReady(const MotorOuterLoop *instance)
{
    (void)instance;
    return outer_ready;
}
void MotorOuterLoop_RequestReset(MotorOuterLoop *instance)
{
    (void)instance;
    outer_ready = false;
}

static bool stop_during_outer, fault_during_outer;
void MotorOuterLoop_SlowTick(MotorOuterLoop *instance,
                             const MotorConfiguration *config,
                             MotorControlState *calculated,
                             PiController *controller,
                             EncoderState *feedback)
{
    (void)instance;
    (void)config;
    (void)controller;
    (void)feedback;
    outer_ready = true;
    calculated->iq_target_a = 0.5f;
    if (stop_during_outer)
    {
        stop_during_outer = false;
        MotorStateMachine_RequestStop(&machine);
    }
    if (fault_during_outer)
    {
        fault_during_outer = false;
        motor.fault_code = MOTOR_FAULT_OVERCURRENT;
        phases_disabled = true;
    }
}
static void tick_machine(MotorStateMachine *m)
{
    MotorStateMachine_FinishFastTick(
        m, (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE}, m->epoch);
    MotorStateMachine_SupervisorTick(m);
    uint32_t outer_epoch = 0U;
    bool allowed = MotorStateMachine_BeginOuterTick(m, &outer_epoch);
    if (allowed)
    {
        MotorOuterLoop_SlowTick(&outer, &configuration, &motor, &pi, &encoder);
    }
    MotorStateMachine_FinishOuterTick(m, allowed, outer_epoch);
    MotorStateMachine_BeginFastTick(m);
    assert(critical_depth == 0U);
}

static void tick(void)
{
    tick_machine(&machine);
}

static void reset(void);

static MotorStateMachine *reset_protocol_axis(void)
{
    reset();
    memset(&s_test_axis, 0, sizeof(s_test_axis));
    static const MotorPowerOutput proto_power = {.enable = BspPwm_Enable,
                                                 .disable = BspPwm_Disable,
                                                 .phases_disabled = BspPwm_ArePhasesDisabled};
    MotorStateMachineBindings bindings = {.configuration = &configuration,
                                          .motor = &motor,
                                          .foc = &foc,
                                          .speed_pi = &pi,
                                          .rotor_encoder = &encoder,
                                          .sensorless_startup = &startup,
                                          .outer = &outer,
                                          .calibration = &session,
                                          .motor_temperature = &motor_temperature,
                                          .power = &proto_power};
    MotorStateMachine_Init(&s_test_axis.state_machine, &bindings);
    memset(&endpoint, 0, sizeof(endpoint));
    assert(Protocol_Init(&endpoint, 1U));
    AppProtocol_Init(&adapter, &endpoint, &s_test_axis);
    tick_machine(&s_test_axis.state_machine);
    return &s_test_axis.state_machine;
}

static void reset(void)
{
    s_now_ms = 0U;
    disable_calls = 0U;
    motor_temperature = (MotorTemperatureTelemetry){.celsius = 25.0f, .valid = true};
    memset(&configuration, 0, sizeof(configuration));
    memset(&motor, 0, sizeof(motor));
    memset(&foc, 0, sizeof(foc));
    memset(&encoder, 0, sizeof(encoder));
    memset(&outer, 0, sizeof(outer));
    configuration.application.axis_profile_valid = true;
    configuration.configuration_confirmed = true;
    configuration.application.current_limit_a = 6.0f;
    configuration.application.speed_limit_rad_s = 20.0f;
    configuration.model.motor_pole_pairs = 7U;
    configuration.device.phase_a_offset_counts = 2048.0f;
    configuration.device.encoder.calib_flag = ENC_CALIB_ALL;
    encoder.has_valid_sample = true;
    foc.bus_voltage_v = foc.bus_voltage_filtered_v = 30.0f;
    phases_disabled = true;
    start_fails = stop_fails = outer_ready = false;
    critical_calls = fault_on_enter = 0U;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    latch_temperature_on_enter = recover_sample_on_enter = 0U;
    s_submillisecond_cycles = 0U;
#endif
    calibration_cancel_count = 0U;
    calibration_resources_released = true;
    static const MotorPowerOutput power = {.enable = BspPwm_Enable,
                                           .disable = BspPwm_Disable,
                                           .phases_disabled = BspPwm_ArePhasesDisabled};
    MotorStateMachineBindings bindings = {.configuration = &configuration,
                                          .motor = &motor,
                                          .foc = &foc,
                                          .speed_pi = &pi,
                                          .rotor_encoder = &encoder,
                                          .sensorless_startup = &startup,
                                          .outer = &outer,
                                          .calibration = &session,
                                          .motor_temperature = &motor_temperature,
                                          .power = &power};
    MotorStateMachine_Init(&machine, &bindings);
    assert(machine.state == MOTOR_STATE_IDLE);
    tick();
}

static void test_control_and_stop(void)
{
    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    assert(machine.state == MOTOR_STATE_IDLE && phases_disabled);
    tick();
    assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
    uint32_t epoch = machine.epoch;
    MotorStateMachine_RequestStop(&machine);
    tick();
    assert(machine.state == MOTOR_STATE_IDLE && phases_disabled);
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_FAILED, MOTOR_FAULT_ENCODER}, epoch);
    tick();
    assert(motor.fault_code == MOTOR_FAULT_NONE);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_SPEED) == MOTOR_CONTROL_ACCEPTED);
    stop_during_outer = true;
    tick();
    assert(phases_disabled && motor.iq_target_a == 0.0f);
}
static void test_fault_snapshot_preserves_all_bits(void)
{
    reset();
    MotorStatus sample;
    assert(MotorStateMachine_ReadStatus(&machine, &sample));
    assert(sample.state == MOTOR_STATE_IDLE && sample.fault == MOTOR_FAULT_NONE &&
           sample.mode == MOTOR_CONTROL_NONE);
    const uint32_t faults[] = {MOTOR_FAULT_BUS_OVERCURRENT,
                               MOTOR_FAULT_MOTOR_OVERTEMPERATURE,
                               MOTOR_FAULT_CALIBRATION_OVERSPEED,
                               UINT32_C(0x20000000),
                               UINT32_MAX};
    for (unsigned i = 0U; i < sizeof(faults) / sizeof(faults[0]); ++i)
    {
        motor.fault_code = faults[i];
        MotorStateMachine_ReadStatusMetadata(&machine, &sample);
        assert(sample.fault == faults[i]);
        assert(MotorStateMachine_ReadStatus(&machine, &sample));
        assert(sample.fault == faults[i]);
    }
    motor.fault_code = MOTOR_FAULT_NONE;
}

static void test_outer_dispatch_warning_only(void)
{
    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    tick();
    machine.outer_warnings = MOTOR_WARNING_OUTER_DELAY;
    for (unsigned i = 0U; i < 8U; ++i)
    {
        tick();
        MotorStatus status;
        assert(MotorStateMachine_ReadStatus(&machine, &status));
        assert(((status.warnings & MOTOR_WARNING_OUTER_DELAY) != 0U) ==
               MOTOR_FIVE_PROTECTIONS_ENABLED);
        assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
        assert(status.fault == MOTOR_FAULT_NONE && status.latched_faults == 0U);
    }
}

static void test_faults_and_safety(void)
{
    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    start_fails = true;
    tick();
    tick();
    if (MOTOR_FIVE_PROTECTIONS_ENABLED)
    {
        assert(machine.state == MOTOR_STATE_RUNNING && phases_disabled);
        uint32_t disables_before = disable_calls;
        MotorStateMachine_RequestStop(&machine);
        MotorStateMachine_BeginFastTick(&machine);
        assert(disable_calls > disables_before);
        tick();
    }
    else
    {
        assert(machine.state == MOTOR_STATE_IDLE && phases_disabled && !machine.start_pending);
        assert(motor.fault_code == MOTOR_FAULT_NONE);
    }
    start_fails = false;
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_ACCEPTED);
    assert(machine.state == MOTOR_STATE_IDLE && motor.control_mode == MOTOR_CONTROL_NONE);
    assert(phases_disabled);

    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    tick();
    stop_fails = true;
    MotorStateMachine_RequestStop(&machine);
    tick();
    assert(machine.state == MOTOR_STATE_IDLE && motor.fault_code == MOTOR_FAULT_NONE &&
           !MotorStateMachine_ArePhasesDisabled(&machine));
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) == MOTOR_CONTROL_DENIED);
    assert(MotorStateMachine_RequestFaultClear(&machine) != MOTOR_CONTROL_ACCEPTED);
    if (!MOTOR_FIVE_PROTECTIONS_ENABLED)
    {
        stop_fails = false;
        tick();
        assert(MotorStateMachine_ArePhasesDisabled(&machine));
    }

    reset();
    configuration.device.phase_a_offset_counts = 0.0f;
    tick();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) !=
           MOTOR_CONTROL_ACCEPTED);
    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    foc.bus_voltage_filtered_v = NAN;
    tick();
    if (MOTOR_FIVE_PROTECTIONS_ENABLED)
    {
        assert(phases_disabled && machine.start_pending && motor.fault_code == MOTOR_FAULT_NONE);
        foc.bus_voltage_filtered_v = 37.0f;
        tick();
        assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
    }
    else
    {
        assert(phases_disabled && machine.state == MOTOR_STATE_IDLE && !machine.start_pending);
        assert(motor.fault_code == MOTOR_FAULT_NONE);
    }

    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    tick();
    configuration.configuration_confirmed = false;
    tick();
    assert(phases_disabled && machine.state == MOTOR_STATE_IDLE);
    assert(motor.control_mode == MOTOR_CONTROL_NONE && motor.fault_code == MOTOR_FAULT_NONE);

    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    tick();
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_FAILED, MOTOR_FAULT_OVERCURRENT}, machine.epoch);
    assert(phases_disabled);
    tick();
    assert(machine.state == MOTOR_STATE_FAULT);
}

#if MOTOR_FIVE_PROTECTIONS_ENABLED
static void test_at32_warnings_and_clear_interlock(void)
{
    reset();
    motor_temperature.valid = false;
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) == MOTOR_CONTROL_DENIED);
    motor_temperature.valid = true;
    motor_temperature.sample_ms = UINT32_MAX - 30U;
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) == MOTOR_CONTROL_DENIED);
    motor_temperature.sample_ms = s_now_ms;
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    foc.bus_voltage_filtered_v = 38.01f;
    tick();
    assert(machine.start_pending && machine.phase_enable_epoch == machine.epoch && phases_disabled);
    foc.bus_voltage_filtered_v = 23.0f;
    tick();
    assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);

    MotorStatus sample;
    motor_temperature.valid = false;
    machine.outer_warnings = MOTOR_WARNING_OUTER_DELAY;
    foc.phase_current_a.b = NAN;
    /* 电气样本无效仅使派生量不可用。 */
    assert(MotorStateMachine_ReadStatus(&machine, &sample));
    assert(sample.warnings == MOTOR_WARNING_OUTER_DELAY);
    assert(sample.measurements_valid && isnan(sample.iq_a) && isnan(sample.iq_reference_a) &&
           isnan(sample.vq_v) && isnan(sample.vd_v));
    MotorStateMachine_SupervisorTick(&machine);
    assert(MotorStateMachine_ReadStatus(&machine, &sample));
    assert(sample.warnings == MOTOR_WARNING_OUTER_DELAY);
    assert(sample.fault == MOTOR_FAULT_NONE && !sample.measurements_valid && !phases_disabled);
    foc.phase_current_a.b = 1.0f;
    tick();
    assert(MotorStateMachine_ReadStatus(&machine, &sample));
    assert(sample.warnings == MOTOR_WARNING_OUTER_DELAY);
    assert(sample.measurements_valid && sample.fault == MOTOR_FAULT_NONE);

    unsigned before = disable_calls;
    phases_disabled = true;
    MotorFault_Report(&motor, MOTOR_FAULT_CAN_DISCONNECTED);
    MotorStateMachine_BeginFastTick(&machine);
    assert(disable_calls > before);
    tick();
    assert(machine.state == MOTOR_STATE_FAULT && phases_disabled);
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_DENIED);
    motor_temperature = (MotorTemperatureTelemetry){.celsius = 25.0f, .valid = true};
    /* 注入全屏蔽复核前的实际新故障，旧清错不得覆盖。 */
    fault_on_enter = critical_calls + 2U;
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_DENIED);
    assert(machine.state == MOTOR_STATE_FAULT && motor.fault_code == MOTOR_FAULT_OVERCURRENT);

    reset();
    MotorFault_Report(&motor, MOTOR_FAULT_ENCODER);
    tick();
    /* 新来源已锁存，首因仍相同，清错必须复核来源位图。 */
    latch_temperature_on_enter = critical_calls + 2U;
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_DENIED);
    assert(machine.state == MOTOR_STATE_FAULT && motor.fault_code == MOTOR_FAULT_ENCODER);
    assert(MotorFault_GetProtectionBits(&machine.recovery) == MOTOR_FAULT_MOTOR_OVERTEMPERATURE);
}

static void runtime_tick_at(uint32_t time_us, bool fast_advanced)
{
    s_now_ms = time_us / 1000U;
    s_submillisecond_cycles = (time_us % 1000U) * 180U;
    if (fast_advanced)
    {
        tick();
    }
    else
    {
        MotorStateMachine_SupervisorTick(&machine);
    }
}

static void begin_runtime_test(MotorControlMode mode)
{
    reset();
    assert(MotorStateMachine_RequestStart(&machine, mode) == MOTOR_CONTROL_ACCEPTED);
    tick();
    assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
}

static void test_at32_overtemperature_first_fault_and_clear(void)
{
    begin_runtime_test(MOTOR_CONTROL_CURRENT);
    uint32_t sample_ms = 0U;
    const float temperatures[] = {85.01f, 80.0f};
    for (unsigned phase = 0U; phase < sizeof(temperatures) / sizeof(temperatures[0]); ++phase)
    {
        for (unsigned i = 0U; i <= 500U; ++i)
        {
            sample_ms += 10U;
            motor_temperature = (MotorTemperatureTelemetry){
                .celsius = temperatures[phase], .sample_ms = sample_ms, .valid = true};
            const MotorProtectionSample sample = {
                .kind = MOTOR_PROTECTION_SAMPLE_TEMPERATURE,
                .value.temperature = {.celsius = temperatures[phase], .time_ms = sample_ms}};
            assert(MotorFault_Update(&machine.recovery, &motor, &sample) ==
                   (phase == 0U && i == 500U));
            runtime_tick_at(sample_ms * 1000U, true);
            if (phase == 1U && i == 499U)
            {
                assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_DENIED);
            }
        }
        MotorStatus status;
        assert(MotorStateMachine_ReadStatus(&machine, &status));
        assert(status.state == MOTOR_STATE_FAULT && phases_disabled);
        assert(status.fault == MOTOR_FAULT_MOTOR_OVERTEMPERATURE);
        assert(status.latched_faults == MOTOR_FAULT_MOTOR_OVERTEMPERATURE);
        if (phase == 0U)
        {
            assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_DENIED);
        }
    }
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_ACCEPTED);
    MotorStatus status;
    assert(MotorStateMachine_ReadStatus(&machine, &status));
    assert(status.state == MOTOR_STATE_IDLE && status.mode == MOTOR_CONTROL_NONE &&
           phases_disabled);
    assert(status.fault == MOTOR_FAULT_NONE && status.latched_faults == 0U);
}

static void test_at32_missing_samples_preserve_safety_gates(void)
{
    begin_runtime_test(MOTOR_CONTROL_CURRENT);
    uint32_t fast_before = machine.fast_sample_ticks;
    for (uint32_t time_us = 500U; time_us <= 3500U; time_us += 500U)
    {
        runtime_tick_at(time_us, false);
        MotorStatus status;
        assert(MotorStateMachine_ReadStatus(&machine, &status));
        assert(machine.fast_sample_ticks == fast_before && !status.measurements_valid);
        assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
        assert(status.warnings == 0U && status.fault == MOTOR_FAULT_NONE &&
               status.latched_faults == 0U);
    }
    uint32_t boot_progress;
    assert(!MotorStateMachine_ReadBootHealth(&machine, &boot_progress));
    runtime_tick_at(4000U, true);
    assert(MotorStateMachine_ReadBootHealth(&machine, &boot_progress));

    MotorFault_Report(&motor, MOTOR_FAULT_CAN_DISCONNECTED);
    runtime_tick_at(4500U, false);
    assert(machine.state == MOTOR_STATE_FAULT && phases_disabled);
    assert(motor.fault_code == MOTOR_FAULT_CAN_DISCONNECTED);
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_DENIED);
    runtime_tick_at(5000U, true);
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_ACCEPTED);
    assert(machine.state == MOTOR_STATE_IDLE && phases_disabled);
    runtime_tick_at(5500U, false);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) == MOTOR_CONTROL_DENIED);
    runtime_tick_at(6000U, true);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    runtime_tick_at(6500U, true);
    assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
}

static void test_at32_nonfinite_samples_hide_telemetry(void)
{
    begin_runtime_test(MOTOR_CONTROL_CURRENT);
    foc.phase_current_a.b = NAN;
    foc.bus_current_a = NAN;
    foc.bus_current_filtered_a = 4.0f;
    for (uint32_t time_us = 500U; time_us <= 3500U; time_us += 500U)
    {
        runtime_tick_at(time_us, true);
        MotorStatus status;
        assert(MotorStateMachine_ReadStatus(&machine, &status));
        assert(status.warnings == 0U && status.fault == MOTOR_FAULT_NONE &&
               status.latched_faults == 0U);
        assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
        assert(isnan(status.iq_a) && isnan(status.vq_v) && isnan(status.bus_current_a));
    }
}

static void test_at32_position_plan_deadline(void)
{
    /* O(1) 实时 OTG 已移除前台异步规划队列，位置运行不再产生规划截止告警。 */
    begin_runtime_test(MOTOR_CONTROL_POSITION);
    for (uint32_t time_us = 500U; time_us <= 4500U; time_us += 500U)
    {
        runtime_tick_at(time_us, true);
        MotorStatus status;
        assert(MotorStateMachine_ReadStatus(&machine, &status));
        assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
        assert(status.fault == MOTOR_FAULT_NONE && status.latched_faults == 0U);
        assert((status.warnings & MOTOR_WARNING_OUTER_DELAY) == 0U);
    }
}

static void test_at32_missing_ntc_preserves_telemetry_and_gates(void)
{
    begin_runtime_test(MOTOR_CONTROL_CURRENT);
    motor_temperature.valid = false;
    for (uint32_t time_us = 500U; time_us <= 70000U; time_us += 500U)
    {
        runtime_tick_at(time_us, true);
        MotorStatus status;
        assert(MotorStateMachine_ReadStatus(&machine, &status));
        assert(status.warnings == 0U && status.fault == MOTOR_FAULT_NONE &&
               status.latched_faults == 0U);
        assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
        assert(!status.motor_temperature_valid && isnan(status.motor_temperature_c));
        if (time_us == 35000U)
        {
            /* 旧的有限温度超过有效期也只撤销遥测资格。 */
            motor_temperature =
                (MotorTemperatureTelemetry){.celsius = 25.0f, .sample_ms = 0U, .valid = true};
        }
    }
    MotorFault_Report(&motor, MOTOR_FAULT_CAN_DISCONNECTED);
    runtime_tick_at(70500U, true);
    assert(machine.state == MOTOR_STATE_FAULT && phases_disabled);
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_DENIED);
    motor_temperature.sample_ms = s_now_ms;
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_ACCEPTED);
    assert(machine.state == MOTOR_STATE_IDLE && phases_disabled);

    runtime_tick_at(101000U, true);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) == MOTOR_CONTROL_DENIED);
}

static void test_at32_adc_recovers_before_supervisor_snapshot(void)
{
    begin_runtime_test(MOTOR_CONTROL_CURRENT);
    runtime_tick_at(500U, false);
    runtime_tick_at(1000U, false);
    assert(!machine.fast_samples_fresh);
    assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);

    /* 在监督获得全屏蔽的入口，模拟 ADC 完成此次恢复采样。 */
    recover_sample_on_enter = critical_calls + 1U;
    runtime_tick_at(1500U, false);
    assert(machine.fast_samples_fresh);
    assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
    assert(motor.fault_code == MOTOR_FAULT_NONE &&
           MotorFault_GetProtectionBits(&machine.recovery) == 0U);
}

static void test_at32_stopped_sampling_breaks_electrical_continuity(void)
{
    reset();
    foc.bus_voltage_filtered_v = 39.0f;
    const MotorProtectionSample sample = {
        .kind = MOTOR_PROTECTION_SAMPLE_ELECTRICAL,
        .value.electrical = {.foc = &foc, .cycles = BspSystem_CycleCount()}};
    assert(!MotorFault_Update(&machine.recovery, &motor, &sample));
    assert(machine.recovery.has_electrical_sample &&
           machine.recovery.dwell[MOTOR_PROTECTION_OVERVOLTAGE].timing);
    runtime_tick_at(500U, false);
    assert(!machine.recovery.has_electrical_sample &&
           !machine.recovery.dwell[MOTOR_PROTECTION_OVERVOLTAGE].timing);
    assert(machine.state == MOTOR_STATE_IDLE && motor.fault_code == MOTOR_FAULT_NONE);
}
#endif

static void test_runtime_and_boot_health(void)
{
    MotorRuntimeProgress progress;
    uint32_t supervisor_ticks;
    reset();
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress));
    assert(progress.fast_ticks == machine.fast_sample_ticks &&
           progress.supervisor_ticks == machine.supervisor_ticks &&
           progress.outer_ticks == machine.outer_ticks);
    assert(MotorStateMachine_ReadBootHealth(&machine, &supervisor_ticks));
    assert(supervisor_ticks == machine.supervisor_ticks);
    assert(!MotorStateMachine_ReadRuntimeHealth(&machine, NULL));
    assert(!MotorStateMachine_ReadBootHealth(&machine, NULL));

    /* 上电早期过压中止零偏后，可靠关相仍可保持诊断，但不能确认新镜像或启动。 */
    configuration.device.phase_a_offset_counts = NAN;
    foc.phase_current_a.a = NAN;
    motor.fault_code = MOTOR_FAULT_OVERVOLTAGE;
    tick();
    assert(machine.state == MOTOR_STATE_FAULT && phases_disabled);
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress));
    assert(!MotorStateMachine_ReadBootHealth(&machine, &supervisor_ticks));
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) !=
           MOTOR_CONTROL_ACCEPTED);
    assert(MotorStateMachine_RequestFaultClear(&machine) != MOTOR_CONTROL_ACCEPTED);

    const MotorFaultCode recoverable_faults[] = {MOTOR_FAULT_OVERVOLTAGE,
                                                 MOTOR_FAULT_UNDERVOLTAGE,
                                                 MOTOR_FAULT_OVERCURRENT,
                                                 MOTOR_FAULT_ENCODER};
    for (unsigned i = 0U; i < sizeof(recoverable_faults) / sizeof(recoverable_faults[0]); ++i)
    {
        reset();
        motor.fault_code = recoverable_faults[i];
        tick();
        assert(machine.state == MOTOR_STATE_FAULT && phases_disabled);
        assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress));
        assert(!MotorStateMachine_ReadBootHealth(&machine, &supervisor_ticks));
        phases_disabled = false;
        assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress) ==
               MOTOR_FIVE_PROTECTIONS_ENABLED);
        phases_disabled = true;
    }

    reset();
    /* 故障事件尚未转成 FAULT 时，也必须实际关相。 */
    motor.fault_code = MOTOR_FAULT_OVERVOLTAGE;
    phases_disabled = false;
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress) ==
           MOTOR_FIVE_PROTECTIONS_ENABLED);
    assert(!MotorStateMachine_ReadBootHealth(&machine, &supervisor_ticks));
    phases_disabled = true;
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress));
    motor.fault_code = MOTOR_FAULT_NONE;
    machine.state = MOTOR_STATE_FAULT;
    assert(!MotorStateMachine_ReadBootHealth(&machine, &supervisor_ticks));

    reset();
    phases_disabled = false;
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress) ==
           MOTOR_FIVE_PROTECTIONS_ENABLED);
    machine.state = MOTOR_STATE_SELF_TEST;
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress) ==
           MOTOR_FIVE_PROTECTIONS_ENABLED);
    phases_disabled = true;
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress));
    machine.state = (MotorState)99;
    assert(!MotorStateMachine_ReadRuntimeHealth(&machine, &progress));
    machine.state = (MotorState)-1;
    assert(!MotorStateMachine_ReadRuntimeHealth(&machine, &progress));

    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    tick();
    assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress));
    foc.phase_current_a.a = NAN;
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress) ==
           MOTOR_FIVE_PROTECTIONS_ENABLED);
    assert(!MotorStateMachine_ReadBootHealth(&machine, &supervisor_ticks));
    motor.fault_code = MOTOR_FAULT_OVERCURRENT;
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress) ==
           MOTOR_FIVE_PROTECTIONS_ENABLED);
    phases_disabled = true;
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress));

    reset();
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_MECHANICAL_ZERO) ==
           MOTOR_CONTROL_ACCEPTED);
    assert(machine.state == MOTOR_STATE_CALIBRATION);
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress));
    configuration.device.phase_a_offset_counts = NAN;
    assert(MotorStateMachine_ReadRuntimeHealth(&machine, &progress) ==
           MOTOR_FIVE_PROTECTIONS_ENABLED);
}

static void test_commit_preemption_and_stop(void)
{
    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_SPEED) == MOTOR_CONTROL_ACCEPTED);
    tick();
    fault_during_outer = true;
    tick();
    assert(phases_disabled && motor.iq_target_a == 0.0f);
    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    tick();
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_STOP_REQUESTED, MOTOR_FAULT_NONE}, machine.epoch);
    tick();
    assert(phases_disabled && machine.state == MOTOR_STATE_IDLE);
    assert(MotorStateMachine_LockStartsAndRequestStop(&machine));
    tick();
    assert(MotorStateMachine_IsStopped(&machine));
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_MECHANICAL_ZERO) ==
           MOTOR_CONTROL_BUSY);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) == MOTOR_CONTROL_BUSY);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) !=
           MOTOR_CONTROL_ACCEPTED);
}

static void test_direct_control_updates(void)
{
    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_OPEN_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    tick();
    MotorTarget target = {
        .mode = MOTOR_CONTROL_OPEN_CURRENT, .id_a = 1.0f, .iq_a = -1.0f, .frequency_hz = -20.0f};
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_ACCEPTED);
    assert(motor.id_target_a == 1.0f && motor.iq_target_a == -1.0f &&
           motor.open_loop_frequency_hz == -20.0f);
    target.id_a = 0.5f;
    target.iq_a = 0.25f;
    target.frequency_hz = 10.0f;
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_ACCEPTED);
    assert(motor.id_target_a == 0.5f && motor.iq_target_a == 0.25f &&
           motor.open_loop_frequency_hz == 10.0f);
    MotorStateMachine_RequestStop(&machine);
    MotorStateMachine_BeginFastTick(&machine);
    assert(phases_disabled);
    tick();
    assert(motor.iq_target_a == 0.0f && motor.open_loop_frequency_hz == 0.0f);

    reset();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_SPEED) == MOTOR_CONTROL_ACCEPTED);
    uint32_t outer_epoch = 0U;
    assert(MotorStateMachine_BeginOuterTick(&machine, &outer_epoch));
    MotorOuterLoop_SlowTick(&outer, &configuration, &motor, &pi, &encoder);
    motor.iq_target_a = 5.0f;
    pi.integral_output = 4.0f;
    MotorStateMachine_FinishOuterTick(&machine, true, outer_epoch);
    assert(motor.iq_target_a == 5.0f && pi.integral_output == 4.0f);
    assert(phases_disabled && machine.state == MOTOR_STATE_IDLE);
    MotorStateMachine_FinishOuterTick(&machine, true, outer_epoch);
    MotorStateMachine_BeginFastTick(&machine);
    MotorStateMachine_BeginFastTick(&machine);
    assert(!phases_disabled && machine.state == MOTOR_STATE_RUNNING &&
           motor.fault_code == MOTOR_FAULT_NONE);
    motor.fault_code = MOTOR_FAULT_OVERCURRENT;
    MotorStateMachine_BeginFastTick(&machine);
    assert(phases_disabled && machine.phase_enable_epoch == 0U);
    tick();
    assert(machine.state == MOTOR_STATE_FAULT && motor.iq_target_a == 0.0f &&
           pi.integral_output == 0.0f);
}

static void test_calibration_completes_to_idle(void)
{
    reset();
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_NONE) ==
           MOTOR_CONTROL_INVALID);
    assert(MotorStateMachine_RequestCalibration(&machine, (MotorCalibrationType)99) ==
           MOTOR_CONTROL_INVALID);
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_MECHANICAL_ZERO) ==
           MOTOR_CONTROL_ACCEPTED);
    uint32_t calibration_epoch = machine.epoch;
    assert(machine.state == MOTOR_STATE_CALIBRATION && phases_disabled);
    assert(MotorStateMachine_IsCalibrationRunnable(&machine));
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) !=
           MOTOR_CONTROL_ACCEPTED);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) !=
           MOTOR_CONTROL_ACCEPTED);
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_COMPLETED, MOTOR_FAULT_NONE}, calibration_epoch);
    assert(!MotorStateMachine_IsCalibrationRunnable(&machine));
    tick();
    assert(machine.state == MOTOR_STATE_CALIBRATION && phases_disabled);
    uint32_t mask = BspSystem_EnterCritical();
    MotorStateMachine_CompleteCalibrationPublication(&machine, calibration_epoch, true);
    BspSystem_ExitCritical(mask);
    tick();
    assert(machine.state == MOTOR_STATE_IDLE && phases_disabled);
    assert(MotorStateMachine_GetCalibrationType(&machine) == MOTOR_CALIBRATION_NONE);
    assert(machine.epoch != calibration_epoch);
    assert(calibration_cancel_count == 1U);

    reset();
    configuration.device.encoder.calib_flag = ENC_CALIB_LINEARIZED;
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_ELECTRICAL_ZERO) ==
           MOTOR_CONTROL_ACCEPTED);
    assert(phases_disabled && !MotorStateMachine_IsCalibrationRunnable(&machine));
    MotorStateMachine_BeginFastTick(&machine);
    assert(!phases_disabled && machine.state == MOTOR_STATE_CALIBRATION);
    calibration_epoch = machine.epoch;
    /* 监督读取功率时 ADC 抢占，完成标定并关相，随后监督应接受新的交接阶段。 */
    if (MOTOR_FIVE_PROTECTIONS_ENABLED)
    {
        MotorStateMachine_FinishFastTick(
            &machine, (MotorTaskResult){MOTOR_TASK_COMPLETED, MOTOR_FAULT_NONE}, calibration_epoch);
    }
    else
    {
        complete_calibration_on_power_read = true;
    }
    ++machine.fast_sample_ticks;
    MotorStateMachine_SupervisorTick(&machine);
    assert(!complete_calibration_on_power_read && motor.fault_code == MOTOR_FAULT_NONE);
    assert(phases_disabled &&
           machine.calibration_handoff == MOTOR_CALIBRATION_AWAITING_PUBLICATION);
    tick();
    assert(machine.state == MOTOR_STATE_CALIBRATION);
    mask = BspSystem_EnterCritical();
    MotorStateMachine_CompleteCalibrationPublication(&machine, calibration_epoch, true);
    BspSystem_ExitCritical(mask);
    tick();
    assert(machine.state == MOTOR_STATE_IDLE);
}

static void test_calibration_stop_fault_and_late_result(void)
{
    reset();
    encoder.has_valid_sample = false;
    assert(MotorStateMachine_RequestCalibration(
               &machine, MOTOR_CALIBRATION_ENCODER_LINEARIZATION) == MOTOR_CONTROL_DENIED);
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_ELECTRICAL_ZERO) ==
           MOTOR_CONTROL_DENIED);
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_MECHANICAL_ZERO) ==
           MOTOR_CONTROL_DENIED);
    assert(machine.state == MOTOR_STATE_IDLE && phases_disabled);

    reset();
    configuration.device.encoder.calib_flag = 0U;
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_ELECTRICAL_ZERO) ==
           MOTOR_CONTROL_DENIED);
    assert(MotorStateMachine_RequestCalibration(
               &machine, MOTOR_CALIBRATION_ENCODER_LINEARIZATION) == MOTOR_CONTROL_ACCEPTED);
    uint32_t cancelled_epoch = machine.epoch;
    MotorStateMachine_BeginFastTick(&machine);
    MotorStateMachine_RequestStop(&machine);
    assert(machine.stop_pending && machine.phase_enable_epoch == 0U);
    tick();
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_COMPLETED, MOTOR_FAULT_NONE}, cancelled_epoch);
    tick();
    assert(phases_disabled && machine.state == MOTOR_STATE_IDLE);
    assert(MotorStateMachine_GetCalibrationType(&machine) == MOTOR_CALIBRATION_NONE);

    reset();
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_ELECTRICAL_ZERO) ==
           MOTOR_CONTROL_ACCEPTED);
    MotorStateMachine_BeginFastTick(&machine);
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_FAILED, MOTOR_FAULT_ENCODER}, machine.epoch);
    assert(phases_disabled);
    tick();
    assert(machine.state == MOTOR_STATE_FAULT);
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_ACCEPTED);
    assert(machine.state == MOTOR_STATE_IDLE);

    reset();
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_ELECTRICAL_ZERO) ==
           MOTOR_CONTROL_ACCEPTED);
    MotorStateMachine_BeginFastTick(&machine);
    stop_fails = true;
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_COMPLETED, MOTOR_FAULT_NONE}, machine.epoch);
    if (MOTOR_FIVE_PROTECTIONS_ENABLED)
    {
        assert(motor.fault_code == MOTOR_FAULT_NONE && !phases_disabled);
        assert(machine.calibration_handoff == MOTOR_CALIBRATION_AWAITING_PUBLICATION);
        tick();
        assert(machine.state == MOTOR_STATE_CALIBRATION);
    }
    else
    {
        assert(motor.fault_code == MOTOR_FAULT_NONE);
        assert(machine.calibration_result == MOTOR_CALIBRATION_RESULT_FAILED);
        assert(machine.calibration_failure == MOTOR_FAULT_NONE);
        assert(machine.calibration_handoff == MOTOR_CALIBRATION_NO_HANDOFF);
        stop_fails = false;
        tick();
        assert(machine.state == MOTOR_STATE_IDLE && phases_disabled);
    }
}

static void test_linearization_waits_for_publication(void)
{
    reset();
    assert(MotorStateMachine_RequestCalibration(
               &machine, MOTOR_CALIBRATION_ENCODER_LINEARIZATION) == MOTOR_CONTROL_ACCEPTED);
    MotorStateMachine_BeginFastTick(&machine);
    uint32_t calibration_epoch = machine.epoch;
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_FINALIZE, MOTOR_FAULT_NONE}, calibration_epoch);
    tick();
    assert(phases_disabled && machine.state == MOTOR_STATE_CALIBRATION);
    assert(!MotorStateMachine_IsCalibrationRunnable(&machine));
    uint32_t publication_epoch;
    uint32_t interrupt_mask = BspSystem_EnterCritical();
    assert(MotorStateMachine_ReadPendingCalibrationPublication(&machine, &publication_epoch));
    assert(publication_epoch == calibration_epoch);
    MotorStateMachine_CompleteCalibrationPublication(&machine, calibration_epoch + 1U, true);
    assert(MotorStateMachine_ReadPendingCalibrationPublication(&machine, &publication_epoch));
    MotorStateMachine_CompleteCalibrationPublication(&machine, calibration_epoch, true);
    BspSystem_ExitCritical(interrupt_mask);
    tick();
    assert(machine.state == MOTOR_STATE_IDLE);

    reset();
    assert(MotorStateMachine_RequestCalibration(
               &machine, MOTOR_CALIBRATION_ENCODER_LINEARIZATION) == MOTOR_CONTROL_ACCEPTED);
    MotorStateMachine_BeginFastTick(&machine);
    calibration_epoch = machine.epoch;
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_FINALIZE, MOTOR_FAULT_NONE}, calibration_epoch);
    interrupt_mask = BspSystem_EnterCritical();
    MotorStateMachine_CompleteCalibrationPublication(&machine, calibration_epoch, false);
    BspSystem_ExitCritical(interrupt_mask);
    tick();
    assert(machine.state == MOTOR_STATE_FAULT && phases_disabled);

    reset();
    assert(MotorStateMachine_RequestCalibration(
               &machine, MOTOR_CALIBRATION_ENCODER_LINEARIZATION) == MOTOR_CONTROL_ACCEPTED);
    MotorStateMachine_BeginFastTick(&machine);
    calibration_epoch = machine.epoch;
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_FINALIZE, MOTOR_FAULT_NONE}, calibration_epoch);
    MotorStateMachine_RequestStop(&machine);
    assert(machine.stop_pending && machine.phase_enable_epoch == 0U);
    interrupt_mask = BspSystem_EnterCritical();
    assert(!MotorStateMachine_ReadPendingCalibrationPublication(&machine, &publication_epoch));
    MotorStateMachine_CompleteCalibrationPublication(&machine, calibration_epoch, true);
    BspSystem_ExitCritical(interrupt_mask);
    tick();
    assert(machine.state == MOTOR_STATE_IDLE);
}

/* 阶段切换只排队；实际启相仍拒绝 STOP、故障和无效 LUT。 */
static void test_joint_zero_rechecks_power(void)
{
    static const MotorAxisPreset pitch = {
        .joint = MOTOR_JOINT_PITCH, .gear_ratio = YQ_JOINT_GEAR_RATIO, .has_linear_hall = true};
    for (unsigned condition = 0; condition < 4; ++condition)
    {
        reset();
        assert(MotorStateMachine_RequestCalibration(
                   &machine, MOTOR_CALIBRATION_ENCODER_LINEARIZATION) == MOTOR_CONTROL_ACCEPTED);
        MotorStateMachine_BeginFastTick(&machine);
        MotorStateMachine_FinishFastTick(
            &machine, (MotorTaskResult){MOTOR_TASK_FINALIZE, MOTOR_FAULT_NONE}, machine.epoch);
        configuration.preset = &pitch;
        configuration.device.encoder.calib_flag = ENC_CALIB_LINEARIZED;
        uint32_t mask = BspSystem_EnterCritical(), epoch;
        assert(MotorStateMachine_ReadPendingCalibrationPublication(&machine, &epoch));
        MotorStateMachine_ContinueElectricalZero(&machine);
        BspSystem_ExitCritical(mask);
        assert(phases_disabled);
        if (condition == 1)
        {
            MotorStateMachine_RequestStop(&machine);
            assert(machine.stop_pending && machine.phase_enable_epoch == 0U);
        }
        if (condition == 2)
        {
            motor.fault_code = MOTOR_FAULT_ENCODER;
        }
        if (condition == 3)
        {
            configuration.device.encoder.calib_flag = 0;
        }
        MotorStateMachine_BeginFastTick(&machine);
        assert(phases_disabled == (condition != 0));
    }
}

static void test_calibration_communication_to_idle(void)
{
    const uint8_t kinds[] = {PROTOCOL_CALIB_KIND_ENCODER_LUT,
                             PROTOCOL_CALIB_KIND_ELECTRICAL_ZERO,
                             PROTOCOL_CALIB_KIND_MECHANICAL_ZERO};
    const MotorCalibrationType types[] = {MOTOR_CALIBRATION_ENCODER_LINEARIZATION,
                                          MOTOR_CALIBRATION_ELECTRICAL_ZERO,
                                          MOTOR_CALIBRATION_MECHANICAL_ZERO};
    for (unsigned index = 0U; index < 3U; ++index)
    {
        MotorStateMachine *sm = reset_protocol_axis();
        uint8_t payload[2] = {PROTOCOL_CALIB_OP_START, kinds[index]};
        yg_protocol_message_t req = {.version = YG_PROTOCOL_VERSION,
                                     .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     .source_node = PROTOCOL_MASTER_ID,
                                     .destination_node = 1U,
                                     .message_type = PROTOCOL_CALIBRATION,
                                     .sequence = (uint16_t)(index + 1U),
                                     .payload_length = sizeof(payload),
                                     .payload = payload};
        ProtocolResponse reply = {0};
        assert(endpoint.app_handler(endpoint.app_context, &req, &reply) == YG_PROTOCOL_OK);
        assert(reply.length == 8U);
        assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_ACCEPTED);
        assert(reply.data[4] == (uint8_t)types[index]);
        assert(reply.data[5] == (uint8_t)MOTOR_CALIBRATION_RESULT_RUNNING);
        assert(reply.data[6] == 0U && reply.data[7] == 0U);
        assert(sm->state == MOTOR_STATE_CALIBRATION);
        assert(MotorStateMachine_GetCalibrationType(sm) == types[index]);
        assert(phases_disabled);

        /* 同一运行会话不能被第二个通信请求覆盖。 */
        reply = (ProtocolResponse){0};
        assert(endpoint.app_handler(endpoint.app_context, &req, &reply) == YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(reply.data) != PROTOCOL_RESULT_ACCEPTED);
        MotorStateMachine_BeginFastTick(sm);
        assert(phases_disabled == (types[index] == MOTOR_CALIBRATION_MECHANICAL_ZERO));
        assert(MotorStateMachine_IsCalibrationRunnable(sm));
        uint32_t calibration_epoch = sm->epoch;

        MotorStateMachine_FinishFastTick(
            sm,
            (MotorTaskResult){types[index] == MOTOR_CALIBRATION_ENCODER_LINEARIZATION
                                  ? MOTOR_TASK_FINALIZE
                                  : MOTOR_TASK_COMPLETED,
                              MOTOR_FAULT_NONE},
            calibration_epoch);
        tick_machine(sm);
        assert(sm->state == MOTOR_STATE_CALIBRATION && phases_disabled);
        uint32_t publication_epoch;
        uint32_t interrupt_mask = BspSystem_EnterCritical();
        assert(MotorStateMachine_ReadPendingCalibrationPublication(sm, &publication_epoch));
        MotorStateMachine_CompleteCalibrationPublication(sm, publication_epoch, true);
        BspSystem_ExitCritical(interrupt_mask);
        tick_machine(sm);
        assert(sm->state == MOTOR_STATE_IDLE && phases_disabled);
        assert(MotorStateMachine_GetCalibrationType(sm) == MOTOR_CALIBRATION_NONE);
        payload[0] = PROTOCOL_CALIB_OP_QUERY;
        payload[1] = 0U;
        reply = (ProtocolResponse){0};
        assert(endpoint.app_handler(endpoint.app_context, &req, &reply) == YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_OK);
        assert(reply.data[5] == (uint8_t)MOTOR_CALIBRATION_RESULT_COMPLETED);
        assert(reply.data[6] == 1U && reply.data[7] == 0U);
        payload[0] = PROTOCOL_CALIB_OP_STOP;
        reply = (ProtocolResponse){0};
        assert(endpoint.app_handler(endpoint.app_context, &req, &reply) == YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_OK);
        assert(reply.data[5] == (uint8_t)MOTOR_CALIBRATION_RESULT_COMPLETED);
        assert(reply.data[6] == 1U);
    }
    puts("PASS calibration communication: three wire kinds -> real state machine -> completion -> "
         "IDLE");
}

static void test_target_fields_by_mode(void)
{
    /* 每次仅置一个非零字段，通过生产准入入口检查六个模式各自接受的字段。 */
    static const struct
    {
        MotorControlMode mode;
        bool allowed[7]; /* position, speed, Id, Iq, Vd, Vq, frequency */
    } cases[] = {
        {MOTOR_CONTROL_CURRENT, {false, false, false, true, false, false, false}},
        {MOTOR_CONTROL_SPEED, {false, true, false, false, false, false, false}},
        {MOTOR_CONTROL_POSITION, {true, false, false, false, false, false, false}},
        {MOTOR_CONTROL_VQ, {false, false, false, false, false, true, false}},
        {MOTOR_CONTROL_OPEN_VOLTAGE, {false, false, false, false, true, true, true}},
        {MOTOR_CONTROL_OPEN_CURRENT, {false, false, true, true, false, false, true}},
    };
    for (unsigned i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        reset();
        assert(MotorStateMachine_RequestStart(&machine, cases[i].mode) == MOTOR_CONTROL_ACCEPTED);
        tick();
        MotorTarget target = {.mode = (uint16_t)cases[i].mode};
        float *fields[] = {&target.position_rad,
                           &target.speed_rad_s,
                           &target.id_a,
                           &target.iq_a,
                           &target.vd_v,
                           &target.vq_v,
                           &target.frequency_hz};
        for (unsigned j = 0U; j < sizeof(fields) / sizeof(fields[0]); ++j)
        {
            *fields[j] = 0.125f;
            unsigned char before[sizeof(motor)];
            memcpy(before, &motor, sizeof(motor));
            MotorControlResult result = MotorStateMachine_SetTarget(&machine, &target);
            assert(result ==
                   (cases[i].allowed[j] ? MOTOR_CONTROL_ACCEPTED : MOTOR_CONTROL_INVALID));
            if (!cases[i].allowed[j])
            {
                assert(memcmp(before, &motor, sizeof(motor)) == 0);
            }
            *fields[j] = 0.0f;
        }
        if (cases[i].mode == MOTOR_CONTROL_CURRENT || cases[i].mode == MOTOR_CONTROL_OPEN_CURRENT)
        {
            target.iq_a = configuration.application.current_limit_a;
            assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_ACCEPTED);
            target.iq_a += 0.125f;
            assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_OUT_OF_RANGE);
        }
    }
}

static void test_live_targets(void)
{
    reset();
    MotorTarget target = {.mode = MOTOR_CONTROL_CURRENT, .iq_a = 0.25f};
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_DENIED);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    tick();
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_ACCEPTED);
    assert(motor.iq_target_a == 0.25f);
    MotorStatus accepted;
    assert(MotorStateMachine_ReadStatus(&machine, &accepted) && accepted.iq_reference_a == 0.25f);
    MotorStateMachine_BeginFastTick(&machine);
    assert(motor.iq_target_a == 0.25f && motor.id_target_a == 0.0f);
    target.iq_a = 6.1f;
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_OUT_OF_RANGE);
    assert(motor.iq_target_a == 0.25f);
    target.iq_a = NAN;
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_INVALID);
    target.iq_a = 0.0f;
    target.mode = MOTOR_CONTROL_SPEED;
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_DENIED);
    target.mode = MOTOR_CONTROL_CURRENT;
    target.speed_rad_s = 1.0f;
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_INVALID);
    target.speed_rad_s = 0.0f;
    MotorStateMachine_RequestStop(&machine);
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_DENIED);
    tick();
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_SPEED) == MOTOR_CONTROL_ACCEPTED);
    tick();
    target.mode = MOTOR_CONTROL_SPEED;
    target.speed_rad_s = -1.0f;
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_ACCEPTED);
    assert(motor.speed_target_rad_s == -1.0f);
    target.speed_rad_s = 20.1f;
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_OUT_OF_RANGE);
    motor.fault_code = MOTOR_FAULT_OVERCURRENT;
    assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_FAULT);
    const MotorControlMode modes[] = {MOTOR_CONTROL_POSITION,
                                      MOTOR_CONTROL_VQ,
                                      MOTOR_CONTROL_OPEN_VOLTAGE,
                                      MOTOR_CONTROL_OPEN_CURRENT};
    for (unsigned i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i)
    {
        reset();
        assert(MotorStateMachine_RequestStart(&machine, modes[i]) == MOTOR_CONTROL_ACCEPTED);
        tick();
        target = (MotorTarget){.mode = (uint16_t)modes[i]};
        if (modes[i] == MOTOR_CONTROL_POSITION)
        {
            target.position_rad = 0.1f;
        }
        else if (modes[i] == MOTOR_CONTROL_OPEN_CURRENT)
        {
            target.id_a = 1.0f;
            target.iq_a = -1.0f;
            target.frequency_hz = -20.0f;
        }
        else
        {
            target.vq_v = 1.0f;
            target.vd_v = modes[i] == MOTOR_CONTROL_OPEN_VOLTAGE ? 1.0f : 0.0f;
        }
        assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_ACCEPTED);
        MotorStateMachine_BeginFastTick(&machine);
        if (modes[i] == MOTOR_CONTROL_POSITION)
        {
            configuration.application.axis_profile.magic = MOTOR_AXIS_PROFILE_MAGIC;
            configuration.application.axis_profile.minimum_position_rad = -1.0f;
            configuration.application.axis_profile.maximum_position_rad = 1.0f;
            target.position_rad = 2.0f;
        }
        else if (modes[i] == MOTOR_CONTROL_OPEN_CURRENT)
        {
            target.frequency_hz = 201.0f;
        }
        else
        {
            target.vq_v = 100.0f;
        }
        assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_OUT_OF_RANGE);
        if (modes[i] == MOTOR_CONTROL_OPEN_CURRENT || modes[i] == MOTOR_CONTROL_OPEN_VOLTAGE)
        {
            float previous_frequency_hz = motor.open_loop_frequency_hz;
            float previous_id_a = motor.id_target_a;
            float previous_vd_v = motor.vd_target_v;
            target.id_a = modes[i] == MOTOR_CONTROL_OPEN_CURRENT ? 7.0f : 0.0f;
            target.vd_v = modes[i] == MOTOR_CONTROL_OPEN_VOLTAGE ? 100.0f : 0.0f;
            target.frequency_hz = 15.0f;
            target.speed_rad_s = 1.0f;
            assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_INVALID);
            target.speed_rad_s = 0.0f;
            assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_OUT_OF_RANGE);
            assert(motor.open_loop_frequency_hz == previous_frequency_hz &&
                   motor.id_target_a == previous_id_a && motor.vd_target_v == previous_vd_v);
        }
    }
    reset();
    foc.bus_current_filtered_a = 0.125f;
    encoder.mechanical_position_rad = 1.5f;
    encoder.mechanical_velocity_continuous_rad_s = -2.25f;
    MotorStatus status;
    assert(MotorStateMachine_ReadStatus(&machine, &status));
    assert(status.measurements_valid && status.position_rad == 1.5f &&
           status.speed_rad_s == -2.25f && status.bus_current_a == 0.125f);
    assert(isnan(status.iq_reference_a) && isnan(status.iq_a) && isnan(status.vq_v));
}

static void test_wheel_position_targets(void)
{
    const MotorJointType wheels[] = {MOTOR_JOINT_WHEEL_LEFT, MOTOR_JOINT_WHEEL_RIGHT};
    for (unsigned i = 0; i < 2; ++i)
    {
        reset();
        MotorAxisProfile *axis = &configuration.application.axis_profile;
        axis = &configuration.application.axis_profile;
        axis->magic = MOTOR_AXIS_PROFILE_NUMERIC_MAGIC;
        axis->version = MOTOR_AXIS_PROFILE_NUMERIC_VERSION;
        axis->identity.numeric.config_revision = MOTOR_PRODUCT_AXIS_REVISION;
        axis->identity.numeric.joint_type = wheels[i];
        encoder.mechanical_position_rad = -8.0f;
        assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_POSITION) ==
               MOTOR_CONTROL_ACCEPTED);
        assert(motor.position_target_rad == -8.0f && motor.position_reference_rad == -8.0f);
        tick();
        MotorTarget target = {.mode = MOTOR_CONTROL_POSITION, .position_rad = 14.0f};
        assert(MotorStateMachine_SetTarget(&machine, &target) == MOTOR_CONTROL_ACCEPTED);
        assert(motor.position_target_rad == 14.0f);
        MotorStateMachine_RequestStop(&machine);
        assert(machine.stop_pending && machine.phase_enable_epoch == 0U);
        tick();
        assert(MotorStateMachine_IsStopped(&machine) && phases_disabled);
    }
}

static void test_calibration_ticket_cancel_and_failure(void)
{
    for (unsigned failure = 0; failure < 5U; ++failure)
    {
        MotorStateMachine *sm = reset_protocol_axis();
        uint8_t start_payload[2] = {PROTOCOL_CALIB_OP_START, PROTOCOL_CALIB_KIND_ELECTRICAL_ZERO};
        yg_protocol_message_t req = {.version = YG_PROTOCOL_VERSION,
                                     .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     .source_node = PROTOCOL_MASTER_ID,
                                     .destination_node = 1U,
                                     .message_type = PROTOCOL_CALIBRATION,
                                     .sequence = (uint16_t)(20U + failure),
                                     .payload_length = sizeof(start_payload),
                                     .payload = start_payload};
        ProtocolResponse reply = {0};
        assert(endpoint.app_handler(endpoint.app_context, &req, &reply) == YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_ACCEPTED);
        reply = (ProtocolResponse){0};
        assert(endpoint.app_handler(endpoint.app_context, &req, &reply) == YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(reply.data) != PROTOCOL_RESULT_ACCEPTED);
        if (failure >= 3U)
        {
            MotorStateMachine_BeginFastTick(sm);
            assert(!phases_disabled);
            if (failure == 4U)
            {
                /* 关相后、结算前从快环报告新的物理故障。 */
                fault_on_enter = critical_calls + 1U;
            }
            MotorStateMachine_FinishFastTick(
                sm, (MotorTaskResult){MOTOR_TASK_FAILED, MOTOR_FAULT_NONE}, sm->epoch);
            MotorFaultCode fault = failure == 4U ? MOTOR_FAULT_OVERCURRENT : MOTOR_FAULT_NONE;
            assert(phases_disabled && motor.control_mode == MOTOR_CONTROL_NONE);
            assert(sm->state == (failure == 4U ? MOTOR_STATE_FAULT : MOTOR_STATE_IDLE));
            assert(sm->calibration_result == MOTOR_CALIBRATION_RESULT_FAILED);
            assert(sm->calibration_failure == fault && motor.fault_code == fault);
        }
        else if (failure)
        {
            if (failure == 2U)
            {
                MotorStateMachine_FinishFastTick(
                    sm, (MotorTaskResult){MOTOR_TASK_COMPLETED, MOTOR_FAULT_NONE}, sm->epoch);
                MotorStateMachine_CompleteCalibrationPublication(sm, sm->epoch, true);
                MotorFault_Report(&motor, MOTOR_FAULT_OVERCURRENT);
            }
            else
            {
                MotorStateMachine_BeginFastTick(sm);
                MotorStateMachine_FinishFastTick(
                    sm,
                    (MotorTaskResult){MOTOR_TASK_FAILED, MOTOR_FAULT_CALIBRATION_STORAGE},
                    sm->epoch);
                assert(motor.fault_code == MOTOR_FAULT_CALIBRATION_STORAGE);
            }
            tick_machine(sm);
            if (failure == 1U)
            {
                assert(sm->calibration_failure == MOTOR_FAULT_CALIBRATION_STORAGE);
            }
        }
        else
        {
            uint8_t stop_payload[2] = {PROTOCOL_CALIB_OP_STOP, 0U};
            req.payload = stop_payload;
            reply = (ProtocolResponse){0};
            assert(endpoint.app_handler(endpoint.app_context, &req, &reply) == YG_PROTOCOL_OK);
            assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_OK);
            MotorStateMachine_FinishFastTick(
                sm, (MotorTaskResult){MOTOR_TASK_FAILED, MOTOR_FAULT_NONE}, sm->epoch);
            tick_machine(sm);
        }
        uint8_t query_payload[2] = {PROTOCOL_CALIB_OP_QUERY, 0U};
        req.payload = query_payload;
        reply = (ProtocolResponse){0};
        assert(endpoint.app_handler(endpoint.app_context, &req, &reply) == YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_OK);
        assert(reply.data[5] == (uint8_t)(failure ? MOTOR_CALIBRATION_RESULT_FAILED
                                                  : MOTOR_CALIBRATION_RESULT_CANCELLED));
        assert(reply.data[6] == (failure == 2U ? 1U : 0U));
        uint8_t expected_failed_fault = (failure == 1U || failure == 2U || failure == 4U) ? 1U : 0U;
        assert(reply.data[7] == expected_failed_fault);
        motor.fault_code = MOTOR_FAULT_NONE;
        reply = (ProtocolResponse){0};
        assert(endpoint.app_handler(endpoint.app_context, &req, &reply) == YG_PROTOCOL_OK);
        assert(reply.data[7] == expected_failed_fault);
    }
}

static void test_rejected_phase_enable_ends_calibration(void)
{
    reset();
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_ELECTRICAL_ZERO) ==
           MOTOR_CONTROL_ACCEPTED);
    machine.phase_enable_epoch = machine.epoch - 1U;
    MotorStateMachine_BeginFastTick(&machine);
    assert(phases_disabled && machine.state == MOTOR_STATE_IDLE);
    assert(machine.phase_enable_epoch == 0U && machine.calibration_type == MOTOR_CALIBRATION_NONE);
    assert(machine.calibration_result == MOTOR_CALIBRATION_RESULT_FAILED);
    assert(motor.fault_code == MOTOR_FAULT_NONE && machine.calibration_failure == MOTOR_FAULT_NONE);
}

static void test_epoch_exhaustion_preserves_real_fault_clear(void)
{
    /* 精简版 epoch 绕回时跳过 0 与 1（UINT32_MAX -> 2U），且仍拒绝旧 epoch 结果并保留故障清除。 */
    reset();
    machine.epoch = UINT32_MAX - 1U;
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    tick();
    assert(machine.epoch == UINT32_MAX);
    assert(machine.state == MOTOR_STATE_RUNNING && !phases_disabled);
    MotorStateMachine_RequestStop(&machine);
    tick();
    assert(phases_disabled && machine.state == MOTOR_STATE_IDLE);
    assert(machine.epoch == 2U && motor.fault_code == MOTOR_FAULT_NONE);
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_FAILED, MOTOR_FAULT_ENCODER}, UINT32_MAX);
    assert(motor.fault_code == MOTOR_FAULT_NONE && phases_disabled);

    MotorFault_Report(&motor, MOTOR_FAULT_ENCODER);
    tick();
    assert(machine.state == MOTOR_STATE_FAULT && motor.fault_code == MOTOR_FAULT_ENCODER);
    assert(MotorStateMachine_RequestFaultClear(&machine) == MOTOR_CONTROL_ACCEPTED);
    assert(machine.state == MOTOR_STATE_IDLE && phases_disabled);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    MotorStateMachine_RequestStop(&machine);
    tick();
    assert(MotorStateMachine_LockStartsAndRequestStop(&machine));
}

void test_state_transition_matrix(void);

static void test_host_position_session(void)
{
    reset();
    memset(&s_test_axis, 0, sizeof(s_test_axis));
    static const MotorPowerOutput host_power = {.enable = BspPwm_Enable,
                                                .disable = BspPwm_Disable,
                                                .phases_disabled = BspPwm_ArePhasesDisabled};
    s_test_axis.configuration = configuration;
    s_test_axis.foc = foc;
    s_test_axis.rotor_encoder = encoder;
    s_test_axis.motor_temperature = motor_temperature;
    MotorStateMachineBindings b = {.configuration = &s_test_axis.configuration,
                                   .motor = &s_test_axis.motor,
                                   .foc = &s_test_axis.foc,
                                   .speed_pi = &s_test_axis.speed_pi,
                                   .rotor_encoder = &s_test_axis.rotor_encoder,
                                   .sensorless_startup = &s_test_axis.startup,
                                   .outer = &s_test_axis.outer,
                                   .calibration = &s_test_axis.calibration.session,
                                   .motor_temperature = &s_test_axis.motor_temperature,
                                   .power = &host_power};
    MotorStateMachine_Init(&s_test_axis.state_machine, &b);
    s_test_axis.state_machine.fast_samples_fresh = true;
    AppProtocol_Init(&adapter, &endpoint, &s_test_axis);
    MotorStateMachine *sm = &s_test_axis.state_machine;
    MotorAxisProfile *axis = &s_test_axis.configuration.application.axis_profile;
    axis->magic = MOTOR_AXIS_PROFILE_NUMERIC_MAGIC;
    axis->version = MOTOR_AXIS_PROFILE_NUMERIC_VERSION;
    axis->identity.numeric.config_revision = MOTOR_PRODUCT_AXIS_REVISION;
    axis->identity.numeric.joint_type = MOTOR_JOINT_PITCH;
    axis->minimum_position_rad = -1.0f;
    axis->maximum_position_rad = 1.0f;
    s_test_axis.rotor_encoder.mechanical_position_rad = 8.0f;
    assert(MotorStateMachine_RequestStart(sm, MOTOR_CONTROL_POSITION) == MOTOR_CONTROL_DENIED);
    uint8_t start[] = {3U, 1U, 0U, 0U};
    yg_protocol_message_t start_req = {.message_type = PROTOCOL_START,
                                       .source_node = PROTOCOL_MASTER_ID,
                                       .destination_node = 1U,
                                       .payload = start,
                                       .payload_length = sizeof(start)};
    ProtocolResponse reply = {0};
    assert(endpoint.app_handler(endpoint.app_context, &start_req, &reply) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_ACCEPTED);
    assert(s_test_axis.motor.host_position_unlimited &&
           s_test_axis.motor.position_target_rad == 8.0f);
    MotorStateMachine_FinishFastTick(
        sm, (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE}, sm->epoch);
    MotorStateMachine_SupervisorTick(sm);
    uint32_t oe = 0U;
    bool ok = MotorStateMachine_BeginOuterTick(sm, &oe);
    if (ok)
    {
        MotorOuterLoop_SlowTick(&s_test_axis.outer,
                                &s_test_axis.configuration,
                                &s_test_axis.motor,
                                &s_test_axis.speed_pi,
                                &s_test_axis.rotor_encoder);
    }
    MotorStateMachine_FinishOuterTick(sm, ok, oe);
    MotorStateMachine_BeginFastTick(sm);
    assert(sm->state == MOTOR_STATE_RUNNING);
    MotorTarget target = {.mode = MOTOR_CONTROL_POSITION, .position_rad = -20.0f};
    assert(MotorStateMachine_SetTarget(sm, &target) == MOTOR_CONTROL_ACCEPTED);
    s_now_ms = 400U;
    yg_protocol_message_t query = {.message_type = PROTOCOL_GET_MOTOR_STATE,
                                   .source_node = PROTOCOL_MASTER_ID,
                                   .destination_node = 1U};
    reply = (ProtocolResponse){0};
    assert(endpoint.app_handler(endpoint.app_context, &query, &reply) == YG_PROTOCOL_OK);
    s_now_ms = 899U;
    MotorStateMachine_FinishFastTick(
        sm, (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE}, sm->epoch);
    MotorStateMachine_SupervisorTick(sm);
    assert(sm->state == MOTOR_STATE_RUNNING && s_test_axis.motor.host_position_unlimited);
    query.source_node = 9U;
    reply = (ProtocolResponse){0};
    assert(endpoint.app_handler(endpoint.app_context, &query, &reply) == YG_PROTOCOL_OK);
    s_now_ms = 900U;
    MotorStateMachine_FinishFastTick(
        sm, (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE}, sm->epoch);
    MotorStateMachine_SupervisorTick(sm);
    MotorStateMachine_BeginFastTick(sm);
    MotorStateMachine_SupervisorTick(sm);
    assert(phases_disabled && sm->state == MOTOR_STATE_FAULT);
    assert(!s_test_axis.motor.host_position_unlimited &&
           s_test_axis.motor.fault_code == MOTOR_FAULT_CAN_DISCONNECTED);

    reset();
    s_now_ms = UINT32_MAX - 100U;
    motor_temperature.sample_ms = s_now_ms;
    assert(MotorStateMachine_RequestHostPosition(&machine) == MOTOR_CONTROL_ACCEPTED);
    tick();
    s_now_ms = 50U;
    motor_temperature.sample_ms = s_now_ms;
    tick();
    assert(machine.state == MOTOR_STATE_RUNNING && motor.host_position_unlimited);
    MotorStateMachine_RequestStop(&machine);
    assert(!motor.host_position_unlimited);
    tick();
    assert(MotorStateMachine_IsStopped(&machine));
    axis = &configuration.application.axis_profile;
    axis->magic = MOTOR_AXIS_PROFILE_NUMERIC_MAGIC;
    axis->version = MOTOR_AXIS_PROFILE_NUMERIC_VERSION;
    axis->identity.numeric.config_revision = MOTOR_PRODUCT_AXIS_REVISION;
    axis->identity.numeric.joint_type = MOTOR_JOINT_PITCH;
    axis->minimum_position_rad = -1.0f;
    axis->maximum_position_rad = 1.0f;
    encoder.mechanical_position_rad = 8.0f;
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_POSITION) ==
           MOTOR_CONTROL_DENIED);
    encoder.mechanical_position_rad = 0.5f;
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_POSITION) ==
           MOTOR_CONTROL_ACCEPTED);
    assert(!motor.host_position_unlimited);
    tick();
    MotorStateMachine_RequestStop(&machine);
    tick();
    assert(MotorStateMachine_RequestHostPosition(&machine) == MOTOR_CONTROL_ACCEPTED);
    tick();
    MotorStateMachine_FinishFastTick(
        &machine, (MotorTaskResult){MOTOR_TASK_FAILED, MOTOR_FAULT_OVERCURRENT}, machine.epoch);
    tick();
    assert(!motor.host_position_unlimited && phases_disabled);
}

static void test_detection_excludes_calibration(void)
{
    reset();
    configuration.device.encoder.calib_flag = ENC_CALIB_LINEARIZED;
    machine.maintenance_capture = true;
    uint32_t epoch = machine.epoch;
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_ELECTRICAL_ZERO) ==
           MOTOR_CONTROL_BUSY);
    assert(machine.epoch == epoch && machine.state == MOTOR_STATE_IDLE && phases_disabled);
    machine.maintenance_capture = false;
    assert(MotorStateMachine_RequestCalibration(&machine, MOTOR_CALIBRATION_ELECTRICAL_ZERO) ==
           MOTOR_CONTROL_ACCEPTED);
    MotorStateMachine_RequestStop(&machine);
    tick();
    assert(MotorStateMachine_IsStopped(&machine));
}

int main(void)
{
    test_detection_excludes_calibration();
    test_host_position_session();
    test_state_transition_matrix();
    AppProtocol_Init(&adapter, &endpoint, &s_test_axis);
    config_validation_calls = 0U;
    reset();
    tick();
    assert(config_validation_calls == 0U);
    assert(MotorStateMachine_RequestStart(&machine, MOTOR_CONTROL_CURRENT) ==
           MOTOR_CONTROL_ACCEPTED);
    test_target_fields_by_mode();
    test_live_targets();
    test_wheel_position_targets();
    assert(MotorStateMachine_NextState(MOTOR_STATE_IDLE, MOTOR_STATE_EVENT_RUN) ==
           MOTOR_STATE_RUNNING);
    test_control_and_stop();
    test_fault_snapshot_preserves_all_bits();
    test_outer_dispatch_warning_only();
    test_faults_and_safety();
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    test_at32_warnings_and_clear_interlock();
    test_at32_overtemperature_first_fault_and_clear();
    test_at32_missing_samples_preserve_safety_gates();
    test_at32_nonfinite_samples_hide_telemetry();
    test_at32_position_plan_deadline();
    test_at32_missing_ntc_preserves_telemetry_and_gates();
    test_at32_adc_recovers_before_supervisor_snapshot();
    test_at32_stopped_sampling_breaks_electrical_continuity();
#endif
    test_runtime_and_boot_health();
    test_commit_preemption_and_stop();
    test_direct_control_updates();
    test_calibration_completes_to_idle();
    test_calibration_stop_fault_and_late_result();
    test_linearization_waits_for_publication();
    test_calibration_communication_to_idle();
    test_joint_zero_rechecks_power();
    test_calibration_ticket_cancel_and_failure();
    test_rejected_phase_enable_ends_calibration();
    test_epoch_exhaustion_preserves_real_fault_clear();
    puts("PASS core state machine and calibration: completion, publication, stale epochs, stop, "
         "fault "
         "shutdown, recovery and preemption");
    return 0;
}
