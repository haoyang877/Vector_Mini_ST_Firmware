/* 完整生产 Execution 与原速度 PI/斜坡；桩只模拟位置核心和反馈/FOC 边界。
 * 位置核心数学由 I 的独立夹具验证，此处检查配置、目标边界及发布/故障/复位合同。 */
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "motor_state_machine.h"
#include "axis_config.h"
#include "control_math.h"
#include "motor_control.h"
#include "speed_control.h"
#include "application_config.h"
#include "yg_protocol_cyclic.h"

static MotorOuterLoop outer;

static MotorConfiguration s_configuration;
static MotorControlState s_motor;
static PiController s_pi;
static EncoderState s_encoder;
static PositionCascadeConfig s_config;
static float s_position_rad, s_speed_rad_s;
static float s_output_iq_a = 99.0f;
static bool s_core_valid = true;
static unsigned s_updates, s_resets, s_current_calls;
static float s_phase_rad, s_phase_velocity_rad_s;
static unsigned s_failures;

#define CHECK(condition)                                                                           \
    do                                                                                             \
    {                                                                                              \
        if (!(condition))                                                                          \
        {                                                                                          \
            ++s_failures;                                                                          \
            printf("FAIL %u: %s\n", __LINE__, #condition);                                         \
        }                                                                                          \
    } while (0)

float Encoder_GetMechPos(const EncoderState *encoder)
{
    (void)encoder;
    return s_position_rad;
}
float Encoder_GetMechVel(const EncoderState *encoder)
{
    (void)encoder;
    return s_speed_rad_s;
}
float Encoder_GetMechVelContinuous(const EncoderState *encoder)
{
    (void)encoder;
    return s_speed_rad_s;
}
float Encoder_GetElecPhase(const EncoderState *encoder)
{
    (void)encoder;
    return 0.75f;
}
float Encoder_GetElecVel(const EncoderState *encoder)
{
    (void)encoder;
    return 2.5f;
}
bool Encoder_IsOnline(const EncoderState *encoder)
{
    return encoder->has_valid_sample;
}
uint8_t Encoder_GetCalibrationFlag(const EncoderCalibration *encoder)
{
    return encoder->calib_flag;
}
float FluxObserver_GetElecPhase(FluxObserverState *observer)
{
    return observer->electrical_angle_rad;
}
float FluxObserver_GetElecVel(FluxObserverState *observer)
{
    return observer->electrical_velocity_rad_s;
}
void MotorFault_Report(MotorControlState *motor, MotorFaultCode fault)
{
    if (motor->fault_code == MOTOR_FAULT_NONE)
    {
        motor->fault_code = fault;
    }
}
float Foc_MaxVoltage(float voltage_v)
{
    return isfinite(voltage_v) && voltage_v > 0.0f ? voltage_v * 0.5f : 0.0f;
}
void Foc_RunCurrent(const MotorConfiguration *configuration,
                    FocState *foc,
                    MotorControlState *motor,
                    float phase,
                    float speed)
{
    (void)configuration;
    (void)foc;
    (void)foc;
    (void)motor;
    ++s_current_calls;
    s_phase_rad = phase;
    s_phase_velocity_rad_s = speed;
}
void Foc_RunVq(const MotorConfiguration *configuration,
               FocState *foc,
               MotorControlState *motor,
               float phase,
               float speed)
{
    Foc_RunCurrent(configuration, foc, motor, phase, speed);
}
void PositionCascade_Reset(PositionCascadeState *instance)
{
    (void)instance;
    ++s_resets;
}
bool PositionCascade_UpdateControl(PositionCascadeState *instance,
                                   const PositionCascadeConfig *config,
                                   float position,
                                   float speed,
                                   PositionCascadeControlOutput *output)
{
    (void)instance;
    ++s_updates;
    s_config = *config;
    if (!s_core_valid)
    {
        return false;
    }
    *output =
        (PositionCascadeControlOutput){config->target_position, 0.2f, speed, s_output_iq_a, false};
    if (isfinite(output->iq_reference))
    {
        float limit_a = config->current_limit_a;
        output->iq_reference = fminf(fmaxf(output->iq_reference, -limit_a), limit_a);
    }
    CHECK(position == s_position_rad);
    return true;
}

static void setup(MotorControlMode mode)
{
    memset(&s_motor, 0, sizeof(s_motor));
    memset(&s_configuration, 0, sizeof(s_configuration));
    memset(&s_pi, 0, sizeof(s_pi));
    s_position_rad = 0.3f;
    s_speed_rad_s = 0.0f;
    s_core_valid = true;
    s_motor.control_mode = mode;
    s_encoder.speed_pll_hz = ENCODER_SPEED_PLL_HZ;
    s_configuration.application.axis_profile_valid = true;
    s_configuration.application.current_limit_a = 4.0f;
    s_configuration.application.speed_kp = 0.5f;
    s_configuration.application.speed_ki = 2.0f;
    s_configuration.application.speed_acceleration_rad_s2 = 0.8f;
    s_configuration.application.speed_deceleration_rad_s2 = 0.5f;
    s_configuration.application.speed_feedforward =
        (SpeedFeedforwardConfig)PARAM_APP_FEEDFORWARD_INITIALIZER;
    s_configuration.application.position_error_window_rad = 0.001f;
    s_configuration.application.position_maximum_speed_rad_s = 0.6f;
    s_configuration.application.position_acceleration_rad_s2 = 1.0f;
    s_configuration.application.position_deceleration_rad_s2 = 2.0f;
    s_configuration.application.speed_limit_rad_s = 0.8f;
    s_configuration.application.cascade_position_kp = 8.0f;
    s_configuration.application.cascade_position_kd = 2.0f;
    s_motor.position_target_rad = 0.3f;
    s_motor.speed_target_rad_s = 0.2f;
    MotorOuterLoop_RequestReset(&outer);
}
static void tick_without_foreground(void)
{
    MotorConfiguration before = s_configuration;
    MotorOuterLoop_SlowTick(&outer, &s_configuration, &s_motor, &s_pi, &s_encoder);
    CHECK(memcmp(&before, &s_configuration, sizeof(before)) == 0);
}

static void tick(void)
{
    tick_without_foreground();
    MotorPositionPlan plan;
    if (MotorOuterLoop_TakePositionPlan(&outer, &plan))
    {
        bool ok = MotorOuterLoop_BuildPositionPlan(&plan);
        MotorOuterLoop_PublishPositionPlan(&outer, &plan, ok);
    }
}

static void check_configuration(void)
{
    setup(MOTOR_CONTROL_POSITION);
    tick();
    CHECK(MotorOuterLoop_IsReady(&outer) && s_motor.iq_target_a == 4.0f);
    CHECK(s_config.call_divider == 1U && s_config.update_period_s == SPEED_LOOP_TS_S);
    CHECK(s_config.target_position == 0.3f &&
          s_config.velocity_filter_hz ==
              (ENCODER_SPEED_PLL_HZ > 0U ? 0.0f : POSITION_SERVO_VELOCITY_FILTER_HZ));
    s_configuration.application.current_limit_a = 0.5f;
    tick();
    CHECK(s_config.current_limit_a == 0.5f && s_motor.iq_target_a == 0.5f);
    s_motor.position_target_rad = -0.4f;
    s_configuration.application.current_limit_a = 1.0f;
    s_configuration.application.speed_kp = 0.7f;
    s_configuration.application.axis_profile.magic = 1U;
    s_configuration.application.axis_profile.minimum_position_rad = -1.0f;
    s_configuration.application.axis_profile.maximum_position_rad = 1.0f;
    s_configuration.application.axis_profile.maximum_speed_rad_s = 0.4f;
    for (unsigned i = 0; i < CASCADE_POSITION_LOOP_FREQ / 100U; ++i)
    {
        tick();
    }
    CHECK(s_config.target_position <= 0.3f && s_config.target_position > -0.4f &&
          s_config.speed_kp == 0.7f);
    CHECK(s_config.maximum_speed == 0.4f && s_motor.iq_target_a == 1.0f);
    CHECK(s_config.velocity_filter_hz == POSITION_SERVO_VELOCITY_FILTER_HZ);
    CHECK(s_motor.position_reference_rad == s_config.target_position &&
          s_motor.position_trajectory_speed_rad_s == s_config.reference_speed_rad_s &&
          s_motor.position_trajectory_speed_rad_s < 0.0f && !s_motor.position_target_reached);
}
static void check_validation(void)
{
    setup(MOTOR_CONTROL_POSITION);
    s_motor.host_position_unlimited = true;
    s_position_rad = 8.0f;
    s_motor.position_target_rad = 12.0f;
    s_configuration.application.axis_profile.magic = 1U;
    s_configuration.application.axis_profile.minimum_position_rad = -1.0f;
    s_configuration.application.axis_profile.maximum_position_rad = 1.0f;
    s_configuration.application.axis_profile.maximum_speed_rad_s = 0.4f;
    for (unsigned i = 0U; i < 100U; ++i)
    {
        tick();
    }
    CHECK(MotorOuterLoop_IsReady(&outer) && s_motor.fault_code == MOTOR_FAULT_NONE);
    CHECK(s_config.target_position >= 8.0f && s_config.maximum_speed == 0.4f);
    CHECK(s_motor.iq_target_a <= s_configuration.application.current_limit_a);
    s_motor.host_position_unlimited = false;
    tick();
    CHECK(!MotorOuterLoop_IsReady(&outer) && s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);

    const size_t offsets[] = {
        offsetof(MotorConfiguration, application.current_limit_a),
        offsetof(MotorConfiguration, application.speed_kp),
        offsetof(MotorConfiguration, application.speed_ki),
        offsetof(MotorConfiguration, application.position_error_window_rad),
        offsetof(MotorConfiguration, application.position_acceleration_rad_s2),
        offsetof(MotorConfiguration, application.position_deceleration_rad_s2),
        offsetof(MotorConfiguration, application.position_maximum_speed_rad_s),
        offsetof(MotorConfiguration, application.speed_limit_rad_s),
        offsetof(MotorConfiguration, application.cascade_position_kp),
        offsetof(MotorConfiguration, application.cascade_position_kd)};
    for (unsigned i = 0U; i < sizeof(offsets) / sizeof(offsets[0]); ++i)
    {
        setup(MOTOR_CONTROL_POSITION);
        tick();
        float invalid = NAN;
        memcpy((char *)&s_configuration + offsets[i], &invalid, sizeof(invalid));
        tick();
        CHECK(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);
        CHECK(s_motor.iq_target_a == 0.0f && !MotorOuterLoop_IsReady(&outer));
    }
    /* 最终目标与实测位置均在界内，但已有速度使本拍参考越过上界。 */
    setup(MOTOR_CONTROL_POSITION);
    s_configuration.application.axis_profile.magic = 1U;
    s_configuration.application.axis_profile.minimum_position_rad = -1.0f;
    s_configuration.application.axis_profile.maximum_position_rad = 0.30001f;
    s_configuration.application.axis_profile.maximum_speed_rad_s = 0.6f;
    s_speed_rad_s = 0.2f;
    tick();
    CHECK(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS && s_motor.iq_target_a == 0.0f);
    setup(MOTOR_CONTROL_POSITION);
    s_core_valid = false;
    tick();
    CHECK(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS && s_motor.iq_target_a == 0.0f);
    setup(MOTOR_CONTROL_POSITION);
    s_output_iq_a = NAN;
    tick();
    CHECK(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS && s_motor.iq_target_a == 0.0f);
    s_output_iq_a = 99.0f;
    setup(MOTOR_CONTROL_SPEED);
}
static void check_runtime(void)
{
    setup(MOTOR_CONTROL_SPEED);
    tick();
    MotorControlState expected = s_motor;
    PiController expected_pi = s_pi;
    for (unsigned i = 0U; i < 64U; ++i)
    {
        if (i % 7U == 0U)
        {
            s_motor.speed_target_rad_s = expected.speed_target_rad_s = -s_motor.speed_target_rad_s;
        }
        SpeedControl_Update(&s_configuration, &expected, &expected_pi, s_speed_rad_s);
        tick();
        CHECK(s_motor.speed_ramped_rad_s == expected.speed_ramped_rad_s &&
              s_motor.iq_target_a == expected.iq_target_a);
        CHECK(memcmp(&s_pi, &expected_pi, sizeof(s_pi)) == 0);
    }
    for (unsigned mode = MOTOR_CONTROL_SPEED; mode <= MOTOR_CONTROL_POSITION; ++mode)
    {
        setup((MotorControlMode)mode);
        tick();
        unsigned resets = s_resets;
        MotorOuterLoop_RequestReset(&outer);
        CHECK(!MotorOuterLoop_IsReady(&outer));
        tick();
        CHECK(s_resets > resets && MotorOuterLoop_IsReady(&outer));
        s_motor.fault_code = MOTOR_FAULT_OVERCURRENT;
        s_motor.iq_target_a = 0.0f;
        tick();
        CHECK(s_motor.iq_target_a == 0.0f);
        setup((MotorControlMode)mode);
        s_speed_rad_s = NAN;
        tick();
        CHECK(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS && s_motor.iq_target_a == 0.0f);
    }
    setup(MOTOR_CONTROL_POSITION);
    s_motor.position_target_rad = 0.6f;
    s_configuration.application.current_limit_a = 0.5f;
    for (unsigned i = 0; i < CASCADE_POSITION_LOOP_FREQ / 100U; ++i)
    {
        tick();
    }
    CHECK(MotorOuterLoop_IsReady(&outer) && s_motor.iq_target_a > 0.0f &&
          s_motor.iq_target_a <= 0.5f);
    s_configuration.application.current_limit_a = 0.0f;
    tick();
    CHECK(!MotorOuterLoop_IsReady(&outer) && s_motor.iq_target_a == 0.0f);
    CHECK(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);
    setup(MOTOR_CONTROL_POSITION);
    s_motor.position_target_rad = 0.6f;
    for (unsigned i = 0; i < CASCADE_POSITION_LOOP_FREQ / 5U; ++i)
    {
        tick();
        s_position_rad = s_motor.position_reference_rad;
        s_speed_rad_s = s_motor.position_trajectory_speed_rad_s;
    }
    float previous_speed = s_speed_rad_s;
    s_motor.position_target_rad = -0.2f;
    tick();
    CHECK(s_motor.position_trajectory_speed_rad_s > 0.0f &&
          fabsf(s_motor.position_trajectory_speed_rad_s - previous_speed) <= SPEED_LOOP_TS_S);
    CHECK(!s_motor.position_target_reached);
    float last_acceleration =
        (s_motor.position_trajectory_speed_rad_s - previous_speed) / CASCADE_POSITION_LOOP_TS_S;
    for (unsigned i = 0; i < 4U * CASCADE_POSITION_LOOP_FREQ && !s_motor.position_target_reached;
         ++i)
    {
        s_position_rad = s_motor.position_reference_rad;
        s_speed_rad_s = s_motor.position_trajectory_speed_rad_s;
        tick();
        float acceleration =
            (s_motor.position_trajectory_speed_rad_s - s_speed_rad_s) / CASCADE_POSITION_LOOP_TS_S;
        CHECK(fabsf(acceleration - last_acceleration) <=
              10.0f * CASCADE_POSITION_LOOP_TS_S + 0.0006f);
        last_acceleration = acceleration;
        CHECK(MotorOuterLoop_IsReady(&outer) &&
              fabsf(s_motor.speed_ramped_rad_s) <=
                  s_configuration.application.position_maximum_speed_rad_s);
    }
    CHECK(s_motor.position_target_reached && s_motor.position_reference_rad == -0.2f &&
          s_motor.position_trajectory_speed_rad_s == 0.0f);
    /* 上一运行的结果不得覆盖复位后的新请求；计划延期时仍保留现有控制输出。 */
    setup(MOTOR_CONTROL_POSITION);
    tick_without_foreground();
    MotorPositionPlan stale;
    CHECK(MotorOuterLoop_TakePositionPlan(&outer, &stale));
    MotorOuterLoop_RequestReset(&outer);
    tick_without_foreground();
    MotorPositionPlan fresh;
    CHECK(MotorOuterLoop_TakePositionPlan(&outer, &fresh) && fresh.serial != stale.serial);
    CHECK(!MotorOuterLoop_PublishPositionPlan(
        &outer, &stale, MotorOuterLoop_BuildPositionPlan(&stale)));
    for (unsigned i = 0; i < CASCADE_POSITION_LOOP_FREQ / 250U; ++i)
    {
        tick_without_foreground();
    }
    CHECK(outer.plan.missed_deadline);
    CHECK(s_motor.fault_code == MOTOR_FAULT_NONE && MotorOuterLoop_IsReady(&outer));
    setup(MOTOR_CONTROL_CURRENT);
    FocState foc = {0};
    FluxObserverState observer = {0};
    (void)MotorControl_Step(&s_configuration, &foc, &s_motor, &s_encoder, &observer);
    CHECK(s_current_calls == 1U && s_phase_rad == 0.75f && s_phase_velocity_rad_s == 2.5f);
    s_motor.uses_sensorless_feedback = true;
    observer.electrical_angle_rad = 1.25f;
    observer.electrical_velocity_rad_s = 5.0f;
    (void)MotorControl_Step(&s_configuration, &foc, &s_motor, &s_encoder, &observer);
    CHECK(s_current_calls == 2U && s_phase_rad == 1.25f && s_phase_velocity_rad_s == 5.0f);
}

static void check_roll_position_hold(void)
{
    static const MotorAxisPreset s_test_presets[] = {
        {.joint = MOTOR_JOINT_UNKNOWN},
        {.joint = MOTOR_JOINT_PITCH},
        {.joint = MOTOR_JOINT_YAW},
        {.joint = MOTOR_JOINT_ROLL, .damper_torque_nm = 1.5f}};
    enum
    {
        RESPONSE_TICKS = 8
    };
    float regular_iq_a[RESPONSE_TICKS];
    for (unsigned axis = 0U; axis < sizeof(s_test_presets) / sizeof(s_test_presets[0]); ++axis)
    {
        setup(MOTOR_CONTROL_POSITION);
        s_configuration.preset = axis == 0U ? NULL : &s_test_presets[axis];
        bool roll = s_test_presets[axis].joint == MOTOR_JOINT_ROLL;
        s_configuration.model.motor_pole_pairs = 21;
        s_configuration.model.motor_flux_wb = 0.0175025f;
        tick();
        float regular_filter_hz =
            s_encoder.speed_pll_hz > 0.0f ? 0.0f : POSITION_SERVO_VELOCITY_FILTER_HZ;
        CHECK(outer.cascade.config.velocity_filter_hz ==
              (roll ? ROLL_POSITION_VELOCITY_FILTER_HZ : regular_filter_hz));
        CHECK(fabsf(outer.cascade.config.damper_current_a - (roll ? 2.7207f : 0.0f)) < 1e-4f);
        CHECK(outer.cascade.hold_phase == POSITION_CASCADE_MOVE &&
              !s_motor.position_target_reached);
        CHECK(outer.cascade.config.roll_motion_enabled == roll);
        CHECK(outer.plan.apply_tick == (roll ? 3U * (CASCADE_POSITION_LOOP_FREQ / 250U)
                                             : CASCADE_POSITION_LOOP_FREQ / 250U));
        for (unsigned step = 0U;
             step < CASCADE_POSITION_LOOP_FREQ / 50U && !s_motor.position_target_reached;
             ++step)
        {
            tick();
        }
        CHECK(MotorOuterLoop_IsReady(&outer) && s_motor.position_target_reached);
        /* 同一到位样本之后两种板型均须完成 50 ms，位置到位状态仍即时发布。 */
        for (unsigned step = 1U; step < CASCADE_POSITION_LOOP_FREQ / 20U; ++step)
        {
            tick();
        }
        CHECK(outer.cascade.hold_phase == (roll ? POSITION_CASCADE_SETTLE : POSITION_CASCADE_MOVE));
        tick();
        CHECK(outer.cascade.hold_phase == (roll ? POSITION_CASCADE_HOLD : POSITION_CASCADE_MOVE));

        s_position_rad -= 0.5f * s_configuration.application.position_error_window_rad;
        for (unsigned step = 0U; step < RESPONSE_TICKS; ++step)
        {
            tick();
            CHECK(s_motor.position_target_reached && s_motor.position_reference_rad == 0.3f &&
                  s_motor.position_trajectory_speed_rad_s == 0.0f && s_motor.iq_target_a > 0.0f);
            if (axis == 0U)
            {
                regular_iq_a[step] = s_motor.iq_target_a;
            }
            else if (!roll)
            {
                CHECK(s_motor.iq_target_a == regular_iq_a[step]);
            }
            else
            {
                CHECK(s_motor.iq_target_a < regular_iq_a[step]);
            }
        }
        if (roll)
        {
            s_motor.position_target_rad = 0.4f;
            tick();
            CHECK(outer.cascade.hold_phase == POSITION_CASCADE_MOVE &&
                  !s_motor.position_target_reached && s_motor.position_reference_rad == 0.3f);
            CHECK(outer.cascade.speed_controller.integral_output > 0.0f);
        }
    }
}

/* 复用冻结 5665ff87 的纯核合同：正反转、收敛、acc/jerk 与前馈限幅。 */
static void check_feedforward_core(void)
{
    SpeedFeedforwardConfig config;
    SpeedFeedforwardState state, previous;
    const float dt_s = 0.0005f;
    config = (SpeedFeedforwardConfig)PARAM_APP_FEEDFORWARD_INITIALIZER;
    CHECK(!config.enabled && SpeedFeedforward_IsValid(&config));
    config.enabled = true;
    config.gain_a_per_rad_s2 = 0.2f;
    SpeedFeedforward_Reset(&state);
    float peak_a = 0.0f;
    for (unsigned tick = 0U; tick < 40000U; ++tick)
    {
        float target = tick < 10000U ? 20.0f : tick < 20000U ? 0.0f : tick < 30000U ? -20.0f : 0.0f;
        previous = state;
        CHECK(SpeedFeedforward_Update(&state, &config, target, 0.0f, dt_s, 6.0f));
        CHECK(fabsf(state.acceleration_rad_s2) <= 20.0001f);
        CHECK(fabsf(state.acceleration_rad_s2 - previous.acceleration_rad_s2) <= 0.10001f);
        CHECK(fabsf(state.current_a) <= 2.00001f && isfinite(state.speed_rad_s));
        peak_a = fmaxf(peak_a, fabsf(state.current_a));
        if (tick % 10000U == 9999U)
        {
            CHECK(fabsf(state.speed_rad_s - target) < 0.001f);
            CHECK(fabsf(state.acceleration_rad_s2) < 0.001f);
        }
    }
    CHECK(peak_a > 1.9f);
    for (unsigned tick = 0U; tick < 2000U; ++tick)
    {
        previous = state;
        CHECK(SpeedFeedforward_Update(
            &state, &config, tick < 1200U ? 20.0f : -20.0f, 0.0f, dt_s, 0.5f));
        CHECK(fabsf(state.current_a) <= 0.25001f);
        CHECK(fabsf(state.acceleration_rad_s2 - previous.acceleration_rad_s2) <= 0.10001f);
    }
    previous = state;
    CHECK(!SpeedFeedforward_Update(&state, &config, NAN, 0.0f, dt_s, 6.0f));
    CHECK(!SpeedFeedforward_Update(&state, &config, 0.0f, 0.0f, 0.01f, 6.0f));
    CHECK(!SpeedFeedforward_Update(&state, &config, 0.0f, 0.0f, dt_s, 0.0f));
    CHECK(memcmp(&state, &previous, sizeof(state)) == 0);
}

static void start_feedforward(void)
{
    setup(MOTOR_CONTROL_SPEED);
    s_configuration.application.speed_feedforward.enabled = true;
    s_configuration.application.speed_feedforward.gain_a_per_rad_s2 = 0.2f;
    s_motor.speed_target_rad_s = 20.0f;
}

static void check_feedforward_runtime(void)
{
    /* 关闭时逐拍比原速度路径，包含 PI 全部状态；标定入口也不读取前馈配置。 */
    setup(MOTOR_CONTROL_SPEED);
    tick();
    MotorControlState expected = s_motor;
    PiController expected_pi = s_pi;
    for (unsigned tick_index = 0U; tick_index < 10000U; ++tick_index)
    {
        s_speed_rad_s = sinf((float)tick_index * 0.01f) * 0.1f;
        s_motor.speed_target_rad_s = expected.speed_target_rad_s =
            tick_index % 2000U < 1000U ? 0.8f : -0.7f;
        SpeedControl_Update(&s_configuration, &expected, &expected_pi, s_speed_rad_s);
        tick();
        CHECK(s_motor.speed_ramped_rad_s == expected.speed_ramped_rad_s);
        CHECK(s_motor.iq_target_a == expected.iq_target_a);
        CHECK(memcmp(&s_pi, &expected_pi, sizeof(s_pi)) == 0);
    }
    s_configuration.application.speed_feedforward.enabled = true;
    SpeedControl_Update(&s_configuration, &s_motor, &s_pi, s_speed_rad_s);
    SpeedControl_Update(&s_configuration, &expected, &expected_pi, s_speed_rad_s);
    CHECK(s_motor.iq_target_a == expected.iq_target_a);
    CHECK(memcmp(&s_pi, &expected_pi, sizeof(s_pi)) == 0);

    start_feedforward();
    tick();
    CHECK(MotorOuterLoop_IsReady(&outer) && s_motor.uses_speed_ramp);
    CHECK(fabsf(s_motor.speed_ramped_rad_s - 0.00005f) < 0.00000001f);
    CHECK(fabsf(s_motor.iq_target_a - 0.0201002f) < 0.0000001f);
    float first_speed = s_motor.speed_ramped_rad_s;
    float first_current_a = s_motor.iq_target_a;
    for (unsigned tick_index = 0U; tick_index < 20U; ++tick_index)
    {
        tick();
    }
    MotorOuterLoop_RequestReset(&outer);
    CHECK(!MotorOuterLoop_IsReady(&outer));
    tick();
    CHECK(s_motor.speed_ramped_rad_s == first_speed && s_motor.iq_target_a == first_current_a);

    /* STOP/NONE、故障、切入位置再返回，均不能沿用旧规划与积分。 */
    s_motor.control_mode = MOTOR_CONTROL_NONE;
    tick();
    CHECK(!MotorOuterLoop_IsReady(&outer));
    s_motor.control_mode = MOTOR_CONTROL_SPEED;
    tick();
    CHECK(s_motor.speed_ramped_rad_s == first_speed && s_motor.iq_target_a == first_current_a);
    s_motor.fault_code = MOTOR_FAULT_OVERCURRENT;
    s_motor.iq_target_a = 0.0f;
    tick();
    CHECK(!MotorOuterLoop_IsReady(&outer) && s_motor.iq_target_a == 0.0f);
    s_motor.fault_code = MOTOR_FAULT_NONE;
    tick();
    CHECK(s_motor.speed_ramped_rad_s == first_speed && s_motor.iq_target_a == first_current_a);
    s_motor.control_mode = MOTOR_CONTROL_POSITION;
    tick();
    s_motor.control_mode = MOTOR_CONTROL_SPEED;
    tick();
    CHECK(s_motor.speed_ramped_rad_s == first_speed && s_motor.iq_target_a == first_current_a);

    start_feedforward();
    /* 显式预算属于速度控制接口，当前APP不调度热降额。 */
    SpeedFeedforwardState limited = {0};
    SpeedFeedforwardState planned = {0};
    for (unsigned tick_index = 0U; tick_index < 10000U; ++tick_index)
    {
        CHECK(SpeedFeedforward_Update(&planned,
                                      &s_configuration.application.speed_feedforward,
                                      20.0f,
                                      0.0f,
                                      SPEED_LOOP_TS_S,
                                      0.5f));
        s_speed_rad_s = tick_index == 0U     ? 0.0f
                        : tick_index < 1000U ? -100.0f
                                             : planned.speed_rad_s;
        CHECK(SpeedControl_UpdateOuter(
            &s_configuration, &s_motor, &s_pi, &limited, s_speed_rad_s, 0.5f));
        CHECK(s_motor.speed_ramped_rad_s == planned.speed_rad_s);
        CHECK(fabsf(s_motor.iq_target_a) <= 0.500001f && isfinite(s_pi.integral_output));
        CHECK(fabsf(planned.current_a) <= 0.250001f);
        CHECK(s_pi.proportional_gain == 0.5f && s_pi.integral_gain == 2.0f);
        CHECK(fabsf(s_pi.output_max - (0.5f - planned.current_a) / 4.0f) < 0.0000001f);
        if (tick_index > 8000U)
        {
            CHECK(fabsf(s_motor.iq_target_a) < 0.01f);
        }
    }
    CHECK(
        SpeedControl_UpdateOuter(&s_configuration, &s_motor, &s_pi, &limited, s_speed_rad_s, 0.0f));
    CHECK(s_motor.fault_code == MOTOR_FAULT_NONE);
    CHECK(s_motor.iq_target_a == 0.0f && s_pi.integral_output == 0.0f);
    s_speed_rad_s = 0.0f;
    CHECK(
        SpeedControl_UpdateOuter(&s_configuration, &s_motor, &s_pi, &limited, s_speed_rad_s, 0.5f));
    CHECK(s_motor.speed_ramped_rad_s == first_speed && s_motor.iq_target_a == first_current_a);

    start_feedforward();
    s_configuration.application.speed_feedforward.gain_a_per_rad_s2 = NAN;
    tick();
    CHECK(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);
    CHECK(!MotorOuterLoop_IsReady(&outer) && s_motor.id_target_a == 0.0f &&
          s_motor.iq_target_a == 0.0f);
    start_feedforward();
    tick();
    s_pi.integral_output = NAN;
    tick();
    CHECK(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);
    CHECK(!MotorOuterLoop_IsReady(&outer) && s_motor.iq_target_a == 0.0f);
    setup(MOTOR_CONTROL_SPEED);
    s_configuration.application.current_limit_a = 0.5f;
    s_speed_rad_s = 100.0f;
    tick();
    CHECK(MotorOuterLoop_IsReady(&outer) && s_motor.iq_target_a == -0.5f);
    CHECK(s_pi.proportional_gain == 0.5f && s_pi.integral_gain == 2.0f);
}

static void check_position_plan_deadline(void)
{
    setup(MOTOR_CONTROL_POSITION);
    tick();
    for (unsigned i = 0; i <= outer.plan.work.lead_ticks; ++i)
    {
        tick();
    }
    CHECK(outer.plan.state == PLAN_IDLE && MotorOuterLoop_IsReady(&outer));
    s_motor.position_target_rad = 0.4f;
    tick_without_foreground();
    MotorPositionPlan plan;
    CHECK(MotorOuterLoop_TakePositionPlan(&outer, &plan));
    for (unsigned i = 0U; outer.plan.tick != outer.plan.apply_tick && i < plan.lead_ticks; ++i)
    {
        tick_without_foreground();
    }
    CHECK(outer.plan.tick == outer.plan.apply_tick);
    PositionCascadeState cascade = outer.cascade;
    PositionOtgReference reference = outer.position_otg.reference;
    float iq_target_a = s_motor.iq_target_a;
    uint32_t frozen_tick = outer.plan.tick;
    tick_without_foreground();
    CHECK(outer.plan.missed_deadline);
    for (unsigned i = 0; i < 3; ++i)
    {
        tick_without_foreground();
    }
    CHECK(s_motor.fault_code == MOTOR_FAULT_NONE && MotorOuterLoop_IsReady(&outer));
    CHECK(outer.plan.tick == frozen_tick && s_motor.iq_target_a == iq_target_a);
    CHECK(memcmp(&cascade, &outer.cascade, sizeof(cascade)) == 0);
    CHECK(memcmp(&reference, &outer.position_otg.reference, sizeof(reference)) == 0);
    CHECK(MotorOuterLoop_BuildPositionPlan(&plan));
    CHECK(MotorOuterLoop_PublishPositionPlan(&outer, &plan, true));
    tick_without_foreground();
    CHECK(!outer.plan.missed_deadline && s_motor.fault_code == MOTOR_FAULT_NONE);
    CHECK(outer.plan.tick == frozen_tick + 1U && outer.position_otg.target_rad == 0.4f);

    s_motor.position_target_rad = 0.5f;
    tick_without_foreground();
    CHECK(MotorOuterLoop_TakePositionPlan(&outer, &plan));
    for (unsigned i = 0U; outer.plan.tick != outer.plan.apply_tick && i < plan.lead_ticks; ++i)
    {
        tick_without_foreground();
    }
    CHECK(outer.plan.tick == outer.plan.apply_tick);
    tick_without_foreground();
    CHECK(outer.plan.missed_deadline);
    CHECK(!MotorOuterLoop_PublishPositionPlan(&outer, &plan, false));
    tick_without_foreground();
    CHECK(!outer.plan.missed_deadline && s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);

    setup(MOTOR_CONTROL_POSITION);
    tick_without_foreground();
    for (unsigned i = 0U; i < outer.plan.work.lead_ticks; ++i)
    {
        tick_without_foreground();
    }
    tick_without_foreground();
    CHECK(outer.plan.missed_deadline && s_motor.fault_code == MOTOR_FAULT_NONE);
    s_configuration.application.position_acceleration_rad_s2 = NAN;
    tick_without_foreground();
    CHECK(!outer.plan.missed_deadline && s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);
}

#if BSP_BOARD == BSP_BOARD_AT32F456
/**
 * @brief 检查两轴用实际外环执行整形后的速度上限、刹停时序和位置跟踪。
 * @param[in] preset 夹具所用的 Pitch 或 Yaw 轴，须在用例内保持有效。
 * @param[in] expected_delay_ticks 预期的最后一个抽头延时，单位为外环拍。
 */
static void check_stop_shaping(const MotorAxisPreset *preset, unsigned expected_delay_ticks)
{
    setup(MOTOR_CONTROL_POSITION);
    s_configuration.preset = preset;
    s_configuration.application.axis_profile.magic = 1U;
    s_configuration.application.axis_profile.minimum_position_rad = -1.5f;
    s_configuration.application.axis_profile.maximum_position_rad = 1.5f;
    s_configuration.application.axis_profile.maximum_speed_rad_s = 0.6f;
    tick();
    s_motor.position_target_rad = -1.2f;
    bool has_lag = false;
    bool has_cruise = false;
    bool delayed_after_raw_finish = false;
    unsigned held_tail_ticks = 0U;
    for (unsigned i = 0U; i < 6U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        tick();
        if (!MotorOuterLoop_IsReady(&outer))
        {
            break;
        }
        s_position_rad = s_motor.position_reference_rad;
        s_speed_rad_s = s_motor.position_trajectory_speed_rad_s;
        CHECK(fabsf(s_speed_rad_s) <= 0.600001f);
        CHECK(s_position_rad >= -1.200001f && s_position_rad <= 0.300001f);
        has_lag |= s_position_rad - outer.position_otg.reference.position_rad > 0.01f;
        has_cruise |= fabsf(s_speed_rad_s + 0.6f) < 0.000001f;
        if (outer.position_otg.finished && outer.position_otg.target_rad == -1.2f &&
            outer.stop_shaper.tail_ticks != 0U)
        {
            delayed_after_raw_finish = true;
            ++held_tail_ticks;
            CHECK(!s_motor.position_target_reached);
        }
        if (s_motor.position_target_reached && outer.position_otg.target_rad == -1.2f)
        {
            break;
        }
    }
    CHECK(MotorOuterLoop_IsReady(&outer) && s_motor.fault_code == MOTOR_FAULT_NONE);
    CHECK(has_lag && has_cruise && delayed_after_raw_finish);
    CHECK(held_tail_ticks == expected_delay_ticks);
    CHECK(s_motor.position_target_reached && s_position_rad == -1.2f && s_speed_rad_s == 0.0f);
    CHECK(s_motor.position_trajectory_acceleration_rad_s2 == 0.0f);
    s_motor.control_mode = MOTOR_CONTROL_VQ;
    tick();
    CHECK(!outer.stop_shaper.armed && outer.stop_shaper.tail_ticks == 0U);
}
#endif

static void check_roll_sustained_phase_current(void)
{
    static const MotorAxisPreset s_roll = {.joint = MOTOR_JOINT_ROLL};
    FocState foc = {0};
    FluxObserverState observer = {0};
    setup(MOTOR_CONTROL_POSITION);
    s_configuration.preset = &s_roll;
    foc.phase_current_a.b = -7.01f;
    for (unsigned tick_index = 0; tick_index < 5U * FOC_FREQ - 1U; ++tick_index)
    {
        (void)MotorControl_Step(&s_configuration, &foc, &s_motor, &s_encoder, &observer);
    }
    CHECK(s_motor.fault_code == MOTOR_FAULT_NONE);
    if (MOTOR_FIVE_PROTECTIONS_ENABLED)
    {
        CHECK(s_motor.roll_phase_overlimit_ticks == 0U);
        return;
    }
    CHECK(s_motor.roll_phase_overlimit_ticks == 5U * FOC_FREQ - 1U);
    foc.phase_current_a.b = -7.0f;
    (void)MotorControl_Step(&s_configuration, &foc, &s_motor, &s_encoder, &observer);
    CHECK(s_motor.roll_phase_overlimit_ticks == 0U);
    for (unsigned tick_index = 0; tick_index < 5U * FOC_FREQ; ++tick_index)
    {
        foc.phase_current_a.a = (tick_index & 1U) ? 7.01f : 0.0f;
        foc.phase_current_a.c = (tick_index & 1U) ? 0.0f : -7.01f;
        (void)MotorControl_Step(&s_configuration, &foc, &s_motor, &s_encoder, &observer);
    }
    CHECK(s_motor.fault_code == MOTOR_FAULT_OVERCURRENT);
    setup(MOTOR_CONTROL_SPEED);
    s_configuration.preset = &s_roll;
    s_motor.roll_phase_overlimit_ticks = 5U * FOC_FREQ - 1U;
    (void)MotorControl_Step(&s_configuration, &foc, &s_motor, &s_encoder, &observer);
    CHECK(s_motor.fault_code == MOTOR_FAULT_NONE && s_motor.roll_phase_overlimit_ticks == 0U);
}

/** @brief 执行单项核心组合合同；失败返回非零，不接触硬件。 */
#if BSP_BOARD == BSP_BOARD_AT32F456
/** @brief MIT 阻尼低通衰减测速阶跃，稳态保持原系数且不会提前判定到位。 */
static void check_mit_damping_filter(void)
{
    setup(MOTOR_CONTROL_POSITION);
    s_configuration.application.axis_profile.minimum_position_rad = -2.0f;
    s_configuration.application.axis_profile.maximum_position_rad = 2.0f;
    tick();
    outer.stream = (PositionStream){
        .mode = PROTOCOL_CYCLIC_ARM_MIT,
        .applied = 1U,
        .reference = {.position_rad = s_position_rad},
        .settled = true,
        .scale = 1.0f,
        .measured_output_rad = s_position_rad,
        .kd_a_rad_s = 1.0f,
        .slew_a_per_tick = 1.0f,
    };
    s_speed_rad_s = 0.2f;
    tick();
    CHECK(s_motor.iq_target_a < 0.0f && s_motor.iq_target_a > -0.01f);
    CHECK(!s_motor.position_target_reached);
    for (unsigned i = 0U; i < 280U; ++i)
    {
        tick();
    }
    CHECK(fabsf(s_motor.iq_target_a + 0.2f) < 0.001f);
    s_speed_rad_s = 0.0f;
    for (unsigned i = 0U; i < 280U; ++i)
    {
        tick();
    }
    CHECK(fabsf(s_motor.iq_target_a) < 0.001f && s_motor.position_target_reached);
    outer.stream = (PositionStream){0};
}

static void check_mit_brake_current(void)
{
    for (int direction = -1; direction <= 1; direction += 2)
    {
        setup(MOTOR_CONTROL_POSITION);
        s_configuration.application.current_limit_a = 7.0f;
        s_configuration.application.axis_profile.minimum_position_rad = -2.0f;
        s_configuration.application.axis_profile.maximum_position_rad = 2.0f;
        tick();
        /* 重放 Roll 联动中旧正向电流尚未卸下、参考已反向的采样。 */
        s_position_rad = direction * 0.630f;
        s_speed_rad_s = direction * 2.8f;
        s_motor.iq_target_a = direction * 5.944f;
        outer.stream = (PositionStream){
            .mode = PROTOCOL_CYCLIC_ARM_MIT,
            .applied = 1U,
            .reference = {direction * -0.063f, direction * -0.030f, 0.0f},
            .scale = 1.0f,
            .measured_output_rad = s_position_rad,
            .kp_a_rad = 40.0f / 0.55132875f,
            .kd_a_rad_s = 0.8f / 0.55132875f,
            .iq_per_nm = 1.0f / 0.55132875f,
            .feedforward_nm = direction * 0.886f,
            .slew_a_per_tick = 0.003f,
        };
        for (unsigned i = 0U; i < 72U; ++i)
        {
            const float previous_a = s_motor.iq_target_a;
            tick();
            CHECK((previous_a - s_motor.iq_target_a) * direction > 0.0f);
            CHECK(fabsf(previous_a - s_motor.iq_target_a) <= 0.087501f);
        }
        CHECK(s_motor.iq_target_a * direction < 0.0f);
        for (unsigned i = 0U; i < 160U; ++i)
        {
            tick();
            CHECK(fabsf(s_motor.iq_target_a) <= 7.0f);
        }
        CHECK(s_motor.iq_target_a == direction * -7.0f && s_motor.fault_code == MOTOR_FAULT_NONE);
        /* 追随运动方向增加驱动力矩时继续使用会话斜率。 */
        outer.stream.reference.position_rad = direction * 1.0f;
        const float braking_a = s_motor.iq_target_a;
        tick();
        CHECK(fabsf(s_motor.iq_target_a - braking_a - direction * 0.003f) < 0.00001f);
        outer.stream = (PositionStream){0};
    }
}

/** @brief 回放两种坐标方向，检查静止积分、最终电流余量和改目标时卸载。 */
static void check_mit_terminal_current(void)
{
    for (int direction = -1; direction <= 1; direction += 2)
    {
        setup(MOTOR_CONTROL_POSITION);
        s_configuration.application.current_limit_a = 1.0f;
        s_configuration.application.axis_profile.minimum_position_rad = -2.0f;
        s_configuration.application.axis_profile.maximum_position_rad = 2.0f;
        tick();
        s_motor.iq_target_a = 0.0f;
        outer.stream = (PositionStream){
            .mode = PROTOCOL_CYCLIC_ARM_MIT,
            .applied = 1U,
            .reference = {.position_rad = s_position_rad + direction * 0.01f},
            .settled = true,
            .scale = direction,
            .motor_origin_rad = s_position_rad,
            .kp_a_rad = 1.0f,
            .iq_per_nm = direction,
            .slew_a_per_tick = 0.005f,
            .terminal_integral = true,
            .ki_a_rad_s = 100.0f,
            .integral_limit_a = 0.2f,
        };
        tick();
        CHECK(outer.stream.integral_a == 0.0f); /* 基础 P 项已占满首拍斜率。 */
        for (unsigned i = 0U; i < 1000U; ++i)
        {
            tick();
        }
        CHECK(fabsf(outer.stream.integral_a - direction * 0.2f) < 1.0e-6f);
        outer.stream.feedforward_nm = 2.0f;
        outer.stream.reference.position_rad = s_position_rad - direction * 0.01f;
        for (unsigned i = 0U; i < 800U; ++i)
        {
            tick();
        }
        CHECK(fabsf(outer.stream.integral_a) < 0.001f);
        CHECK(s_motor.iq_target_a == direction * 1.0f);
        outer.stream.reference.position_rad = s_position_rad + direction * 0.01f;
        for (unsigned i = 0U; i < 100U; ++i)
        {
            tick();
        }
        CHECK(fabsf(outer.stream.integral_a) < 0.001f);

        outer.stream.feedforward_nm = 0.0f;
        for (unsigned i = 0U; i < 1500U; ++i)
        {
            tick();
        }
        CHECK(fabsf(outer.stream.integral_a - direction * 0.2f) < 1.0e-6f);
        outer.stream.settled = false;
        outer.stream.reference.speed_rad_s = direction * 1.0f;
        for (unsigned i = 0U; i <= 240U; ++i)
        {
            float prior_a = s_motor.iq_target_a;
            tick();
            CHECK(fabsf(s_motor.iq_target_a - prior_a) <= 0.005001f);
        }
        CHECK(fabsf(outer.stream.integral_a) < 1.0e-6f);
        CHECK(s_motor.fault_code == MOTOR_FAULT_NONE);
        outer.stream = (PositionStream){0};
    }

    /* v1.14.7：检查停稳软冻结缓滑积分、35 ms 提前冻结窗以及 40:1 减速轴低速有界扰动积分。 */
    setup(MOTOR_CONTROL_POSITION);
    s_configuration.application.current_limit_a = 7.0f;
    s_configuration.application.axis_profile.minimum_position_rad = -100.0f;
    s_configuration.application.axis_profile.maximum_position_rad = 100.0f;
    tick();
    s_motor.iq_target_a = 0.0f;
    s_position_rad = 0.0f;
    s_speed_rad_s = 0.03f * 40.0f; /* 输出轴 0.03 rad/s (1.72°/s) 朝目标缓滑 */
    s_motor.position_velocity_filtered_rad_s = s_speed_rad_s;
    outer.stream = (PositionStream){
        .mode = PROTOCOL_CYCLIC_ARM_MIT,
        .applied = 1U,
        .reference = {.position_rad = 0.01f * 40.0f}, /* 距目标 0.57° */
        .settled = true,
        .scale = 40.0f,
        .kp_a_rad = 0.5f,
        .iq_per_nm = 1.0f / 3.204f,
        .slew_a_per_tick = 0.02f,
        .terminal_integral = true,
        .ki_a_rad_s = 2.0f,
        .integral_limit_a = 3.0f,
    };
    for (unsigned i = 0U; i < 120U; ++i)
    {
        tick();
    }
    CHECK(outer.stream.integral_a > 0.01f); /* 缓滑期间继续柔和补力 */
    s_speed_rad_s = 0.0f;
    s_motor.position_velocity_filtered_rad_s = 0.0f;
    /* 减速轴 0.15° 仍满权修正，进入 0.13° 死区（0.115°）立刻冻结并保留支撑防静摩擦反跳。 */
    outer.stream.reference.position_rad = 0.0026f * 40.0f;
    const float before_full = outer.stream.integral_a;
    for (unsigned i = 0U; i < 40U; ++i)
    {
        tick();
    }
    CHECK(fabsf(outer.stream.integral_a - before_full - 0.00208f) < 1.0e-5f);
    const float before_freeze = outer.stream.integral_a;
    outer.stream.reference.position_rad = 0.0020f * 40.0f;
    for (unsigned i = 0U; i < 40U; ++i)
    {
        tick();
    }
    CHECK(fabsf(outer.stream.integral_a - before_freeze) < 1.0e-6f);
    /* 以 0.055 rad/s 逼近，35 ms 预测剩余 < 0.05° 时应立刻冻结。 */
    outer.stream.reference.position_rad = 0.0025f * 40.0f;
    s_speed_rad_s = 0.055f * 40.0f;
    s_motor.position_velocity_filtered_rad_s = s_speed_rad_s;
    for (unsigned i = 0U; i < 20U; ++i)
    {
        tick();
    }
    CHECK(fabsf(outer.stream.integral_a - before_freeze) < 1.0e-6f);

    /* 40:1 减速轴低速运动（0.20 rad/s）积分封顶于 6% 限流（0.42 A），脱粘超速冻结，反向 4 倍速泄放。 */
    outer.stream.settled = false;
    outer.stream.integral_a = 0.0f;
    outer.stream.reference.position_rad = 0.02f * 40.0f;
    outer.stream.reference.speed_rad_s = 0.20f * 40.0f;
    s_speed_rad_s = 0.15f * 40.0f;
    s_motor.position_velocity_filtered_rad_s = s_speed_rad_s;
    for (unsigned i = 0U; i < 2000U; ++i)
    {
        tick();
    }
    CHECK(fabsf(outer.stream.integral_a - 0.42f) < 1.0e-4f);
    /* 脱粘加速超参考 > 0.06 rad/s 时应冻结同向运动积分不再增长。 */
    outer.stream.integral_a = 0.20f;
    s_speed_rad_s = 0.30f * 40.0f;
    s_motor.position_velocity_filtered_rad_s = s_speed_rad_s;
    for (unsigned i = 0U; i < 40U; ++i)
    {
        tick();
    }
    CHECK(fabsf(outer.stream.integral_a - 0.20f) < 1.0e-5f);
    /* 误差反向时应按 4 倍速快速泄放旧积分，避免过冲后滞留。 */
    outer.stream.integral_a = 0.42f;
    s_speed_rad_s = 0.15f * 40.0f;
    s_motor.position_velocity_filtered_rad_s = s_speed_rad_s;
    outer.stream.reference.position_rad = -0.02f * 40.0f;
    for (unsigned i = 0U; i < 200U; ++i)
    {
        tick();
    }
    CHECK(outer.stream.integral_a < 0.22f);
    outer.stream.reference.speed_rad_s = 1.2f * 40.0f;
    for (unsigned i = 0U; i < 300U; ++i)
    {
        tick();
    }
    CHECK(fabsf(outer.stream.integral_a) < 1.0e-5f);

    /* 1:1 直驱 Roll 减速尾段（0.20 rad/s）积分封顶于 24% 限流（1.68 A），高速 0.80 rad/s 卸载归零。 */
    outer.stream = (PositionStream){
        .mode = PROTOCOL_CYCLIC_ARM_MIT,
        .applied = 1U,
        .reference = {.position_rad = 0.02f, .speed_rad_s = 0.20f},
        .settled = false,
        .scale = 1.0f,
        .kp_a_rad = 40.0f,
        .iq_per_nm = 1.0f / 0.55132875f,
        .slew_a_per_tick = 0.03f,
        .terminal_integral = true,
        .ki_a_rad_s = 250.0f,
        .integral_limit_a = 4.0f,
    };
    s_speed_rad_s = 0.20f;
    s_motor.position_velocity_filtered_rad_s = 0.20f;
    for (unsigned i = 0U; i < 2000U; ++i)
    {
        tick();
    }
    CHECK(fabsf(outer.stream.integral_a - 1.68f) < 1.0e-4f);
    /* ZVD 尾段参考速度量化归零但 settled 尚未置位时必须保持积分，不提前卸载丢力。 */
    outer.stream.reference.speed_rad_s = 0.0f;
    for (unsigned i = 0U; i < 160U; ++i)
    {
        tick();
    }
    CHECK(fabsf(outer.stream.integral_a - 1.68f) < 1.0e-4f);
    outer.stream.reference.speed_rad_s = 0.80f;
    for (unsigned i = 0U; i < 300U; ++i)
    {
        tick();
    }
    CHECK(fabsf(outer.stream.integral_a) < 1.0e-5f);
    /* 两个方向都只退静稳同向积分（0.123° 窗内 1.5 A/s 退流），不卸重力前馈，不在滑动中卸力。 */
    outer.stream.settled = true;
    outer.stream.reference.speed_rad_s = 0.0f;
    for (int direction = -1; direction <= 1; direction += 2)
    {
        outer.stream.reference.position_rad = 0.0f;
        outer.stream.integral_a = direction * 0.2f;
        outer.stream.feedforward_nm = direction * 0.1f;
        s_motor.iq_target_a = direction * 0.38f;
        s_speed_rad_s = direction * 0.03f;
        s_motor.position_velocity_filtered_rad_s = s_speed_rad_s;
        tick();
        CHECK(outer.stream.integral_a == direction * 0.2f);
        s_speed_rad_s = 0.0f;
        s_motor.position_velocity_filtered_rad_s = 0.0f;
        for (unsigned i = 0U; i < 400U; ++i)
        {
            tick();
        }
        CHECK(fabsf(direction * outer.stream.integral_a - 0.05f) < 1.0e-5f);
        /* 误差超出 0.123° 窗（0.143°）后重新恢复正向纠偏积分（多拍越过首拍 P 项斜率占用）。 */
        outer.stream.reference.position_rad = direction * 0.0025f;
        for (unsigned i = 0U; i < 10U; ++i)
        {
            tick();
        }
        CHECK(direction * outer.stream.integral_a > 0.05f);
        outer.stream.reference.position_rad = 0.0f;
        for (unsigned i = 0U; i < 500U; ++i)
        {
            tick();
        }
        CHECK(outer.stream.integral_a == 0.0f);
        CHECK(fabsf(s_motor.iq_target_a - outer.stream.feedforward_nm * outer.stream.iq_per_nm) <
              1.0e-5f);
        outer.stream.integral_a = -direction * 0.05f;
        tick();
        CHECK(outer.stream.integral_a == -direction * 0.05f);
    }
    outer.stream = (PositionStream){0};
}

static void check_cyclic_braking(const MotorAxisPreset *preset)
{
    setup(MOTOR_CONTROL_POSITION);
    s_configuration.preset = preset;
    s_configuration.application.axis_profile.maximum_position_rad = 2.0f;
    s_configuration.application.axis_profile.minimum_position_rad = -2.0f;
    tick();
    outer.stream =
        (PositionStream){.mode = 2U, .applied = 1U, .reference = {s_position_rad, 0.30f, 0.2f}};
    tick();
    CHECK(outer.ready && fabsf(s_motor.position_trajectory_speed_rad_s - 0.30f) < 0.00001f);
    outer.stream.braking = true;
    float old_acceleration = 0.2f;
    for (unsigned i = 0U; i < 6000U; ++i)
    {
        tick();
        CHECK(s_motor.fault_code == MOTOR_FAULT_NONE && outer.ready);
        CHECK(fabsf(s_motor.iq_target_a) <= s_configuration.application.current_limit_a);
        CHECK(fabsf(s_motor.position_trajectory_acceleration_rad_s2 - old_acceleration) <=
              0.00251f);
        old_acceleration = s_motor.position_trajectory_acceleration_rad_s2;
        s_position_rad = s_motor.position_reference_rad;
        s_speed_rad_s = s_motor.position_trajectory_speed_rad_s;
    }
    CHECK(outer.stream.settled && outer.position_otg.finished);
    CHECK(s_motor.position_target_reached && s_motor.position_reference_rad > 0.30f);
    CHECK(s_motor.position_trajectory_speed_rad_s == 0.0f);
    /* 本地刹停后保留原参考。40:1 减速轴的 0.5 mrad 输出静差允许交接。 */
    const float target = outer.stream.reference.position_rad;
    s_configuration.application.position_error_window_rad = 0.001f;
    s_position_rad = target - 0.020f;
    s_speed_rad_s = 0.0f;
    tick();
    CHECK(!s_motor.position_target_reached);
    CHECK(PositionStream_CanTransfer(
        &outer.position_otg, target, target - s_position_rad, 0, 40, false));
    CHECK(!PositionStream_CanTransfer(&outer.position_otg, target + 0.01f, 0, 0, 40, false));
    /* 以各轴对应电机角的最近 binary32 表示测试边界及相邻一格，两侧同样含边界。 */
    const float ratios[] = {1.0f, 40.0f};
    for (unsigned i = 0; i < 2U; ++i)
    {
        const float ratio = ratios[i];
        const float edge = (float)(0.1 * 3.14159265358979323846 / 180.0 * ratio);
        for (int sign = -1; sign <= 1; sign += 2)
        {
            CHECK(PositionStream_CanTransfer(
                &outer.position_otg, target, sign * nextafterf(edge, 0.0f), 0, ratio, false));
            CHECK(PositionStream_CanTransfer(
                &outer.position_otg, target, sign * edge, 0, ratio, false));
            CHECK(!PositionStream_CanTransfer(
                &outer.position_otg, target, sign * nextafterf(edge, INFINITY), 0, ratio, false));
            const float handback_edge = (float)(3.14159265358979323846 / 180.0 * ratio);
            const float observed_error_rad = sign * 0.003002f * ratio;
            CHECK(!PositionStream_CanTransfer(
                &outer.position_otg, target, observed_error_rad, 0, ratio, false));
            CHECK(PositionStream_CanTransfer(
                &outer.position_otg, target, observed_error_rad, 0, ratio, true));
            CHECK(PositionStream_CanTransfer(&outer.position_otg,
                                             target,
                                             sign * handback_edge,
                                             sign * 0.01f * ratio,
                                             ratio,
                                             true));
            CHECK(!PositionStream_CanTransfer(&outer.position_otg,
                                              target,
                                              sign * nextafterf(handback_edge, INFINITY),
                                              0,
                                              ratio,
                                              true));
        }
    }
    CHECK(!PositionStream_CanTransfer(&outer.position_otg, target, 0, -0.401f, 40, false));
    CHECK(!PositionStream_CanTransfer(&outer.position_otg, target, 0, -0.401f, 40, true));
    CHECK(!PositionStream_CanTransfer(&outer.position_otg, target, NAN, 0, 40, true));
    CHECK(!PositionStream_CanTransfer(&outer.position_otg, target + 0.01f, 0, 0, 40, true));
    PositionOtg unfinished = outer.position_otg;
    unfinished.finished = false;
    CHECK(!PositionStream_CanTransfer(&unfinished, target, 0, 0, 40, true));
    outer.stream = (PositionStream){0};
}
#endif

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        return 2;
    }
    if (strcmp(argv[1], "configuration") == 0)
    {
        check_configuration();
    }
    else if (strcmp(argv[1], "validation") == 0)
    {
        check_validation();
    }
    else if (strcmp(argv[1], "feedforward") == 0)
    {
        check_feedforward_core();
        check_feedforward_runtime();
    }
    else
    {
        check_runtime();
        check_roll_position_hold();
        check_position_plan_deadline();
        check_roll_sustained_phase_current();
#if BSP_BOARD == BSP_BOARD_AT32F456
        static const MotorAxisPreset s_pitch = {.joint = MOTOR_JOINT_PITCH};
        static const MotorAxisPreset s_yaw = {.joint = MOTOR_JOINT_YAW};
        static const MotorAxisPreset s_roll = {.joint = MOTOR_JOINT_ROLL};
        check_mit_brake_current();
        check_mit_damping_filter();
        check_mit_terminal_current();
        check_cyclic_braking(&s_roll);
        check_cyclic_braking(&s_pitch);
        check_cyclic_braking(&s_yaw);
        check_stop_shaping(
            &s_pitch, POSITION_STOP_SHAPER_MAX_DELAY_SAMPLES * POSITION_STOP_SHAPER_SAMPLE_TICKS);
        check_stop_shaping(&s_yaw,
                           2U * YAW_STOP_SHAPER_HALF_SAMPLES * POSITION_STOP_SHAPER_SAMPLE_TICKS);
#endif
    }
    printf("core outer %s: %s\n", argv[1], s_failures == 0U ? "PASS" : "FAIL");
    return s_failures == 0U ? 0 : 1;
}

void Foc_Step(const MotorConfiguration *configuration,
              FocState *foc,
              MotorControlState *motor,
              FocControlLaw law,
              float phase,
              float speed,
              float d_reference,
              float q_reference)
{
    (void)law;
    (void)d_reference;
    (void)q_reference;
    Foc_RunCurrent(configuration, foc, motor, phase, speed);
}
