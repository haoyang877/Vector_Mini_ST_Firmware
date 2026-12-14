/* 基础串级离线检查：独立算术期望、限幅/抗饱和、滤波、复位和拒绝不发布。 */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "position_control.h"
#include "application_config.h"

static PositionCascadeState cascade;

static PositionCascadeConfig config(void)
{
    PositionCascadeConfig value = {0};
    value.update_period_s = 0.001f;
    value.target_position = 0.2f;
    value.position_error_window = 0.001f;
    value.velocity_filter_hz = 0.0f;
    value.maximum_speed = 0.4f;
    value.speed_limit_rad_s = 0.5f;
    value.position_kp = 2.0f;
    value.position_kd = 0.5f;
    value.speed_kp = 0.25f;
    value.speed_ki = 0.5f;
    value.current_limit_a = 4.0f;
    return value;
}

static void test_direct_control(void)
{
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    PositionCascade_Reset(&cascade);
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0.1f, &output));
    assert(output.position_reference == 0.2f);
    assert(fabsf(output.speed_reference - 0.35f) < 0.000001f);
    assert(fabsf(output.iq_reference - 0.2505f) < 0.000001f);
    assert(!output.target_reached);
    value.target_position = 0.3f;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0.1f, &output));
    assert(output.position_reference == 0.3f);
    assert(output.speed_reference == 0.5f);
    assert(fabsf(output.iq_reference - 0.4013f) < 0.000001f);
    value.target_position = 0;
    PositionCascade_Reset(&cascade);
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0.1f, &output));
    assert(fabsf(output.speed_reference + 0.05f) < 0.000001f);
    assert(fabsf(output.iq_reference + 0.1503f) < 0.000001f);
}

static void test_limits_and_anti_windup(void)
{
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.target_position = 10;
    value.speed_kp = 10;
    PositionCascade_Reset(&cascade);
    for (unsigned index = 0; index < 1000U; ++index)
    {
        assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
        assert(output.speed_reference == 0.5f);
        assert(output.iq_reference == 4);
    }
    value.target_position = -10;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    assert(output.speed_reference == -0.5f && output.iq_reference == -4);
    value.target_position = 0;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    assert(output.iq_reference == 0 && output.target_reached);

    value = config();
    value.speed_limit_rad_s = 2;
    value.target_position = 10;
    PositionCascade_Reset(&cascade);
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    assert(fabsf(output.speed_reference - 0.6f) < 0.000001f);
}

static void test_filter_and_reset(void)
{
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    float ratio = 6.2831853072f * 10.0f * value.update_period_s;
    float alpha = ratio / (1.0f + ratio);
    value.velocity_filter_hz = 10;
    PositionCascade_Reset(&cascade);
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 1, &output));
    assert(fabsf(output.speed_feedback_rad_s - alpha) < 0.000001f);
    value.velocity_filter_hz = 0;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 1, &output));
    assert(output.speed_feedback_rad_s == 1);
    PositionCascade_Reset(&cascade);
    assert(!cascade.configured);
    value.target_position = 0;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    assert(output.iq_reference == 0 && output.target_reached);
}

static void test_invalid_inputs(void)
{
    static const size_t offsets[] = {offsetof(PositionCascadeConfig, update_period_s),
                                     offsetof(PositionCascadeConfig, target_position),
                                     offsetof(PositionCascadeConfig, position_error_window),
                                     offsetof(PositionCascadeConfig, maximum_speed),
                                     offsetof(PositionCascadeConfig, current_limit_a)};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output = {1, 2, 3, 4, true};
    unsigned char before[sizeof(output)];
    memcpy(before, &output, sizeof(output));
    PositionCascade_Reset(&cascade);
    for (size_t index = 0; index < sizeof(offsets) / sizeof(offsets[0]); ++index)
    {
        PositionCascadeConfig invalid = value;
        float bad = NAN;
        memcpy((unsigned char *)&invalid + offsets[index], &bad, sizeof(bad));
        assert(!PositionCascade_UpdateControl(&cascade, &invalid, 0, 0, &output));
        assert(memcmp(before, &output, sizeof(output)) == 0);
    }
    assert(!PositionCascade_UpdateControl(&cascade, NULL, 0, 0, &output));
    assert(!PositionCascade_UpdateControl(&cascade, &value, NAN, 0, &output));
    assert(!PositionCascade_UpdateControl(&cascade, &value, 0, INFINITY, &output));
    assert(!PositionCascade_UpdateControl(&cascade, &value, 0, 0, NULL));
    value.speed_kp = FLT_MAX;
    assert(!PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
}

static void test_instance_isolation(void)
{
    PositionCascadeState reference[2] = {0}, interleaved[2] = {0};
    PositionCascadeControlOutput expected[2], actual[2];
    PositionCascadeConfig goals[2] = {config(), config()};
    goals[1].target_position = -0.35f;
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        for (unsigned step = 0; step < 7; ++step)
        {
            assert(PositionCascade_UpdateControl(
                &reference[axis], &goals[axis], 0.0f, 0.1f, &expected[axis]));
        }
    }
    for (unsigned step = 0; step < 7; ++step)
    {
        for (unsigned axis = 0; axis < 2; ++axis)
        {
            assert(PositionCascade_UpdateControl(
                &interleaved[axis], &goals[axis], 0.0f, 0.1f, &actual[axis]));
        }
    }
    for (unsigned axis = 0; axis < 2; ++axis)
    {
        assert(actual[axis].iq_reference == expected[axis].iq_reference);
        assert(actual[axis].position_reference == goals[axis].target_position);
    }
    PositionCascade_Reset(&interleaved[0]);
    assert(!interleaved[0].configured && interleaved[1].configured);
}

static void test_hold_confirmation_and_hysteresis(void)
{
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    PositionCascade_Reset(&cascade);
    value.target_position = 0.0f;
    value.hold_confirm_ticks = 50U;
    const float quiet_position_rad = -0.5f * value.position_error_window;
    for (unsigned step = 0U; step < 30U; ++step)
    {
        assert(PositionCascade_UpdateControl(&cascade, &value, quiet_position_rad, 0.0f, &output));
    }
    assert(cascade.hold_phase == POSITION_CASCADE_SETTLE);
    assert(PositionCascade_UpdateControl(&cascade, &value, quiet_position_rad, 0.04f, &output));
    for (unsigned step = 0U; step < 50U; ++step)
    {
        assert(PositionCascade_UpdateControl(&cascade, &value, quiet_position_rad, 0.0f, &output));
        assert(cascade.hold_phase == POSITION_CASCADE_SETTLE);
    }
    const float integral_before_hold_a = cascade.speed_controller.integral_output;
    const float iq_before_hold_a = output.iq_reference;
    assert(PositionCascade_UpdateControl(&cascade, &value, quiet_position_rad, 0.0f, &output));
    assert(cascade.hold_phase == POSITION_CASCADE_HOLD && output.target_reached);
    assert(cascade.speed_controller.integral_output == integral_before_hold_a);
    assert(output.iq_reference == iq_before_hold_a);

    const float small_disturbance_rad = -1.25f * value.position_error_window;
    assert(PositionCascade_UpdateControl(&cascade, &value, small_disturbance_rad, 0.0f, &output));
    assert(cascade.hold_phase == POSITION_CASCADE_HOLD && !output.target_reached);
    assert(cascade.speed_controller.integral_output == integral_before_hold_a);
    assert(output.iq_reference > iq_before_hold_a);
    assert(PositionCascade_UpdateControl(&cascade, &value, quiet_position_rad, 0.06f, &output));
    assert(cascade.hold_phase == POSITION_CASCADE_HOLD && !output.target_reached);
    assert(PositionCascade_UpdateControl(&cascade, &value, quiet_position_rad, 0.081f, &output));
    assert(cascade.hold_phase == POSITION_CASCADE_SETTLE);
    assert(cascade.speed_controller.integral_output < integral_before_hold_a);

    for (unsigned step = 0U; step <= 50U; ++step)
    {
        assert(PositionCascade_UpdateControl(&cascade, &value, quiet_position_rad, 0.0f, &output));
    }
    assert(cascade.hold_phase == POSITION_CASCADE_HOLD);
    assert(PositionCascade_UpdateControl(
        &cascade, &value, -1.51f * value.position_error_window, 0.0f, &output));
    assert(cascade.hold_phase == POSITION_CASCADE_SETTLE);
}

static void test_hold_limit_and_new_reference(void)
{
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    PositionCascade_Reset(&cascade);
    value.target_position = 0.0f;
    value.speed_ki = 4.0f;
    value.hold_confirm_ticks = 50U;
    for (unsigned step = 0U; step < 100U; ++step)
    {
        assert(PositionCascade_UpdateControl(&cascade, &value, -0.1f, 0.0f, &output));
    }
    assert(cascade.hold_phase == POSITION_CASCADE_SETTLE);
    for (unsigned step = 0U; step <= 50U; ++step)
    {
        assert(PositionCascade_UpdateControl(&cascade, &value, 0.0f, 0.0f, &output));
    }
    assert(cascade.hold_phase == POSITION_CASCADE_HOLD && output.iq_reference > 0.125f);
    value.target_position = 0.1f;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0.0f, 0.0f, &output));
    assert(cascade.hold_phase == POSITION_CASCADE_MOVE);
    PositionCascade_Reset(&cascade);
    assert(cascade.hold_phase == POSITION_CASCADE_MOVE &&
           cascade.speed_controller.integral_output == 0.0f);
}

static void test_unified_compensation_with_current_budget(void)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.friction_current_a = 2.72f;
    value.speed_kp = 0.0f;
    value.speed_ki = 0.0f;
    value.reference_speed_rad_s = 0.2f;
    assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.2f, &output));
    assert(fabsf(output.iq_reference - 12.0f * value.update_period_s) < 1e-6f);
    for (unsigned step = 0; step < 1000U; ++step)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.2f, &output));
    }
    assert(fabsf(output.iq_reference - 2.72f) < 1e-6f);

    value.inertia_gain_a_per_rad_s2 = 1.0f;
    value.reference_acceleration_rad_s2 = -0.7f;
    assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.2f, &output));
    assert(fabsf(state.inertia_feedforward_a + 0.7f) < 1e-6f);
    assert(fabsf(output.iq_reference - (2.72f - 0.7f)) < 1e-6f);

    value.inertia_gain_a_per_rad_s2 = 0.0f;
    value.reference_acceleration_rad_s2 = 0.0f;
    value.reference_speed_rad_s = -0.2f;
    for (unsigned step = 0; step < 1000U; ++step)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.0f, -0.2f, &output));
    }
    assert(fabsf(output.iq_reference + 2.72f) < 1e-6f);

    value.reference_speed_rad_s = 0.0f;
    value.hold_confirm_ticks = 2U;
    for (unsigned step = 0; step < 1000U; ++step)
    {
        assert(PositionCascade_UpdateControl(&state, &value, value.target_position, 0.0f, &output));
    }
    assert(state.hold_phase == POSITION_CASCADE_HOLD);
    assert(output.iq_reference == 0.0f);
}

int main(void)
{
    test_unified_compensation_with_current_budget();
    test_hold_confirmation_and_hysteresis();
    test_hold_limit_and_new_reference();
    test_instance_isolation();
    test_direct_control();
    test_limits_and_anti_windup();
    test_filter_and_reset();
    test_invalid_inputs();
    puts("PASS basic cascade: direct target/Kd/PI scaling, limits, anti-windup, filter, reset, "
         "invalid-input rejection, terminal hold, unified compensation");
    return 0;
}
