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
    value.call_divider = 1U;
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
    assert(PositionCascade_GetConfiguration(&cascade) == NULL);
    assert(!PositionCascade_UpdateTargetControl(&cascade, 0.2f, 0, 0, &output));
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0.1f, &output));
    assert(output.position_reference == 0.2f);
    assert(fabsf(output.speed_reference - 0.35f) < 0.000001f);
    assert(fabsf(output.iq_reference - 0.2505f) < 0.000001f);
    assert(!output.target_reached);
    assert(PositionCascade_UpdateTargetControl(&cascade, 0.3f, 0, 0.1f, &output));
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
    assert(PositionCascade_UpdateTargetControl(&cascade, -10, 0, 0, &output));
    assert(output.speed_reference == -0.5f && output.iq_reference == -4);
    assert(PositionCascade_UpdateTargetControl(&cascade, 0, 0, 0, &output));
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
    assert(PositionCascade_UpdateTargetControl(&cascade, 0.2f, 0, 1, &output));
    assert(fabsf(output.speed_feedback_rad_s - alpha) < 0.000001f);
    value.velocity_filter_hz = 0;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 1, &output));
    assert(output.speed_feedback_rad_s == 1);
    PositionCascade_Reset(&cascade);
    assert(PositionCascade_GetConfiguration(&cascade) == NULL);
    value.target_position = 0;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    assert(output.iq_reference == 0 && output.target_reached);
}

static void test_live_limit_and_divider(void)
{
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.update_period_s = 0.1f;
    value.speed_kp = 0;
    value.speed_ki = 1;
    PositionCascade_Reset(&cascade);
    for (unsigned index = 0; index < 24U; ++index)
    {
        assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    }
    assert(output.iq_reference > 3);
    value.call_divider = 10;
    value.current_limit_a = 0.25f;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    assert(output.iq_reference == 0.25f);
    for (unsigned index = 0; index < 9U; ++index)
    {
        assert(PositionCascade_UpdateTargetControl(&cascade, 0, 0, 0, &output));
        assert(output.iq_reference == 0.25f);
    }
    assert(output.speed_reference == 0);
    PositionCascade_Reset(&cascade);
    value.call_divider = 1;
    value.target_position = 0;
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    assert(output.iq_reference == 0);
}

static void test_invalid_inputs(void)
{
    static const size_t offsets[] = {offsetof(PositionCascadeConfig, update_period_s),
                                     offsetof(PositionCascadeConfig, target_position),
                                     offsetof(PositionCascadeConfig, position_error_window),
                                     offsetof(PositionCascadeConfig, velocity_filter_hz),
                                     offsetof(PositionCascadeConfig, maximum_speed),
                                     offsetof(PositionCascadeConfig, speed_limit_rad_s),
                                     offsetof(PositionCascadeConfig, position_kp),
                                     offsetof(PositionCascadeConfig, position_kd),
                                     offsetof(PositionCascadeConfig, speed_kp),
                                     offsetof(PositionCascadeConfig, speed_ki),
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
    value.call_divider = 0;
    assert(!PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    value = config();
    assert(!PositionCascade_UpdateControl(&cascade, NULL, 0, 0, &output));
    assert(!PositionCascade_UpdateControl(&cascade, &value, NAN, 0, &output));
    assert(!PositionCascade_UpdateControl(&cascade, &value, 0, INFINITY, &output));
    assert(!PositionCascade_UpdateControl(&cascade, &value, 0, 0, NULL));
    value.speed_kp = FLT_MAX;
    assert(!PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    value = config();
    assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0, &output));
    memcpy(before, &output, sizeof(output));
    assert(!PositionCascade_UpdateTargetControl(&cascade, NAN, 0, 0, &output));
    assert(!PositionCascade_UpdateTargetControl(&cascade, FLT_MAX, -FLT_MAX, 0, &output));
    assert(memcmp(before, &output, sizeof(output)) == 0);
}

/* 动态额度只改饱和区间，不能改标称电流所定义的实际 PI 增益。 */
static void test_dynamic_current_limit(void)
{
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    PositionCascade_Reset(&cascade);
    assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0.1f, 1.0f, &output));
    assert(fabsf(output.iq_reference - 0.2505f) < 0.000001f);
    assert(PositionCascade_GetConfiguration(&cascade)->current_limit_a == 4.0f);

    value.update_period_s = 0.1f;
    value.speed_kp = 0;
    value.speed_ki = 1;
    PositionCascade_Reset(&cascade);
    for (unsigned index = 0; index < 24U; ++index)
    {
        assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0, 4.0f, &output));
    }
    assert(output.iq_reference > 3);
    value.call_divider = 10;
    assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0, 0.25f, &output));
    assert(output.iq_reference == 0.25f);
    /* 分频等待拍也立即归零；恢复额度后不释放已撤销的支撑积分。 */
    value.target_position = 0;
    assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0, 0, &output));
    assert(output.iq_reference == 0);
    for (unsigned index = 0; index < 10U; ++index)
    {
        assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0, 0.25f, &output));
        assert(output.iq_reference == 0);
    }
    value = config();
    value.target_position = 10;
    value.speed_kp = 10;
    PositionCascade_Reset(&cascade);
    for (unsigned index = 0; index < 1000U; ++index)
    {
        assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0, 0.25f, &output));
        assert(output.iq_reference == 0.25f);
    }
    value.target_position = 0;
    assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0, 0.25f, &output));
    assert(output.iq_reference == 0);
}

static void test_dynamic_limit_rejection_and_legacy_equivalence(void)
{
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput expected[8], output;
    PositionCascade_Reset(&cascade);
    for (unsigned index = 0; index < 8U; ++index)
    {
        value.target_position = index < 4U ? 0.2f : -0.2f;
        assert(PositionCascade_UpdateControl(&cascade, &value, 0, 0.1f, &expected[index]));
    }
    PositionCascade_Reset(&cascade);
    for (unsigned index = 0; index < 8U; ++index)
    {
        value.target_position = index < 4U ? 0.2f : -0.2f;
        assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0.1f, 4.0f, &output));
        assert(output.position_reference == expected[index].position_reference);
        assert(output.speed_reference == expected[index].speed_reference);
        assert(output.speed_feedback_rad_s == expected[index].speed_feedback_rad_s);
        assert(output.iq_reference == expected[index].iq_reference);
        assert(output.target_reached == expected[index].target_reached);
    }

    /* 非法额度必须保留配置、积分、滤波和分频位置；随后序列与无拒绝路径相等。 */
    value = config();
    value.call_divider = 3;
    value.velocity_filter_hz = 10;
    PositionCascade_Reset(&cascade);
    for (unsigned index = 0; index < 3U; ++index)
    {
        assert(PositionCascade_UpdateControlLimited(
            &cascade, &value, 0, 0.1f, 1.0f, &expected[index]));
    }
    PositionCascade_Reset(&cascade);
    assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0.1f, 1.0f, &output));
    PositionCascadeControlOutput before = output;
    PositionCascadeConfig stored = *PositionCascade_GetConfiguration(&cascade);
    PositionCascadeConfig changed = value;
    changed.target_position = 10;
    const float invalid[] = {-1.0f, NAN, INFINITY};
    for (unsigned index = 0; index < sizeof(invalid) / sizeof(invalid[0]); ++index)
    {
        assert(!PositionCascade_UpdateControlLimited(
            &cascade, &changed, 0, 1.0f, invalid[index], &output));
        assert(memcmp(&before, &output, sizeof(output)) == 0);
        assert(memcmp(&stored, PositionCascade_GetConfiguration(&cascade), sizeof(stored)) == 0);
    }
    for (unsigned index = 1U; index < 3U; ++index)
    {
        assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0, 0.1f, 1.0f, &output));
        assert(output.speed_reference == expected[index].speed_reference);
        assert(output.speed_feedback_rad_s == expected[index].speed_feedback_rad_s);
        assert(output.iq_reference == expected[index].iq_reference);
    }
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
    assert(PositionCascade_GetConfiguration(&interleaved[0]) == NULL);
    assert(PositionCascade_GetConfiguration(&interleaved[1])->target_position ==
           goals[1].target_position);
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
    /* 速度刚越过进入阈值，恢复合格后仍需完整确认时间。 */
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
    assert(PositionCascade_UpdateControlLimited(&cascade, &value, 0.0f, 0.0f, 0.125f, &output));
    assert(cascade.hold_phase == POSITION_CASCADE_HOLD && output.iq_reference == 0.125f);
    assert(cascade.speed_controller.integral_output == 0.125f);
    assert(PositionCascade_UpdateControl(&cascade, &value, 0.0f, 0.0f, &output));
    assert(output.iq_reference == 0.125f);

    assert(PositionCascade_UpdateTargetControl(&cascade, 0.1f, 0.0f, 0.0f, &output));
    assert(cascade.hold_phase == POSITION_CASCADE_MOVE);
    assert(cascade.speed_controller.integral_output > 0.125f);
    PositionCascade_Reset(&cascade);
    assert(cascade.hold_phase == POSITION_CASCADE_MOVE &&
           cascade.speed_controller.integral_output == 0.0f);
}

static void test_damper_feedforward_with_current_budget(void)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.damper_current_a = 2.72f;
    value.speed_kp = 0.0f;
    value.speed_ki = 0.0f;
    value.reference_speed_rad_s = 0.2f;
    assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.2f, &output));
    assert(fabsf(output.iq_reference - 10.0f * value.update_period_s) < 1e-6f);
    for (unsigned step = 0; step < 1000U; ++step)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.2f, &output));
    }
    assert(fabsf(output.iq_reference - 2.72f) < 1e-6f);

    value.call_divider = 2U;
    assert(PositionCascade_UpdateControlLimited(&state, &value, 0.0f, 0.2f, 0.25f, &output));
    assert(output.iq_reference == 0.25f);
    assert(state.speed_controller.output_max == 0.0f);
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

static void test_roll_speed_window(void)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.roll_motion_enabled = true;
    value.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    value.velocity_filter_hz = 35.0f;
    value.measured_position_q15 = 65535U;
    for (unsigned i = 0; i < CASCADE_POSITION_LOOP_FREQ / 2U; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.2f, -0.0043f, &output));
    }
    assert(fabsf(output.speed_feedback_rad_s) < 1e-7f);
    value.measured_position_q15 = 0U;
    float peak_rad_s = 0.0f;
    for (unsigned i = 0; i < CASCADE_POSITION_LOOP_FREQ / 4U; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.2f, -0.0043f, &output));
        peak_rad_s = fmaxf(peak_rad_s, output.speed_feedback_rad_s);
    }
    assert(peak_rad_s > 0.0020f && peak_rad_s < 0.0024f);
    assert(fabsf(output.speed_feedback_rad_s) < 1e-7f);
}

static void test_roll_braking_and_endpoint(float direction)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.roll_motion_enabled = true;
    value.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    value.position_kp = 28.0f;
    value.position_kd = 1.6f;
    value.target_position = direction * 0.2f;
    value.reference_speed_rad_s = direction * 0.3f;
    value.reference_acceleration_rad_s2 = -direction * 0.7f;
    value.damper_current_a = 2.72f;
    assert(PositionCascade_UpdateControl(
        &state, &value, value.target_position, value.reference_speed_rad_s, &output));
    assert(output.speed_reference == value.reference_speed_rad_s);
    assert(fabsf(state.inertia_feedforward_a -
                 (0.57f / 0.55f) * value.reference_acceleration_rad_s2) < 1e-6f);
    assert(PositionCascade_UpdateControl(
        &state, &value, value.target_position, direction * 0.35f, &output));
    assert(fabsf(output.speed_reference - direction * 0.22f) < 1e-6f);

    value.hold_confirm_ticks = 3U;
    value.target_position = 0.0f;
    value.reference_speed_rad_s = 0.0f;
    value.reference_acceleration_rad_s2 = 0.0f;
    const float late_position_rad = -direction * 0.0076f;
    /* 固定在实测二次加速附近的误差，跨过旧版半秒切换点仍应连续纠偏。 */
    for (unsigned i = 0; i < CASCADE_POSITION_LOOP_FREQ * 3U / 5U; ++i)
    {
        assert(PositionCascade_UpdateControlLimited(
            &state, &value, late_position_rad, 0.0f, 0.15f, &output));
        assert(fabsf(output.speed_reference + value.position_kp * late_position_rad) < 1e-6f);
        assert(!output.target_reached);
        assert(fabsf(output.iq_reference) <= 0.15f);
    }
    assert(PositionCascade_UpdateControl(&state, &value, -direction * 0.0005f, 0.0f, &output));
    assert(output.target_reached && fabsf(output.speed_reference - direction * 0.014f) < 1e-6f);
    assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.0f, &output));
    assert(output.target_reached && output.speed_reference == 0.0f);
}

/* 固定反馈隔离积分记忆。负载能否保持还取决于实际角度和速度是否开始变化。 */
static void test_roll_hold_current_relief(float initial_a)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.target_position = 0.0f;
    value.hold_confirm_ticks = CASCADE_POSITION_LOOP_FREQ / 20U;
    value.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    value.roll_motion_enabled = true;
    value.current_limit_a = 7.0f;
    value.damper_current_a = 2.72f;
    value.velocity_filter_hz = ROLL_POSITION_VELOCITY_FILTER_HZ;
    assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.0f, &output));
    state.speed_controller.integral_output = initial_a;
    state.speed_controller.output = initial_a;
    float previous_a = initial_a;
    for (unsigned i = 0U; i < 45U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.0f, &output));
        assert(output.target_reached && output.position_reference == 0.0f);
        if (i < CASCADE_POSITION_LOOP_FREQ * 4U / 5U)
        {
            assert(output.iq_reference == initial_a);
        }
        assert(fabsf(output.iq_reference) <= fabsf(previous_a) &&
               fabsf(output.iq_reference - previous_a) <= 0.001f);
        previous_a = output.iq_reference;
    }
    assert(state.hold_phase == POSITION_CASCADE_HOLD && fabsf(output.iq_reference) < 0.3f);
    const float disturbance_rad = copysignf(2.0f * value.position_error_window, initial_a);
    assert(PositionCascade_UpdateControl(&state, &value, -disturbance_rad, 0.0f, &output));
    assert(!output.target_reached && output.iq_reference * disturbance_rad > 0.0f &&
           state.hold_phase == POSITION_CASCADE_SETTLE);
    assert(PositionCascade_UpdateTargetControl(&state, disturbance_rad, 0.0f, 0.0f, &output));
    assert(state.hold_phase == POSITION_CASCADE_MOVE &&
           output.position_reference == disturbance_rad);
}

static void test_roll_zero_current_near_target(float direction)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    const float position_rad = -direction * 0.0012f;
    value.target_position = 0.0f;
    value.hold_confirm_ticks = CASCADE_POSITION_LOOP_FREQ / 20U;
    value.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    value.roll_motion_enabled = true;
    value.current_limit_a = 7.0f;
    assert(PositionCascade_UpdateControl(&state, &value, position_rad, 0.0f, &output));
    state.speed_controller.integral_output = direction * 0.15f;
    state.speed_controller.output = direction * 0.15f;
    float previous_a = state.speed_controller.output;
    for (unsigned i = 0U; i < 3U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, position_rad, 0.0f, &output));
        assert(!output.target_reached && output.position_reference == 0.0f);
        if (i < CASCADE_POSITION_LOOP_FREQ * 4U / 5U)
        {
            assert(fabsf(output.iq_reference) > 0.1f);
        }
        if (i >= 2U * CASCADE_POSITION_LOOP_FREQ)
        {
            assert(output.iq_reference == 0.0f);
        }
        assert(i == 0U || fabsf(output.iq_reference - previous_a) <= 0.001f);
        previous_a = output.iq_reference;
    }

    assert(PositionCascade_UpdateControl(&state, &value, 2.0f * position_rad, 0.0f, &output));
    assert(output.iq_reference * direction > 0.0f);
    value.target_position = direction * 0.02f;
    assert(PositionCascade_UpdateControl(&state, &value, position_rad, 0.0f, &output));
    assert(output.position_reference == value.target_position &&
           output.iq_reference * direction > 0.0f);
}

static void test_roll_relief_after_late_arrival(float direction)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.target_position = 0.0f;
    value.hold_confirm_ticks = CASCADE_POSITION_LOOP_FREQ / 20U;
    value.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    value.roll_motion_enabled = true;
    value.current_limit_a = 7.0f;
    value.position_kp = 28.0f;

    /* 先在 0.1 度外停住，再进入 0.04 至 0.08 度之间，仍能缓退高电流。 */
    const float outside_rad = -direction * 0.0021f;
    assert(PositionCascade_UpdateControl(&state, &value, outside_rad, 0.0f, &output));
    state.speed_controller.integral_output = direction * 3.7f;
    state.speed_controller.output = direction * 3.7f;
    for (unsigned i = 0; i < CASCADE_POSITION_LOOP_FREQ * 3U / 5U; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, outside_rad, 0.0f, &output));
    }
    const float inside_rad = -direction * 0.0011f;
    assert(PositionCascade_UpdateControl(&state, &value, inside_rad, 0.0f, &output));
    float previous_a = output.iq_reference;
    assert(previous_a * direction > 3.7f);
    for (unsigned i = 1U; i < 11U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, inside_rad, 0.0f, &output));
        if (i < CASCADE_POSITION_LOOP_FREQ * 4U / 5U)
        {
            assert(output.iq_reference == previous_a);
        }
        assert(fabsf(output.iq_reference) <= fabsf(previous_a) + 1e-6f);
        assert(fabsf(output.iq_reference - previous_a) <= 0.001f);
        previous_a = output.iq_reference;
    }
    assert(output.iq_reference == 0.0f);
}

/* 已有微动表明轴需要支撑时，仍以原位置保持，不反复卸流。 */
static void test_roll_loaded_hold(void)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.target_position = 0.0f;
    value.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    value.hold_confirm_ticks = CASCADE_POSITION_LOOP_FREQ / 20U;
    value.roll_motion_enabled = true;
    value.current_limit_a = 7.0f;
    value.damper_current_a = 2.72f;
    value.velocity_filter_hz = ROLL_POSITION_VELOCITY_FILTER_HZ;
    assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.0f, &output));
    state.speed_controller.integral_output = 3.05f;
    state.speed_controller.output = 3.05f;
    for (unsigned i = 0U; i < 4U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.0f, &output));
    }
    const float before_drift_a = output.iq_reference;
    assert(before_drift_a < 1.7f && before_drift_a > 1.4f);
    value.measured_position_q15 = UINT16_MAX - 11U;
    for (unsigned i = 0U; i < CASCADE_POSITION_LOOP_FREQ / 10U; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, -0.00115f, 0.0f, &output));
    }
    value.measured_position_q15 = 0U;
    for (unsigned i = 0U; i < CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.0f, &output));
    }
    const float support_a = output.iq_reference;
    assert(support_a > before_drift_a && support_a < before_drift_a + 0.67f &&
           state.hold_phase == POSITION_CASCADE_HOLD);
    for (unsigned i = 0U; i < 3U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.0f, &output));
        assert(fabsf(output.iq_reference - support_a) < 0.001f && output.target_reached);
    }
}

static void test_roll_relief_tolerates_encoder_noise(void)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.target_position = 0.0f;
    value.hold_confirm_ticks = CASCADE_POSITION_LOOP_FREQ / 20U;
    value.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    value.roll_motion_enabled = true;
    assert(PositionCascade_UpdateControl(&state, &value, -0.0011f, 0.0f, &output));
    state.speed_controller.integral_output = 3.05f;
    state.speed_controller.output = 3.05f;
    for (unsigned i = 0U; i < 2U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        const float position_rad = (i % 2U) == 0U ? -0.0011f : -0.00119587f;
        assert(PositionCascade_UpdateControl(&state, &value, position_rad, 0.0f, &output));
    }
    assert(output.iq_reference > 2.4f && output.iq_reference < 2.65f);
    const float before_pulse_a = output.iq_reference;
    for (unsigned i = 0U; i < CASCADE_POSITION_LOOP_FREQ * 3U / 1000U; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, -0.00129174f, 0.0f, &output));
    }
    for (unsigned i = 0U; i < CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, -0.00119587f, 0.0f, &output));
    }
    assert(output.iq_reference < before_pulse_a - 0.4f);
}

static void test_roll_relief_does_not_restore_cut_current(void)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.target_position = 0.0f;
    value.hold_confirm_ticks = CASCADE_POSITION_LOOP_FREQ / 20U;
    value.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    value.roll_motion_enabled = true;
    assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.0f, &output));
    state.speed_controller.integral_output = 3.05f;
    state.speed_controller.output = 3.05f;
    for (unsigned i = 0U; i < 2U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, 0.0f, 0.0f, &output));
    }
    assert(output.iq_reference > 2.0f && output.iq_reference < 3.0f);
    assert(PositionCascade_UpdateControlLimited(&state, &value, 0.0f, 0.0f, 0.0f, &output));
    assert(output.iq_reference == 0.0f);
    assert(PositionCascade_UpdateControl(&state, &value, -0.0003f, 0.0f, &output));
    assert(output.iq_reference > 0.0f && output.iq_reference < 0.01f);

    /* 新微小目标也重新确认静稳，避免沿用旧终点的试探进度。 */
    value.target_position = -0.0002f;
    value.hold_confirm_ticks = 0U;
    assert(PositionCascade_UpdateControl(&state, &value, -0.0003f, 0.0f, &output));
    assert(output.position_reference == value.target_position && output.iq_reference > 0.0f);
    assert(state.roll_relief_ticks == 0U && state.roll_relief_recovery_a == 0.0f);
}

static void test_roll_relief_slip_margin(float direction, unsigned plateau_counts)
{
    PositionCascadeState state = {0};
    PositionCascadeConfig value = config();
    PositionCascadeControlOutput output;
    value.target_position = 0.0f;
    value.hold_confirm_ticks = CASCADE_POSITION_LOOP_FREQ / 20U;
    value.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    value.roll_motion_enabled = true;
    const float count_rad = 6.2831853072f / 65536.0f;
    const float resting_error_rad = plateau_counts == 0U ? 0.00134f : 0.0007f;
    const float position_rad = -direction * resting_error_rad;
    assert(PositionCascade_UpdateControl(&state, &value, position_rad, 0.0f, &output));
    state.speed_controller.integral_output = direction * 3.05f;
    state.speed_controller.output = direction * 3.05f;
    for (unsigned i = 0U; i < 2U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        assert(PositionCascade_UpdateControl(&state, &value, position_rad, 0.0f, &output));
    }
    assert(direction * state.roll_relief_recovery_a > 0.4f);
    if (plateau_counts == 0U)
    {
        /* 当前误差还在 0.09° 内，一码外移和 40 ms 外推已经越界，立即回补。 */
        assert(PositionCascade_UpdateControl(
            &state, &value, position_rad - direction * count_rad, -direction * 0.005f, &output));
        assert(state.roll_relief_ticks == UINT16_MAX);
        return;
    }
    const float before_a = direction * output.iq_reference;
    const float plateau_rad = position_rad - direction * plateau_counts * count_rad;
    for (unsigned i = 0U; i < 2U * CASCADE_POSITION_LOOP_FREQ; ++i)
    {
        /* 编码器跳变在 40 ms 差分测速窗内同时产生一个速度脉冲。 */
        const float speed_rad_s = i < CASCADE_POSITION_LOOP_FREQ / 25U
                                      ? -direction * plateau_counts * count_rad / 0.040f
                                      : 0.0f;
        assert(PositionCascade_UpdateControl(&state, &value, plateau_rad, speed_rad_s, &output));
        assert(direction * output.iq_reference < before_a + 0.17f);
    }
    /* 新平台恢复退流，再出现一码才确认同向移动。 */
    assert(direction * output.iq_reference < before_a - 0.65f);
    assert(PositionCascade_UpdateControl(
        &state, &value, plateau_rad - direction * count_rad, 0.0f, &output));
    assert(state.roll_relief_ticks == UINT16_MAX);
}

int main(void)
{
    test_roll_hold_current_relief(3.05f);
    test_roll_hold_current_relief(-1.90f);
    test_roll_zero_current_near_target(1.0f);
    test_roll_zero_current_near_target(-1.0f);
    test_roll_relief_after_late_arrival(1.0f);
    test_roll_relief_after_late_arrival(-1.0f);
    test_roll_loaded_hold();
    test_roll_relief_tolerates_encoder_noise();
    test_roll_relief_does_not_restore_cut_current();
    test_roll_relief_slip_margin(1.0f, 2U);
    test_roll_relief_slip_margin(-1.0f, 2U);
    test_roll_relief_slip_margin(1.0f, 4U);
    test_roll_relief_slip_margin(-1.0f, 4U);
    test_roll_relief_slip_margin(1.0f, 0U);
    test_roll_relief_slip_margin(-1.0f, 0U);
    test_roll_speed_window();
    test_roll_braking_and_endpoint(1.0f);
    test_roll_braking_and_endpoint(-1.0f);
    test_damper_feedforward_with_current_budget();
    test_hold_confirmation_and_hysteresis();
    test_hold_limit_and_new_reference();
    test_instance_isolation();
    test_direct_control();
    test_limits_and_anti_windup();
    test_filter_and_reset();
    test_live_limit_and_divider();
    test_invalid_inputs();
    test_dynamic_current_limit();
    test_dynamic_limit_rejection_and_legacy_equivalence();
    puts("PASS basic cascade: direct target/Kd/PI scaling, limits, anti-windup, filter, reset, "
         "live limit, dynamic budget/nominal gains, invalid-input rejection, terminal hold");
    return 0;
}
