/* 位置串级控制器：统一速度反馈滤波、串级 P-PI、惯量前馈、摩擦/阻尼补偿与到位保持。 */
#include "position_control.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "application_config.h"

#define POSITION_SPEED_HEADROOM_RATIO 1.50f
#define POSITION_TARGET_REACHED_SPEED_RAD_S 0.03f
#define POSITION_HOLD_EXIT_WINDOW_RATIO 1.5f
#define POSITION_HOLD_EXIT_SPEED_RAD_S 0.08f
#define POSITION_FRICTION_SPEED_FULL_RAD_S 0.04f
#define POSITION_FRICTION_ERROR_DEADBAND_RAD 0.00261799f /* 0.15 deg */
#define POSITION_FRICTION_ERROR_FULL_RAD 0.01221730f     /* 0.70 deg */
#define POSITION_FRICTION_RISE_SLEW_A_S 12.0f
#define POSITION_FRICTION_FALL_SLEW_A_S 24.0f

static float clamp_sym(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

static bool all_finite(const float *values, unsigned count)
{
    for (unsigned i = 0U; i < count; ++i)
    {
        if (!isfinite(values[i]))
        {
            return false;
        }
    }
    return true;
}

static bool config_valid(const PositionCascadeConfig *c)
{
    if (c == NULL || c->call_divider == 0U)
    {
        return false;
    }
    const float fields[] = {c->update_period_s,
                            c->target_position,
                            c->reference_speed_rad_s,
                            c->reference_acceleration_rad_s2,
                            c->position_error_window,
                            c->velocity_filter_hz,
                            c->maximum_speed,
                            c->speed_limit_rad_s,
                            c->position_kp,
                            c->position_kd,
                            c->speed_kp,
                            c->speed_ki,
                            c->current_limit_a,
                            c->friction_current_a,
                            c->inertia_gain_a_per_rad_s2,
                            c->speed_kp * c->current_limit_a,
                            c->speed_ki * c->current_limit_a};
    return all_finite(fields, sizeof(fields) / sizeof(fields[0])) && c->update_period_s > 0.0f &&
           c->position_error_window > 0.0f &&
           c->position_error_window <= POSITION_CASCADE_POSITION_ERROR_WINDOW_MAX_RAD &&
           c->velocity_filter_hz >= 0.0f && c->velocity_filter_hz * c->update_period_s <= 0.5f &&
           c->maximum_speed > 0.0f && c->speed_limit_rad_s >= c->maximum_speed &&
           c->position_kp >= 0.0f && c->position_kp <= CASCADE_POSITION_KP_MAX_PER_S &&
           c->position_kd >= 0.0f && c->position_kd <= CASCADE_POSITION_KD_MAX &&
           c->speed_kp >= 0.0f && c->speed_ki >= 0.0f && c->current_limit_a > 0.0f &&
           c->friction_current_a >= 0.0f && c->inertia_gain_a_per_rad_s2 >= 0.0f;
}

static bool in_target_window(const PositionCascadeConfig *c, float error_rad, float speed_rad_s)
{
    return fabsf(error_rad) <= c->position_error_window &&
           fabsf(speed_rad_s) <= POSITION_TARGET_REACHED_SPEED_RAD_S;
}

/* 同步更新 PI 剩余电流限幅，保证 PI 输出与前馈之和不超过 current_budget_a。 */
static void sync_pi_budget(PositionCascadeState *s)
{
    PiController *pi = &s->speed_controller;
    float ff_a =
        clamp_sym(s->friction_feedforward_a + s->inertia_feedforward_a, s->current_budget_a);
    pi->output_min = -s->current_budget_a - ff_a;
    pi->output_max = s->current_budget_a - ff_a;
    PiController_TrackOutput(pi, fminf(fmaxf(pi->output, pi->output_min), pi->output_max));
}

/* 统一前馈补偿：惯量前馈跟踪规划加速度；摩擦/阻尼补偿按运动或误差方向平滑施加，HOLD 态卸零。 */
static void update_compensation(PositionCascadeState *s, float error_rad)
{
    const PositionCascadeConfig *c = &s->config;
    float target_fric_a = 0.0f;
    if (c->friction_current_a > 0.0f && s->hold_phase != POSITION_CASCADE_HOLD)
    {
        float ref_v = c->reference_speed_rad_s;
        if (fabsf(ref_v) >= POSITION_FRICTION_SPEED_FULL_RAD_S * 0.25f)
        {
            float w = fminf(1.0f, fabsf(ref_v) / POSITION_FRICTION_SPEED_FULL_RAD_S);
            target_fric_a = (ref_v > 0.0f ? w : -w) * c->friction_current_a;
        }
        else if (c->position_kp > 0.0f && fabsf(error_rad) > POSITION_FRICTION_ERROR_DEADBAND_RAD)
        {
            float w = fminf(
                1.0f,
                (fabsf(error_rad) - POSITION_FRICTION_ERROR_DEADBAND_RAD) /
                    (POSITION_FRICTION_ERROR_FULL_RAD - POSITION_FRICTION_ERROR_DEADBAND_RAD));
            target_fric_a = (error_rad > 0.0f ? w : -w) * c->friction_current_a;
        }
    }
    target_fric_a = clamp_sym(target_fric_a, s->current_budget_a);
    float prev_a = s->friction_feedforward_a;
    float slew = (target_fric_a * prev_a >= 0.0f && fabsf(target_fric_a) > fabsf(prev_a))
                     ? POSITION_FRICTION_RISE_SLEW_A_S
                     : POSITION_FRICTION_FALL_SLEW_A_S;
    s->friction_feedforward_a =
        prev_a + clamp_sym(target_fric_a - prev_a, slew * c->update_period_s);

    float rem_a = fmaxf(0.0f, s->current_budget_a - fabsf(s->friction_feedforward_a));
    s->inertia_feedforward_a =
        clamp_sym(c->inertia_gain_a_per_rad_s2 * c->reference_acceleration_rad_s2, rem_a);
    sync_pi_budget(s);
}

static void update_hold_phase(PositionCascadeState *s, float error_rad, float speed_rad_s)
{
    const PositionCascadeConfig *c = &s->config;
    if (c->hold_confirm_ticks == 0U)
    {
        return;
    }
    if (s->hold_phase == POSITION_CASCADE_HOLD)
    {
        if (fabsf(error_rad) > c->position_error_window * POSITION_HOLD_EXIT_WINDOW_RATIO ||
            fabsf(speed_rad_s) > POSITION_HOLD_EXIT_SPEED_RAD_S)
        {
            s->hold_phase = POSITION_CASCADE_SETTLE;
            s->hold_settle_ticks = 0U;
        }
        return;
    }
    s->hold_phase = POSITION_CASCADE_SETTLE;
    if (!in_target_window(c, error_rad, speed_rad_s))
    {
        s->hold_settle_ticks = 0U;
    }
    else if (s->hold_settle_ticks == c->hold_confirm_ticks)
    {
        s->hold_phase = POSITION_CASCADE_HOLD;
    }
    else
    {
        ++s->hold_settle_ticks;
    }
}

static bool run_cascade(PositionCascadeState *s,
                        float measured_position_rad,
                        float measured_speed_rad_s,
                        PositionCascadeControlOutput *output)
{
    const PositionCascadeConfig *c = &s->config;
    float error_rad = c->target_position - measured_position_rad;
    if (!isfinite(error_rad))
    {
        return false;
    }
    if (++s->loop_count >= c->call_divider)
    {
        s->loop_count = 0U;
        float speed_fb =
            c->velocity_filter_hz <= 0.0f
                ? measured_speed_rad_s
                : s->filtered_speed_rad_s +
                      s->velocity_filter_alpha * (measured_speed_rad_s - s->filtered_speed_rad_s);
        if (!isfinite(speed_fb))
        {
            return false;
        }
        float v_limit =
            fminf(c->maximum_speed * POSITION_SPEED_HEADROOM_RATIO, c->speed_limit_rad_s);
        float v_cmd = clamp_sym(c->reference_speed_rad_s + c->position_kp * error_rad -
                                    c->position_kd * speed_fb,
                                v_limit);
        if (!isfinite(v_cmd) || !isfinite(v_cmd - speed_fb))
        {
            return false;
        }
        update_hold_phase(s, error_rad, speed_fb);
        update_compensation(s, error_rad);

        PiController *pi = &s->speed_controller;
        float saved_ki = pi->integral_gain;
        if (s->hold_phase == POSITION_CASCADE_HOLD)
        {
            pi->integral_gain = 0.0f;
        }
        float iq_pi = PiController_Run(pi, v_cmd, speed_fb);
        pi->integral_gain = saved_ki;
        if (!isfinite(iq_pi))
        {
            return false;
        }
        PiController_TrackOutput(pi, iq_pi);
        s->filtered_speed_rad_s = speed_fb;
    }
    output->position_reference = c->target_position;
    output->speed_reference = s->speed_controller.reference;
    output->speed_feedback_rad_s = s->filtered_speed_rad_s;
    output->iq_reference =
        clamp_sym(s->speed_controller.output + s->friction_feedforward_a + s->inertia_feedforward_a,
                  s->current_budget_a);
    output->target_reached = in_target_window(c, error_rad, s->filtered_speed_rad_s);
    return true;
}

bool PositionCascade_UpdateControl(PositionCascadeState *state,
                                   const PositionCascadeConfig *config,
                                   float measured_position,
                                   float measured_speed,
                                   PositionCascadeControlOutput *output)
{
    return config != NULL &&
           PositionCascade_UpdateControlLimited(
               state, config, measured_position, measured_speed, config->current_limit_a, output);
}

bool PositionCascade_UpdateControlLimited(PositionCascadeState *state,
                                          const PositionCascadeConfig *config,
                                          float measured_position,
                                          float measured_speed,
                                          float available_current_a,
                                          PositionCascadeControlOutput *output)
{
    if (output == NULL || !isfinite(measured_position) || !isfinite(measured_speed) ||
        !isfinite(available_current_a) || available_current_a < 0.0f || !config_valid(config))
    {
        return false;
    }
    float alpha = state->velocity_filter_alpha;
    if (!state->configured || config->velocity_filter_hz != state->config.velocity_filter_hz ||
        config->update_period_s != state->config.update_period_s)
    {
        float ratio = 6.2831853072f * config->velocity_filter_hz * config->update_period_s;
        alpha = ratio / (1.0f + ratio);
        if (!isfinite(alpha))
        {
            return false;
        }
    }
    if (!state->configured)
    {
        state->filtered_speed_rad_s = measured_speed;
    }
    if (state->hold_phase != POSITION_CASCADE_MOVE &&
        (config->hold_confirm_ticks != state->config.hold_confirm_ticks ||
         config->target_position != state->config.target_position))
    {
        state->hold_phase = POSITION_CASCADE_MOVE;
        state->hold_settle_ticks = 0U;
    }
    state->config = *config;
    state->velocity_filter_alpha = alpha;
    state->configured = true;
    state->current_budget_a = fminf(available_current_a, config->current_limit_a);
    if (config->friction_current_a == 0.0f)
    {
        state->friction_feedforward_a = 0.0f;
    }
    if (config->inertia_gain_a_per_rad_s2 == 0.0f)
    {
        state->inertia_feedforward_a = 0.0f;
    }
    state->friction_feedforward_a =
        clamp_sym(state->friction_feedforward_a, state->current_budget_a);
    state->inertia_feedforward_a =
        clamp_sym(state->inertia_feedforward_a,
                  fmaxf(0.0f, state->current_budget_a - fabsf(state->friction_feedforward_a)));
    PiController_Configure(&state->speed_controller,
                           config->speed_kp * config->current_limit_a,
                           config->speed_ki * config->current_limit_a,
                           config->update_period_s,
                           -state->current_budget_a,
                           state->current_budget_a);
    sync_pi_budget(state);
    return run_cascade(state, measured_position, measured_speed, output);
}

bool PositionCascade_UpdateTargetControl(PositionCascadeState *state,
                                         float target_position,
                                         float measured_position,
                                         float measured_speed,
                                         PositionCascadeControlOutput *output)
{
    if (!state->configured || output == NULL || !isfinite(target_position) ||
        !isfinite(measured_position) || !isfinite(measured_speed))
    {
        return false;
    }
    if (state->config.hold_confirm_ticks != 0U && target_position != state->config.target_position)
    {
        state->config.hold_confirm_ticks = 0U;
        state->hold_phase = POSITION_CASCADE_MOVE;
        state->hold_settle_ticks = 0U;
    }
    state->config.target_position = target_position;
    state->config.reference_acceleration_rad_s2 = 0.0f;
    return run_cascade(state, measured_position, measured_speed, output);
}

void PositionCascade_Reset(PositionCascadeState *state)
{
    memset(state, 0, sizeof(*state));
}

const PositionCascadeConfig *PositionCascade_GetConfiguration(const PositionCascadeState *state)
{
    return state->configured ? &state->config : NULL;
}
