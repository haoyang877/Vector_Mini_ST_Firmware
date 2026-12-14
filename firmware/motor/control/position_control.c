/* 位置串级控制器：速度反馈滤波 -> 串级 P-PI -> 惯量前馈 + 摩擦/阻尼补偿 -> 统一限流与到位保持。 */
#include "position_control.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define POSITION_SPEED_HEADROOM_RATIO 1.50f
#define POSITION_TARGET_REACHED_SPEED_RAD_S 0.03f
#define POSITION_HOLD_EXIT_WINDOW_RATIO 1.5f
#define POSITION_HOLD_EXIT_SPEED_RAD_S 0.08f
#define POSITION_FRICTION_SPEED_FULL_RAD_S 0.04f
#define POSITION_FRICTION_ERROR_DEADBAND_RAD 0.00261799f
#define POSITION_FRICTION_ERROR_FULL_RAD 0.01221730f
#define POSITION_FRICTION_RISE_SLEW_A_S 12.0f
#define POSITION_FRICTION_FALL_SLEW_A_S 24.0f

static float clamp_symmetric(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

bool PositionCascade_UpdateControl(PositionCascadeState *state,
                                   const PositionCascadeConfig *config,
                                   float measured_position,
                                   float measured_speed,
                                   PositionCascadeControlOutput *output)
{
    if (state == NULL || config == NULL || output == NULL || !isfinite(measured_position) ||
        !isfinite(measured_speed) || !isfinite(config->target_position) ||
        !(config->update_period_s > 0.0f) || !(config->current_limit_a > 0.0f) ||
        !(config->maximum_speed > 0.0f) || !(config->speed_limit_rad_s > 0.0f) ||
        !(config->position_error_window > 0.0f) || !(config->position_kp >= 0.0f) ||
        !(config->position_kd >= 0.0f) || !(config->speed_kp >= 0.0f) ||
        !(config->speed_ki >= 0.0f))
    {
        return false;
    }
    float position_error_rad = config->target_position - measured_position;
    if (!isfinite(position_error_rad))
    {
        return false;
    }
    if (!state->configured)
    {
        state->filtered_speed_rad_s = measured_speed;
        state->configured = true;
    }
    bool reset_hold = (config->hold_confirm_ticks == 0U) ||
                      (state->hold_phase != POSITION_CASCADE_MOVE &&
                       (config->hold_confirm_ticks != state->prev_hold_ticks ||
                        config->target_position != state->prev_target_rad));
    if (reset_hold)
    {
        state->hold_phase = POSITION_CASCADE_MOVE;
        state->hold_settle_ticks = 0U;
    }
    state->prev_hold_ticks = config->hold_confirm_ticks;
    state->prev_target_rad = config->target_position;

    /* ---------- 阶段 1：速度反馈低通滤波与位置 P-D 外环 ---------- */
    float filtered_speed_rad_s = measured_speed;
    if (config->velocity_filter_hz > 0.0f)
    {
        float omega_dt = 6.2831853072f * config->velocity_filter_hz * config->update_period_s;
        filtered_speed_rad_s =
            state->filtered_speed_rad_s +
            (omega_dt / (1.0f + omega_dt)) * (measured_speed - state->filtered_speed_rad_s);
    }
    float speed_command_limit_rad_s =
        fminf(config->maximum_speed * POSITION_SPEED_HEADROOM_RATIO, config->speed_limit_rad_s);
    float speed_command_rad_s =
        clamp_symmetric(config->reference_speed_rad_s + config->position_kp * position_error_rad -
                            config->position_kd * filtered_speed_rad_s,
                        speed_command_limit_rad_s);

    /* ---------- 阶段 2：到位保持状态机（MOVE -> SETTLE -> HOLD，带迟滞退出） ---------- */
    bool within_target_window = fabsf(position_error_rad) <= config->position_error_window &&
                                fabsf(filtered_speed_rad_s) <= POSITION_TARGET_REACHED_SPEED_RAD_S;
    if (!reset_hold)
    {
        if (state->hold_phase == POSITION_CASCADE_HOLD)
        {
            if (fabsf(position_error_rad) >
                    config->position_error_window * POSITION_HOLD_EXIT_WINDOW_RATIO ||
                fabsf(filtered_speed_rad_s) > POSITION_HOLD_EXIT_SPEED_RAD_S)
            {
                state->hold_phase = POSITION_CASCADE_SETTLE;
                state->hold_settle_ticks = 0U;
            }
        }
        else
        {
            state->hold_phase = POSITION_CASCADE_SETTLE;
            if (!within_target_window)
            {
                state->hold_settle_ticks = 0U;
            }
            else if (state->hold_settle_ticks == config->hold_confirm_ticks)
            {
                state->hold_phase = POSITION_CASCADE_HOLD;
            }
            else
            {
                ++state->hold_settle_ticks;
            }
        }
    }

    /* ---------- 阶段 3：摩擦前馈与惯量前馈（统一共享 current_limit_a 预算） ---------- */
    /* 优先按参考速度方向施加库仑摩擦补偿；低速起步期改按位置误差死区斜坡激活，并做不对称斜率限幅防抖动。 */
    float current_budget_a = config->current_limit_a;
    float target_friction_a = 0.0f;
    if (config->friction_current_a > 0.0f && state->hold_phase != POSITION_CASCADE_HOLD)
    {
        float reference_speed_rad_s = config->reference_speed_rad_s;
        float direction_source = 0.0f;
        float activation_weight = 0.0f;
        if (fabsf(reference_speed_rad_s) >= POSITION_FRICTION_SPEED_FULL_RAD_S * 0.25f)
        {
            direction_source = reference_speed_rad_s;
            activation_weight = fabsf(reference_speed_rad_s) / POSITION_FRICTION_SPEED_FULL_RAD_S;
        }
        else if (config->position_kp > 0.0f &&
                 fabsf(position_error_rad) > POSITION_FRICTION_ERROR_DEADBAND_RAD)
        {
            direction_source = position_error_rad;
            activation_weight =
                (fabsf(position_error_rad) - POSITION_FRICTION_ERROR_DEADBAND_RAD) /
                (POSITION_FRICTION_ERROR_FULL_RAD - POSITION_FRICTION_ERROR_DEADBAND_RAD);
        }
        if (activation_weight > 0.0f)
        {
            target_friction_a = (direction_source > 0.0f ? 1.0f : -1.0f) *
                                fminf(1.0f, activation_weight) * config->friction_current_a;
        }
    }
    target_friction_a = clamp_symmetric(target_friction_a, current_budget_a);
    float previous_friction_a =
        config->friction_current_a == 0.0f ? 0.0f : state->friction_feedforward_a;
    float friction_slew_rate_a_s = (target_friction_a * previous_friction_a >= 0.0f &&
                                    fabsf(target_friction_a) > fabsf(previous_friction_a))
                                       ? POSITION_FRICTION_RISE_SLEW_A_S
                                       : POSITION_FRICTION_FALL_SLEW_A_S;
    state->friction_feedforward_a =
        previous_friction_a + clamp_symmetric(target_friction_a - previous_friction_a,
                                              friction_slew_rate_a_s * config->update_period_s);
    state->inertia_feedforward_a =
        config->inertia_gain_a_per_rad_s2 == 0.0f
            ? 0.0f
            : clamp_symmetric(config->inertia_gain_a_per_rad_s2 *
                                  config->reference_acceleration_rad_s2,
                              fmaxf(0.0f, current_budget_a - fabsf(state->friction_feedforward_a)));

    /* ---------- 阶段 4：速度 PI 闭环（在扣除前馈后的剩余电流预算内抗饱和）与输出 ---------- */
    float total_feedforward_a = clamp_symmetric(
        state->friction_feedforward_a + state->inertia_feedforward_a, current_budget_a);
    PiController *speed_controller = &state->speed_controller;
    float speed_kp_a = config->speed_kp * current_budget_a;
    /* HOLD 保持态冻结积分增益，防止静摩擦区内积分持续爬升导致微幅极限环。 */
    float speed_ki_a =
        state->hold_phase == POSITION_CASCADE_HOLD ? 0.0f : config->speed_ki * current_budget_a;
    if (!isfinite(speed_kp_a) || !isfinite(speed_ki_a))
    {
        return false;
    }
    PiController_Configure(speed_controller,
                           speed_kp_a,
                           speed_ki_a,
                           config->update_period_s,
                           -current_budget_a - total_feedforward_a,
                           current_budget_a - total_feedforward_a);
    float speed_pi_iq_a =
        PiController_Run(speed_controller, speed_command_rad_s, filtered_speed_rad_s);
    if (!isfinite(speed_pi_iq_a))
    {
        return false;
    }
    PiController_TrackOutput(speed_controller, speed_pi_iq_a);
    state->filtered_speed_rad_s = filtered_speed_rad_s;
    *output = (PositionCascadeControlOutput){
        .position_reference = config->target_position,
        .speed_reference = speed_command_rad_s,
        .speed_feedback_rad_s = filtered_speed_rad_s,
        .iq_reference = clamp_symmetric(speed_pi_iq_a + total_feedforward_a, current_budget_a),
        .target_reached = within_target_window};
    return true;
}

void PositionCascade_Reset(PositionCascadeState *state)
{
    memset(state, 0, sizeof(*state));
}
