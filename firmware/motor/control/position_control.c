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

static float clamp_sym(float x, float lim)
{
    return x > lim ? lim : (x < -lim ? -lim : x);
}

bool PositionCascade_UpdateControl(PositionCascadeState *s,
                                   const PositionCascadeConfig *c,
                                   float measured_position,
                                   float measured_speed,
                                   PositionCascadeControlOutput *output)
{
    if (s == NULL || c == NULL || output == NULL || !isfinite(measured_position) ||
        !isfinite(measured_speed) || !isfinite(c->target_position) ||
        !(c->update_period_s > 0.0f) || !(c->current_limit_a > 0.0f) ||
        !(c->maximum_speed > 0.0f) || !(c->speed_limit_rad_s > 0.0f) ||
        !(c->position_error_window > 0.0f) || !(c->position_kp >= 0.0f) ||
        !(c->position_kd >= 0.0f) || !(c->speed_kp >= 0.0f) || !(c->speed_ki >= 0.0f))
    {
        return false;
    }
    float error_rad = c->target_position - measured_position;
    if (!isfinite(error_rad))
    {
        return false;
    }
    if (!s->configured)
    {
        s->filtered_speed_rad_s = measured_speed;
        s->configured = true;
    }
    bool reset_hold =
        (c->hold_confirm_ticks == 0U) ||
        (s->hold_phase != POSITION_CASCADE_MOVE &&
         (c->hold_confirm_ticks != s->prev_hold_ticks || c->target_position != s->prev_target_rad));
    if (reset_hold)
    {
        s->hold_phase = POSITION_CASCADE_MOVE;
        s->hold_settle_ticks = 0U;
    }
    s->prev_hold_ticks = c->hold_confirm_ticks;
    s->prev_target_rad = c->target_position;

    /* ---------- 阶段 1：速度反馈低通滤波与位置 P-D 外环 ---------- */
    float speed_fb = measured_speed;
    if (c->velocity_filter_hz > 0.0f)
    {
        float ratio = 6.2831853072f * c->velocity_filter_hz * c->update_period_s;
        speed_fb = s->filtered_speed_rad_s +
                   (ratio / (1.0f + ratio)) * (measured_speed - s->filtered_speed_rad_s);
    }
    float v_limit = fminf(c->maximum_speed * POSITION_SPEED_HEADROOM_RATIO, c->speed_limit_rad_s);
    float v_cmd = clamp_sym(
        c->reference_speed_rad_s + c->position_kp * error_rad - c->position_kd * speed_fb, v_limit);

    /* ---------- 阶段 2：到位保持状态机（MOVE -> SETTLE -> HOLD，带迟滞退出） ---------- */
    bool in_win = fabsf(error_rad) <= c->position_error_window &&
                  fabsf(speed_fb) <= POSITION_TARGET_REACHED_SPEED_RAD_S;
    if (!reset_hold)
    {
        if (s->hold_phase == POSITION_CASCADE_HOLD)
        {
            if (fabsf(error_rad) > c->position_error_window * POSITION_HOLD_EXIT_WINDOW_RATIO ||
                fabsf(speed_fb) > POSITION_HOLD_EXIT_SPEED_RAD_S)
            {
                s->hold_phase = POSITION_CASCADE_SETTLE;
                s->hold_settle_ticks = 0U;
            }
        }
        else
        {
            s->hold_phase = POSITION_CASCADE_SETTLE;
            if (!in_win)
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
    }

    /* ---------- 阶段 3：摩擦前馈与惯量前馈（统一共享 current_limit_a 预算） ---------- */
    /* 优先按参考速度方向施加库仑摩擦补偿；低速起步期改按位置误差死区斜坡激活，并做不对称斜率限幅防抖动。 */
    float budget = c->current_limit_a;
    float target_fric = 0.0f;
    if (c->friction_current_a > 0.0f && s->hold_phase != POSITION_CASCADE_HOLD)
    {
        float ref_v = c->reference_speed_rad_s;
        float src = 0.0f, w = 0.0f;
        if (fabsf(ref_v) >= POSITION_FRICTION_SPEED_FULL_RAD_S * 0.25f)
        {
            src = ref_v;
            w = fabsf(ref_v) / POSITION_FRICTION_SPEED_FULL_RAD_S;
        }
        else if (c->position_kp > 0.0f && fabsf(error_rad) > POSITION_FRICTION_ERROR_DEADBAND_RAD)
        {
            src = error_rad;
            w = (fabsf(error_rad) - POSITION_FRICTION_ERROR_DEADBAND_RAD) /
                (POSITION_FRICTION_ERROR_FULL_RAD - POSITION_FRICTION_ERROR_DEADBAND_RAD);
        }
        if (w > 0.0f)
        {
            target_fric = (src > 0.0f ? 1.0f : -1.0f) * fminf(1.0f, w) * c->friction_current_a;
        }
    }
    target_fric = clamp_sym(target_fric, budget);
    float prev_f = c->friction_current_a == 0.0f ? 0.0f : s->friction_feedforward_a;
    float slew = (target_fric * prev_f >= 0.0f && fabsf(target_fric) > fabsf(prev_f))
                     ? POSITION_FRICTION_RISE_SLEW_A_S
                     : POSITION_FRICTION_FALL_SLEW_A_S;
    s->friction_feedforward_a = prev_f + clamp_sym(target_fric - prev_f, slew * c->update_period_s);
    s->inertia_feedforward_a =
        c->inertia_gain_a_per_rad_s2 == 0.0f
            ? 0.0f
            : clamp_sym(c->inertia_gain_a_per_rad_s2 * c->reference_acceleration_rad_s2,
                        fmaxf(0.0f, budget - fabsf(s->friction_feedforward_a)));

    /* ---------- 阶段 4：速度 PI 闭环（在扣除前馈后的剩余电流预算内抗饱和）与输出 ---------- */
    float ff_a = clamp_sym(s->friction_feedforward_a + s->inertia_feedforward_a, budget);
    PiController *pi = &s->speed_controller;
    float kp_a = c->speed_kp * budget;
    /* HOLD 保持态冻结积分增益，防止静摩擦区内积分持续爬升导致微幅极限环。 */
    float ki_a = s->hold_phase == POSITION_CASCADE_HOLD ? 0.0f : c->speed_ki * budget;
    if (!isfinite(kp_a) || !isfinite(ki_a))
    {
        return false;
    }
    PiController_Configure(pi, kp_a, ki_a, c->update_period_s, -budget - ff_a, budget - ff_a);
    float iq_pi = PiController_Run(pi, v_cmd, speed_fb);
    if (!isfinite(iq_pi))
    {
        return false;
    }
    PiController_TrackOutput(pi, iq_pi);
    s->filtered_speed_rad_s = speed_fb;
    *output = (PositionCascadeControlOutput){.position_reference = c->target_position,
                                             .speed_reference = v_cmd,
                                             .speed_feedback_rad_s = speed_fb,
                                             .iq_reference = clamp_sym(iq_pi + ff_a, budget),
                                             .target_reached = in_win};
    return true;
}

void PositionCascade_Reset(PositionCascadeState *state)
{
    memset(state, 0, sizeof(*state));
}
