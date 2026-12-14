/* 冻结 5665ff87 的纯整形核心；状态由 外环独占，无硬件访问。 */
#include "speed_feedforward.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

static float clamp_sym(float x, float lim)
{
    return fminf(fmaxf(x, -lim), lim);
}

bool SpeedFeedforward_IsValid(const SpeedFeedforwardConfig *c)
{
    return c != NULL && c->gain_a_per_rad_s2 >= 0.0f && c->gain_a_per_rad_s2 <= 0.2f &&
           c->acceleration_limit_rad_s2 >= 0.1f && c->acceleration_limit_rad_s2 <= 100.0f &&
           c->jerk_limit_rad_s3 >= 1.0f && c->jerk_limit_rad_s3 <= 2000.0f &&
           c->current_limit_a >= 0.0f && c->current_limit_a <= 10.0f;
}

void SpeedFeedforward_Reset(SpeedFeedforwardState *state)
{
    memset(state, 0, sizeof(*state));
}

bool SpeedFeedforward_Update(SpeedFeedforwardState *s,
                             const SpeedFeedforwardConfig *c,
                             float target_rad_s,
                             float initial_speed_rad_s,
                             float dt_s,
                             float total_current_limit_a)
{
    if (s == NULL || !SpeedFeedforward_IsValid(c) || !c->enabled || !isfinite(target_rad_s) ||
        !isfinite(initial_speed_rad_s) || !(dt_s > 0.0f && dt_s <= 0.001f) ||
        !(total_current_limit_a > 0.0f))
    {
        return false;
    }
    if (!s->initialized)
    {
        s->speed_rad_s = initial_speed_rad_s;
        s->acceleration_rad_s2 = s->current_a = 0.0f;
        s->initialized = true;
    }
    float err = target_rad_s - s->speed_rad_s;
    float w = fminf(100.0f, c->jerk_limit_rad_s3 / (2.0f * c->acceleration_limit_rad_s2));
    float jerk = clamp_sym(w * w * err - 2.0f * w * s->acceleration_rad_s2, c->jerk_limit_rad_s3);
    s->acceleration_rad_s2 =
        clamp_sym(s->acceleration_rad_s2 + jerk * dt_s, c->acceleration_limit_rad_s2);
    s->speed_rad_s += s->acceleration_rad_s2 * dt_s;
    if (fabsf(err) < 1e-6f && fabsf(s->acceleration_rad_s2) <= c->jerk_limit_rad_s3 * dt_s)
    {
        s->speed_rad_s = target_rad_s;
        s->acceleration_rad_s2 = 0.0f;
    }
    s->current_a = clamp_sym(c->gain_a_per_rad_s2 * s->acceleration_rad_s2,
                             fminf(c->current_limit_a, 0.5f * total_current_limit_a));
    return isfinite(s->speed_rad_s) && isfinite(s->current_a);
}
