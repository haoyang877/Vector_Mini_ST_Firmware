/* 冻结 5665ff87 的纯整形核心；状态由外环独占，无硬件访问。 */
#include "speed_feedforward.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

static float clamp_symmetric(float value, float limit)
{
    return fminf(fmaxf(value, -limit), limit);
}

bool SpeedFeedforward_IsValid(const SpeedFeedforwardConfig *config)
{
    return config != NULL && config->gain_a_per_rad_s2 >= 0.0f &&
           config->gain_a_per_rad_s2 <= 0.2f && config->acceleration_limit_rad_s2 >= 0.1f &&
           config->acceleration_limit_rad_s2 <= 100.0f && config->jerk_limit_rad_s3 >= 1.0f &&
           config->jerk_limit_rad_s3 <= 2000.0f && config->current_limit_a >= 0.0f &&
           config->current_limit_a <= 10.0f;
}

void SpeedFeedforward_Reset(SpeedFeedforwardState *state)
{
    memset(state, 0, sizeof(*state));
}

bool SpeedFeedforward_Update(SpeedFeedforwardState *state,
                             const SpeedFeedforwardConfig *config,
                             float target_rad_s,
                             float initial_speed_rad_s,
                             float dt_s,
                             float total_current_limit_a)
{
    if (state == NULL || !SpeedFeedforward_IsValid(config) || !config->enabled ||
        !isfinite(target_rad_s) || !isfinite(initial_speed_rad_s) ||
        !(dt_s > 0.0f && dt_s <= 0.001f) || !(total_current_limit_a > 0.0f))
    {
        return false;
    }
    if (!state->initialized)
    {
        state->speed_rad_s = initial_speed_rad_s;
        state->acceleration_rad_s2 = 0.0f;
        state->current_a = 0.0f;
        state->initialized = true;
    }
    float speed_error_rad_s = target_rad_s - state->speed_rad_s;
    float natural_freq_rad_s =
        fminf(100.0f, config->jerk_limit_rad_s3 / (2.0f * config->acceleration_limit_rad_s2));
    float jerk_rad_s3 =
        clamp_symmetric(natural_freq_rad_s * natural_freq_rad_s * speed_error_rad_s -
                            2.0f * natural_freq_rad_s * state->acceleration_rad_s2,
                        config->jerk_limit_rad_s3);
    state->acceleration_rad_s2 = clamp_symmetric(state->acceleration_rad_s2 + jerk_rad_s3 * dt_s,
                                                 config->acceleration_limit_rad_s2);
    state->speed_rad_s += state->acceleration_rad_s2 * dt_s;
    if (fabsf(speed_error_rad_s) < 1e-6f &&
        fabsf(state->acceleration_rad_s2) <= config->jerk_limit_rad_s3 * dt_s)
    {
        state->speed_rad_s = target_rad_s;
        state->acceleration_rad_s2 = 0.0f;
    }
    state->current_a =
        clamp_symmetric(config->gain_a_per_rad_s2 * state->acceleration_rad_s2,
                        fminf(config->current_limit_a, 0.5f * total_current_limit_a));
    return isfinite(state->speed_rad_s) && isfinite(state->current_a);
}
