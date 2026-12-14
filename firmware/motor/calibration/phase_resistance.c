#include "phase_resistance.h"
#include "board_config.h"
#include <math.h>
#include <string.h>

/* 相电阻辨识仅用于产线硬件自检，不在正常快环热区，优先节省 Flash。 */
#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma O2
#pragma Ospace
#endif

#define MAX_TEST_VOLTAGE_V 12.5f

static const uint8_t s_first[3] = {0U, 1U, 2U};
static const uint8_t s_second[3] = {1U, 2U, 0U};

static __attribute__((noinline)) void finish(PhaseResistance *state)
{
    PhaseResistanceReport *r = &state->report;
    state->done = true;
    state->voltage_v = 0.0f;
    if (r->failure != 0U)
    {
        return;
    }
    if (r->open_lines != 0U)
    {
        r->result = 2U;
        for (unsigned i = 0U; i < 3U; ++i)
        {
            unsigned adj = (1U << i) | (1U << ((i + 2U) % 3U));
            if ((r->open_lines & adj) == adj)
            {
                r->open_phases |= (uint8_t)(1U << i);
            }
        }
        return;
    }
    for (unsigned i = 0U; i < 3U; ++i)
    {
        float res =
            0.5f * (r->line_ohm[i] + r->line_ohm[(i + 2U) % 3U] - r->line_ohm[(i + 1U) % 3U]);
        r->phase_ohm[i] = res;
        r->valid |= (uint8_t)(1U << i);
        if (res < 0.5f * r->nominal_ohm)
        {
            r->low_phases |= (uint8_t)(1U << i);
        }
        if (res > 1.5f * r->nominal_ohm)
        {
            r->high_phases |= (uint8_t)(1U << i);
        }
    }
    r->result = r->low_phases != 0U ? 3U : (r->high_phases == 0U ? 1U : 0U);
    r->failure = r->high_phases != 0U ? 10U : 0U;
}

static __attribute__((noinline)) void fail_resistance(PhaseResistance *state, uint8_t code)
{
    state->report.failure = code;
    finish(state);
}

static void reset_window(PhaseResistance *state)
{
    state->window_position = state->window_min = state->window_max = 0.0f;
    state->window_ticks = state->stable_ticks = state->samples = 0U;
    state->sum_v = state->sum_a = 0.0f;
    state->window_current_stable = true;
}

void PhaseResistance_Init(PhaseResistance *state,
                          float nominal_ohm,
                          float inductance_h,
                          float turns)
{
    memset(state, 0, sizeof(*state));
    state->report.nominal_ohm = nominal_ohm;
    state->nominal_inductance_h = inductance_h;
    state->last_turns = turns;
    state->window_current_stable = true;
}

uint8_t PhaseResistance_Step(PhaseResistance *state,
                             const float current_a[3],
                             float bus_v,
                             float turns,
                             float period_s,
                             float duty[3])
{
    unsigned line = state->excitation >> 1U;
    uint8_t first = s_first[line], second = s_second[line];
    uint8_t mask = (uint8_t)((1U << first) | (1U << second));
    duty[0] = duty[1] = duty[2] = 0.5f;
    if (state->done)
    {
        return mask;
    }
    float max_a = 0.0f;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        if (!isfinite(current_a[i]))
        {
            fail_resistance(state, 4U);
            return mask;
        }
        max_a = fmaxf(max_a, fabsf(current_a[i]));
    }
    state->peak_current_a = fmaxf(state->peak_current_a, max_a);
    if (!isfinite(turns) || !(bus_v > 0.0f) || !isfinite(bus_v))
    {
        fail_resistance(state, 4U);
        return mask;
    }
    if (max_a > 7.0f)
    {
        fail_resistance(state, 1U);
        return mask;
    }

    float dt = turns - state->last_turns;
    dt -= (float)(int32_t)(dt >= 0.0f ? dt + 0.5f : dt - 0.5f);
    state->last_turns = turns;
    ++state->ticks;

    float sign = (state->excitation & 1U) == 0U ? 1.0f : -1.0f;
    float meas_a = sign * 0.5f * (current_a[first] - current_a[second]);
    float desired_a = state->gap ? 0.0f
                                 : (state->level == 0U ? PHASE_RESISTANCE_LOW_CURRENT_A
                                                       : PHASE_RESISTANCE_HIGH_CURRENT_A);
    float max_v = fminf(MAX_TEST_VOLTAGE_V, 0.45f * bus_v);
    float ramp_a = (state->gap ? 10.0f : (state->level != 0U ? 5.0f : 2.0f)) * period_s;
    state->target_a = state->target_a < desired_a ? fminf(desired_a, state->target_a + ramp_a)
                                                  : fmaxf(desired_a, state->target_a - ramp_a);
    float err_a = state->target_a - meas_a;
    float r_nom2 = 2.0f * state->report.nominal_ohm;
    float out_v = r_nom2 * state->target_a + (1000.0f * state->nominal_inductance_h) * err_a +
                  state->integral_v;
    if ((out_v < max_v || err_a < 0.0f) && (out_v > 0.0f || err_a > 0.0f))
    {
        state->integral_v += (500.0f * r_nom2) * err_a * period_s;
    }

    if (state->gap)
    {
        state->zero_ticks =
            (state->target_a == 0.0f && max_a < 0.05f) ? state->zero_ticks + 1U : 0U;
        if ((float)state->zero_ticks * period_s >= 0.002f)
        {
            out_v = 0.0f;
            if (state->excitation == 5U)
            {
                finish(state);
            }
            else
            {
                ++state->excitation;
                state->gap = false;
                state->level = 0U;
                state->ticks = state->zero_ticks = 0U;
                state->target_a = state->integral_v = 0.0f;
                reset_window(state);
            }
        }
    }
    else
    {
        bool cur_ok = state->target_a == desired_a && fabsf(err_a) <= 0.05f;
        state->window_position += dt;
        state->window_min = fminf(state->window_min, state->window_position);
        state->window_max = fmaxf(state->window_max, state->window_position);
        bool still = state->window_max - state->window_min <= 0.1f / 360.0f;
        if (!cur_ok || !still)
        {
            reset_window(state);
        }
        else if ((float)(++state->stable_ticks) * period_s >= 0.200f)
        {
            state->sum_v += state->voltage_v;
            state->sum_a += meas_a;
            if ((float)(++state->samples) * period_s >= 0.050f)
            {
                unsigned lv = state->level, ex = state->excitation;
                float inv_n = 1.0f / (float)state->samples;
                state->points_v[lv] = state->measured_v[ex][lv] = state->sum_v * inv_n;
                state->points_a[lv] = state->measured_a[ex][lv] = state->sum_a * inv_n;
                if (lv == 0U)
                {
                    state->level = 1U;
                    reset_window(state);
                }
                else
                {
                    float da = state->points_a[1] - state->points_a[0];
                    float ohm = (state->points_v[1] - state->points_v[0]) / da;
                    if (!(da > 0.2f) || !(ohm >= 0.0f) || !isfinite(ohm))
                    {
                        fail_resistance(state, 4U);
                    }
                    else
                    {
                        if ((ex & 1U) == 0U)
                        {
                            state->positive_ohm = ohm;
                        }
                        else
                        {
                            state->report.line_ohm[line] = 0.5f * (state->positive_ohm + ohm);
                            state->report.valid |= (uint8_t)(8U << line);
                        }
                        state->gap = true;
                        state->zero_ticks = 0U;
                    }
                }
            }
        }
    }

    if (!state->done && (float)state->ticks * period_s > 4.0f)
    {
        if (!state->gap && fabsf(meas_a) < 0.1f && state->voltage_v > max_v - 0.2f)
        {
            state->report.open_lines |= (uint8_t)(1U << line);
            state->excitation |= 1U;
            state->gap = true;
            state->ticks = state->zero_ticks = 0U;
        }
        else
        {
            fail_resistance(state, 3U);
        }
    }

    state->voltage_v = state->done ? 0.0f : fminf(max_v, fmaxf(0.0f, out_v));
    float delta_duty = sign * state->voltage_v / (2.0f * bus_v);
    duty[first] -= delta_duty;
    duty[second] += delta_duty;
    return mask;
}
