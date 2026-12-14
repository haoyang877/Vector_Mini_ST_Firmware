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

static const uint8_t s_first_phase[3] = {0U, 1U, 2U};
static const uint8_t s_second_phase[3] = {1U, 2U, 0U};

static __attribute__((noinline)) void finish_resistance(PhaseResistance *state)
{
    PhaseResistanceReport *report = &state->report;
    state->done = true;
    state->voltage_v = 0.0f;
    if (report->failure != 0U)
    {
        return;
    }
    if (report->open_lines != 0U)
    {
        report->result = 2U;
        for (unsigned phase = 0U; phase < 3U; ++phase)
        {
            unsigned adjacent_mask = (1U << phase) | (1U << ((phase + 2U) % 3U));
            if ((report->open_lines & adjacent_mask) == adjacent_mask)
            {
                report->open_phases |= (uint8_t)(1U << phase);
            }
        }
        return;
    }
    for (unsigned phase = 0U; phase < 3U; ++phase)
    {
        float phase_ohm = 0.5f * (report->line_ohm[phase] + report->line_ohm[(phase + 2U) % 3U] -
                                  report->line_ohm[(phase + 1U) % 3U]);
        report->phase_ohm[phase] = phase_ohm;
        report->valid |= (uint8_t)(1U << phase);
        if (phase_ohm < 0.5f * report->nominal_ohm)
        {
            report->low_phases |= (uint8_t)(1U << phase);
        }
        if (phase_ohm > 1.5f * report->nominal_ohm)
        {
            report->high_phases |= (uint8_t)(1U << phase);
        }
    }
    report->result = report->low_phases != 0U ? 3U : (report->high_phases == 0U ? 1U : 0U);
    report->failure = report->high_phases != 0U ? 10U : 0U;
}

static __attribute__((noinline)) void fail_resistance(PhaseResistance *state, uint8_t failure_code)
{
    state->report.failure = failure_code;
    finish_resistance(state);
}

static void reset_window(PhaseResistance *state)
{
    state->window_position = 0.0f;
    state->window_min = 0.0f;
    state->window_max = 0.0f;
    state->window_ticks = 0U;
    state->stable_ticks = 0U;
    state->samples = 0U;
    state->sum_v = 0.0f;
    state->sum_a = 0.0f;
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
    uint8_t first_phase = s_first_phase[line];
    uint8_t second_phase = s_second_phase[line];
    uint8_t phase_mask = (uint8_t)((1U << first_phase) | (1U << second_phase));
    duty[0] = 0.5f;
    duty[1] = 0.5f;
    duty[2] = 0.5f;
    if (state->done)
    {
        return phase_mask;
    }
    float max_phase_current_a = 0.0f;
    for (unsigned phase = 0U; phase < 3U; ++phase)
    {
        if (!isfinite(current_a[phase]))
        {
            fail_resistance(state, 4U);
            return phase_mask;
        }
        max_phase_current_a = fmaxf(max_phase_current_a, fabsf(current_a[phase]));
    }
    state->peak_current_a = fmaxf(state->peak_current_a, max_phase_current_a);
    if (!isfinite(turns) || !(bus_v > 0.0f) || !isfinite(bus_v))
    {
        fail_resistance(state, 4U);
        return phase_mask;
    }
    if (max_phase_current_a > 7.0f)
    {
        fail_resistance(state, 1U);
        return phase_mask;
    }

    float delta_turns = turns - state->last_turns;
    delta_turns -= (float)(int32_t)(delta_turns >= 0.0f ? delta_turns + 0.5f : delta_turns - 0.5f);
    state->last_turns = turns;
    ++state->ticks;

    float polarity = (state->excitation & 1U) == 0U ? 1.0f : -1.0f;
    float measured_current_a = polarity * 0.5f * (current_a[first_phase] - current_a[second_phase]);
    float desired_current_a = state->gap ? 0.0f
                                         : (state->level == 0U ? PHASE_RESISTANCE_LOW_CURRENT_A
                                                               : PHASE_RESISTANCE_HIGH_CURRENT_A);
    float max_voltage_v = fminf(MAX_TEST_VOLTAGE_V, 0.45f * bus_v);
    float ramp_step_a = (state->gap ? 10.0f : (state->level != 0U ? 5.0f : 2.0f)) * period_s;
    state->target_a = state->target_a < desired_current_a
                          ? fminf(desired_current_a, state->target_a + ramp_step_a)
                          : fmaxf(desired_current_a, state->target_a - ramp_step_a);
    float current_error_a = state->target_a - measured_current_a;
    float nominal_line_ohm = 2.0f * state->report.nominal_ohm;
    float output_voltage_v = nominal_line_ohm * state->target_a +
                             (1000.0f * state->nominal_inductance_h) * current_error_a +
                             state->integral_v;
    if ((output_voltage_v < max_voltage_v || current_error_a < 0.0f) &&
        (output_voltage_v > 0.0f || current_error_a > 0.0f))
    {
        state->integral_v += (500.0f * nominal_line_ohm) * current_error_a * period_s;
    }

    if (state->gap)
    {
        state->zero_ticks =
            (state->target_a == 0.0f && max_phase_current_a < 0.05f) ? state->zero_ticks + 1U : 0U;
        if ((float)state->zero_ticks * period_s >= 0.002f)
        {
            output_voltage_v = 0.0f;
            if (state->excitation == 5U)
            {
                finish_resistance(state);
            }
            else
            {
                ++state->excitation;
                state->gap = false;
                state->level = 0U;
                state->ticks = 0U;
                state->zero_ticks = 0U;
                state->target_a = 0.0f;
                state->integral_v = 0.0f;
                reset_window(state);
            }
        }
    }
    else
    {
        bool current_settled =
            state->target_a == desired_current_a && fabsf(current_error_a) <= 0.05f;
        state->window_position += delta_turns;
        state->window_min = fminf(state->window_min, state->window_position);
        state->window_max = fmaxf(state->window_max, state->window_position);
        bool rotor_still = state->window_max - state->window_min <= 0.1f / 360.0f;
        if (!current_settled || !rotor_still)
        {
            reset_window(state);
        }
        else if ((float)(++state->stable_ticks) * period_s >= 0.200f)
        {
            state->sum_v += state->voltage_v;
            state->sum_a += measured_current_a;
            if ((float)(++state->samples) * period_s >= 0.050f)
            {
                unsigned level = state->level;
                unsigned excitation = state->excitation;
                float inv_sample_count = 1.0f / (float)state->samples;
                float mean_voltage_v = state->sum_v * inv_sample_count;
                float mean_current_a = state->sum_a * inv_sample_count;
                state->points_v[level] = mean_voltage_v;
                state->measured_v[excitation][level] = mean_voltage_v;
                state->points_a[level] = mean_current_a;
                state->measured_a[excitation][level] = mean_current_a;
                if (level == 0U)
                {
                    state->level = 1U;
                    reset_window(state);
                }
                else
                {
                    float delta_current_a = state->points_a[1] - state->points_a[0];
                    float measured_ohm =
                        (state->points_v[1] - state->points_v[0]) / delta_current_a;
                    if (!(delta_current_a > 0.2f) || !(measured_ohm >= 0.0f) ||
                        !isfinite(measured_ohm))
                    {
                        fail_resistance(state, 4U);
                    }
                    else
                    {
                        if ((excitation & 1U) == 0U)
                        {
                            state->positive_ohm = measured_ohm;
                        }
                        else
                        {
                            state->report.line_ohm[line] =
                                0.5f * (state->positive_ohm + measured_ohm);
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
        if (!state->gap && fabsf(measured_current_a) < 0.1f &&
            state->voltage_v > max_voltage_v - 0.2f)
        {
            state->report.open_lines |= (uint8_t)(1U << line);
            state->excitation |= 1U;
            state->gap = true;
            state->ticks = 0U;
            state->zero_ticks = 0U;
        }
        else
        {
            fail_resistance(state, 3U);
        }
    }

    state->voltage_v = state->done ? 0.0f : fminf(max_voltage_v, fmaxf(0.0f, output_voltage_v));
    float delta_duty = polarity * state->voltage_v / (2.0f * bus_v);
    duty[first_phase] -= delta_duty;
    duty[second_phase] += delta_duty;
    return phase_mask;
}
