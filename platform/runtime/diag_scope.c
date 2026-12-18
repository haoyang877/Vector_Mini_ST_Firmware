#include "axis_runtime.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

PLAT_COLD_FUNC void DiagScope_InitFaultBlackbox(DiagScopeState *sc, uint8_t outer_divider)
{
    if (sc == NULL)
    {
        return;
    }
    memset(sc, 0, sizeof(*sc));
    /* 上电自动武装故障前触发黑匣子（外环 4 kHz × 128 帧 = 32 ms，零 20 kHz 快环开销） */
    sc->trig_mode = (uint8_t)SCOPE_TRIG_ON_FAULT;
    sc->decim = outer_divider > 0U ? outer_divider : 1U;
    sc->target_count = 128U;
    sc->state = SCOPE_STATE_ARMED;
}

PLAT_COLD_FUNC void DiagScope_Step(AxisRuntime *axis,
                                   float iq_ref_a,
                                   float id_a,
                                   float iq_a,
                                   float iq_cog_ff_a,
                                   const AxisFeedback *fb)
{
    DiagScopeState *sc = &axis->scope;
    if (axis->state == AXIS_STATE_CALIBRATE || axis->pending_comm_save != COMM_SAVE_NONE)
    {
        sc->state = SCOPE_STATE_IDLE;
        return;
    }

    bool fault_ring = (sc->trig_mode == (uint8_t)SCOPE_TRIG_ON_FAULT);
    bool fault_now = fault_ring && (axis->safety.latched_faults != FAULT_BIT_NONE);
    uint16_t cap = sc->target_count;
    if (cap == 0U || cap > AXIS_SCOPE_CAPACITY)
    {
        cap = AXIS_SCOPE_CAPACITY;
    }

    if (fault_ring)
    {
        if (!fault_now && axis->state != AXIS_STATE_RUN)
        {
            return;
        }
    }
    else
    {
        if (sc->state == SCOPE_STATE_ARMED)
        {
            bool trig =
                (sc->trig_mode == SCOPE_TRIG_IMMEDIATE) ||
                (sc->trig_mode == SCOPE_TRIG_ON_RUN && axis->state == AXIS_STATE_RUN) ||
                (sc->trig_mode == SCOPE_TRIG_ON_IQ_REF &&
                 fabsf(iq_ref_a) * 1000.0f >= (float)sc->trig_ma);
            if (!trig)
            {
                return;
            }
            sc->pos_anchor_rad = fb->joint_pos_rad;
            sc->write_idx = 0U;
            sc->decim_cnt = 0U;
            sc->state = SCOPE_STATE_CAPTURING;
        }
        if (sc->state != SCOPE_STATE_CAPTURING)
        {
            return;
        }
    }

    if (!(fault_ring && fault_now))
    {
        if (sc->decim_cnt > 0U)
        {
            sc->decim_cnt--;
            return;
        }
        uint16_t step_decim =
            fault_ring ? (uint16_t)(sc->decim / axis->outer_divider) : sc->decim;
        sc->decim_cnt = step_decim > 1U ? (uint16_t)(step_decim - 1U) : 0U;
    }
    if (fault_ring && !sc->ring_wrapped && sc->write_idx == 0U)
    {
        sc->pos_anchor_rad = fb->joint_pos_rad;
    }

    uint16_t idx = sc->write_idx;
    if (idx < cap)
    {
        const AxisTelemetry *tel = &axis->telemetry_buf[axis->telemetry_idx];
        ScopeSample *s = &axis->scratch.scope_ws[idx];
        s->iq_ref_ma = MathFast_SatI16(iq_ref_a * 1000.0f);
        s->iq_meas_ma = MathFast_SatI16(iq_a * 1000.0f);
        s->id_meas_ma = MathFast_SatI16(id_a * 1000.0f);
        s->iq_cog_ma = MathFast_SatI16(iq_cog_ff_a * 1000.0f);
        s->vel_mrads = MathFast_SatI16(fb->joint_vel_rad_s * 1000.0f);
        s->pos_mrad = MathFast_SatI16((fb->joint_pos_rad - sc->pos_anchor_rad) * 1000.0f);
        s->trq_mnm = MathFast_SatI16(tel->torque_est_nm * 1000.0f);
        s->dist_mnm = MathFast_SatI16(tel->dist_effort_est * 1000.0f);
        idx++;
    }

    if (fault_ring)
    {
        if (idx >= cap)
        {
            idx = 0U;
            sc->ring_wrapped = 1U;
        }
        sc->write_idx = idx;
        if (fault_now)
        {
            sc->state = SCOPE_STATE_DONE;
        }
    }
    else
    {
        sc->write_idx = idx;
        if (idx >= cap)
        {
            sc->state = SCOPE_STATE_DONE;
        }
    }
}

static uint16_t scope_captured_count(const DiagScopeState *sc)
{
    uint16_t cnt = (sc->trig_mode == (uint8_t)SCOPE_TRIG_ON_FAULT && sc->ring_wrapped != 0U)
                       ? sc->target_count
                       : sc->write_idx;
    return cnt > AXIS_SCOPE_CAPACITY ? AXIS_SCOPE_CAPACITY : cnt;
}

static PLAT_COLD_FUNC void fill_scope_status(const AxisRuntime *axis, AxisScopeStatus *out)
{
    if (out == NULL)
    {
        return;
    }
    const DiagScopeState *sc = &axis->scope;
    uint16_t decim = sc->decim > 0U ? sc->decim : 1U;
    uint32_t fast_hz = axis->fast_dt_s > 0.0f ? (uint32_t)(1.0f / axis->fast_dt_s + 0.5f) : 20000U;
    out->state = sc->state;
    out->trigger_mode = sc->trig_mode;
    out->decim = decim;
    out->captured_count = scope_captured_count(sc);
    out->capacity = AXIS_SCOPE_CAPACITY;
    out->sample_rate_hz = (uint16_t)(fast_hz / decim);
}

PLAT_COLD_FUNC void Axis_ReadDiagnostics(AxisRuntime *axis, bool reset_peaks, AxisDiagnostics *out)
{
    if (axis == NULL || out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    uint32_t primask = Mcu_CriticalEnter();
    out->cycles_per_us = (uint16_t)Mcu_CyclesPerUs();
    out->fast_last_cycles = axis->fast_cycles_last;
    out->fast_avg_cycles = (uint16_t)(axis->fast_cycles_avg_q4 >> 4U);
    out->fast_max_cycles = axis->fast_cycles_max;
    out->outer_last_cycles = axis->outer_cycles_last;
    out->outer_avg_cycles = (uint16_t)(axis->outer_cycles_avg_q4 >> 4U);
    out->outer_max_cycles = axis->outer_cycles_max;
    out->outer_overrun_count = axis->outer_overrun_count;
    out->fast_sensor_cycles = axis->fast_sensor_cycles_last;
    out->fast_tick_count = axis->fast_tick_count;
    out->hw_check = axis->last_hw_check;
    const AxisFeedback fb = axis->fast_status_buf[axis->fast_status_idx].feedback;
    const AxisTelemetry tel = axis->telemetry_buf[axis->telemetry_idx];
    out->rotor_pos_rad = fb.rotor_pos_rad;
    out->joint_pos_rad = fb.joint_pos_rad;
    out->output_abs_rad = axis->fusion.last_output_angle_rad;
    out->output_valid = axis->fusion.last_output_valid ? 1U : 0U;
    out->dual_diff_rad =
        axis->fusion.last_output_valid
            ? MathFast_WrapPi(axis->fusion.last_output_angle_rad -
                              MathFast_Wrap2Pi(fb.joint_pos_rad + axis->fusion.calib.joint_zero_rad))
            : 0.0f;
    out->iq_a = tel.iq_a;
    out->hall_sin_raw = axis->fusion.last_output_raw.sin_raw;
    out->hall_cos_raw = axis->fusion.last_output_raw.cos_raw;
    out->rotor_mech_q15 = fb.rotor_mech_q15;
    out->sensor_health = fb.health_flags;
    if (reset_peaks)
    {
        axis->fast_cycles_max = axis->fast_cycles_last;
        axis->outer_cycles_max = axis->outer_cycles_last;
        axis->outer_overrun_count = 0U;
    }
    Mcu_CriticalExit(primask);
}

PLAT_COLD_FUNC PlatformStatus Axis_ScopeArm(AxisRuntime *axis,
                                            uint8_t trigger_mode,
                                            uint16_t decim,
                                            uint16_t count,
                                            int16_t trigger_ma,
                                            AxisScopeStatus *out_status)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    DiagScopeState *sc = &axis->scope;
    if (count == 0U)
    {
        uint32_t pm = Mcu_CriticalEnter();
        sc->state = SCOPE_STATE_IDLE;
        sc->write_idx = 0U;
        sc->ring_wrapped = 0U;
        fill_scope_status(axis, out_status);
        Mcu_CriticalExit(pm);
        return PLAT_OK;
    }
    if (axis->state == AXIS_STATE_CALIBRATE || axis->pending_comm_save != COMM_SAVE_NONE)
    {
        fill_scope_status(axis, out_status);
        return PLAT_ERR_DENIED_STATE;
    }
    if (trigger_mode > (uint8_t)SCOPE_TRIG_ON_FAULT || decim == 0U || decim > 1000U ||
        count > AXIS_SCOPE_CAPACITY)
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }
    if (trigger_mode == (uint8_t)SCOPE_TRIG_ON_FAULT && decim < axis->outer_divider)
    {
        decim = axis->outer_divider;
    }
    uint32_t pm = Mcu_CriticalEnter();
    sc->state = SCOPE_STATE_IDLE;
    sc->trig_mode = trigger_mode;
    sc->ring_wrapped = 0U;
    sc->decim = decim;
    sc->decim_cnt = 0U;
    sc->target_count = count;
    sc->write_idx = 0U;
    sc->trig_ma = trigger_ma > 0 ? trigger_ma : (int16_t)-trigger_ma;
    sc->state = SCOPE_STATE_ARMED;
    fill_scope_status(axis, out_status);
    Mcu_CriticalExit(pm);
    return PLAT_OK;
}

PLAT_COLD_FUNC PlatformStatus Axis_ScopeRead(const AxisRuntime *axis,
                                             uint16_t start_idx,
                                             uint8_t max_count,
                                             ScopeSample *out_samples,
                                             uint8_t *out_count,
                                             AxisScopeStatus *out_status)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    const DiagScopeState *sc = &axis->scope;
    uint32_t pm = Mcu_CriticalEnter();
    fill_scope_status(axis, out_status);
    uint8_t copied = 0U;
    if (out_samples != NULL && max_count > 0U && axis->state != AXIS_STATE_CALIBRATE &&
        axis->pending_comm_save == COMM_SAVE_NONE)
    {
        uint16_t avail = scope_captured_count(sc);
        bool ring = (sc->trig_mode == (uint8_t)SCOPE_TRIG_ON_FAULT && sc->ring_wrapped != 0U &&
                     sc->target_count > 0U);
        while (copied < max_count && (uint32_t)start_idx + (uint32_t)copied < (uint32_t)avail)
        {
            uint32_t pos = (uint32_t)start_idx + (uint32_t)copied;
            uint32_t slot = ring ? ((sc->write_idx + pos) % sc->target_count) : pos;
            out_samples[copied] = axis->scratch.scope_ws[slot];
            copied++;
        }
    }
    Mcu_CriticalExit(pm);
    if (out_count != NULL)
    {
        *out_count = copied;
    }
    return PLAT_OK;
}
