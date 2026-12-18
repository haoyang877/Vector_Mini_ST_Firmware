#include "axis_runtime.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#if CFG_ENABLE_CYCLIC_STREAM

/* 周期位置 / 4 kHz MIT 流物理门限常量（统一带单位具名管理） */
#define CYCLIC_FIRST_SUNFLOWER_NODE 5U
#define CYCLIC_LAST_SUNFLOWER_NODE 7U
#define CYCLIC_TICK_US 250U
#define CYCLIC_MIT_STARVE_MS 15U
#define CYCLIC_MIT_EXTRAP_MAX_TICKS 8U
#define CYCLIC_MAX_STEP_MIT_MS 15U
#define CYCLIC_MAX_STEP_POS_MS 3U
#define CYCLIC_VEL_LPF_HZ 15.0f
#define CYCLIC_POS_WINDOW_STD_RAD (0.1f * PLAT_DEG_TO_RAD)
#define CYCLIC_POS_WINDOW_TERM_RAD (1.0f * PLAT_DEG_TO_RAD)
#define CYCLIC_SETTLED_VEL_RAD_S 0.010f
#define CYCLIC_MAX_POS_RAD 2147.4835f
#define CYCLIC_MAX_VEL_RAD_S 32.768f
#define CYCLIC_MAX_BUDGET_A 65.536f
#define CYCLIC_MIN_KT_UNM_PER_A 10000U
#define CYCLIC_MAX_TERM_KI_UNM 4000000000U
#define CYCLIC_MAX_TERM_LIM_UNM 2147000000U

static int cyclic_slot_for_axis(const AxisRuntime *axis)
{
    uint32_t id = axis->param_store.ram.can_node_id;
    return (id >= CYCLIC_FIRST_SUNFLOWER_NODE && id <= CYCLIC_LAST_SUNFLOWER_NODE)
               ? (int)(id - CYCLIC_FIRST_SUNFLOWER_NODE)
               : -1;
}

static bool cyclic_active_session_valid(const AxisRuntime *axis)
{
    uint32_t now_ms = Mcu_TimeMs();
    uint32_t timeout = axis->safety.limits.comm_timeout_ms;
    bool lease_ok =
        axis->safety.comm_watchdog_armed &&
        (timeout == 0U || (uint32_t)(now_ms - axis->safety.last_comm_ms) < timeout);
    return axis->state == AXIS_STATE_RUN && axis->active_mode == CTRL_MODE_POSITION_OTG &&
           !axis->host_pos_unlimited && axis->safety.latched_faults == FAULT_BIT_NONE && lease_ok;
}

static void fill_cyclic_status(const CyclicStreamState *cs, CyclicStatusSnap *out)
{
    out->mode = cs->mode;
    out->flags = (uint8_t)((cs->synchronized ? CYCLIC_FLAG_SYNCED : 0U) |
                           (cs->applied != 0U ? CYCLIC_FLAG_APPLIED : 0U) |
                           ((cs->mode != 0U && cs->mit.terminal_integral) ? CYCLIC_FLAG_MIT_TERMINAL
                                                                          : 0U));
    out->last_sequence = (cs->applied == 0U)
                             ? 0U
                             : (uint16_t)(cs->sequence - (uint16_t)(cs->last_ms - cs->applied_ms));
    out->session = cs->session;
    out->last_execute_tick_ms = cs->applied_ms;
    out->received = cs->received;
    out->applied = cs->applied;
    out->rejected = cs->rejected;
    out->missing = cs->missing;
    out->max_late_us = cs->max_late_us;
    out->captured_reference_output_urad = cs->captured_output_urad;
    out->captured_iq_ma = cs->captured_iq_ma;
}

PLAT_COLD_FUNC void CyclicStream_Init(AxisRuntime *axis)
{
    float lpf_r = PLAT_TWO_PI * CYCLIC_VEL_LPF_HZ * axis->outer_dt_s;
    axis->cyclic.vel_lpf_alpha = lpf_r / (1.0f + lpf_r);
}

PLAT_FAST_FUNC void CyclicStream_UpdateVelLpf(AxisRuntime *axis, float joint_vel_rad_s)
{
    CyclicStreamState *cs = &axis->cyclic;
    cs->mit.out_vel_lpf_rad_s += cs->vel_lpf_alpha * (joint_vel_rad_s - cs->mit.out_vel_lpf_rad_s);
}

static void cyclic_advance_queue(CyclicStreamState *cs, uint32_t outer_tick)
{
    bool is_mit = (cs->mode == CYCLIC_OP_ARM_MIT);
    if (is_mit && cs->applied != 0U &&
        (uint32_t)(outer_tick - cs->previous.tick) >=
            CYCLIC_MIT_STARVE_MS * CYCLIC_STREAM_TICKS_PER_MS)
    {
        ++cs->missing;
        cs->count = 0U;
        if (!cs->braking)
        {
            cs->terminal_handback = cs->mit.terminal_integral;
        }
        cs->braking = true;
        cs->disarming = true;
        return;
    }

    bool interpolated = false;
    while (cs->count != 0U)
    {
        const CyclicStreamPoint *pt = &cs->points[cs->head];
        int32_t late = (int32_t)(outer_tick - pt->tick);
        if (late < 0)
        {
            if (cs->applied != 0U)
            {
                float frac = (float)(outer_tick - cs->previous.tick) /
                             (float)(pt->tick - cs->previous.tick);
                cs->mit.ref_pos_rad =
                    cs->previous.pos_rad + frac * (pt->pos_rad - cs->previous.pos_rad);
                cs->mit.ref_vel_rad_s =
                    cs->previous.vel_rad_s + frac * (pt->vel_rad_s - cs->previous.vel_rad_s);
                cs->ref_acc_rad_s2 =
                    cs->previous.acc_rad_s2 + frac * (pt->acc_rad_s2 - cs->previous.acc_rad_s2);
                cs->mit.ref_ff_nm = cs->previous.ff_nm + frac * (pt->ff_nm - cs->previous.ff_nm);
                cs->mit.settled = cs->previous.settled && pt->settled &&
                                  cs->previous.pos_rad == pt->pos_rad;
            }
            interpolated = true;
            break;
        }
        uint32_t late_us = (uint32_t)late * CYCLIC_TICK_US;
        if (late_us > cs->max_late_us)
        {
            cs->max_late_us = late_us;
        }
        cs->mit.ref_pos_rad = pt->pos_rad;
        cs->mit.ref_vel_rad_s = pt->vel_rad_s;
        cs->ref_acc_rad_s2 = pt->acc_rad_s2;
        cs->mit.ref_ff_nm = pt->ff_nm;
        cs->mit.settled = pt->settled;
        cs->previous = *pt;
        cs->head = (uint8_t)((cs->head + 1U) % CYCLIC_STREAM_CAPACITY);
        --cs->count;
        ++cs->applied;
        cs->applied_ms = pt->master_ms;
    }

    if (!interpolated && cs->applied != 0U && outer_tick != cs->previous.tick)
    {
        if (is_mit)
        {
            uint32_t elapsed = outer_tick - cs->previous.tick;
            float dt_ext =
                (float)(elapsed < CYCLIC_MIT_EXTRAP_MAX_TICKS ? elapsed : CYCLIC_MIT_EXTRAP_MAX_TICKS) *
                (float)CYCLIC_TICK_US * 1.0e-6f;
            cs->mit.ref_pos_rad = cs->previous.pos_rad + cs->previous.vel_rad_s * dt_ext;
        }
        else
        {
            ++cs->missing;
            cs->braking = true;
            cs->disarming = true;
        }
    }
}

PLAT_FAST_FUNC void CyclicStream_StepOuter(AxisRuntime *axis, const AxisFeedback *fb)
{
    CyclicStreamState *cs = &axis->cyclic;
    if (cs->mode == 0U)
    {
        return;
    }
    bool cyc_ok =
        (cs->mode == CYCLIC_OP_ARM_SHADOW)
            ? (axis->state == AXIS_STATE_OFF)
            : (axis->state == AXIS_STATE_RUN && axis->active_mode == CTRL_MODE_POSITION_OTG &&
               !axis->host_pos_unlimited && axis->safety.latched_faults == FAULT_BIT_NONE &&
               axis->safety.comm_watchdog_armed);
    if (!cyc_ok || cs->epoch != axis->session_epoch)
    {
        cs->mode = 0U;
        cs->count = 0U;
        return;
    }

    uint32_t prev_applied = cs->applied;
    if (!cs->braking)
    {
        cyclic_advance_queue(cs, axis->outer_tick_count);
    }
    if (cs->mode == CYCLIC_OP_ARM_MIT && cs->applied != prev_applied)
    {
        uint8_t h = cs->feedback_head;
        cs->feedback[h].tick = axis->outer_tick_count;
        cs->feedback[h].master_ms = cs->applied_ms;
        cs->feedback[h].pos_rad = fb->joint_pos_rad;
        cs->feedback[h].vel_rad_s = fb->joint_vel_rad_s;
        cs->feedback_head ^= 1U;
        if (cs->feedback_count < 2U)
        {
            ++cs->feedback_count;
        }
    }
}

PLAT_FAST_FUNC bool CyclicStream_TryStepRun(AxisRuntime *axis,
                                               const AxisFeedback *fb,
                                               float dob_comp_effort,
                                               float eff_limit_a,
                                               float *out_iq_ref_a)
{
    CyclicStreamState *cs = &axis->cyclic;
    bool cyc_running =
        (cs->mode == CYCLIC_OP_ARM_ACTIVE || cs->mode == CYCLIC_OP_ARM_MIT) && cs->applied != 0U;
    if (!cyc_running)
    {
        return false;
    }

    if (cs->mode == CYCLIC_OP_ARM_MIT && !cs->braking)
    {
        float prev_iq = isfinite(axis->last_iq_ref_a) ? axis->last_iq_ref_a : 0.0f;
        *out_iq_ref_a = MotionCtrl_StepCyclicMit(&cs->mit,
                                                 &axis->motion,
                                                 &axis->active_cfg,
                                                 &axis->active_load,
                                                 fb,
                                                 prev_iq,
                                                 axis->outer_dt_s,
                                                 eff_limit_a);
        return true;
    }

    if (cs->braking && !cs->brake_started)
    {
        MotionCtrl_BeginOtgBrake(&axis->motion,
                                 cs->mit.ref_pos_rad,
                                 cs->mit.ref_vel_rad_s,
                                 cs->ref_acc_rad_s2,
                                 axis->active_cfg.limits.max_accel,
                                 axis->active_cfg.limits.max_jerk);
        cs->brake_started = true;
    }
    if (cs->brake_started)
    {
        bool done = MotionCtrl_StepOtgBrake(&axis->motion,
                                            axis->active_cfg.limits.max_speed,
                                            axis->active_cfg.limits.max_accel,
                                            axis->active_cfg.limits.max_jerk,
                                            axis->outer_dt_s);
        cs->mit.ref_pos_rad = axis->motion.otg_pos;
        cs->mit.ref_vel_rad_s = axis->motion.otg_vel;
        cs->ref_acc_rad_s2 = axis->motion.otg_acc;
        cs->mit.settled = done;
    }
    *out_iq_ref_a = MotionCtrl_StepCyclicCascade(&axis->motion,
                                                 &axis->load_filters,
                                                 &axis->active_cfg,
                                                 &axis->active_load,
                                                 cs->mit.ref_pos_rad,
                                                 cs->mit.ref_vel_rad_s,
                                                 cs->ref_acc_rad_s2,
                                                 fb,
                                                 dob_comp_effort,
                                                 axis->outer_dt_s,
                                                 eff_limit_a);
    if (cs->disarming && cs->brake_started && cs->mit.settled)
    {
        float win =
            cs->terminal_handback ? CYCLIC_POS_WINDOW_TERM_RAD : CYCLIC_POS_WINDOW_STD_RAD;
        float v_chk = cs->terminal_handback ? fb->joint_vel_rad_s : cs->mit.out_vel_lpf_rad_s;
        if (fabsf(cs->mit.ref_pos_rad - fb->joint_pos_rad) <= win &&
            fabsf(v_chk) <= CYCLIC_SETTLED_VEL_RAD_S)
        {
            axis->active_target.payload.position.pos_rad = cs->mit.ref_pos_rad;
            axis->motion.otg_target = cs->mit.ref_pos_rad;
            cs->mode = 0U;
            cs->count = 0U;
        }
    }
    return true;
}

static CyclicCtrlResult cyclic_arm_active_or_mit(AxisRuntime *axis,
                                                 uint8_t operation,
                                                 uint32_t session,
                                                 const CyclicMitGains *gains,
                                                 bool req_terminal,
                                                 CyclicStatusSnap *out_status)
{
    CyclicStreamState *cs = &axis->cyclic;
    AxisTelemetry tel = axis->telemetry_buf[axis->telemetry_idx];
    bool out_ok = (tel.gear_ratio <= 1.0f) || ((tel.output_flags & AXIS_OUT_FLAG_TRACKED_FRESH) != 0U);
    if (!cyclic_active_session_valid(axis) || !out_ok || !isfinite(tel.joint_pos_rad) ||
        !(tel.gear_ratio >= 1.0f) || (tel.output_direction != 1 && tel.output_direction != -1))
    {
        return CYCLIC_RES_DENIED;
    }
    float origin = axis->motion.otg_initialized ? axis->motion.otg_pos : tel.joint_pos_rad;
    float scaled = origin * 1.0e6f;
    if (!isfinite(origin) || fabsf(origin) > CYCLIC_MAX_POS_RAD)
    {
        return CYCLIC_RES_OUT_OF_RANGE;
    }
    bool otg_done =
        axis->motion.otg_initialized &&
        fabsf(axis->motion.otg_pos - axis->active_target.payload.position.pos_rad) <= 1e-4f &&
        fabsf(axis->motion.otg_vel) <= 1e-3f && fabsf(axis->motion.otg_acc) <= 1e-2f;
    bool settled = otg_done && fabsf(origin - tel.joint_pos_rad) <= CYCLIC_POS_WINDOW_STD_RAD &&
                   fabsf(cs->mit.out_vel_lpf_rad_s) <= CYCLIC_SETTLED_VEL_RAD_S;
    if (!settled)
    {
        out_status->detail = CYCLIC_DETAIL_WAIT_SETTLED;
        return CYCLIC_RES_BUSY;
    }

    int32_t captured_urad = (int32_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
    float keep_lpf = cs->mit.out_vel_lpf_rad_s;
    float keep_alpha = cs->vel_lpf_alpha;
    float out_dir = (tel.output_direction < 0) ? -1.0f : 1.0f;
    float iq_now = isfinite(axis->last_iq_ref_a) ? axis->last_iq_ref_a : 0.0f;
    memset(cs, 0, sizeof(*cs));
    cs->vel_lpf_alpha = keep_alpha;
    cs->mit.out_vel_lpf_rad_s = keep_lpf;
    cs->session = session;
    cs->mode = operation;
    cs->epoch = axis->session_epoch;
    cs->origin_out_rad = origin;
    cs->captured_output_urad = captured_urad;
    if (operation == CYCLIC_OP_ARM_MIT && gains != NULL)
    {
        cs->mit.iq_per_nm = (out_dir * 1.0e6f) / (float)gains->torque_per_amp_unm_per_a;
        cs->mit.kp_nm_per_rad = (float)gains->kp_unm_per_rad * 1.0e-6f;
        cs->mit.kd_nm_per_rad_s = (float)gains->kd_unm_per_rad_s * 1.0e-6f;
        cs->mit.slew_a_per_tick = (float)gains->current_slew_ua_per_s * 1.0e-6f * axis->outer_dt_s;
        cs->mit.terminal_integral = req_terminal;
        cs->mit.ki_a_per_out_rad_s =
            (float)gains->terminal_ki_unm_per_rad_s * 1.0e-6f * cs->mit.iq_per_nm;
        cs->mit.integral_limit_a =
            (float)gains->terminal_limit_unm * 1.0e-6f * fabsf(cs->mit.iq_per_nm);
        float iq_ma_f = iq_now * out_dir * 1000.0f;
        cs->captured_iq_ma = (int32_t)(iq_ma_f >= 0.0f ? (iq_ma_f + 0.5f) : (iq_ma_f - 0.5f));
    }
    return CYCLIC_RES_OK;
}

PLAT_COLD_FUNC CyclicCtrlResult Axis_CyclicControl(AxisRuntime *axis,
                                                   uint8_t operation,
                                                   uint32_t session,
                                                   const CyclicMitGains *gains,
                                                   CyclicStatusSnap *out_status)
{
    if (axis == NULL || out_status == NULL)
    {
        return CYCLIC_RES_DENIED;
    }
    memset(out_status, 0, sizeof(*out_status));
    if (operation == CYCLIC_OP_ARM_MIT)
    {
        if (gains == NULL || gains->kp_unm_per_rad == 0U || gains->kd_unm_per_rad_s == 0U ||
            gains->torque_per_amp_unm_per_a < CYCLIC_MIN_KT_UNM_PER_A ||
            gains->current_slew_ua_per_s == 0U ||
            gains->terminal_ki_unm_per_rad_s > CYCLIC_MAX_TERM_KI_UNM ||
            gains->terminal_limit_unm > CYCLIC_MAX_TERM_LIM_UNM ||
            ((gains->terminal_ki_unm_per_rad_s == 0U) != (gains->terminal_limit_unm == 0U)))
        {
            return CYCLIC_RES_OUT_OF_RANGE;
        }
    }

    uint32_t primask = Mcu_CriticalEnter();
    CyclicStreamState *cs = &axis->cyclic;
    CyclicCtrlResult res = CYCLIC_RES_OK;

    if (operation == CYCLIC_OP_ARM_SHADOW || operation == CYCLIC_OP_ARM_ACTIVE ||
        operation == CYCLIC_OP_ARM_MIT)
    {
        bool req_terminal = (gains != NULL && gains->terminal);
        if (cs->mode != 0U)
        {
            if (cs->session != session || cs->mode != operation || cs->disarming || cs->braking ||
                cs->mit.terminal_integral != req_terminal)
            {
                res = CYCLIC_RES_BUSY;
            }
            else if (cs->epoch == axis->session_epoch &&
                     (operation == CYCLIC_OP_ARM_SHADOW || cyclic_active_session_valid(axis)))
            {
                res = CYCLIC_RES_OK; /* 幂等重复 ARM 返回同一原捕获值 */
            }
            else
            {
                res = CYCLIC_RES_DENIED;
            }
        }
        else if (session == 0U || session == cs->session || cyclic_slot_for_axis(axis) < 0)
        {
            res = CYCLIC_RES_DENIED;
        }
        else if (operation == CYCLIC_OP_ARM_SHADOW)
        {
            FastStatusSnap st = axis->fast_status_buf[axis->fast_status_idx];
            if (axis->state != AXIS_STATE_OFF || !st.pwm_actually_off)
            {
                res = CYCLIC_RES_DENIED;
            }
            else
            {
                float keep_lpf = cs->mit.out_vel_lpf_rad_s;
                float keep_alpha = cs->vel_lpf_alpha;
                memset(cs, 0, sizeof(*cs));
                cs->vel_lpf_alpha = keep_alpha;
                cs->mit.out_vel_lpf_rad_s = keep_lpf;
                cs->session = session;
                cs->mode = operation;
                cs->epoch = axis->session_epoch;
            }
        }
        else
        {
            res = cyclic_arm_active_or_mit(
                axis, operation, session, gains, req_terminal, out_status);
        }
    }
    else if (operation == CYCLIC_OP_DISARM)
    {
        if (session == 0U || session != cs->session)
        {
            res = CYCLIC_RES_DENIED;
        }
        else if (cs->mode != CYCLIC_OP_ARM_SHADOW && cs->applied != 0U)
        {
            if (!cs->braking)
            {
                cs->terminal_handback = cs->mit.terminal_integral;
            }
            cs->braking = true;
            cs->disarming = true;
            cs->count = 0U;
            res = CYCLIC_RES_ACCEPTED;
        }
        else
        {
            cs->mode = 0U;
            cs->count = 0U;
        }
    }

    fill_cyclic_status(cs, out_status);
    Mcu_CriticalExit(primask);
    return res;
}

PLAT_COLD_FUNC void Axis_CyclicSync(AxisRuntime *axis, uint32_t session, uint32_t master_ms)
{
    if (axis == NULL)
    {
        return;
    }
    uint32_t primask = Mcu_CriticalEnter();
    CyclicStreamState *cs = &axis->cyclic;
    if (cs->mode == 0U || session != cs->session || axis->session_epoch != cs->epoch)
    {
        ++cs->rejected;
        Mcu_CriticalExit(primask);
        return;
    }
    uint32_t tick = axis->outer_tick_count;
    if (cs->synchronized)
    {
        int32_t interval = (int32_t)(master_ms - cs->sync_observed_ms);
        if (interval <= 0)
        {
            Mcu_CriticalExit(primask);
            return;
        }
        uint32_t expected =
            cs->local_tick + (master_ms - cs->master_ms) * CYCLIC_STREAM_TICKS_PER_MS;
        int32_t error = (int32_t)(tick - expected);
        if (error < -12 || error > 12)
        {
            cs->sync_error_ticks = 0;
            ++cs->rejected;
            Mcu_CriticalExit(primask);
            return;
        }
        int32_t corr = (error > 0 ? 1 : 0) - (error < 0 ? 1 : 0);
        if (error < -4 || error > 4)
        {
            int32_t change = error - (int32_t)cs->sync_error_ticks;
            cs->sync_error_ticks = (int8_t)error;
            if (interval < 25 || interval > 100 || change < -2 || change > 2)
            {
                cs->sync_observed_ms = master_ms;
                ++cs->rejected;
                Mcu_CriticalExit(primask);
                return;
            }
            cs->sync_error_ticks = (int8_t)(cs->sync_error_ticks - corr);
        }
        else
        {
            cs->sync_error_ticks = 0;
        }
        tick = expected + (uint32_t)corr;
    }
    cs->sync_observed_ms = master_ms;
    cs->master_ms = master_ms;
    cs->local_tick = tick;
    cs->synchronized = true;
    Mcu_CriticalExit(primask);
}

static bool cyclic_ref_allowed(const AxisRuntime *axis,
                               const CyclicStreamState *cs,
                               float pos_rad,
                               float vel_rad_s,
                               float acc_rad_s2,
                               float output_rad,
                               uint32_t master_ms)
{
    float max_spd = axis->active_cfg.limits.max_speed;
    float max_acc = axis->active_cfg.limits.max_accel;
    float max_jerk = axis->active_cfg.limits.max_jerk;
    if (axis->active_cfg.limits.pos_limit_enabled &&
        (pos_rad < axis->active_cfg.limits.pos_min || pos_rad > axis->active_cfg.limits.pos_max))
    {
        return false;
    }
    if (fabsf(vel_rad_s) > max_spd || fabsf(acc_rad_s2) > max_acc)
    {
        return false;
    }
    if (cs->received == 0U)
    {
        return pos_rad == cs->origin_out_rad && vel_rad_s == 0.0f && acc_rad_s2 == 0.0f;
    }
    uint32_t delta_ms = master_ms - cs->last_ms;
    uint32_t max_step =
        (cs->mode == CYCLIC_OP_ARM_MIT) ? CYCLIC_MAX_STEP_MIT_MS : CYCLIC_MAX_STEP_POS_MS;
    if (delta_ms == 0U || delta_ms > max_step)
    {
        return false;
    }
    uint8_t tail =
        (uint8_t)((cs->head + cs->count + CYCLIC_STREAM_CAPACITY - 1U) % CYCLIC_STREAM_CAPACITY);
    const CyclicStreamPoint *old = (cs->count != 0U) ? &cs->points[tail] : &cs->previous;
    float dt = (float)delta_ms * 0.001f;
    float quant = 1.1e-6f;
    float rounding = 4.0f * FLT_EPSILON * (1.0f + fabsf(pos_rad) + fabsf(old->pos_rad));
    float wire_round = 2.0f * FLT_EPSILON * (fabsf(output_rad) + max_spd * dt);
    float jerk_lim = max_jerk > 0.0f ? max_jerk : (max_acc / 0.1f);
    return fabsf(pos_rad - old->pos_rad - old->vel_rad_s * dt) <=
               0.5f * max_acc * dt * dt + quant + rounding + wire_round &&
           fabsf(vel_rad_s - old->vel_rad_s) <= max_acc * dt + quant &&
           fabsf(acc_rad_s2 - old->acc_rad_s2) <= jerk_lim * dt + quant;
}

PLAT_COLD_FUNC void Axis_CyclicPoint(AxisRuntime *axis, const CyclicBroadcastPoint *point)
{
    if (axis == NULL || point == NULL)
    {
        return;
    }
    uint32_t primask = Mcu_CriticalEnter();
    CyclicStreamState *cs = &axis->cyclic;
    int slot = cyclic_slot_for_axis(axis);
    if (cs->mode == 0U || point->session != cs->session || slot < 0 ||
        cs->epoch != axis->session_epoch || point->mit != (cs->mode == CYCLIC_OP_ARM_MIT))
    {
        ++cs->rejected;
        Mcu_CriticalExit(primask);
        return;
    }

    const CyclicAxisPoint *ax = &point->axes[slot];
    float output_rad = (float)ax->position_urad * 1.0e-6f;
    float pos_rad = output_rad;
    float vel_rad_s = (float)ax->speed_urad_s * 1.0e-6f;
    float acc_rad_s2 = point->mit ? 0.0f : ((float)ax->dynamics_u * 1.0e-6f);
    float ff_nm = point->mit ? ((float)ax->dynamics_u * 1.0e-6f) : 0.0f;
    bool active = (cs->mode != CYCLIC_OP_ARM_SHADOW);
    bool settled = (point->settled_mask & (1U << (unsigned)slot)) != 0U;

    if (active)
    {
        int64_t delta_urad = (int64_t)ax->position_urad - (int64_t)cs->captured_output_urad;
        pos_rad = cs->origin_out_rad + (float)delta_urad * 1.0e-6f;
        if ((cs->received == 0U && ax->position_urad != cs->captured_output_urad) ||
            !cyclic_active_session_valid(axis) ||
            !cyclic_ref_allowed(
                axis, cs, pos_rad, vel_rad_s, acc_rad_s2, output_rad, point->execute_tick_ms))
        {
            ++cs->rejected;
            Mcu_CriticalExit(primask);
            return;
        }
    }

    uint32_t tick = axis->outer_tick_count;
    uint16_t step = (uint16_t)(point->sequence - cs->sequence);
    uint32_t time_step = point->execute_tick_ms - cs->last_ms;
    uint32_t due =
        cs->local_tick + (point->execute_tick_ms - cs->master_ms) * CYCLIC_STREAM_TICKS_PER_MS;
    int32_t ahead = (int32_t)(due - tick);
    uint32_t max_step =
        (cs->mode == CYCLIC_OP_ARM_MIT) ? CYCLIC_MAX_STEP_MIT_MS : CYCLIC_MAX_STEP_POS_MS;
    uint8_t tail =
        (uint8_t)((cs->head + cs->count + CYCLIC_STREAM_CAPACITY - 1U) % CYCLIC_STREAM_CAPACITY);
    uint32_t last_due = (cs->count != 0U) ? cs->points[tail].tick : cs->previous.tick;

    if (!cs->synchronized || cs->braking || cs->count == CYCLIC_STREAM_CAPACITY || ahead <= 0 ||
        ahead > (int32_t)(CYCLIC_STREAM_CAPACITY * CYCLIC_STREAM_TICKS_PER_MS) ||
        (int32_t)(point->execute_tick_ms - cs->master_ms) < 0 ||
        (point->execute_tick_ms - cs->master_ms) > 2000U ||
        (cs->received != 0U &&
         (step == 0U || step > max_step || time_step != step || (int32_t)(due - last_due) <= 0)) ||
        !isfinite(pos_rad) || !isfinite(vel_rad_s) || !isfinite(acc_rad_s2) || !isfinite(ff_nm) ||
        (settled && (vel_rad_s != 0.0f || acc_rad_s2 != 0.0f)))
    {
        ++cs->rejected;
        Mcu_CriticalExit(primask);
        return;
    }

    uint8_t idx = (uint8_t)((cs->head + cs->count) % CYCLIC_STREAM_CAPACITY);
    cs->points[idx].pos_rad = pos_rad;
    cs->points[idx].vel_rad_s = vel_rad_s;
    cs->points[idx].acc_rad_s2 = acc_rad_s2;
    cs->points[idx].ff_nm = ff_nm;
    cs->points[idx].tick = due;
    cs->points[idx].master_ms = point->execute_tick_ms;
    cs->points[idx].settled = settled;

    if (cs->received != 0U)
    {
        if (cs->mode != CYCLIC_OP_ARM_MIT)
        {
            cs->missing += (uint32_t)(step - 1U);
        }
        else if (cs->period_ms == 0U)
        {
            if (step <= 4U)
            {
                cs->period_ms = (uint8_t)step;
            }
            else
            {
                cs->period_ms = 1U;
                cs->missing += (uint32_t)(step - 1U);
            }
        }
        else if (step < cs->period_ms)
        {
            cs->missing += (uint32_t)(cs->period_ms - 1U) / step;
            cs->period_ms = (uint8_t)step;
        }
        else if (step > cs->period_ms)
        {
            cs->missing += (uint32_t)(step - 1U) / cs->period_ms;
        }
    }
    ++cs->received;
    ++cs->count;
    cs->sequence = point->sequence;
    cs->last_ms = point->execute_tick_ms;
    Mcu_CriticalExit(primask);
}

PLAT_COLD_FUNC bool Axis_CyclicPopFeedback(AxisRuntime *axis, CyclicMitFeedbackFrame *out_fb)
{
    if (axis == NULL || out_fb == NULL)
    {
        return false;
    }
    int slot = cyclic_slot_for_axis(axis);
    if (slot < 0)
    {
        return false;
    }
    uint32_t primask = Mcu_CriticalEnter();
    CyclicStreamState *cs = &axis->cyclic;
    uint8_t idx = (uint8_t)((cs->feedback_head - cs->feedback_count) & 1U);
    const CyclicFeedbackSnap *snap = &cs->feedback[idx];
    uint32_t age = axis->outer_tick_count - snap->tick;
    /* 外环首行已自增 outer_tick_count，故提交后首拍 age==0：Roll/Pitch/Yaw 分别错峰 0/250/500 us */
    if (cs->mode != CYCLIC_OP_ARM_MIT || cs->feedback_count == 0U || cs->braking ||
        age < (uint32_t)slot)
    {
        Mcu_CriticalExit(primask);
        return false;
    }
    --cs->feedback_count;
    uint32_t sample_ms = snap->master_ms;
    uint32_t session = cs->session;
    float q = snap->pos_rad;
    float v = snap->vel_rad_s;
    float budget = axis->active_cfg.limits.current_limit_a;
    Mcu_CriticalExit(primask);

    if (!(fabsf(q) < CYCLIC_MAX_POS_RAD && fabsf(v) < CYCLIC_MAX_VEL_RAD_S && budget >= 0.0f &&
          budget < CYCLIC_MAX_BUDGET_A))
    {
        return false;
    }
    out_fb->session = session;
    out_fb->sample_ms = sample_ms;
    out_fb->position_urad = (int32_t)(q * 1.0e6f);
    out_fb->speed_mrads = (int16_t)(v * 1000.0f);
    out_fb->current_budget_ma = (uint16_t)(budget * 1000.0f);
    return true;
}

#endif /* CFG_ENABLE_CYCLIC_STREAM */
