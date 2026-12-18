#include "axis_runtime_internal.h"
#include "drive_foc.h"
#include "flux_observer.h"
#include "motion_ctrl.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define AXIS_COLD PLAT_COLD_FUNC
#define AXIS_MINSIZE PLAT_MINSIZE_FUNC

static uint16_t record_cycle_stat(uint32_t elapsed, uint16_t *last, uint32_t *avg_q4, uint16_t *max_cyc)
{
    uint16_t cyc = (elapsed > 65535U) ? 65535U : (uint16_t)elapsed;
    *last = cyc;
    if (*avg_q4 == 0U)
    {
        *avg_q4 = (uint32_t)cyc << 4U;
    }
    else
    {
        *avg_q4 += (uint32_t)cyc - (*avg_q4 >> 4U);
    }
    if (cyc > *max_cyc)
    {
        *max_cyc = cyc;
    }
    return cyc;
}

static AXIS_COLD void track_idle_offsets(AxisRuntime *axis, const uint16_t raw_adc[])
{
    /* 关波静止态慢速追踪运放温漂零偏（tau≈0.8 s，严格限窗拒毛刺，运行期零开销且不占 ITCM） */
    const BoardSpec *b = axis->board;
    for (unsigned ch = 0U; ch < 3U; ++ch)
    {
        uint16_t r = raw_adc[b->phase_adc_map[ch]];
        float diff = (float)r - axis->offsets.phase_offset_counts[ch];
        if (r >= b->offset_min_counts && r <= b->offset_max_counts && fabsf(diff) <= 120.0f)
        {
            axis->offsets.phase_offset_counts[ch] += 0.001f * diff;
        }
    }
    if (b->has_ibus_sense)
    {
        float bdiff = (float)raw_adc[MCU_ADC_IBUS] - axis->offsets.ibus_offset_counts;
        if (fabsf(bdiff) <= 120.0f)
        {
            axis->offsets.ibus_offset_counts += 0.001f * bdiff;
        }
    }
}

static AXIS_COLD FaultFreezeFrame build_freeze_frame(const AxisRuntime *axis,
                                           const BoardElectricalSample *elec,
                                           const AxisFeedback *fb,
                                           const FocStepOutput *foc_out,
                                           uint16_t hw_detail)
{
    FaultFreezeFrame frame;
    memset(&frame, 0, sizeof(frame));
    frame.timestamp_ms = Mcu_TimeMs();
    frame.state_and_mode =
        (uint16_t)(((uint16_t)axis->state << 8U) | ((uint16_t)axis->active_mode & 0xFFU));
    frame.elec_angle_q15 = fb->elec_angle_q15;
    frame.vbus_10mv = MathFast_SatU16(elec->vbus_v * 100.0f);
    frame.ia_10ma = MathFast_SatI16(elec->ia_a * 100.0f);
    frame.ib_10ma = MathFast_SatI16(elec->ib_a * 100.0f);
    frame.ic_10ma = MathFast_SatI16(elec->ic_a * 100.0f);
    frame.id_10ma = MathFast_SatI16(foc_out->id_a * 100.0f);
    frame.iq_10ma = MathFast_SatI16(foc_out->iq_a * 100.0f);
    frame.vd_10mv = MathFast_SatI16(foc_out->vd_v * 100.0f);
    frame.vq_10mv = MathFast_SatI16(foc_out->vq_v * 100.0f);
    frame.mosfet_temp_0p1c = MathFast_SatI16(axis->mosfet_temp_c * 10.0f);
    frame.motor_temp_0p1c =
        axis->motor_temp_valid ? MathFast_SatI16(axis->motor_temp_c * 10.0f) : (int16_t)-32768;
    frame.duty_a_q15 = MathFast_SatU16(foc_out->duty[0] * 65535.0f);
    frame.duty_b_q15 = MathFast_SatU16(foc_out->duty[1] * 65535.0f);
    frame.duty_c_q15 = MathFast_SatU16(foc_out->duty[2] * 65535.0f);
    frame.sensor_health = fb->health_flags;
    frame.joint_pos_rad = fb->joint_pos_rad;
    frame.joint_vel_rad_s = fb->joint_vel_rad_s;
    frame.ibus_10ma = isfinite(elec->ibus_a) ? MathFast_SatI16(elec->ibus_a * 100.0f) : 0;
    frame.hw_fault_detail = hw_detail;
    return frame;
}

static AXIS_COLD void latch_fast_fault(AxisRuntime *axis,
                                       uint32_t fast_faults,
                                       const BoardElectricalSample *elec,
                                       const AxisFeedback *fb,
                                       const FocStepOutput *foc_out,
                                       bool hw_bkin)
{
    Mcu_PwmDisable(axis->axis_index);
    FaultFreezeFrame freeze = build_freeze_frame(axis, elec, fb, foc_out, hw_bkin ? 1U : 0U);
    Safety_LatchAndFreeze(&axis->safety, fast_faults, &freeze);
}

#if CFG_ENABLE_COMMISSIONING
static AXIS_COLD uint32_t step_commissioning_fast(AxisRuntime *axis,
                                                  const BoardElectricalSample *elec,
                                                  const AxisFeedback *fb,
                                                  FastCommandSnap *cmd)
{
    SensorRaw rotor_raw;
    SensorRaw output_raw;
    SensorFusion_ReadLastRaw(&axis->fusion, &rotor_raw, &output_raw);
    const FastStatusSnap *prev_fast = &axis->fast_status_buf[axis->fast_status_idx];
    CommissioningObserverView obs;
    obs.valid = axis->observer.valid;
    obs.geom_valid = axis->observer.geom.valid;
    obs.geom_blocks = axis->observer.geom.valid_blocks;
    obs.epoch = axis->observer.epoch;
    obs.elec_turns = axis->observer.elec_turns;
    obs.elec_rad = axis->observer.elec_rad;
    obs.corr_delta_rad = axis->observer.corr_delta_rad;
    obs.elec_vel_rad_s = axis->observer.elec_vel_rad_s;
    obs.center_norm = axis->observer.geom.center_norm;
    CommissioningDriveRequest req;
    memset(&req, 0, sizeof(req));
    uint32_t comm_fault = FAULT_BIT_NONE;
    const CommissioningFastInput comm_in = {
        .dt_s = axis->fast_dt_s,
        .ia_a = elec->ia_a,
        .ib_a = elec->ib_a,
        .ic_a = elec->ic_a,
        .id_a = prev_fast->id_a,
        .iq_a = axis->foc.iq_filtered_a,
        .vd_v = prev_fast->vd_v,
        .vq_v = prev_fast->vq_v,
        .vbus_v = elec->vbus_v,
        .rotor_raw = &rotor_raw,
        .output_raw = &output_raw,
        .fb = fb,
        .obs = &obs,
    };
    CommissioningStepStatus step_st =
        Commissioning_StepFast(&axis->commissioning, &comm_in, &req, &comm_fault);
    if (step_st == COMM_STEP_RUNNING)
    {
        if (req.reset_observer)
        {
            FluxObserver_Reset(&axis->observer, 0.0f, 0.0f, axis->active_cfg.electrical.flux_wb, false);
        }
        axis->observer.geom_mode = req.observer_geom_mode;
        cmd->primitive = (DrivePrimitiveKind)req.primitive;
        cmd->phase_mask_abc = req.phase_mask_abc;
        cmd->override_elec_angle = req.override_elec_angle;
        cmd->direct_dq_raw = req.override_elec_angle;
        cmd->elec_angle_q15 = req.elec_angle_q15;
        cmd->d_ref = req.d_ref;
        cmd->q_ref = req.q_ref;
        cmd->current_limit_a = axis->active_cfg.limits.current_limit_a;
        cmd->reset_integrators = false;
        cmd->run_observer = req.run_observer;
    }
    else
    {
        axis->observer.geom_mode = (uint8_t)OBS_GEOM_ADAPT_ALL;
        cmd->run_observer = false;
        cmd->primitive = DRIVE_PRIM_FREEWHEEL;
        if (step_st == COMM_STEP_DONE_SAVE_USER)
        {
            axis->pending_comm_save = (uint8_t)COMM_SAVE_USER_PAGE_B;
        }
        else if (step_st == COMM_STEP_DONE_SAVE_CALIB)
        {
            axis->pending_comm_save = (uint8_t)COMM_SAVE_CALIB_PAGE_A;
        }
        else if (step_st == COMM_STEP_DONE_NO_SAVE &&
                 axis->commissioning.completed_task == COMM_TASK_FACTORY_HW_CHECK)
        {
            axis->last_hw_check = axis->commissioning.result.hw_check;
        }
        else if (step_st == COMM_STEP_FAILED && comm_fault == FAULT_BIT_NONE)
        {
            comm_fault = FAULT_BIT_CALIBRATION_FAIL;
        }
    }
    return comm_fault;
}
#endif

#if CFG_ENABLE_COMMISSIONING
static inline bool commissioning_needs_observer(const AxisRuntime *axis)
{
    return axis->state == AXIS_STATE_CALIBRATE && axis->commissioning.needs_observer;
}

static inline uint32_t try_step_commissioning_fast(AxisRuntime *axis,
                                                   const BoardElectricalSample *elec,
                                                   const AxisFeedback *fb,
                                                   FastCommandSnap *cmd)
{
    if (axis->state == AXIS_STATE_CALIBRATE && axis->commissioning.active_task != COMM_TASK_NONE &&
        axis->offsets.ready)
    {
        return step_commissioning_fast(axis, elec, fb, cmd);
    }
    return FAULT_BIT_NONE;
}
#else
static inline bool commissioning_needs_observer(const AxisRuntime *axis)
{
    (void)axis;
    return false;
}

static inline uint32_t try_step_commissioning_fast(AxisRuntime *axis,
                                                   const BoardElectricalSample *elec,
                                                   const AxisFeedback *fb,
                                                   FastCommandSnap *cmd)
{
    (void)axis;
    (void)elec;
    (void)fb;
    (void)cmd;
    return FAULT_BIT_NONE;
}
#endif

static inline uint8_t populate_output_hall_telemetry(const AxisRuntime *axis, AxisTelemetry *tel)
{
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    bool has_hall = (axis->fusion.mode == FUSION_MODE_DUAL_MULTITURN &&
                     axis->fusion.output_kind == SENSOR_KIND_LINEAR_HALL);
    bool hall_fresh = has_hall && axis->fusion.last_output_valid && tel->output_age_ms <= 10U;
    tel->output_hall_rad =
        hall_fresh
            ? MathFast_Wrap2Pi(axis->fusion.last_output_angle_rad - axis->fusion.calib.joint_zero_rad)
            : NAN;
    uint8_t flags = 0U;
    if (hall_fresh)
    {
        flags |= AXIS_OUT_FLAG_HALL_FRESH;
    }
    if (has_hall)
    {
        flags |= AXIS_OUT_FLAG_HAS_HALL;
    }
    return flags;
#else
    (void)axis;
    tel->output_hall_rad = NAN;
    return 0U;
#endif
}

static inline uint32_t step_outer_dob(AxisRuntime *axis,
                                      const AxisFeedback *fb,
                                      float applied_out_effort,
                                      float *out_comp_effort)
{
#if CFG_ENABLE_LOAD_DOB
    bool dob_enabled = (axis->active_load.protection.dob_bandwidth_hz > 0.0f ||
                        axis->active_load.protection.collision_effort_thr > 0.0f ||
                        axis->active_load.protection.stall_effort_thr > 0.0f);
    if (axis->state == AXIS_STATE_RUN && dob_enabled)
    {
        float expected_drag = LoadModel_ComputeFeedforwardEffort(
            &axis->active_load, fb->joint_pos_rad, fb->joint_vel_rad_s, 0.0f);
        return LoadDob_Step(&axis->load_dob,
                            &axis->active_load,
                            fb->joint_vel_rad_s,
                            applied_out_effort,
                            expected_drag,
                            axis->outer_dt_s,
                            out_comp_effort);
    }
    LoadDob_Reset(&axis->load_dob, fb->joint_vel_rad_s);
#else
    (void)axis;
    (void)fb;
    (void)applied_out_effort;
#endif
    *out_comp_effort = 0.0f;
    return FAULT_BIT_NONE;
}

static void publish_fast_cmd(AxisRuntime *axis, const FastCommandSnap *cmd)
{
    uint8_t next_idx = axis->fast_cmd_idx ^ 1U;
    axis->fast_cmd_buf[next_idx] = *cmd;
    axis->fast_cmd_buf[next_idx].seq = axis->fast_cmd_buf[axis->fast_cmd_idx].seq + 1U;
    Mcu_MemoryBarrier();
    axis->fast_cmd_idx = next_idx;
}

static AXIS_COLD void transition_state(AxisRuntime *axis, AxisState next_state, const AxisFeedback *fb)
{
    if (axis->state == next_state)
    {
        return;
    }

    if (axis->state == AXIS_STATE_CALIBRATE && axis->pending_comm_save == (uint8_t)COMM_SAVE_NONE)
    {
        Commissioning_Cancel(&axis->commissioning);
    }

    axis->state = next_state;
    axis->fusion.eso_dist_accel = 0.0f;
    if (next_state == AXIS_STATE_CALIBRATE)
    {
        DiagScope_Disarm(&axis->scope);
    }

    if (next_state == AXIS_STATE_OFF || next_state == AXIS_STATE_FAULT ||
        next_state == AXIS_STATE_BOOTLOAD)
    {
        axis->active_mode = CTRL_MODE_NONE;
        axis->host_pos_unlimited = false;
        axis->last_iq_ref_a = NAN;
        MotionCtrl_Reset(&axis->motion, fb->joint_pos_rad, fb->joint_vel_rad_s);
        LoadFilterBank_Reset(&axis->load_filters);
        LoadDob_Reset(&axis->load_dob, fb->joint_vel_rad_s);
        FastCommandSnap stop_cmd;
        memset(&stop_cmd, 0, sizeof(stop_cmd));
        stop_cmd.primitive = DRIVE_PRIM_FREEWHEEL;
        stop_cmd.phase_mask_abc = 0x7U;
        stop_cmd.reset_integrators = true;
        publish_fast_cmd(axis, &stop_cmd);
    }
    else if (next_state == AXIS_STATE_RUN)
    {
        axis->session_epoch++;
        axis->last_iq_ref_a = 0.0f;
        MotionCtrl_Reset(&axis->motion, fb->joint_pos_rad, fb->joint_vel_rad_s);
        LoadFilterBank_Reset(&axis->load_filters);
        LoadDob_Reset(&axis->load_dob, fb->joint_vel_rad_s);
        if (axis->fusion.mode == FUSION_MODE_SENSORLESS ||
            axis->fusion.mode == FUSION_MODE_HYBRID_FALLBACK)
        {
            uint16_t init_q15 =
                (axis->fusion.mode == FUSION_MODE_HYBRID_FALLBACK) ? fb->elec_angle_q15 : 0U;
            float init_vel =
                (axis->fusion.mode == FUSION_MODE_HYBRID_FALLBACK) ? fb->elec_vel_rad_s : 0.0f;
            FluxObserver_Reset(&axis->observer,
                               (float)init_q15 * PLAT_Q15_TO_RAD,
                               init_vel,
                               axis->active_cfg.electrical.flux_wb,
                               axis->fusion.mode == FUSION_MODE_SENSORLESS);
        }
        else
        {
            axis->observer.open_loop = false;
        }
    }
}

static AXIS_COLD void arm_spi_cold(AxisRuntime *axis)
{
    SensorFusion_BeginFast(&axis->fusion, axis->axis_index, false);
}

PLAT_FAST_FUNC void Axis_FastTick20kHz(AxisRuntime *axis)
{
    uint32_t start_cycles = Mcu_CyclesNow();

    /* 上拍末尾已异步预触发 SPI+DMA 时直接零等待收割；仅首拍冷启动或停线恢复时同步触发一次 */
    if (!axis->fusion.spi_pipeline_armed)
    {
        arm_spi_cold(axis);
    }

    uint16_t raw_adc[MCU_ADC_CH_COUNT];
    Mcu_AdcReadFast(axis->axis_index, raw_adc);

    const FastCommandSnap *cmd_src = &axis->fast_cmd_buf[axis->fast_cmd_idx];
    FastCommandSnap cmd = *cmd_src;
    bool need_pre_pwm_chk =
        (!axis->offsets.ready || axis->state == AXIS_STATE_OFF || cmd.clear_hw_fault);
    bool pwm_off = need_pre_pwm_chk ? Mcu_PwmIsDisabled(axis->axis_index) : false;
    if (pwm_off)
    {
        if (!axis->offsets.ready)
        {
            (void)Board_AccumulateOffsets(axis->axis_index, raw_adc, &axis->offsets);
        }
        else if (axis->state == AXIS_STATE_OFF && (axis->fast_tick_count & 15U) == 0U &&
                 fabsf(axis->fusion.pll_vel_rad_s) < 0.05f)
        {
            track_idle_offsets(axis, raw_adc);
        }
    }

    BoardElectricalSample elec;
    Board_ConvertElectrical(axis->axis_index, raw_adc, axis->foc.last_duty, &axis->offsets, &elec);

    /* 在传感器融合与标定前以 prev_v[k-1]+i[k] 推进磁链观测器，实现观测器与编码器同拍零时差对齐 */
    bool run_obs = cmd.run_observer || commissioning_needs_observer(axis);
    if (run_obs && axis->offsets.ready)
    {
        float obs_va_v = 0.0f;
        float obs_vb_v = 0.0f;
        DriveFoc_GetPrevVoltageAB(&axis->foc, &obs_va_v, &obs_vb_v);
        FluxObserver_StepFast(&axis->observer,
                              &axis->active_cfg,
                              obs_va_v,
                              obs_vb_v,
                              &elec,
                              axis->fast_dt_s);
    }

    /* 直接写入双缓冲后台槽，省去每拍 48 B AxisFeedback 栈拷贝；
     * RUN 态注入上一拍剥离齿槽前馈的净加速电流供 20 kHz Model-Aided ESO 零相移预测速度。 */
    bool need_rotor_sensor = (cmd.primitive == DRIVE_PRIM_CURRENT_DQ && !cmd.override_elec_angle);
    const FastStatusSnap *prev_fast = &axis->fast_status_buf[axis->fast_status_idx];
    float eso_iq_eff_a = (axis->state == AXIS_STATE_RUN && need_rotor_sensor && axis->offsets.ready)
                             ? (prev_fast->iq_a - prev_fast->iq_cog_ff_a)
                             : 0.0f;
    uint8_t next_s = axis->fast_status_idx ^ 1U;
    FastStatusSnap *snap = &axis->fast_status_buf[next_s];
    AxisFeedback *fb = &snap->feedback;
    SensorFusion_StepFast(&axis->fusion,
                          axis->axis_index,
                          axis->fast_dt_s,
                          raw_adc,
                          eso_iq_eff_a,
                          axis->observer.valid,
                          axis->observer.corr_elec_rad,
                          axis->observer.elec_vel_rad_s,
                          fb);
    uint32_t sensor_elapsed = Mcu_CyclesNow() - start_cycles;
    axis->fast_sensor_cycles_last =
        (sensor_elapsed > 65535U) ? 65535U : (uint16_t)sensor_elapsed;

    if (cmd.clear_hw_fault && pwm_off)
    {
        Mcu_PwmHwFaultClear(axis->axis_index);
    }

    uint32_t comm_fault = try_step_commissioning_fast(axis, &elec, fb, &cmd);

    bool hw_bkin = Mcu_PwmHwFaultActive(axis->axis_index);
    bool sensor_ok = (fb->health_flags & SENSOR_HEALTH_ROTOR_ONLINE) != 0U;
    uint32_t fast_faults = Safety_EvalFast(&axis->safety,
                                           axis->offsets.ready ? elec.ia_a : 0.0f,
                                           axis->offsets.ready ? elec.ib_a : 0.0f,
                                           axis->offsets.ready ? elec.ic_a : 0.0f,
                                           elec.vbus_v,
                                           axis->offsets.ready ? elec.ibus_a : NAN,
                                           axis->offsets.ready ? elec.valid : isfinite(elec.vbus_v),
                                           hw_bkin,
                                           need_rotor_sensor,
                                           sensor_ok);
    fast_faults |= comm_fault;

    float iq_cog_ff_a = 0.0f;
    if (axis->state == AXIS_STATE_RUN && cmd.primitive == DRIVE_PRIM_CURRENT_DQ &&
        !cmd.override_elec_angle && fb->active_source != SENSOR_KIND_FLUX_OBSERVER &&
        (fb->health_flags & SENSOR_HEALTH_ROTOR_ONLINE) != 0U)
    {
        float cog_gain = axis->active_cfg.tuning.cogging_comp_gain;
        if (cog_gain > 0.0f)
        {
            float abs_w = fabsf(fb->rotor_vel_rad_s);
            /* 低中速全补偿，高速按电流环带宽自适应平滑渐出，避免高齿频相移叠加 */
            float taper = (abs_w <= axis->cog_taper_start_rad_s)
                              ? 1.0f
                              : MathFast_Clamp(1.0f - (abs_w - axis->cog_taper_start_rad_s) *
                                                          axis->cog_taper_inv_span,
                                               0.0f,
                                               1.0f);
            if (taper > 0.0f)
            {
                int32_t lead_q15 = (int32_t)(fb->rotor_vel_rad_s * axis->cog_lead_q15_per_rad_s);
                uint16_t cog_q15 = (uint16_t)((int32_t)fb->rotor_mech_q15 + lead_q15);
                iq_cog_ff_a =
                    SensorFusion_EvalCoggingCurrentA(&axis->fusion.calib, cog_q15, cog_gain * taper);
                cmd.q_ref += iq_cog_ff_a;
            }
        }
    }

    /* 纯通信超时且配置低侧高阻尼制动时放行 BRAKE_LOWSIDE；一旦叠加任何快环硬故障仍立即封波 */
    bool allow_timeout_brake =
        (axis->offsets.ready && fast_faults == FAULT_BIT_NONE &&
         axis->safety.latched_faults == FAULT_BIT_COMM_TIMEOUT &&
         axis->safety.limits.comm_timeout_action == COMM_TIMEOUT_DAMPING_BRAKE &&
         cmd.primitive == DRIVE_PRIM_BRAKE_LOWSIDE);
    if (!allow_timeout_brake && (!axis->offsets.ready || fast_faults != FAULT_BIT_NONE ||
                                 axis->safety.latched_faults != FAULT_BIT_NONE))
    {
        cmd.primitive = DRIVE_PRIM_FREEWHEEL;
        cmd.reset_integrators = true;
        iq_cog_ff_a = 0.0f;
    }

    FocStepOutput foc_out;
    DriveFoc_StepFast(&axis->foc,
                      &axis->active_cfg,
                      axis->board,
                      &cmd,
                      &elec,
                      fb->elec_angle_q15,
                      cmd.override_elec_angle ? 0.0f : fb->elec_vel_rad_s,
                      cmd.override_elec_angle ? 0.0f : fb->sensor_latency_s,
                      axis->fast_dt_s,
                      &foc_out);

    bool pwm_active_now = false;
    if (fast_faults != FAULT_BIT_NONE)
    {
        latch_fast_fault(axis, fast_faults, &elec, fb, &foc_out, hw_bkin);
    }
    else if (foc_out.brake_lowside)
    {
        Mcu_PwmBrakeLowside(axis->axis_index);
    }
    else if (foc_out.pwm_enable)
    {
        /* 先装载本拍占空比再开波，避免从 OFF 或 BRAKE_LOWSIDE 切入 RUN 首拍输出残留 CCR 毛刺 */
        Mcu_PwmSetDuty(axis->axis_index, foc_out.duty[0], foc_out.duty[1], foc_out.duty[2]);
        if (foc_out.phase_mask_abc != 0x7U)
        {
            Mcu_PwmSelectPhases(axis->axis_index, foc_out.phase_mask_abc);
        }
        else
        {
            Mcu_PwmEnable(axis->axis_index);
        }
        pwm_active_now = true;
    }
    else
    {
        Mcu_PwmDisable(axis->axis_index);
    }

    if (axis->board->has_brake_resistor)
    {
        Mcu_BrakeResistorSetDuty(axis->axis_index, Board_ComputeBrakeResistorDuty(elec.vbus_v));
    }

    /* 尾端异步预触发下一拍 SPI+DMA（此时距上拍拉高 CS 已 >5 us，远超 MT6835/TLE5012 t_CSH 要求） */
    SensorFusion_BeginFast(&axis->fusion, axis->axis_index, true);

    snap->seq = axis->fast_status_buf[axis->fast_status_idx].seq + 1U;
    snap->ia_a = elec.ia_a;
    snap->ib_a = elec.ib_a;
    snap->ic_a = elec.ic_a;
    snap->id_a = foc_out.id_a;
    snap->iq_a = foc_out.iq_a;
    snap->iq_cog_ff_a = iq_cog_ff_a;
    snap->vd_v = foc_out.vd_v;
    snap->vq_v = foc_out.vq_v;
    snap->vbus_v = elec.vbus_v;
    snap->ibus_a = elec.ibus_a;
    snap->duty[0] = foc_out.duty[0];
    snap->duty[1] = foc_out.duty[1];
    snap->duty[2] = foc_out.duty[2];
    snap->fast_fault_bits = fast_faults;
    snap->pwm_actually_off = pwm_active_now ? false : Mcu_PwmIsDisabled(axis->axis_index);
    snap->offsets_ready = axis->offsets.ready;
    if (axis->scope.trig_mode != (uint8_t)SCOPE_TRIG_ON_FAULT &&
        (axis->scope.state == SCOPE_STATE_ARMED || axis->scope.state == SCOPE_STATE_CAPTURING))
    {
        float scope_iq_ref = (cmd.primitive == DRIVE_PRIM_CURRENT_DQ) ? cmd.q_ref : 0.0f;
        DiagScope_Step(axis, scope_iq_ref, foc_out.id_a, foc_out.iq_a, iq_cog_ff_a, fb);
    }

    snap->isr_cycles = record_cycle_stat(Mcu_CyclesNow() - start_cycles,
                                         &axis->fast_cycles_last,
                                         &axis->fast_cycles_avg_q4,
                                         &axis->fast_cycles_max);
    axis->fast_tick_count++;
    Mcu_MemoryBarrier();
    axis->fast_status_idx = next_s;

    if (++axis->fast_tick_div >= axis->outer_divider)
    {
        axis->fast_tick_div = 0U;
        Mcu_TriggerOuterIrq(axis->axis_index);
    }
}

static AXIS_COLD void latch_slow_fault(AxisRuntime *axis,
                                       uint32_t slow_faults,
                                       const FastStatusSnap *st,
                                       const AxisFeedback *fb,
                                       uint32_t gate_fault)
{
    if (Safety_GetSeverity(slow_faults) == FAULT_SEV_HARD_KILL)
    {
        Mcu_PwmDisable(axis->axis_index);
    }
    BoardElectricalSample elec_snap = {st->ia_a, st->ib_a, st->ic_a, st->vbus_v, st->ibus_a, true};
    FocStepOutput foc_snap;
    memset(&foc_snap, 0, sizeof(foc_snap));
    foc_snap.id_a = st->id_a;
    foc_snap.iq_a = st->iq_a;
    foc_snap.vd_v = st->vd_v;
    foc_snap.vq_v = st->vq_v;
    memcpy(foc_snap.duty, st->duty, sizeof(foc_snap.duty));
    FaultFreezeFrame freeze =
        build_freeze_frame(axis, &elec_snap, fb, &foc_snap, (uint16_t)gate_fault);
    Safety_LatchAndFreeze(&axis->safety, slow_faults, &freeze);
}

static AXIS_COLD void handle_outer_command(AxisRuntime *axis,
                                           const AxisCommand *cmd,
                                           const FastStatusSnap *st,
                                           AxisFeedback *fb,
                                           uint32_t now_ms)
{
    switch (cmd->op)
    {
    case CMD_OP_DISABLE:
        if (axis->state == AXIS_STATE_CALIBRATE)
        {
            axis->last_comm_result = (uint8_t)COMM_RES_CANCELLED;
        }
        transition_state(axis, AXIS_STATE_OFF, fb);
        break;

    case CMD_OP_START_MODE:
        if (axis->state == AXIS_STATE_OFF && st->offsets_ready &&
            axis->active_cfg.electrical.identified_valid &&
            (cmd->mode == CTRL_MODE_CURRENT_IQ || cmd->mode == CTRL_MODE_TORQUE ||
             cmd->mode == CTRL_MODE_SPEED || cmd->mode == CTRL_MODE_POSITION_OTG))
        {
            AxisCommand hold_target;
            memset(&hold_target, 0, sizeof(hold_target));
            hold_target.op = CMD_OP_SET_TARGET;
            hold_target.mode = cmd->mode;
            axis->host_pos_unlimited =
                (cmd->mode == CTRL_MODE_POSITION_OTG && cmd->payload.start.flags == 1U);
            if (cmd->mode == CTRL_MODE_POSITION_OTG)
            {
                hold_target.payload.position.pos_rad = fb->joint_pos_rad;
                hold_target.payload.position.unlimited = axis->host_pos_unlimited;
            }
            axis->active_target = hold_target;
            axis->active_mode = cmd->mode;
            Safety_FeedCommWatchdog(&axis->safety, now_ms);
            transition_state(axis, AXIS_STATE_RUN, fb);
        }
        break;

    case CMD_OP_RENEW_LEASE:
        if (axis->state == AXIS_STATE_RUN)
        {
            Safety_FeedCommWatchdog(&axis->safety, now_ms);
        }
        break;

    case CMD_OP_SET_TARGET:
        if ((axis->state == AXIS_STATE_OFF || axis->state == AXIS_STATE_RUN) && st->offsets_ready &&
            axis->active_cfg.electrical.identified_valid)
        {
            bool mode_changed = (axis->active_mode != cmd->mode);
            axis->active_target = *cmd;
            if (cmd->mode == CTRL_MODE_POSITION_OTG && axis->host_pos_unlimited)
            {
                axis->active_target.payload.position.unlimited = true;
            }
            axis->active_mode = cmd->mode;
            if (axis->state != AXIS_STATE_RUN)
            {
                transition_state(axis, AXIS_STATE_RUN, fb);
            }
            else if (mode_changed)
            {
                MotionCtrl_Reset(&axis->motion, fb->joint_pos_rad, fb->joint_vel_rad_s);
            }
        }
        break;

    case CMD_OP_START_COMMISSIONING:
        if (CFG_ENABLE_COMMISSIONING && axis->state == AXIS_STATE_OFF && st->offsets_ready &&
            st->pwm_actually_off)
        {
            if (cmd->payload.commissioning.task_id == (uint8_t)COMM_TASK_SET_JOINT_ZERO)
            {
                float new_off = MathFast_Wrap2Pi(axis->param_store.ram.joint_zero_offset_rad +
                                                 fb->joint_pos_rad);
                uint32_t primask = Mcu_CriticalEnter();
                axis->param_store.ram.joint_zero_offset_rad = new_off;
                SensorFusion_SetJointZero(
                    &axis->fusion, axis->factory_joint_zero_rad + new_off, fb);
                Mcu_CriticalExit(primask);
                MotionCtrl_Reset(&axis->motion, 0.0f, fb->joint_vel_rad_s);
                axis->comm_epoch++;
                axis->last_comm_result = (uint8_t)COMM_RES_RUNNING;
                axis->last_comm_committed = 0U;
                axis->pending_comm_save = (uint8_t)COMM_SAVE_ZERO_PAGE_B;
            }
            else if (Commissioning_Start(&axis->commissioning,
                                         (CommissioningTaskId)cmd->payload.commissioning.task_id,
                                         &axis->scratch,
                                         &axis->active_cfg,
                                         &axis->active_load) == PLAT_OK)
            {
                axis->comm_epoch++;
                axis->last_comm_result = (uint8_t)COMM_RES_RUNNING;
                axis->last_comm_committed = 0U;
                axis->pending_comm_save = (uint8_t)COMM_SAVE_NONE;
                transition_state(axis, AXIS_STATE_CALIBRATE, fb);
            }
        }
        break;

    case CMD_OP_CANCEL_COMMISSIONING:
        if (axis->state == AXIS_STATE_CALIBRATE)
        {
            axis->last_comm_result = (uint8_t)COMM_RES_CANCELLED;
            transition_state(axis, AXIS_STATE_OFF, fb);
        }
        break;

    case CMD_OP_ENTER_BOOTLOAD:
        if (axis->state == AXIS_STATE_OFF && st->pwm_actually_off)
        {
            axis->bootload_arg = cmd->payload.commissioning.task_arg;
            axis->bootload_requested = true;
            transition_state(axis, AXIS_STATE_BOOTLOAD, fb);
        }
        break;

    default:
        break;
    }
}

static AXIS_COLD void step_sensorless_open_loop(AxisRuntime *axis,
                                                const AxisFeedback *fb,
                                                float eff_limit_a,
                                                FastCommandSnap *run_cmd)
{
    float target_hint = 1.0f;
    if (axis->active_mode == CTRL_MODE_SPEED)
    {
        target_hint = axis->active_target.payload.speed.speed_rad_s;
    }
    else if (axis->active_mode == CTRL_MODE_TORQUE)
    {
        target_hint = axis->active_target.payload.torque.torque_nm;
    }
    else if (axis->active_mode == CTRL_MODE_POSITION_OTG)
    {
        target_hint = axis->active_target.payload.position.pos_rad - fb->joint_pos_rad;
    }
    else if (axis->active_mode == CTRL_MODE_MIT_IMPEDANCE)
    {
        target_hint = axis->active_target.payload.mit.vel_rad_s;
    }
    float dir_sign = (target_hint < 0.0f ? -1.0f : 1.0f) *
                     (float)axis->active_load.transmission.output_direction;
    if (FluxObserver_StepOpenLoopStartup(&axis->observer,
                                         &axis->active_cfg,
                                         dir_sign,
                                         eff_limit_a,
                                         axis->outer_dt_s,
                                         &run_cmd->d_ref,
                                         &run_cmd->elec_angle_q15))
    {
        MotionCtrl_Reset(&axis->motion, fb->joint_pos_rad, fb->joint_vel_rad_s);
    }
    run_cmd->override_elec_angle = true;
    run_cmd->direct_dq_raw = true;
    run_cmd->q_ref = 0.0f;
}

static AXIS_COLD void handle_outer_fault_state(AxisRuntime *axis,
                                               bool has_new_cmd,
                                               const AxisCommand *cmd,
                                               const FastStatusSnap *st,
                                               const AxisFeedback *fb,
                                               uint32_t slow_faults)
{
    if (axis->state != AXIS_STATE_FAULT)
    {
        transition_state(axis, AXIS_STATE_FAULT, fb);
    }
    bool in_timeout_brake =
        (axis->safety.latched_faults == FAULT_BIT_COMM_TIMEOUT &&
         axis->safety.limits.comm_timeout_action == COMM_TIMEOUT_DAMPING_BRAKE);
    if (has_new_cmd &&
        (cmd->op == CMD_OP_CLEAR_FAULT || (in_timeout_brake && cmd->op == CMD_OP_DISABLE)) &&
        (st->pwm_actually_off || in_timeout_brake))
    {
        uint32_t active_now = slow_faults | st->fast_fault_bits;
        if (Safety_TryClearFaults(&axis->safety, active_now))
        {
            Board_ClearGateDriverFault(axis->axis_index);
            FastCommandSnap clr;
            memset(&clr, 0, sizeof(clr));
            clr.primitive = DRIVE_PRIM_FREEWHEEL;
            clr.phase_mask_abc = 0x7U;
            clr.reset_integrators = true;
            clr.clear_hw_fault = true;
            publish_fast_cmd(axis, &clr);
            transition_state(axis, AXIS_STATE_OFF, fb);
        }
    }
}

static AXIS_COLD void publish_outer_telemetry(AxisRuntime *axis,
                                              const FastStatusSnap *st,
                                              const AxisFeedback *fb,
                                              float applied_out_effort,
                                              uint32_t now_ms)
{
    uint8_t next_t = axis->telemetry_idx ^ 1U;
    AxisTelemetry *tel = &axis->telemetry_buf[next_t];
    tel->seq = axis->telemetry_buf[axis->telemetry_idx].seq + 1U;
    tel->state = axis->state;
    tel->active_mode = axis->active_mode;
    tel->fault_bits = axis->safety.latched_faults;
    tel->warning_bits = axis->safety.warning_bits;
    tel->joint_pos_rad = fb->joint_pos_rad;
    tel->joint_vel_rad_s = fb->joint_vel_rad_s;
    tel->ref_pos_rad =
        (axis->state == AXIS_STATE_RUN && axis->active_mode == CTRL_MODE_POSITION_OTG)
            ? axis->motion.otg_pos
            : ((axis->state == AXIS_STATE_RUN && axis->active_mode == CTRL_MODE_SYNC_POSITION)
                   ? axis->active_target.payload.position.pos_rad
                   : NAN);
    tel->ref_vel_rad_s =
        (axis->state == AXIS_STATE_RUN &&
         (axis->active_mode == CTRL_MODE_SPEED || axis->active_mode == CTRL_MODE_POSITION_OTG ||
          axis->active_mode == CTRL_MODE_SYNC_POSITION))
            ? axis->motion.speed_ramped
            : NAN;
    tel->rotor_pos_rad = fb->rotor_pos_rad;
    tel->rotor_vel_rad_s = fb->rotor_vel_rad_s;
    tel->iq_ref_a = (axis->state == AXIS_STATE_RUN) ? axis->last_iq_ref_a : NAN;
    tel->iq_a = st->iq_a;
    tel->id_a = st->id_a;
    tel->ibus_a = st->ibus_a;
    tel->vq_v = st->vq_v;
    tel->vd_v = st->vd_v;
    tel->torque_est_nm = applied_out_effort;
    tel->dist_effort_est = axis->load_dob.dist_effort_hat;
    tel->vbus_v = st->vbus_v;
    tel->mosfet_temp_c = axis->mosfet_temp_c;
    tel->motor_temp_c = axis->motor_temp_c;
    tel->output_zero_rad = axis->fusion.calib.joint_zero_rad;
    tel->gear_ratio = axis->active_load.transmission.trans_ratio_rad_per_unit;
    tel->output_direction = axis->active_load.transmission.output_direction;
    tel->session_epoch = axis->session_epoch;
    tel->output_age_ms = axis->output_seen ? (now_ms - axis->last_output_update_ms) : 0xFFFFFFFFU;
    tel->sample_counter = axis->outer_tick_count;
    tel->comm_epoch = axis->comm_epoch;
    bool tracked_fresh =
        ((fb->health_flags & SENSOR_HEALTH_MULTITURN_READY) != 0U) && tel->output_age_ms <= 10U;
    uint8_t oflags = populate_output_hall_telemetry(axis, tel);
    if (tracked_fresh)
    {
        oflags |= AXIS_OUT_FLAG_TRACKED_FRESH;
    }
    if ((axis->fusion.calib.calib_flags & SENSOR_CALIB_FLAG_JOINT_ZERO) != 0U)
    {
        oflags |= AXIS_OUT_FLAG_ZERO_SET;
    }
    if ((axis->fusion.calib.calib_flags & SENSOR_CALIB_FLAG_DUAL_ALIGNED) != 0U ||
        axis->fusion.gear_ratio == 1.0f)
    {
        oflags |= AXIS_OUT_FLAG_DUAL_ALIGNED;
    }
    tel->output_flags = oflags;
    tel->sensor_health = fb->health_flags;
    tel->pwm_actually_off = st->pwm_actually_off ? 1U : 0U;
    tel->offsets_ready = st->offsets_ready ? 1U : 0U;
    tel->motor_temp_valid = axis->motor_temp_valid ? 1U : 0U;
    tel->calib_ready =
        (axis->active_cfg.electrical.identified_valid &&
         (((axis->fusion.calib.calib_flags & SENSOR_CALIB_FLAG_ELEC_ZERO) != 0U) ||
          axis->fusion.mode == FUSION_MODE_SENSORLESS))
            ? 1U
            : 0U;
    tel->commissioning_state = (uint8_t)axis->commissioning.active_task;
    tel->commissioning_progress_pct = axis->commissioning.progress_pct;
    tel->last_comm_result = axis->last_comm_result;
    tel->last_comm_committed = axis->last_comm_committed;
    tel->legacy_calib_loaded = axis->param_store.legacy_calib_loaded ? 1U : 0U;
    tel->elec_zero_q15 = axis->fusion.calib.elec_zero_q15;
    tel->mech_zero_q15 = axis->param_store.legacy_mech_zero_q15;
    tel->rotor_direction = axis->fusion.calib.direction;
    Mcu_MemoryBarrier();
    axis->telemetry_idx = next_t;

    /* 故障前触发黑匣子（外环 4 kHz 单写者，零 20 kHz 快环开销，任意故障自动冻结 32 ms 波形） */
    if (axis->scope.trig_mode == (uint8_t)SCOPE_TRIG_ON_FAULT &&
        axis->scope.state == SCOPE_STATE_ARMED &&
        (axis->state == AXIS_STATE_RUN || axis->safety.latched_faults != FAULT_BIT_NONE))
    {
        float iq_ref = isfinite(axis->last_iq_ref_a) ? axis->last_iq_ref_a : 0.0f;
        DiagScope_Step(axis, iq_ref, st->id_a, st->iq_a, st->iq_cog_ff_a, fb);
    }
}

AXIS_MINSIZE void Axis_ControlTickOuter(AxisRuntime *axis)
{
    uint32_t outer_start = Mcu_CyclesNow();
    uint32_t now_ms = Mcu_TimeMs();

    /* 1. 原子切换五维配置与滤波器系数 */
    if (axis->cfg_applied_seq != axis->cfg_publish_seq)
    {
        axis->active_cfg = axis->staged_cfg;
        axis->active_load = axis->staged_load;
        axis->cfg_applied_seq = axis->cfg_publish_seq;
        Axis_SyncSafetyAndFilters(axis);
    }

    /* 2. 消费 Fast 快照 + 外环多传感融合（锁定前 4 kHz 快速定圈，锁定后 1 kHz 监护降 75% 算力） */
    axis->outer_tick_count++;
    FastStatusSnap st = axis->fast_status_buf[axis->fast_status_idx];
    AxisFeedback fb = st.feedback;
    if (!axis->fusion.multiturn_locked || (axis->outer_tick_count & 3U) == 0U)
    {
        float fusion_dt =
            axis->fusion.multiturn_locked ? (4.0f * axis->outer_dt_s) : axis->outer_dt_s;
        SensorFusion_StepOuter(&axis->fusion, axis->axis_index, fusion_dt, &fb);
        if (axis->fusion.last_output_valid || axis->fusion.multiturn_locked)
        {
            axis->last_output_update_ms = now_ms;
            axis->output_seen = true;
        }
    }
    CyclicStream_UpdateVelLpf(axis, fb.joint_vel_rad_s);

    /* 3. 低速温度采集降频至 125 Hz (8 ms，首拍立采) 与智能栅驱故障 */
    if ((axis->outer_tick_count & 31U) == 1U)
    {
        if (axis->board->has_mosfet_temp)
        {
            uint16_t raw = Mcu_AdcReadSlow(axis->axis_index, MCU_ADC_TEMP_MOSFET);
            (void)Board_ConvertMosfetTemp(raw, &axis->mosfet_temp_c);
        }
        if (axis->board->has_motor_temp)
        {
            uint16_t raw = Mcu_AdcReadSlow(axis->axis_index, MCU_ADC_TEMP_MOTOR);
            axis->motor_temp_valid = Board_ConvertMotorTemp(raw, &axis->motor_temp_c);
        }
    }
    uint32_t gate_fault = Board_ReadGateDriverFault(axis->axis_index);

    /* 4. 计算当前输出端实测出力（剥离已抵消齿槽的内部前馈电流），仅启用时推进 4 kHz DOB/碰撞/堵转 */
    float applied_motor_tau =
        (st.iq_a - st.iq_cog_ff_a) * axis->active_cfg.electrical.torque_constant_nm_per_a;
    float applied_out_effort = LoadModel_MotorTorqueToOutputEffort(
        &axis->active_load, applied_motor_tau, fb.joint_vel_rad_s);
    float dob_comp_effort = 0.0f;
    uint32_t load_faults = step_outer_dob(axis, &fb, applied_out_effort, &dob_comp_effort);

    /* 5. 慢环正交保护（I^2*t 直收 id^2+iq^2 零 sqrtf + 双温降额 + 通信看门狗 + 栅驱 + 负载保护） */
    float derate_ratio = 1.0f;
    float i_rms_sq_a2 = st.id_a * st.id_a + st.iq_a * st.iq_a;
    uint32_t slow_faults = Safety_EvalSlow(&axis->safety,
                                           i_rms_sq_a2,
                                           axis->outer_dt_s,
                                           axis->mosfet_temp_c,
                                           axis->motor_temp_c,
                                           axis->motor_temp_valid,
                                           axis->state == AXIS_STATE_RUN,
                                           now_ms,
                                           &derate_ratio);
    slow_faults |= load_faults;
    if (axis->pending_comm_fault != FAULT_BIT_NONE)
    {
        slow_faults |= axis->pending_comm_fault;
        axis->pending_comm_fault = FAULT_BIT_NONE;
    }
    if (gate_fault != 0U)
    {
        slow_faults |= FAULT_BIT_GATE_DRIVER;
    }
    if (slow_faults != FAULT_BIT_NONE)
    {
        latch_slow_fault(axis, slow_faults, &st, &fb, gate_fault);
    }

    /* 6. 消费 Service 域命令邮箱 */
    bool has_new_cmd = (axis->cmd_consumed_seq != axis->cmd_published_seq);
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    if (has_new_cmd)
    {
        uint8_t idx = axis->cmd_write_idx;
        cmd = axis->cmd_mailbox[idx];
        axis->cmd_consumed_seq = axis->cmd_published_seq;
        if (cmd.op == CMD_OP_SET_TARGET)
        {
            Safety_FeedCommWatchdog(&axis->safety, now_ms);
        }
    }

    /* 7. 唯一 5 态状态机决策 */
    if (axis->safety.latched_faults != FAULT_BIT_NONE)
    {
        handle_outer_fault_state(axis, has_new_cmd, &cmd, &st, &fb, slow_faults);
    }
    else if (has_new_cmd)
    {
        handle_outer_command(axis, &cmd, &st, &fb, now_ms);
    }

    /* 7.5 推进 4 kHz 周期位置 / MIT 点队列与缺流保护（未启用时编译期折叠为 0 字节） */
    CyclicStream_StepOuter(axis, &fb);

    /* 8. 执行活动状态控制并发布 FastCommandSnap */
    if (axis->state == AXIS_STATE_RUN)
    {
        float eff_limit_a = axis->active_cfg.limits.current_limit_a * derate_ratio;
        FastCommandSnap run_cmd;
        memset(&run_cmd, 0, sizeof(run_cmd));
        run_cmd.primitive = DRIVE_PRIM_CURRENT_DQ;
        run_cmd.phase_mask_abc = 0x7U;
        run_cmd.current_limit_a = eff_limit_a;
        run_cmd.run_observer = (axis->fusion.mode == FUSION_MODE_SENSORLESS ||
                                axis->fusion.mode == FUSION_MODE_HYBRID_FALLBACK);

        if (axis->fusion.mode == FUSION_MODE_SENSORLESS && axis->observer.open_loop)
        {
            step_sensorless_open_loop(axis, &fb, eff_limit_a, &run_cmd);
        }
        else
        {
            float iq_ref_a = 0.0f;
            if (!CyclicStream_TryStepRun(axis, &fb, dob_comp_effort, eff_limit_a, &iq_ref_a))
            {
                iq_ref_a = MotionCtrl_StepOuter(&axis->motion,
                                                &axis->load_filters,
                                                &axis->active_cfg,
                                                &axis->active_load,
                                                &axis->active_target,
                                                &fb,
                                                dob_comp_effort,
                                                axis->outer_dt_s,
                                                eff_limit_a);
            }
            run_cmd.d_ref = 0.0f;
            run_cmd.q_ref = iq_ref_a;
        }
        axis->last_iq_ref_a = run_cmd.q_ref;
        publish_fast_cmd(axis, &run_cmd);
    }
    else if (axis->state == AXIS_STATE_CALIBRATE)
    {
        if (axis->pending_comm_save != (uint8_t)COMM_SAVE_NONE ||
            axis->commissioning.active_task == COMM_TASK_NONE)
        {
            if (axis->pending_comm_save == (uint8_t)COMM_SAVE_NONE &&
                axis->last_comm_result == (uint8_t)COMM_RES_RUNNING)
            {
                axis->last_comm_result = (uint8_t)COMM_RES_FAILED;
            }
            transition_state(axis, AXIS_STATE_OFF, &fb);
        }
    }
    else if (axis->state == AXIS_STATE_FAULT &&
             (axis->safety.latched_faults == FAULT_BIT_COMM_TIMEOUT) &&
             axis->safety.limits.comm_timeout_action == COMM_TIMEOUT_DAMPING_BRAKE)
    {
        FastCommandSnap brake_cmd;
        memset(&brake_cmd, 0, sizeof(brake_cmd));
        brake_cmd.primitive = DRIVE_PRIM_BRAKE_LOWSIDE;
        brake_cmd.phase_mask_abc = 0x7U;
        brake_cmd.reset_integrators = true;
        publish_fast_cmd(axis, &brake_cmd);
    }

    /* 9. 发布遥测快照与外环故障前触发黑匣子（含实测广义出力、DOB 扰动与现役 45B/126 字段） */
    publish_outer_telemetry(axis, &st, &fb, applied_out_effort, now_ms);

    uint32_t outer_elapsed = Mcu_CyclesNow() - outer_start;
    (void)record_cycle_stat(outer_elapsed,
                            &axis->outer_cycles_last,
                            &axis->outer_cycles_avg_q4,
                            &axis->outer_cycles_max);
    if (axis->outer_budget_cycles > 0U && outer_elapsed > axis->outer_budget_cycles &&
        axis->outer_overrun_count < 65535U)
    {
        axis->outer_overrun_count++;
    }
}
