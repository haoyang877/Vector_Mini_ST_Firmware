#include "axis_runtime.h"
#include "drive_foc.h"
#include "motion_ctrl.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef CFG_ENABLE_COMMISSIONING
#define CFG_ENABLE_COMMISSIONING 1
#endif

#ifndef CFG_ENABLE_LOAD_NOTCH
#define CFG_ENABLE_LOAD_NOTCH 1
#endif

#ifndef CFG_ENABLE_LOAD_DOB
#define CFG_ENABLE_LOAD_DOB 1
#endif

#ifndef CFG_ENABLE_SENSOR_LINEAR_HALL
#define CFG_ENABLE_SENSOR_LINEAR_HALL 1
#endif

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

static int16_t saturate_i16(float value)
{
    if (!isfinite(value))
    {
        return 0;
    }
    if (value > 32767.0f)
    {
        return 32767;
    }
    if (value < -32768.0f)
    {
        return -32768;
    }
    return (int16_t)value;
}

static uint16_t saturate_u16(float value)
{
    if (!isfinite(value) || value <= 0.0f)
    {
        return 0U;
    }
    if (value >= 65535.0f)
    {
        return 65535U;
    }
    return (uint16_t)value;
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

static AXIS_COLD void step_scope_fast(AxisRuntime *axis,
                                      float iq_ref_a,
                                      float id_a,
                                      float iq_a,
                                      float iq_cog_ff_a,
                                      const AxisFeedback *fb)
{
    if (axis->state == AXIS_STATE_CALIBRATE || axis->pending_comm_save != 0U)
    {
        axis->scope_state = SCOPE_STATE_IDLE;
        return;
    }
    bool fault_ring = (axis->scope_trig_mode == (uint8_t)SCOPE_TRIG_ON_FAULT);
    bool fault_now = fault_ring && (axis->safety.latched_faults != FAULT_BIT_NONE);
    uint16_t cap = axis->scope_target_count;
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
        if (axis->scope_state == SCOPE_STATE_ARMED)
        {
            bool trig = (axis->scope_trig_mode == SCOPE_TRIG_IMMEDIATE) ||
                        (axis->scope_trig_mode == SCOPE_TRIG_ON_RUN &&
                         axis->state == AXIS_STATE_RUN) ||
                        (axis->scope_trig_mode == SCOPE_TRIG_ON_IQ_REF &&
                         fabsf(iq_ref_a) * 1000.0f >= (float)axis->scope_trig_ma);
            if (!trig)
            {
                return;
            }
            axis->scope_pos_anchor_rad = fb->joint_pos_rad;
            axis->scope_write_idx = 0U;
            axis->scope_decim_cnt = 0U;
            axis->scope_state = SCOPE_STATE_CAPTURING;
        }
        if (axis->scope_state != SCOPE_STATE_CAPTURING)
        {
            return;
        }
    }
    if (!(fault_ring && fault_now))
    {
        if (axis->scope_decim_cnt > 0U)
        {
            axis->scope_decim_cnt--;
            return;
        }
        uint16_t step_decim =
            fault_ring ? (uint16_t)(axis->scope_decim / axis->outer_divider) : axis->scope_decim;
        axis->scope_decim_cnt = step_decim > 1U ? (uint16_t)(step_decim - 1U) : 0U;
    }
    if (fault_ring && !axis->scope_ring_wrapped && axis->scope_write_idx == 0U)
    {
        axis->scope_pos_anchor_rad = fb->joint_pos_rad;
    }

    uint16_t idx = axis->scope_write_idx;
    if (idx < cap)
    {
        const AxisTelemetry *tel = &axis->telemetry_buf[axis->telemetry_idx];
        ScopeSample *s = &axis->scratch.scope_ws[idx];
        s->iq_ref_ma = saturate_i16(iq_ref_a * 1000.0f);
        s->iq_meas_ma = saturate_i16(iq_a * 1000.0f);
        s->id_meas_ma = saturate_i16(id_a * 1000.0f);
        s->iq_cog_ma = saturate_i16(iq_cog_ff_a * 1000.0f);
        s->vel_mrads = saturate_i16(fb->joint_vel_rad_s * 1000.0f);
        s->pos_mrad = saturate_i16((fb->joint_pos_rad - axis->scope_pos_anchor_rad) * 1000.0f);
        s->trq_mnm = saturate_i16(tel->torque_est_nm * 1000.0f);
        s->dist_mnm = saturate_i16(tel->dist_effort_est * 1000.0f);
        idx++;
    }
    if (fault_ring)
    {
        if (idx >= cap)
        {
            idx = 0U;
            axis->scope_ring_wrapped = 1U;
        }
        axis->scope_write_idx = idx;
        if (fault_now)
        {
            axis->scope_state = SCOPE_STATE_DONE;
        }
    }
    else
    {
        axis->scope_write_idx = idx;
        if (idx >= cap)
        {
            axis->scope_state = SCOPE_STATE_DONE;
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
    frame.vbus_10mv = saturate_u16(elec->vbus_v * 100.0f);
    frame.ia_10ma = saturate_i16(elec->ia_a * 100.0f);
    frame.ib_10ma = saturate_i16(elec->ib_a * 100.0f);
    frame.ic_10ma = saturate_i16(elec->ic_a * 100.0f);
    frame.id_10ma = saturate_i16(foc_out->id_a * 100.0f);
    frame.iq_10ma = saturate_i16(foc_out->iq_a * 100.0f);
    frame.vd_10mv = saturate_i16(foc_out->vd_v * 100.0f);
    frame.vq_10mv = saturate_i16(foc_out->vq_v * 100.0f);
    frame.mosfet_temp_0p1c = saturate_i16(axis->mosfet_temp_c * 10.0f);
    frame.motor_temp_0p1c =
        axis->motor_temp_valid ? saturate_i16(axis->motor_temp_c * 10.0f) : (int16_t)-32768;
    frame.duty_a_q15 = saturate_u16(foc_out->duty[0] * 65535.0f);
    frame.duty_b_q15 = saturate_u16(foc_out->duty[1] * 65535.0f);
    frame.duty_c_q15 = saturate_u16(foc_out->duty[2] * 65535.0f);
    frame.sensor_health = fb->health_flags;
    frame.joint_pos_rad = fb->joint_pos_rad;
    frame.joint_vel_rad_s = fb->joint_vel_rad_s;
    frame.ibus_10ma = isfinite(elec->ibus_a) ? saturate_i16(elec->ibus_a * 100.0f) : 0;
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
    obs.valid = axis->foc.observer_valid;
    obs.geom_valid = axis->foc.observer_geom.valid;
    obs.geom_blocks = axis->foc.observer_geom.valid_blocks;
    obs.epoch = axis->foc.observer_epoch;
    obs.elec_turns = axis->foc.observer_elec_turns;
    obs.elec_rad = axis->foc.observer_elec_rad;
    obs.corr_delta_rad = axis->foc.observer_corr_delta_rad;
    obs.elec_vel_rad_s = axis->foc.observer_elec_vel_rad_s;
    obs.center_norm = axis->foc.observer_geom.center_norm;
    CommissioningDriveRequest req;
    memset(&req, 0, sizeof(req));
    uint32_t comm_fault = FAULT_BIT_NONE;
    CommissioningStepStatus step_st = Commissioning_StepFast(&axis->commissioning,
                                                             axis->fast_dt_s,
                                                             elec->ia_a,
                                                             elec->ib_a,
                                                             elec->ic_a,
                                                             prev_fast->id_a,
                                                             axis->foc.iq_filtered_a,
                                                             prev_fast->vd_v,
                                                             prev_fast->vq_v,
                                                             elec->vbus_v,
                                                             &rotor_raw,
                                                             &output_raw,
                                                             fb,
                                                             &obs,
                                                             &req,
                                                             &comm_fault);
    if (step_st == COMM_STEP_RUNNING)
    {
        if (req.reset_observer)
        {
            DriveFoc_ResetObserver(&axis->foc, 0.0f, 0.0f, axis->active_cfg.electrical.flux_wb);
        }
        axis->foc.observer_bias_freeze = req.freeze_observer_bias;
        cmd->primitive = (DrivePrimitiveKind)req.primitive;
        cmd->phase_mask_abc = req.phase_mask_abc;
        cmd->override_elec_angle = req.override_elec_angle;
        cmd->elec_angle_q15 = req.elec_angle_q15;
        cmd->d_ref = req.d_ref;
        cmd->q_ref = req.q_ref;
        cmd->current_limit_a = axis->active_cfg.limits.current_limit_a;
        cmd->reset_integrators = false;
        cmd->run_observer = req.run_observer;
    }
    else
    {
        axis->foc.observer_bias_freeze = false;
        cmd->run_observer = false;
        cmd->primitive = DRIVE_PRIM_FREEWHEEL;
        if (step_st == COMM_STEP_DONE_SAVE_USER)
        {
            axis->pending_comm_save = 1U;
        }
        else if (step_st == COMM_STEP_DONE_SAVE_CALIB)
        {
            axis->pending_comm_save = 2U;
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

static AXIS_COLD void sync_safety_and_filters(AxisRuntime *axis)
{
    SafetyLimits lim;
    lim.max_phase_current_a =
        fminf(axis->active_cfg.thermal.peak_current_a, axis->board->abs_max_phase_current_a);
    lim.max_bus_current_a = axis->board->abs_max_bus_current_a;
    lim.max_bus_voltage_v = axis->board->abs_max_bus_voltage_v;
    lim.min_bus_voltage_v = axis->board->abs_min_bus_voltage_v;
    lim.mosfet_warn_c = axis->board->abs_max_mosfet_temp_c - 15.0f;
    lim.mosfet_fault_c = axis->board->abs_max_mosfet_temp_c;
    lim.motor_warn_c = axis->active_cfg.thermal.motor_temp_warn_c;
    lim.motor_fault_c = axis->active_cfg.thermal.motor_temp_fault_c;
    lim.rated_current_a = axis->active_cfg.thermal.rated_current_a;
    lim.thermal_tau_s = axis->active_cfg.thermal.thermal_tau_s;
    lim.comm_timeout_ms = axis->param_store.ram.comm_timeout_ms;
    lim.comm_timeout_action = (CommTimeoutAction)axis->param_store.ram.comm_timeout_action;
    axis->safety.limits = lim;

    /* 同步广义传动比、方向、传感融合模式、ABZ 分辨率及测速 PLL 到传感器融合层 */
    axis->fusion.mode = (SensorFusionMode)axis->param_store.ram.sensor_fusion_mode;
    axis->fusion.pole_pairs = axis->active_cfg.electrical.pole_pairs;
    axis->fusion.inv_pole_pairs =
        axis->fusion.pole_pairs > 0U ? (1.0f / (float)axis->fusion.pole_pairs) : 1.0f;
    axis->fusion.gear_ratio = axis->active_load.transmission.trans_ratio_rad_per_unit;
    axis->fusion.inv_gear_ratio =
        axis->fusion.gear_ratio > 1e-6f ? (1.0f / axis->fusion.gear_ratio) : 1.0f;
    axis->fusion.calib.output_direction = axis->active_load.transmission.output_direction;
    SensorFusion_SetPllBandwidth(&axis->fusion, axis->param_store.ram.speed_pll_hz, axis->fast_dt_s);
    SensorFusion_SetAbzCpr(&axis->fusion, axis->param_store.ram.abz_cpr);

    /* 按电流环带宽预计算齿槽超前时间与高速渐出区间（0 ISR 除法，通用适配任意槽数与带宽） */
    float bw_hz = axis->active_cfg.tuning.current_bandwidth_hz;
    if (bw_hz < 100.0f)
    {
        bw_hz = 1000.0f;
    }
    float tau_lead_s = 1.5f * axis->fast_dt_s + (1.0f / (PLAT_TWO_PI * bw_hz));
    axis->cog_lead_q15_per_rad_s = tau_lead_s * PLAT_RAD_TO_Q15;
    float bw_scale = MathFast_Clamp(bw_hz * 0.001f, 0.25f, 2.0f);
    axis->cog_taper_start_rad_s = 40.0f * bw_scale;
    axis->cog_taper_inv_span = 1.0f / (80.0f * bw_scale);

#if CFG_ENABLE_LOAD_NOTCH
    LoadFilterBank_Configure(&axis->load_filters, &axis->active_load, 1.0f / axis->outer_dt_s);
#endif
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

    if (axis->state == AXIS_STATE_CALIBRATE && axis->pending_comm_save == 0U)
    {
#if CFG_ENABLE_COMMISSIONING
        Commissioning_Cancel(&axis->commissioning);
#endif
    }

    axis->state = next_state;
    if (next_state == AXIS_STATE_CALIBRATE)
    {
        axis->scope_state = SCOPE_STATE_IDLE;
    }

    if (next_state == AXIS_STATE_OFF || next_state == AXIS_STATE_FAULT ||
        next_state == AXIS_STATE_BOOTLOAD)
    {
        axis->active_mode = CTRL_MODE_NONE;
        axis->host_pos_unlimited = false;
        axis->last_iq_ref_a = NAN;
        MotionCtrl_Reset(&axis->motion, fb->joint_pos_rad, fb->joint_vel_rad_s);
#if CFG_ENABLE_LOAD_NOTCH
        LoadFilterBank_Reset(&axis->load_filters);
#endif
#if CFG_ENABLE_LOAD_DOB
        LoadDob_Reset(&axis->load_dob, fb->joint_vel_rad_s);
#endif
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
#if CFG_ENABLE_LOAD_NOTCH
        LoadFilterBank_Reset(&axis->load_filters);
#endif
#if CFG_ENABLE_LOAD_DOB
        LoadDob_Reset(&axis->load_dob, fb->joint_vel_rad_s);
#endif
        if (axis->fusion.mode == FUSION_MODE_SENSORLESS ||
            axis->fusion.mode == FUSION_MODE_HYBRID_FALLBACK)
        {
            uint16_t init_q15 =
                (axis->fusion.mode == FUSION_MODE_HYBRID_FALLBACK) ? fb->elec_angle_q15 : 0U;
            float init_vel =
                (axis->fusion.mode == FUSION_MODE_HYBRID_FALLBACK) ? fb->elec_vel_rad_s : 0.0f;
            DriveFoc_ResetObserver(&axis->foc,
                                   (float)init_q15 * PLAT_Q15_TO_RAD,
                                   init_vel,
                                   axis->active_cfg.electrical.flux_wb);
            axis->sensorless_open_loop = (axis->fusion.mode == FUSION_MODE_SENSORLESS);
            axis->sensorless_align_ticks = 0U;
            axis->sensorless_open_elec_rad = 0.0f;
            axis->sensorless_open_elec_vel = 0.0f;
        }
        else
        {
            axis->sensorless_open_loop = false;
        }
    }
}

AXIS_COLD PlatformStatus Axis_Init(AxisRuntime *axis, const AxisInitOptions *opt)
{
    if (axis == NULL || opt == NULL || opt->pwm_freq_hz == 0U || opt->outer_freq_hz == 0U ||
        (opt->pwm_freq_hz % opt->outer_freq_hz) != 0U)
    {
        return PLAT_ERR_INVALID_ARG;
    }

    memset(axis, 0, sizeof(*axis));
    axis->axis_index = opt->axis_index;
    axis->board = Board_GetSpec();
    axis->preset_fn = opt->preset_fn;
    axis->fast_dt_s = 1.0f / (float)opt->pwm_freq_hz;
    axis->outer_dt_s = 1.0f / (float)opt->outer_freq_hz;
    axis->outer_divider = (uint8_t)(opt->pwm_freq_hz / opt->outer_freq_hz);
    axis->outer_budget_cycles = (Mcu_CyclesPerUs() * 1000000U) / opt->outer_freq_hz;
#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
    {
        float lpf_r = PLAT_TWO_PI * 15.0f * axis->outer_dt_s;
        axis->cyclic_vel_lpf_alpha = lpf_r / (1.0f + lpf_r);
    }
#endif
    axis->state = AXIS_STATE_OFF;
    axis->last_iq_ref_a = NAN;
    /* 上电自动武装故障前触发黑匣子（外环 4 kHz × 128 帧 = 32 ms，零 20 kHz 快环开销，手动 CMD 130 可随时接管） */
    axis->scope_trig_mode = (uint8_t)SCOPE_TRIG_ON_FAULT;
    axis->scope_decim = axis->outer_divider;
    axis->scope_target_count = 128U;
    axis->scope_state = SCOPE_STATE_ARMED;

    Mcu_PwmDisable(axis->axis_index);
    PlatformStatus st = Board_PowerStageInit(axis->axis_index);
    if (st != PLAT_OK)
    {
        return st;
    }
    st = Mcu_PwmConfigure(axis->axis_index, opt->pwm_freq_hz, axis->board->deadtime_ns);
    if (st != PLAT_OK)
    {
        return st;
    }

    SensorCalibView calib;
    PlatformStatus param_st = ParamStore_LoadAll(&axis->param_store,
                                                 axis->axis_index,
                                                 axis->board,
                                                 opt->preset_fn,
                                                 &axis->active_cfg,
                                                 &axis->active_load,
                                                 &calib);
    axis->factory_joint_zero_rad =
        MathFast_Wrap2Pi(calib.joint_zero_rad - axis->param_store.ram.joint_zero_offset_rad);
    axis->staged_cfg = axis->active_cfg;
    axis->staged_load = axis->active_load;

    if (!axis->param_store.loaded_from_flash && !axis->param_store.legacy_calib_loaded &&
        axis->param_store.ram.sensor_fusion_mode == 0U)
    {
        axis->param_store.ram.sensor_fusion_mode = (uint32_t)opt->default_fusion_mode;
    }

    Board_ResetOffsets(&axis->offsets);
    DriveFoc_Reset(&axis->foc);
    SensorFusion_Init(&axis->fusion,
                      (SensorFusionMode)axis->param_store.ram.sensor_fusion_mode,
                      opt->rotor_sensor,
                      opt->output_sensor,
                      axis->active_cfg.electrical.pole_pairs,
                      axis->active_load.transmission.trans_ratio_rad_per_unit,
                      axis->param_store.ram.speed_pll_hz,
                      &calib);
    if (opt->spi_profile != NULL)
    {
        SensorFusion_SetSpiProfile(&axis->fusion, opt->spi_profile);
    }
    if (!axis->board->has_mosfet_temp)
    {
        axis->mosfet_temp_c = NAN;
    }

    SafetyLimits lim;
    memset(&lim, 0, sizeof(lim));
    Safety_Init(&axis->safety, &lim);
    sync_safety_and_filters(axis);
#if CFG_ENABLE_LOAD_DOB
    LoadDob_Reset(&axis->load_dob, 0.0f);
#endif

    if (param_st != PLAT_OK)
    {
        Safety_LatchAndFreeze(&axis->safety, FAULT_BIT_INVALID_PARAM, NULL);
        axis->state = AXIS_STATE_FAULT;
    }

    FastCommandSnap init_cmd;
    memset(&init_cmd, 0, sizeof(init_cmd));
    init_cmd.primitive = DRIVE_PRIM_FREEWHEEL;
    init_cmd.phase_mask_abc = 0x7U;
    init_cmd.reset_integrators = true;
    axis->fast_cmd_buf[0] = init_cmd;
    axis->fast_cmd_buf[1] = init_cmd;
    return PLAT_OK;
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
    bool run_obs = cmd.run_observer;
#if CFG_ENABLE_COMMISSIONING
    if (axis->state == AXIS_STATE_CALIBRATE && axis->commissioning.needs_observer)
    {
        run_obs = true;
    }
#endif
    if (run_obs && axis->offsets.ready)
    {
        DriveFoc_StepObserver(&axis->foc, &axis->active_cfg, &elec, axis->fast_dt_s);
    }

    /* 直接写入双缓冲后台槽，省去每拍 48 B AxisFeedback 栈拷贝 */
    uint8_t next_s = axis->fast_status_idx ^ 1U;
    FastStatusSnap *snap = &axis->fast_status_buf[next_s];
    AxisFeedback *fb = &snap->feedback;
    SensorFusion_StepFast(&axis->fusion,
                          axis->axis_index,
                          axis->fast_dt_s,
                          raw_adc,
                          axis->foc.observer_valid,
                          axis->foc.observer_corr_elec_rad,
                          axis->foc.observer_elec_vel_rad_s,
                          fb);
    uint32_t sensor_elapsed = Mcu_CyclesNow() - start_cycles;
    axis->fast_sensor_cycles_last =
        (sensor_elapsed > 65535U) ? 65535U : (uint16_t)sensor_elapsed;

    if (cmd.clear_hw_fault && pwm_off)
    {
        Mcu_PwmHwFaultClear(axis->axis_index);
    }

    uint32_t comm_fault = FAULT_BIT_NONE;
#if CFG_ENABLE_COMMISSIONING
    if (axis->state == AXIS_STATE_CALIBRATE && axis->commissioning.active_task != COMM_TASK_NONE &&
        axis->offsets.ready)
    {
        FastCommandSnap comm_cmd = cmd;
        comm_fault = step_commissioning_fast(axis, &elec, fb, &comm_cmd);
        cmd = comm_cmd;
    }
#endif

    bool hw_bkin = Mcu_PwmHwFaultActive(axis->axis_index);
    bool need_rotor_sensor = (cmd.primitive == DRIVE_PRIM_CURRENT_DQ && !cmd.override_elec_angle);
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
                              : MathFast_ClampFast(1.0f - (abs_w - axis->cog_taper_start_rad_s) *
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
        if (foc_out.phase_mask_abc != 0x7U)
        {
            Mcu_PwmSelectPhases(axis->axis_index, foc_out.phase_mask_abc);
        }
        else
        {
            Mcu_PwmEnable(axis->axis_index);
        }
        Mcu_PwmSetDuty(axis->axis_index, foc_out.duty[0], foc_out.duty[1], foc_out.duty[2]);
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
    if (axis->scope_trig_mode != (uint8_t)SCOPE_TRIG_ON_FAULT &&
        (axis->scope_state == SCOPE_STATE_ARMED || axis->scope_state == SCOPE_STATE_CAPTURING))
    {
        float scope_iq_ref = (cmd.primitive == DRIVE_PRIM_CURRENT_DQ) ? cmd.q_ref : 0.0f;
        step_scope_fast(axis, scope_iq_ref, foc_out.id_a, foc_out.iq_a, iq_cog_ff_a, fb);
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
            axis->last_comm_result = 3U; /* CANCELLED */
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
#if CFG_ENABLE_COMMISSIONING
        if (axis->state == AXIS_STATE_OFF && st->offsets_ready && st->pwm_actually_off)
        {
            if (cmd->payload.commissioning.task_id == (uint8_t)COMM_TASK_SET_JOINT_ZERO)
            {
                float new_off = MathFast_Wrap2Pi(axis->param_store.ram.joint_zero_offset_rad +
                                                 fb->joint_pos_rad);
                uint32_t primask = Mcu_CriticalEnter();
                axis->param_store.ram.joint_zero_offset_rad = new_off;
                axis->fusion.calib.joint_zero_rad =
                    MathFast_Wrap2Pi(axis->factory_joint_zero_rad + new_off);
                axis->fusion.calib.calib_flags |= SENSOR_CALIB_FLAG_JOINT_ZERO;
                axis->fusion.joint_anchor_rad = 0.0f;
                axis->fusion.joint_anchor_rotor_q15 = axis->fusion.rotor_accum_q15;
                axis->fusion.multiturn_locked = true;
                axis->fusion.dual_mismatch_streak = 0U;
                Mcu_CriticalExit(primask);
                fb->joint_pos_rad = 0.0f;
                fb->health_flags |= SENSOR_HEALTH_ZERO_SET | SENSOR_HEALTH_MULTITURN_READY;
                MotionCtrl_Reset(&axis->motion, 0.0f, fb->joint_vel_rad_s);
                axis->comm_epoch++;
                axis->last_comm_result = 1U;
                axis->last_comm_committed = 0U;
                axis->pending_comm_save = 3U; /* 持久化至 Page B，不擦写 Page A 出厂标定 */
            }
            else if (Commissioning_Start(&axis->commissioning,
                                         (CommissioningTaskId)cmd->payload.commissioning.task_id,
                                         &axis->scratch,
                                         &axis->active_cfg,
                                         &axis->active_load) == PLAT_OK)
            {
                axis->comm_epoch++;
                axis->last_comm_result = 1U;
                axis->last_comm_committed = 0U;
                axis->pending_comm_save = 0U;
                transition_state(axis, AXIS_STATE_CALIBRATE, fb);
            }
        }
#endif
        break;

    case CMD_OP_CANCEL_COMMISSIONING:
        if (axis->state == AXIS_STATE_CALIBRATE)
        {
            axis->last_comm_result = 3U; /* CANCELLED */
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
    float pp_f = (float)axis->active_cfg.electrical.pole_pairs;
    float w_handoff_elec =
        fminf(axis->active_cfg.tuning.sensorless_handoff_speed_rad_s * pp_f, 120.0f);
    float i_open = fminf(axis->active_cfg.tuning.sensorless_open_current_a, eff_limit_a);

    if (axis->sensorless_align_ticks < 400U)
    {
        axis->sensorless_align_ticks++;
        run_cmd->d_ref = i_open * ((float)axis->sensorless_align_ticks / 400.0f);
    }
    else
    {
        if (axis->sensorless_align_ticks < 60000U)
        {
            axis->sensorless_align_ticks++;
        }
        float target_w = dir_sign * w_handoff_elec;
        float step_w = 400.0f * axis->outer_dt_s;
        axis->sensorless_open_elec_vel =
            (axis->sensorless_open_elec_vel < target_w)
                ? fminf(axis->sensorless_open_elec_vel + step_w, target_w)
                : fmaxf(axis->sensorless_open_elec_vel - step_w, target_w);
        axis->sensorless_open_elec_rad = MathFast_Wrap2Pi(
            axis->sensorless_open_elec_rad + axis->sensorless_open_elec_vel * axis->outer_dt_s);
        run_cmd->d_ref = i_open;
        if (axis->sensorless_align_ticks >= 900U &&
            fabsf(axis->sensorless_open_elec_vel) >= 0.99f * w_handoff_elec &&
            fabsf(axis->foc.observer_elec_vel_rad_s) >= 0.60f * w_handoff_elec)
        {
            axis->sensorless_open_loop = false;
            MotionCtrl_Reset(&axis->motion, fb->joint_pos_rad, fb->joint_vel_rad_s);
        }
    }
    run_cmd->override_elec_angle = true;
    run_cmd->elec_angle_q15 =
        (uint16_t)(MathFast_Wrap2Pi(axis->sensorless_open_elec_rad) * PLAT_RAD_TO_Q15);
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
    uint8_t oflags = 0U;
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    bool has_hall = (axis->fusion.mode == FUSION_MODE_DUAL_MULTITURN &&
                     axis->fusion.output_kind == SENSOR_KIND_LINEAR_HALL);
    bool hall_fresh = has_hall && axis->fusion.last_output_valid && tel->output_age_ms <= 10U;
    tel->output_hall_rad =
        hall_fresh
            ? MathFast_Wrap2Pi(axis->fusion.last_output_angle_rad - axis->fusion.calib.joint_zero_rad)
            : NAN;
    if (hall_fresh)
    {
        oflags |= (1U << 0U);
    }
    if (has_hall)
    {
        oflags |= (1U << 4U);
    }
#else
    tel->output_hall_rad = NAN;
#endif
    if (tracked_fresh)
    {
        oflags |= (1U << 1U);
    }
    if ((axis->fusion.calib.calib_flags & SENSOR_CALIB_FLAG_JOINT_ZERO) != 0U)
    {
        oflags |= (1U << 2U);
    }
    if ((axis->fusion.calib.calib_flags & SENSOR_CALIB_FLAG_DUAL_ALIGNED) != 0U ||
        axis->fusion.gear_ratio == 1.0f)
    {
        oflags |= (1U << 3U);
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
    if (axis->scope_trig_mode == (uint8_t)SCOPE_TRIG_ON_FAULT &&
        axis->scope_state == SCOPE_STATE_ARMED &&
        (axis->state == AXIS_STATE_RUN || axis->safety.latched_faults != FAULT_BIT_NONE))
    {
        float iq_ref = isfinite(axis->last_iq_ref_a) ? axis->last_iq_ref_a : 0.0f;
        step_scope_fast(axis, iq_ref, st->id_a, st->iq_a, st->iq_cog_ff_a, fb);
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
        sync_safety_and_filters(axis);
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
#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
    axis->cyclic.mit.out_vel_lpf_rad_s +=
        axis->cyclic_vel_lpf_alpha * (fb.joint_vel_rad_s - axis->cyclic.mit.out_vel_lpf_rad_s);
#endif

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
    uint32_t load_faults = FAULT_BIT_NONE;

#if CFG_ENABLE_LOAD_DOB
    bool dob_enabled = (axis->active_load.protection.dob_bandwidth_hz > 0.0f ||
                        axis->active_load.protection.collision_effort_thr > 0.0f ||
                        axis->active_load.protection.stall_effort_thr > 0.0f);
    if (axis->state == AXIS_STATE_RUN && dob_enabled)
    {
        float expected_drag = LoadModel_ComputeFeedforwardEffort(
            &axis->active_load, fb.joint_pos_rad, fb.joint_vel_rad_s, 0.0f);
        load_faults = LoadDob_Step(&axis->load_dob,
                                   &axis->active_load,
                                   fb.joint_vel_rad_s,
                                   applied_out_effort,
                                   expected_drag,
                                   axis->outer_dt_s,
                                   &dob_comp_effort);
    }
    else
    {
        LoadDob_Reset(&axis->load_dob, fb.joint_vel_rad_s);
    }
#endif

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

#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
    /* 7.5 推进 4 kHz 周期位置 / MIT 点队列、4 kHz 原生插值、15 ms 缺流看门狗与 Type 204 采样 */
    if (axis->cyclic.mode != 0U)
    {
        bool cyc_ok =
            (axis->cyclic.mode == CYCLIC_OP_ARM_SHADOW)
                ? (axis->state == AXIS_STATE_OFF)
                : (axis->state == AXIS_STATE_RUN && axis->active_mode == CTRL_MODE_POSITION_OTG &&
                   !axis->host_pos_unlimited && axis->safety.latched_faults == FAULT_BIT_NONE &&
                   axis->safety.comm_watchdog_armed);
        if (!cyc_ok || axis->cyclic.epoch != axis->session_epoch)
        {
            axis->cyclic.mode = 0U;
            axis->cyclic.count = 0U;
        }
        else
        {
            uint32_t prev_applied = axis->cyclic.applied;
            CyclicStreamState *cs = &axis->cyclic;
            if (!cs->braking)
            {
                bool is_mit = (cs->mode == CYCLIC_OP_ARM_MIT);
                if (is_mit && cs->applied != 0U &&
                    (uint32_t)(axis->outer_tick_count - cs->previous.tick) >=
                        15U * CYCLIC_STREAM_TICKS_PER_MS)
                {
                    ++cs->missing;
                    cs->count = 0U;
                    if (!cs->braking)
                    {
                        cs->terminal_handback = cs->mit.terminal_integral;
                    }
                    cs->braking = true;
                    cs->disarming = true;
                }
                else
                {
                    bool interpolated = false;
                    while (cs->count != 0U)
                    {
                        const CyclicStreamPoint *pt = &cs->points[cs->head];
                        int32_t late = (int32_t)(axis->outer_tick_count - pt->tick);
                        if (late < 0)
                        {
                            if (cs->applied != 0U)
                            {
                                float frac = (float)(axis->outer_tick_count - cs->previous.tick) /
                                             (float)(pt->tick - cs->previous.tick);
                                cs->mit.ref_pos_rad =
                                    cs->previous.pos_rad + frac * (pt->pos_rad - cs->previous.pos_rad);
                                cs->mit.ref_vel_rad_s =
                                    cs->previous.vel_rad_s +
                                    frac * (pt->vel_rad_s - cs->previous.vel_rad_s);
                                cs->ref_acc_rad_s2 =
                                    cs->previous.acc_rad_s2 +
                                    frac * (pt->acc_rad_s2 - cs->previous.acc_rad_s2);
                                cs->mit.ref_ff_nm =
                                    cs->previous.ff_nm + frac * (pt->ff_nm - cs->previous.ff_nm);
                                cs->mit.settled = cs->previous.settled && pt->settled &&
                                                  cs->previous.pos_rad == pt->pos_rad;
                            }
                            interpolated = true;
                            break;
                        }
                        uint32_t late_us = (uint32_t)late * 250U;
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
                    if (!interpolated && cs->applied != 0U &&
                        axis->outer_tick_count != cs->previous.tick)
                    {
                        if (is_mit)
                        {
                            uint32_t elapsed = axis->outer_tick_count - cs->previous.tick;
                            float dt_ext = (float)(elapsed < 8U ? elapsed : 8U) * 0.00025f;
                            cs->mit.ref_pos_rad =
                                cs->previous.pos_rad + cs->previous.vel_rad_s * dt_ext;
                        }
                        else
                        {
                            ++cs->missing;
                            cs->braking = true;
                            cs->disarming = true;
                        }
                    }
                }
            }
            if (cs->mode == CYCLIC_OP_ARM_MIT && cs->applied != prev_applied)
            {
                uint8_t h = cs->feedback_head;
                cs->feedback[h].tick = axis->outer_tick_count;
                cs->feedback[h].master_ms = cs->applied_ms;
                cs->feedback[h].pos_rad = fb.joint_pos_rad;
                cs->feedback[h].vel_rad_s = fb.joint_vel_rad_s;
                cs->feedback_head ^= 1U;
                if (cs->feedback_count < 2U)
                {
                    ++cs->feedback_count;
                }
            }
        }
    }
#endif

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

        if (axis->fusion.mode == FUSION_MODE_SENSORLESS && axis->sensorless_open_loop)
        {
            step_sensorless_open_loop(axis, &fb, eff_limit_a, &run_cmd);
        }
        else
        {
            float iq_ref_a = 0.0f;
#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
            CyclicStreamState *cs = &axis->cyclic;
            bool cyc_running = (cs->mode == CYCLIC_OP_ARM_ACTIVE || cs->mode == CYCLIC_OP_ARM_MIT) &&
                               cs->applied != 0U;
            if (cyc_running && cs->mode == CYCLIC_OP_ARM_MIT && !cs->braking)
            {
                float prev_iq = isfinite(axis->last_iq_ref_a) ? axis->last_iq_ref_a : 0.0f;
                iq_ref_a = MotionCtrl_StepCyclicMit(&cs->mit,
                                                    &axis->motion,
                                                    &axis->active_cfg,
                                                    &axis->active_load,
                                                    &fb,
                                                    prev_iq,
                                                    axis->outer_dt_s,
                                                    eff_limit_a);
            }
            else if (cyc_running)
            {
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
                iq_ref_a = MotionCtrl_StepCyclicCascade(&axis->motion,
                                                        &axis->load_filters,
                                                        &axis->active_cfg,
                                                        &axis->active_load,
                                                        cs->mit.ref_pos_rad,
                                                        cs->mit.ref_vel_rad_s,
                                                        cs->ref_acc_rad_s2,
                                                        &fb,
                                                        dob_comp_effort,
                                                        axis->outer_dt_s,
                                                        eff_limit_a);
                if (cs->disarming && cs->brake_started && cs->mit.settled)
                {
                    float win = cs->terminal_handback ? 0.0174532925f : 0.0017453293f;
                    float v_chk =
                        cs->terminal_handback ? fb.joint_vel_rad_s : cs->mit.out_vel_lpf_rad_s;
                    if (fabsf(cs->mit.ref_pos_rad - fb.joint_pos_rad) <= win &&
                        fabsf(v_chk) <= 0.010f)
                    {
                        axis->active_target.payload.position.pos_rad = cs->mit.ref_pos_rad;
                        axis->motion.otg_target = cs->mit.ref_pos_rad;
                        cs->mode = 0U;
                        cs->count = 0U;
                    }
                }
            }
            else
#endif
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
        if (axis->pending_comm_save != 0U || axis->commissioning.active_task == COMM_TASK_NONE)
        {
            if (axis->pending_comm_save == 0U && axis->last_comm_result == 1U)
            {
                axis->last_comm_result = 4U; /* FAILED */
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

#if CFG_ENABLE_COMMISSIONING
static AXIS_COLD void copy_bytes_fwd(uint8_t *dst, const void *src, size_t n)
{
    if (n == 0U || src == NULL)
    {
        return;
    }
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0U; i < n; ++i)
    {
        dst[i] = s[i];
    }
}

/* 合并已有 Page A 字段与新标定结果，在 ServiceScratch 原地拼装 0 额外 RAM 并写入 Flash */
static AXIS_COLD bool save_factory_calib_merged(AxisRuntime *axis, const CommissioningResult *res)
{
    if (axis == NULL || res == NULL)
    {
        return false;
    }
    const SensorCalibView prev = axis->fusion.calib;
    FactoryCalibBlobHeader hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = FACTORY_CALIB_MAGIC;
    hdr.version = FACTORY_CALIB_VERSION;
    hdr.elec_zero_q15 = prev.elec_zero_q15;
    hdr.rotor_direction = prev.direction == -1 ? -1 : 1;
    hdr.calib_flags = prev.calib_flags;
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    hdr.hall_sin_offset = prev.hall_sin_offset;
    hdr.hall_cos_offset = prev.hall_cos_offset;
    hdr.hall_sin_amp = prev.hall_sin_amp > 1e-3f ? prev.hall_sin_amp : 1.0f;
    hdr.hall_cos_amp = prev.hall_cos_amp > 1e-3f ? prev.hall_cos_amp : 1.0f;
    hdr.dual_phase_offset_rad = prev.dual_phase_offset_rad;
#endif
    hdr.joint_zero_rad = axis->factory_joint_zero_rad;
    hdr.output_direction = prev.output_direction == -1 ? -1 : 1;

    if (res->has_elec_zero)
    {
        int8_t new_dir = res->rotor_direction == -1 ? -1 : 1;
        if (!res->has_rotor_lut && new_dir != hdr.rotor_direction)
        {
            hdr.calib_flags &=
                (uint8_t)~(SENSOR_CALIB_FLAG_ROTOR_LUT | SENSOR_CALIB_FLAG_COGGING_LUT);
        }
        hdr.elec_zero_q15 = res->elec_zero_q15;
        hdr.rotor_direction = new_dir;
        hdr.calib_flags |= SENSOR_CALIB_FLAG_ELEC_ZERO;
    }
    if (res->has_rotor_lut)
    {
        hdr.calib_flags |= SENSOR_CALIB_FLAG_ROTOR_LUT;
    }
    if (res->has_cogging_lut)
    {
        hdr.calib_flags |= SENSOR_CALIB_FLAG_COGGING_LUT;
    }
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    if (res->has_dual_output)
    {
        hdr.hall_sin_offset = res->hall_sin_offset;
        hdr.hall_cos_offset = res->hall_cos_offset;
        hdr.hall_sin_amp = res->hall_sin_amp;
        hdr.hall_cos_amp = res->hall_cos_amp;
        hdr.dual_phase_offset_rad = res->dual_phase_offset_rad;
        hdr.output_direction = res->output_direction == -1 ? -1 : 1;
        hdr.calib_flags |= SENSOR_CALIB_FLAG_DUAL_ALIGNED;
        if (res->hall_inverted)
        {
            hdr.calib_flags |= SENSOR_CALIB_FLAG_HALL_INVERTED;
        }
        else
        {
            hdr.calib_flags &= (uint8_t)~SENSOR_CALIB_FLAG_HALL_INVERTED;
        }
    }
#endif

    uint16_t rotor_cnt =
        res->has_rotor_lut
            ? res->rotor_lut_count
            : (((hdr.calib_flags & SENSOR_CALIB_FLAG_ROTOR_LUT) != 0U &&
                prev.rotor_lut_q15_xip != NULL)
                   ? prev.lut_size
                   : 0U);
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    uint16_t out_cnt =
        res->has_dual_output
            ? res->output_lut_count
            : (prev.output_lut_q15_xip != NULL ? prev.output_lut_size : 0U);
#else
    uint16_t out_cnt = 0U;
#endif
    uint16_t cog_cnt =
        res->has_cogging_lut
            ? res->cogging_lut_count
            : (((hdr.calib_flags & SENSOR_CALIB_FLAG_COGGING_LUT) != 0U &&
                prev.cogging_lut_ma_xip != NULL)
                   ? prev.cogging_lut_size
                   : 0U);

    size_t rotor_bytes = (size_t)rotor_cnt * sizeof(int16_t);
    size_t out_bytes = (size_t)out_cnt * sizeof(int16_t);
    size_t cog_bytes = (size_t)cog_cnt * sizeof(int16_t);
    size_t total_bytes = sizeof(FactoryCalibBlobHeader) + rotor_bytes + out_bytes + cog_bytes;
    if (total_bytes > sizeof(axis->scratch.raw_bytes))
    {
        return false;
    }

    uint8_t *buf = axis->scratch.raw_bytes;
    const int16_t *rotor_src = res->has_rotor_lut ? res->rotor_lut_ptr : prev.rotor_lut_q15_xip;
    const int16_t *cog_src = res->has_cogging_lut ? res->cogging_lut_ptr : prev.cogging_lut_ma_xip;
    /* 三段 dst 均严格 <= src（Flash 或 scratch[4096/5120]），正向搬运零重叠且免引入 memmove */
    copy_bytes_fwd(buf + sizeof(hdr), rotor_src, rotor_bytes);
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    const int16_t *out_src = res->has_dual_output ? res->output_lut_ptr : prev.output_lut_q15_xip;
    copy_bytes_fwd(buf + sizeof(hdr) + rotor_bytes, out_src, out_bytes);
#endif
    copy_bytes_fwd(buf + sizeof(hdr) + rotor_bytes + out_bytes, cog_src, cog_bytes);

    hdr.cogging_lut_count = cog_cnt;
    hdr.rotor_lut_count = rotor_cnt;
    hdr.output_lut_count = out_cnt;
    hdr.crc32 = 0U;
    memcpy(buf, &hdr, sizeof(hdr));
    hdr.crc32 = MathFast_Crc32(buf, total_bytes);
    memcpy(buf, &hdr, sizeof(hdr));

    SensorCalibView new_calib;
    bool had_user_page = axis->param_store.loaded_from_flash;
    if (ParamStore_SaveFactoryCalib(
            &axis->param_store, axis->axis_index, buf, total_bytes, &new_calib) != PLAT_OK)
    {
        return false;
    }
    if (!had_user_page)
    {
        /* 首次将老 schema14 迁移至 5D FCAL 时，同步落盘 Page B 保留节点号与预设 */
        (void)Axis_SaveUserParams(axis);
    }
    uint32_t primask = Mcu_CriticalEnter();
    axis->factory_joint_zero_rad = new_calib.joint_zero_rad;
    if (fabsf(axis->param_store.ram.joint_zero_offset_rad) > 1e-6f)
    {
        new_calib.joint_zero_rad =
            MathFast_Wrap2Pi(new_calib.joint_zero_rad + axis->param_store.ram.joint_zero_offset_rad);
        new_calib.calib_flags |= SENSOR_CALIB_FLAG_JOINT_ZERO;
    }
    axis->fusion.calib = new_calib;
    axis->fusion.multiturn_locked = false;
    axis->fusion.lock_sin_sum = 0U;
    axis->fusion.lock_cos_sum = 0U;
    axis->fusion.lock_sample_cnt = 0U;
    axis->fusion.dual_mismatch_streak = 0U;
    if (res->has_elec_zero || res->has_rotor_lut)
    {
        axis->fusion.initialized = false;
    }
    Mcu_CriticalExit(primask);
    return true;
}
#endif

#if CFG_ENABLE_COMMISSIONING
static AXIS_COLD void write_f32_param(AxisRuntime *axis, uint16_t param_id, float value)
{
    uint32_t bits = 0U;
    memcpy(&bits, &value, 4U);
    (void)Axis_WriteParam(axis, param_id, PARAM_TYPE_F32, bits);
}
#endif

AXIS_COLD void Axis_ServicePoll(AxisRuntime *axis)
{
    Mcu_WatchdogKick();

#if CFG_ENABLE_COMMISSIONING
    if (axis->pending_comm_save != 0U && Axis_IsSafeForFlash(axis))
    {
        const CommissioningResult *res = Commissioning_GetResult(&axis->commissioning);
        uint8_t save_kind = axis->pending_comm_save;
        axis->pending_comm_save = 0U;

        if (save_kind == 1U)
        {
            if (res->has_rl)
            {
                write_f32_param(axis, 0x0202U, res->rs_ohm);
                write_f32_param(axis, 0x0203U, res->ld_h);
                write_f32_param(axis, 0x0204U, res->lq_h);
            }
            if (res->has_flux)
            {
                (void)Axis_WriteParam(axis, 0x0201U, PARAM_TYPE_U32, (uint32_t)res->pole_pairs);
                write_f32_param(axis, 0x0205U, res->flux_wb);
            }
            if (res->has_load_id)
            {
                write_f32_param(axis, 0x0606U, res->load_inertia_eq);
                write_f32_param(axis, 0x0607U, res->load_viscous_damping);
                write_f32_param(axis, 0x0608U, res->load_coulomb_friction);
                write_f32_param(axis, 0x060AU, res->load_static_bias_effort);
            }
            PlatformStatus st_save = Axis_SaveUserParams(axis);
            axis->last_comm_result = (st_save == PLAT_OK) ? 2U : 5U;
            axis->last_comm_committed = (st_save == PLAT_OK) ? 1U : 0U;
        }
        else if (save_kind == 2U)
        {
            if (!Commissioning_Finalize(&axis->commissioning) ||
                !save_factory_calib_merged(axis, Commissioning_GetResult(&axis->commissioning)))
            {
                axis->pending_comm_fault = FAULT_BIT_CALIBRATION_FAIL;
                axis->last_comm_result = 5U;
                axis->last_comm_committed = 0U;
            }
            else
            {
                axis->last_comm_result = 2U;
                axis->last_comm_committed = 1U;
            }
        }
        else if (save_kind == 3U)
        {
            if (axis->param_store.ram_revision < 0xFFFFFFFFU)
            {
                axis->param_store.ram_revision++;
            }
            PlatformStatus st_save = Axis_SaveUserParams(axis);
            axis->last_comm_result = (st_save == PLAT_OK) ? 2U : 5U;
            axis->last_comm_committed = (st_save == PLAT_OK) ? 1U : 0U;
        }
    }
#endif

    if (axis->bootload_requested && Axis_IsSafeForFlash(axis))
    {
        axis->bootload_requested = false;
        Mcu_RequestBootloader(0x424F4F54U, axis->bootload_arg);
    }
}

AXIS_COLD bool Axis_PostCommand(AxisRuntime *axis, const AxisCommand *cmd)
{
    if (axis == NULL || cmd == NULL)
    {
        return false;
    }
    uint8_t next_idx = axis->cmd_write_idx ^ 1U;
    axis->cmd_mailbox[next_idx] = *cmd;
    Mcu_MemoryBarrier();
    axis->cmd_write_idx = next_idx;
    axis->cmd_published_seq = axis->cmd_published_seq + 1U;
    return true;
}

AXIS_COLD void Axis_ReadTelemetry(const AxisRuntime *axis, AxisTelemetry *out)
{
    if (axis == NULL || out == NULL)
    {
        return;
    }
    *out = axis->telemetry_buf[axis->telemetry_idx];
}

AXIS_COLD bool Axis_ReadFreezeFrame(const AxisRuntime *axis, FaultFreezeFrame *out)
{
    return axis != NULL && Safety_ReadFreezeFrame(&axis->safety, out);
}

AXIS_COLD void Axis_ReadDiagnostics(AxisRuntime *axis, bool reset_peaks, AxisDiagnostics *out)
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

static uint16_t scope_captured_count(const AxisRuntime *axis)
{
    uint16_t cnt = (axis->scope_trig_mode == (uint8_t)SCOPE_TRIG_ON_FAULT &&
                    axis->scope_ring_wrapped != 0U)
                       ? axis->scope_target_count
                       : axis->scope_write_idx;
    return cnt > AXIS_SCOPE_CAPACITY ? AXIS_SCOPE_CAPACITY : cnt;
}

static AXIS_COLD void fill_scope_status(const AxisRuntime *axis, AxisScopeStatus *out)
{
    if (out == NULL)
    {
        return;
    }
    uint16_t decim = axis->scope_decim > 0U ? axis->scope_decim : 1U;
    uint32_t fast_hz = axis->fast_dt_s > 0.0f ? (uint32_t)(1.0f / axis->fast_dt_s + 0.5f) : 20000U;
    out->state = axis->scope_state;
    out->trigger_mode = axis->scope_trig_mode;
    out->decim = decim;
    out->captured_count = scope_captured_count(axis);
    out->capacity = AXIS_SCOPE_CAPACITY;
    out->sample_rate_hz = (uint16_t)(fast_hz / decim);
}

AXIS_COLD PlatformStatus Axis_ScopeArm(AxisRuntime *axis,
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
    if (count == 0U)
    {
        uint32_t pm = Mcu_CriticalEnter();
        axis->scope_state = SCOPE_STATE_IDLE;
        axis->scope_write_idx = 0U;
        axis->scope_ring_wrapped = 0U;
        fill_scope_status(axis, out_status);
        Mcu_CriticalExit(pm);
        return PLAT_OK;
    }
    if (axis->state == AXIS_STATE_CALIBRATE || axis->pending_comm_save != 0U)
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
    axis->scope_state = SCOPE_STATE_IDLE;
    axis->scope_trig_mode = trigger_mode;
    axis->scope_ring_wrapped = 0U;
    axis->scope_decim = decim;
    axis->scope_decim_cnt = 0U;
    axis->scope_target_count = count;
    axis->scope_write_idx = 0U;
    axis->scope_trig_ma = trigger_ma > 0 ? trigger_ma : (int16_t)-trigger_ma;
    axis->scope_state = SCOPE_STATE_ARMED;
    fill_scope_status(axis, out_status);
    Mcu_CriticalExit(pm);
    return PLAT_OK;
}

AXIS_COLD PlatformStatus Axis_ScopeRead(const AxisRuntime *axis,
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
    uint32_t pm = Mcu_CriticalEnter();
    fill_scope_status(axis, out_status);
    uint8_t copied = 0U;
    if (out_samples != NULL && max_count > 0U && axis->state != AXIS_STATE_CALIBRATE &&
        axis->pending_comm_save == 0U)
    {
        uint16_t avail = scope_captured_count(axis);
        bool ring = (axis->scope_trig_mode == (uint8_t)SCOPE_TRIG_ON_FAULT &&
                     axis->scope_ring_wrapped != 0U && axis->scope_target_count > 0U);
        while (copied < max_count && (uint32_t)start_idx + (uint32_t)copied < (uint32_t)avail)
        {
            uint32_t pos = (uint32_t)start_idx + (uint32_t)copied;
            uint32_t slot = ring ? ((axis->scope_write_idx + pos) % axis->scope_target_count) : pos;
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

AXIS_COLD bool Axis_IsSafeForFlash(const AxisRuntime *axis)
{
    if (axis == NULL)
    {
        return false;
    }
    FastStatusSnap st = axis->fast_status_buf[axis->fast_status_idx];
    return (axis->state == AXIS_STATE_OFF || axis->state == AXIS_STATE_FAULT ||
            axis->state == AXIS_STATE_BOOTLOAD) &&
           st.pwm_actually_off;
}

AXIS_COLD PlatformStatus Axis_ReadParam(const AxisRuntime *axis,
                              uint16_t param_id,
                              ParamType *out_type,
                              uint32_t *out_raw_bits)
{
    return axis != NULL ? ParamStore_Read(&axis->param_store, param_id, out_type, out_raw_bits)
                        : PLAT_ERR_INVALID_ARG;
}

AXIS_COLD PlatformStatus
Axis_WriteParam(AxisRuntime *axis, uint16_t param_id, ParamType type, uint32_t raw_bits)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    bool needs_recompute = false;
    PlatformStatus st = ParamStore_Write(
        &axis->param_store, axis->board, param_id, type, raw_bits, axis->state, &needs_recompute);
    if (st != PLAT_OK)
    {
        return st;
    }
    MotorConfig cand_cfg;
    LoadModel cand_load;
    st = ParamStore_ExportModels(&axis->param_store, axis->board, &cand_cfg, &cand_load);
    if (st != PLAT_OK)
    {
        return st;
    }
    axis->staged_cfg = cand_cfg;
    axis->staged_load = cand_load;
    Mcu_MemoryBarrier();
    axis->cfg_publish_seq = axis->cfg_publish_seq + 1U;
    (void)needs_recompute;
    return PLAT_OK;
}

AXIS_COLD PlatformStatus Axis_SaveUserParams(AxisRuntime *axis)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (!Axis_IsSafeForFlash(axis))
    {
        return PLAT_ERR_DENIED_STATE;
    }
    return ParamStore_SaveUser(&axis->param_store, axis->axis_index);
}

AXIS_COLD PlatformStatus Axis_RestoreUserDefaults(AxisRuntime *axis)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (!Axis_IsSafeForFlash(axis))
    {
        return PLAT_ERR_DENIED_STATE;
    }
    MotorConfig cand_cfg;
    LoadModel cand_load;
    PlatformStatus st = ParamStore_RestoreDefaults(
        &axis->param_store, axis->board, axis->preset_fn, &cand_cfg, &cand_load);
    if (st != PLAT_OK)
    {
        return st;
    }
    axis->staged_cfg = cand_cfg;
    axis->staged_load = cand_load;
    Mcu_MemoryBarrier();
    axis->cfg_publish_seq = axis->cfg_publish_seq + 1U;
    uint32_t primask = Mcu_CriticalEnter();
    axis->fusion.calib.joint_zero_rad = axis->factory_joint_zero_rad;
    axis->fusion.multiturn_locked = false;
    Mcu_CriticalExit(primask);
    return PLAT_OK;
}

AXIS_COLD PlatformStatus Axis_ReadSavedParam(const AxisRuntime *axis,
                                             uint16_t param_id,
                                             ParamType *out_type,
                                             uint32_t *out_raw_bits)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (!Axis_IsSafeForFlash(axis))
    {
        return PLAT_ERR_DENIED_STATE;
    }
    return ParamStore_ReadSaved(
        &axis->param_store, axis->preset_fn, param_id, out_type, out_raw_bits);
}

AXIS_COLD void Axis_ReadParamStatus(const AxisRuntime *axis,
                                    uint32_t *out_rev,
                                    uint32_t *out_saved_rev,
                                    uint8_t *out_flags)
{
    if (axis == NULL)
    {
        return;
    }
    uint32_t rev = axis->param_store.ram_revision;
    uint32_t srev = axis->param_store.saved_revision;
    uint8_t flags = 0U;
    if (srev != 0U)
    {
        flags |= (1U << 0U);
    }
    if (srev == 0U || rev != srev)
    {
        flags |= (1U << 1U);
    }
    if (axis->param_store.last_save_failed)
    {
        flags |= (1U << 2U);
    }
    if (out_rev != NULL)
    {
        *out_rev = rev;
    }
    if (out_saved_rev != NULL)
    {
        *out_saved_rev = srev;
    }
    if (out_flags != NULL)
    {
        *out_flags = flags;
    }
}

AXIS_COLD bool Axis_ReadCoordinateCrc(const AxisRuntime *axis, bool saved_only, uint32_t *out_crc)
{
    if (axis == NULL || !Axis_IsSafeForFlash(axis))
    {
        return false;
    }
    return ParamStore_ComputeCoordinateCrc(
        &axis->param_store, &axis->fusion.calib, saved_only, out_crc);
}

#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
static int cyclic_slot_for_axis(const AxisRuntime *axis)
{
    uint32_t id = axis->param_store.ram.can_node_id;
    return (id >= 5U && id <= 7U) ? (int)(id - 5U) : -1;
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

AXIS_COLD uint16_t Axis_CyclicControl(AxisRuntime *axis,
                                      uint8_t operation,
                                      uint32_t session,
                                      const CyclicMitGains *gains,
                                      CyclicStatusSnap *out_status)
{
    if (axis == NULL || out_status == NULL)
    {
        return 5U;
    }
    memset(out_status, 0, sizeof(*out_status));
    if (operation == CYCLIC_OP_ARM_MIT)
    {
        if (gains == NULL || gains->kp_unm_per_rad == 0U || gains->kd_unm_per_rad_s == 0U ||
            gains->torque_per_amp_unm_per_a < 10000U || gains->current_slew_ua_per_s == 0U ||
            gains->terminal_ki_unm_per_rad_s > 4000000000U ||
            gains->terminal_limit_unm > 2147000000U ||
            ((gains->terminal_ki_unm_per_rad_s == 0U) != (gains->terminal_limit_unm == 0U)))
        {
            return 11U; /* OUT_OF_RANGE */
        }
    }

    uint32_t primask = Mcu_CriticalEnter();
    CyclicStreamState *cs = &axis->cyclic;
    uint16_t code = 0U; /* OK */

    if (operation == CYCLIC_OP_ARM_SHADOW || operation == CYCLIC_OP_ARM_ACTIVE ||
        operation == CYCLIC_OP_ARM_MIT)
    {
        bool req_terminal = (gains != NULL && gains->terminal);
        if (cs->mode != 0U)
        {
            if (cs->session != session || cs->mode != operation || cs->disarming || cs->braking ||
                cs->mit.terminal_integral != req_terminal)
            {
                code = 6U; /* BUSY */
            }
            else if (cs->epoch == axis->session_epoch &&
                     (operation == CYCLIC_OP_ARM_SHADOW || cyclic_active_session_valid(axis)))
            {
                code = 0U; /* 幂等重复 ARM 返回同一原捕获值 */
            }
            else
            {
                code = 5U; /* DENIED */
            }
        }
        else if (session == 0U || session == cs->session || cyclic_slot_for_axis(axis) < 0)
        {
            code = 5U;
        }
        else if (operation == CYCLIC_OP_ARM_SHADOW)
        {
            FastStatusSnap st = axis->fast_status_buf[axis->fast_status_idx];
            if (axis->state != AXIS_STATE_OFF || !st.pwm_actually_off)
            {
                code = 5U;
            }
            else
            {
                float keep_lpf = cs->mit.out_vel_lpf_rad_s;
                memset(cs, 0, sizeof(*cs));
                cs->mit.out_vel_lpf_rad_s = keep_lpf;
                cs->session = session;
                cs->mode = operation;
                cs->epoch = axis->session_epoch;
            }
        }
        else
        {
            AxisTelemetry tel = axis->telemetry_buf[axis->telemetry_idx];
            bool out_ok = (tel.gear_ratio <= 1.0f) || ((tel.output_flags & (1U << 1U)) != 0U);
            if (!cyclic_active_session_valid(axis) || !out_ok || !isfinite(tel.joint_pos_rad) ||
                !(tel.gear_ratio >= 1.0f) ||
                (tel.output_direction != 1 && tel.output_direction != -1))
            {
                code = 5U;
            }
            else
            {
                float origin = axis->motion.otg_initialized ? axis->motion.otg_pos : tel.joint_pos_rad;
                float scaled = origin * 1.0e6f;
                if (!isfinite(origin) || fabsf(origin) > 2147.4835f)
                {
                    code = 11U; /* OUT_OF_RANGE */
                }
                else
                {
                    bool otg_done =
                        axis->motion.otg_initialized &&
                        fabsf(axis->motion.otg_pos - axis->active_target.payload.position.pos_rad) <=
                            1e-4f &&
                        fabsf(axis->motion.otg_vel) <= 1e-3f &&
                        fabsf(axis->motion.otg_acc) <= 1e-2f;
                    bool settled = otg_done &&
                                   fabsf(origin - tel.joint_pos_rad) <= 0.0017453293f &&
                                   fabsf(cs->mit.out_vel_lpf_rad_s) <= 0.010f;
                    if (!settled)
                    {
                        out_status->detail = CYCLIC_DETAIL_WAIT_SETTLED;
                        code = 6U; /* BUSY */
                    }
                    else
                    {
                        int32_t captured_urad =
                            (int32_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
                        float keep_lpf = cs->mit.out_vel_lpf_rad_s;
                        float out_dir = (tel.output_direction < 0) ? -1.0f : 1.0f;
                        float iq_now = isfinite(axis->last_iq_ref_a) ? axis->last_iq_ref_a : 0.0f;
                        memset(cs, 0, sizeof(*cs));
                        cs->mit.out_vel_lpf_rad_s = keep_lpf;
                        cs->session = session;
                        cs->mode = operation;
                        cs->epoch = axis->session_epoch;
                        cs->origin_out_rad = origin;
                        cs->captured_output_urad = captured_urad;
                        if (operation == CYCLIC_OP_ARM_MIT && gains != NULL)
                        {
                            cs->mit.iq_per_nm =
                                (out_dir * 1.0e6f) / (float)gains->torque_per_amp_unm_per_a;
                            cs->mit.kp_nm_per_rad = (float)gains->kp_unm_per_rad * 1.0e-6f;
                            cs->mit.kd_nm_per_rad_s = (float)gains->kd_unm_per_rad_s * 1.0e-6f;
                            cs->mit.slew_a_per_tick =
                                (float)gains->current_slew_ua_per_s * 1.0e-6f * axis->outer_dt_s;
                            cs->mit.terminal_integral = req_terminal;
                            cs->mit.ki_a_per_out_rad_s = (float)gains->terminal_ki_unm_per_rad_s *
                                                         1.0e-6f * cs->mit.iq_per_nm;
                            cs->mit.integral_limit_a = (float)gains->terminal_limit_unm * 1.0e-6f *
                                                       fabsf(cs->mit.iq_per_nm);
                            float iq_ma_f = iq_now * out_dir * 1000.0f;
                            cs->captured_iq_ma =
                                (int32_t)(iq_ma_f >= 0.0f ? (iq_ma_f + 0.5f) : (iq_ma_f - 0.5f));
                        }
                    }
                }
            }
        }
    }
    else if (operation == CYCLIC_OP_DISARM)
    {
        if (session == 0U || session != cs->session)
        {
            code = 5U; /* DENIED */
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
            code = 1U; /* ACCEPTED */
        }
        else
        {
            cs->mode = 0U;
            cs->count = 0U;
        }
    }

    fill_cyclic_status(cs, out_status);
    Mcu_CriticalExit(primask);
    return code;
}

AXIS_COLD void Axis_CyclicSync(AxisRuntime *axis, uint32_t session, uint32_t master_ms)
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
    uint32_t max_step = (cs->mode == CYCLIC_OP_ARM_MIT) ? 15U : 3U;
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

AXIS_COLD void Axis_CyclicPoint(AxisRuntime *axis, const CyclicBroadcastPoint *point)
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
    uint32_t max_step = (cs->mode == CYCLIC_OP_ARM_MIT) ? 15U : 3U;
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

AXIS_COLD bool Axis_CyclicPopFeedback(AxisRuntime *axis, CyclicMitFeedbackFrame *out_fb)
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

    if (!(fabsf(q) < 2147.4835f && fabsf(v) < 32.768f && budget >= 0.0f && budget < 65.536f))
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
#endif
