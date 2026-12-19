#include "axis_runtime_internal.h"
#include "drive_foc.h"
#include "flux_observer.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/*
 * 轴运行时 20 kHz 硬实时快环域（独立编译单元 -O2 / -Os + ER_FAST / ER_CCM）：
 * - 严格与 4 kHz 外环状态机（axis_runtime.c）和前台服务冷域（axis_service.c）物理分文件隔离；
 * - 主函数 Axis_FastTick20kHz 零 #if、零无意义结构体全拷、零稳态 APB PWM 重复 RMW。
 */

#define AXIS_COLD PLAT_COLD_FUNC

static AXIS_COLD void track_idle_offsets(AxisRuntime *axis, const uint16_t raw_adc[])
{
    /* 关波静止态慢速追踪运放温漂零偏（tau≈0.8 s，严格限窗拒毛刺，运行期零开销且不占热区） */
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

static AXIS_COLD void latch_fast_fault(AxisRuntime *axis,
                                       uint32_t fast_faults,
                                       const BoardElectricalSample *elec,
                                       const AxisFeedback *fb,
                                       const FocStepOutput *foc_out,
                                       bool hw_bkin)
{
    Mcu_PwmDisable(axis->axis_index);
    axis->pwm_hw_enabled = false;
    FaultFreezeFrame freeze = Axis_BuildFreezeFrame(axis, elec, fb, foc_out, hw_bkin ? 1U : 0U);
    Safety_LatchAndFreeze(&axis->safety, fast_faults, &freeze);
}

#if CFG_ENABLE_COMMISSIONING
static AXIS_COLD uint32_t step_commissioning_fast(AxisRuntime *axis,
                                                  const BoardElectricalSample *elec,
                                                  const AxisFeedback *fb,
                                                  const FastCommandSnap *cmd_in,
                                                  FastCommandSnap *cmd)
{
    *cmd = *cmd_in;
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

static inline bool commissioning_needs_observer(const AxisRuntime *axis)
{
    return axis->state == AXIS_STATE_CALIBRATE && axis->commissioning.needs_observer;
}

static inline uint32_t try_step_commissioning_fast(AxisRuntime *axis,
                                                   const BoardElectricalSample *elec,
                                                   const AxisFeedback *fb,
                                                   const FastCommandSnap **cmd_ptr,
                                                   FastCommandSnap *cmd_mut)
{
    if (axis->state == AXIS_STATE_CALIBRATE && axis->commissioning.active_task != COMM_TASK_NONE &&
        axis->offsets.ready)
    {
        const FastCommandSnap *cmd_in = *cmd_ptr;
        *cmd_ptr = cmd_mut;
        return step_commissioning_fast(axis, elec, fb, cmd_in, cmd_mut);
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
                                                   const FastCommandSnap **cmd_ptr,
                                                   FastCommandSnap *cmd_mut)
{
    (void)axis;
    (void)elec;
    (void)fb;
    (void)cmd_ptr;
    (void)cmd_mut;
    return FAULT_BIT_NONE;
}
#endif

PLAT_FAST_FUNC void Axis_FastTick20kHz(AxisRuntime *axis)
{
    uint32_t start_cycles = Mcu_CyclesNow();

    /* 上拍末尾已异步预触发 SPI+DMA 时直接零等待收割；仅首拍冷启动或停线恢复时同步触发一次 */
    if (!axis->fusion.spi_pipeline_armed)
    {
        SensorFusion_BeginFast(&axis->fusion, axis->axis_index, false);
    }

    uint16_t raw_adc[MCU_ADC_CH_COUNT];
    Mcu_AdcReadFast(axis->axis_index, raw_adc);

    /* 直接按只读指针消费双缓冲命令快照（20 kHz ISR 优先级高于 4 kHz，无撕裂风险，零 44 B 常规拷贝） */
    const FastCommandSnap *cmd_ptr = &axis->fast_cmd_buf[axis->fast_cmd_idx];
    FastCommandSnap cmd_mut;

    bool need_pre_pwm_chk =
        (!axis->offsets.ready || axis->state == AXIS_STATE_OFF || cmd_ptr->clear_hw_fault);
    bool pwm_off = need_pre_pwm_chk ? Mcu_PwmIsDisabled(axis->axis_index) : false;
    if (pwm_off)
    {
        axis->pwm_hw_enabled = false;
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
    bool run_obs = cmd_ptr->run_observer || commissioning_needs_observer(axis);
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
    bool need_rotor_sensor =
        (cmd_ptr->primitive == DRIVE_PRIM_CURRENT_DQ && !cmd_ptr->override_elec_angle);
    bool run_closed_dq = (axis->state == AXIS_STATE_RUN && need_rotor_sensor);
    const FastStatusSnap *prev_fast = &axis->fast_status_buf[axis->fast_status_idx];
    float eso_iq_eff_a =
        (run_closed_dq && axis->offsets.ready) ? (prev_fast->iq_a - prev_fast->iq_cog_ff_a) : 0.0f;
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

    if (cmd_ptr->clear_hw_fault && pwm_off)
    {
        Mcu_PwmHwFaultClear(axis->axis_index);
    }

    uint32_t comm_fault = try_step_commissioning_fast(axis, &elec, fb, &cmd_ptr, &cmd_mut);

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
    if (run_closed_dq && fb->active_source != SENSOR_KIND_FLUX_OBSERVER && sensor_ok)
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
            }
        }
    }

    /* 纯通信超时且配置低侧高阻尼制动时放行 BRAKE_LOWSIDE；一旦叠加任何快环硬故障仍立即封波 */
    bool allow_timeout_brake =
        (axis->offsets.ready && fast_faults == FAULT_BIT_NONE &&
         axis->safety.latched_faults == FAULT_BIT_COMM_TIMEOUT &&
         axis->safety.limits.comm_timeout_action == COMM_TIMEOUT_DAMPING_BRAKE &&
         cmd_ptr->primitive == DRIVE_PRIM_BRAKE_LOWSIDE);
    if (!allow_timeout_brake && (!axis->offsets.ready || fast_faults != FAULT_BIT_NONE ||
                                 axis->safety.latched_faults != FAULT_BIT_NONE))
    {
        static const FastCommandSnap s_freewheel_cmd = {
            .primitive = DRIVE_PRIM_FREEWHEEL,
            .reset_integrators = true,
        };
        cmd_ptr = &s_freewheel_cmd;
        iq_cog_ff_a = 0.0f;
    }

    FocStepOutput foc_out;
    DriveFoc_StepFast(&axis->foc,
                      &axis->active_cfg,
                      axis->board,
                      cmd_ptr,
                      &elec,
                      fb->elec_angle_q15,
                      cmd_ptr->override_elec_angle ? 0.0f : fb->elec_vel_rad_s,
                      cmd_ptr->override_elec_angle ? 0.0f : fb->sensor_latency_s,
                      iq_cog_ff_a,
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
        axis->pwm_hw_enabled = false;
    }
    else if (foc_out.pwm_enable)
    {
        /* 先装载本拍占空比再开波，稳态 RUN 已使能时跳过重复 APB RMW 寄存器开销 */
        Mcu_PwmSetDuty(axis->axis_index, foc_out.duty[0], foc_out.duty[1], foc_out.duty[2]);
        if (foc_out.phase_mask_abc != 0x7U)
        {
            Mcu_PwmSelectPhases(axis->axis_index, foc_out.phase_mask_abc);
            axis->pwm_hw_enabled = false;
        }
        else if (!axis->pwm_hw_enabled)
        {
            Mcu_PwmEnable(axis->axis_index);
            axis->pwm_hw_enabled = true;
        }
        pwm_active_now = true;
    }
    else
    {
        Mcu_PwmDisable(axis->axis_index);
        axis->pwm_hw_enabled = false;
    }

    if (axis->board->has_brake_resistor)
    {
        Mcu_BrakeResistorSetDuty(axis->axis_index, Board_ComputeBrakeResistorDuty(elec.vbus_v));
    }

    /* 尾端异步预触发下一拍 SPI+DMA（此时距上拍拉高 CS 已 >5 us，远超 MT6835/TLE5012 t_CSH 要求） */
    SensorFusion_BeginFast(&axis->fusion, axis->axis_index, true);

    snap->seq = prev_fast->seq + 1U;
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
        float scope_iq_ref =
            (cmd_ptr->primitive == DRIVE_PRIM_CURRENT_DQ) ? (cmd_ptr->q_ref + iq_cog_ff_a) : 0.0f;
        DiagScope_Step(axis, scope_iq_ref, foc_out.id_a, foc_out.iq_a, iq_cog_ff_a, fb);
    }

    snap->isr_cycles = Axis_RecordCycleStat(Mcu_CyclesNow() - start_cycles,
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
