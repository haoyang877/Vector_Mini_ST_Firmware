#include "commissioning_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define COMM_COLD PLAT_COLD_FUNC

COMM_COLD CommissioningStepStatus Comm_StepCalibElecZero(CommissioningRunner *runner,
                                                         const CommFastInput *in,
                                                         CommissioningDriveRequest *out_drive,
                                                         uint32_t *out_fault_bit)
{
    const SensorRaw *rotor_raw = in->rotor_raw;
    const uint32_t sample_ticks = 2000U;

    if (runner->stage < 2U)
    {
        int st = Comm_StepAlignAndProbeDir(runner, rotor_raw, out_drive, out_fault_bit);
        runner->progress_pct = (uint8_t)(runner->stage == 0U ? 25U : 60U);
        return st < 0 ? COMM_STEP_FAILED : COMM_STEP_RUNNING;
    }

    if (rotor_raw == NULL || !rotor_raw->valid)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;
    out_drive->elec_angle_q15 = 0U;
    out_drive->d_ref = runner->test_current_a;
    out_drive->q_ref = 0.0f;

    uint16_t directed_q15 =
        (runner->detected_dir < 0) ? (uint16_t)(0U - rotor_raw->angle_q15) : rotor_raw->angle_q15;
    uint16_t elec_q15 =
        (uint16_t)((uint32_t)directed_q15 * (uint32_t)runner->cfg_copy.electrical.pole_pairs);
    if (runner->sample_count == 0U)
    {
        runner->angle_anchor_q15 = elec_q15;
        runner->angle_sum_q15 = 0;
    }
    runner->angle_sum_q15 += (int16_t)(elec_q15 - runner->angle_anchor_q15);
    runner->sample_count++;
    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)(60U + (runner->stage_ticks * 40U) / sample_ticks);

    if (runner->stage_ticks >= sample_ticks)
    {
        int32_t avg_offset = runner->angle_sum_q15 / (int32_t)runner->sample_count;
        runner->result.elec_zero_q15 = (uint16_t)((int32_t)runner->angle_anchor_q15 + avg_offset);
        runner->result.rotor_direction = runner->detected_dir;
        runner->result.has_elec_zero = true;
        runner->completed_task = COMM_TASK_CALIB_ELEC_ZERO;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    return COMM_STEP_RUNNING;
}

/*
 * 无感磁链观测器闭环构建 1024 点转子线性化 LUT（同步求方向与无静摩擦偏置电零位）：
 * - Stage 0：d 轴预对齐并复位观测器；
 * - Stage 1：I/F 开环升速至交接电角速度，自动判向并无扰旋转切入观测器闭环；
 * - Stage 2：低带宽稳速 + 整电周期直流偏置归心收敛，随后冻结 b_hat 并锁定稳态 (cx, cy, W)；
 * - Stage 3：整电周期几何修正参考（消 1p/2p 干扰且保留编码器真实 p 阶）+ 整数圈取模无浮点漂移采样 8 圈。
 */
COMM_COLD CommissioningStepStatus Comm_StepCalibRotorLut(CommissioningRunner *runner,
                                                         const CommFastInput *in,
                                                         CommissioningDriveRequest *out_drive,
                                                         uint32_t *out_fault_bit)
{
    const float dt_s = in->dt_s;
    const float vbus_v = in->vbus_v;
    const SensorRaw *rotor_raw = in->rotor_raw;
    const CommissioningObserverView *obs = in->obs;
    if (rotor_raw == NULL || !rotor_raw->valid)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }
    if (obs == NULL)
    {
        goto fail_calib;
    }

    const MotorConfig *cfg = &runner->cfg_copy;
    uint32_t pp = cfg->electrical.pole_pairs > 0U ? cfg->electrical.pole_pairs : 1U;
    float pp_f = (float)pp;
    float i_cl_lim = fminf(fmaxf(runner->test_current_a * 2.0f, 2.5f), cfg->limits.current_limit_a);

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;

    if (runner->stage == 0U)
    {
        if (runner->stage_ticks == 0U)
        {
            float vbus_use = (vbus_v > 6.0f && vbus_v < 120.0f) ? vbus_v : 24.0f;
            float w_e_tgt =
                MathFast_Clamp((0.18f * vbus_use) / fmaxf(cfg->electrical.flux_wb, 0.002f),
                               160.0f,
                               420.0f);
            runner->rotor_we_tgt = MathFast_Clamp(w_e_tgt, 10.0f * pp_f, 35.0f * pp_f);
            runner->rotor_we_open = 0.0f;
            runner->angle_rad = 0.0f;
            runner->angle_sum_q15 = 0;
            out_drive->reset_observer = true;
        }
        const uint32_t align_ticks = 4000U; /* 0.20 s 软升流预对齐 */
        float ramp = fminf((float)(runner->stage_ticks + 1U) * 0.0004f, 1.0f);
        out_drive->elec_angle_q15 = 0U;
        out_drive->d_ref = runner->test_current_a * ramp;
        out_drive->q_ref = 0.0f;
        runner->prev_raw_q15 = rotor_raw->angle_q15;
        runner->progress_pct = (uint8_t)(++runner->stage_ticks >> 9U);
        if (runner->stage_ticks >= align_ticks)
        {
            out_drive->reset_observer = true;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
            runner->sample_count = 0U;
            runner->angle_sum_q15 = 0;
        }
        return COMM_STEP_RUNNING;
    }

    if (runner->stage == 1U)
    {
        float w_handoff = 0.50f * runner->rotor_we_tgt;
        runner->rotor_we_open =
            Comm_SlewToward(runner->rotor_we_open, w_handoff, (w_handoff * 2.2222222f) * dt_s);
        runner->angle_rad = MathFast_Wrap2Pi(runner->angle_rad + runner->rotor_we_open * dt_s);
        runner->angle_sum_q15 += (int16_t)(rotor_raw->angle_q15 - runner->prev_raw_q15);
        runner->prev_raw_q15 = rotor_raw->angle_q15;

        out_drive->run_observer = true;
        out_drive->freeze_observer_bias = true; /* 开环升速期冻结 b_hat，避免非零均值 I/F 电流污染偏置估计 */
        out_drive->elec_angle_q15 = (uint16_t)(runner->angle_rad * PLAT_RAD_TO_Q15);
        out_drive->d_ref = runner->test_current_a;
        out_drive->q_ref = 0.0f;
        uint32_t st1 = ++runner->stage_ticks;
        runner->progress_pct = (uint8_t)(8U + (st1 < 24576U ? (st1 >> 11U) : 12U));

        if (runner->rotor_we_open >= 0.98f * w_handoff && obs->valid &&
            obs->elec_vel_rad_s >= 0.70f * w_handoff)
        {
            if (++runner->sample_count >= 1000U) /* 50 ms 观测器速度锁定 */
            {
                if (runner->angle_sum_q15 > -512 && runner->angle_sum_q15 < 512)
                {
                    *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
                    return COMM_STEP_FAILED;
                }
                runner->detected_dir = (runner->angle_sum_q15 >= 0) ? 1 : -1;
                /* 无扰切入观测器坐标系：将开环 (Id, 0) 旋转换算至 (handoff_id, init_iq) */
                float s_d = 0.0f;
                float c_d = 1.0f;
                uint16_t dq15 =
                    (uint16_t)(MathFast_Wrap2Pi(runner->angle_rad - obs->elec_rad) * PLAT_RAD_TO_Q15);
                MathFast_SinCosQ15(dq15, &s_d, &c_d);
                runner->rotor_handoff_id_a = runner->test_current_a * c_d;
                runner->load_vel_integral =
                    MathFast_Clamp(runner->test_current_a * s_d, 0.0f, i_cl_lim);
                runner->rotor_speed_ref_m = obs->elec_vel_rad_s;
                runner->rotor_bias_frozen = false;
                runner->rotor_freeze_block = 0U;
                runner->stage = 2U;
                runner->stage_ticks = 0U;
                runner->sample_count = 0U;
            }
        }
        else
        {
            runner->sample_count = 0U;
        }
        if (st1 >= 40000U) /* 2.0 s 锁定超时 */
        {
            goto fail_calib;
        }
        return COMM_STEP_RUNNING;
    }

    /* Stage 2（稳速 + 直流偏置归心 + 冻结几何锁）与 Stage 3（1024 分箱全分辨率采集）共用闭环驱动 */
    float w_e_tgt = runner->rotor_we_tgt;
    if (!obs->valid || obs->elec_vel_rad_s < 0.25f * w_e_tgt)
    {
        goto fail_calib;
    }

    runner->rotor_speed_ref_m =
        Comm_SlewToward(runner->rotor_speed_ref_m, w_e_tgt, (w_e_tgt * 4.0f) * dt_s);
    float v_err = runner->rotor_speed_ref_m - obs->elec_vel_rad_s;
    runner->load_vel_integral = MathFast_Clamp(
        runner->load_vel_integral + runner->rotor_spd_ki * v_err * dt_s, -i_cl_lim, i_cl_lim);
    runner->rotor_handoff_id_a =
        Comm_SlewToward(runner->rotor_handoff_id_a, 0.0f, (runner->test_current_a * 6.6666667f) * dt_s);

    /* 换相直接用瞬时物理磁链角 obs->elec_rad（已由 b_hat 物理归心至 <2%），杜绝跨块延迟耦合；
     * 标定构表参考角采用 obs->elec_rad + obs->corr_delta_rad（圆心+椭圆白化）。 */
    out_drive->run_observer = true;
    out_drive->elec_angle_q15 = (uint16_t)(obs->elec_rad * PLAT_RAD_TO_Q15);
    out_drive->d_ref = runner->rotor_handoff_id_a;
    out_drive->q_ref =
        MathFast_Clamp(runner->rotor_spd_kp * v_err + runner->load_vel_integral, -i_cl_lim, i_cl_lim);

    uint16_t directed_q15 =
        (runner->detected_dir < 0) ? (uint16_t)(0U - rotor_raw->angle_q15) : rotor_raw->angle_q15;
    bool spd_ok = fabsf(obs->elec_vel_rad_s - w_e_tgt) <= 0.15f * w_e_tgt &&
                  fabsf(runner->rotor_speed_ref_m - w_e_tgt) <= 0.02f * w_e_tgt;
    /* 仅在稳速且 handoff_id 归零的 Stage 2 归心期放开 b_hat 适应，其余阶段一律冻结 */
    bool adapt_bias = (runner->stage == 2U && !runner->rotor_bias_frozen && spd_ok &&
                       runner->rotor_handoff_id_a == 0.0f);
    out_drive->freeze_observer_bias = !adapt_bias;

    if (runner->stage == 2U)
    {
        uint32_t st2 = ++runner->stage_ticks;
        runner->progress_pct = (uint8_t)(20U + (st2 < 30720U ? (st2 >> 11U) : 15U));
        if (!runner->rotor_bias_frozen)
        {
            if (adapt_bias && obs->geom_valid && obs->geom_blocks >= 1U &&
                (obs->center_norm < 0.03f || obs->geom_blocks >= 8U))
            {
                runner->rotor_bias_frozen = true;
                runner->rotor_freeze_block = obs->geom_blocks;
                out_drive->freeze_observer_bias = true;
            }
        }
        else if (spd_ok && obs->geom_valid &&
                 (uint16_t)(obs->geom_blocks - runner->rotor_freeze_block) >= 1U)
        {
            /* 冻结偏置后已完成 1 个完整 8 电周期几何锁定块，正式锚定参考起点进入采样 */
            runner->rotor_obs_epoch = obs->epoch;
            runner->rotor_start_turns = obs->elec_turns;
            runner->rotor_start_theta_rad = obs->elec_rad + obs->corr_delta_rad;
            runner->angle_anchor_q15 = directed_q15;
            runner->prev_raw_q15 = directed_q15;
            runner->angle_sum_q15 = 0;
            runner->stage = 3U;
            runner->stage_ticks = 0U;
            return COMM_STEP_RUNNING;
        }
        if (st2 >= 70000U) /* 3.5 s 稳速/归心超时 */
        {
            goto fail_calib;
        }
        return COMM_STEP_RUNNING;
    }

    /* Stage 3：全分辨率 1024 分箱采样（采满 8 整机械圈，任一拍观测器复位或几何退化立即中止） */
    const uint32_t target_turns = 8U;
    if (!obs->geom_valid || obs->epoch != runner->rotor_obs_epoch)
    {
        goto fail_calib;
    }

    runner->angle_sum_q15 += (int16_t)(directed_q15 - runner->prev_raw_q15);
    runner->prev_raw_q15 = directed_q15;
    if (runner->angle_sum_q15 < -65536)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    int32_t d_turns = obs->elec_turns - runner->rotor_start_turns;
    if (spd_ok)
    {
        float rem_elec = (float)(d_turns % (int32_t)pp) * PLAT_TWO_PI +
                         (obs->elec_rad + obs->corr_delta_rad - runner->rotor_start_theta_rad);
        uint16_t ref_q15 =
            (uint16_t)((int32_t)runner->angle_anchor_q15 + Comm_RoundI32((rem_elec * PLAT_RAD_TO_Q15) / pp_f));
        int32_t err_q15 = (int16_t)(directed_q15 - ref_q15);
        uint32_t bin = (uint32_t)((uint16_t)(directed_q15 + 32U) >> 6U);
        uint16_t cnt = runner->scratch->rotor_ws.bins.samples[bin];
        if (cnt > 0U)
        {
            int32_t avg = runner->scratch->rotor_ws.error_sum[bin] / (int32_t)cnt;
            err_q15 = avg + (int16_t)(uint16_t)((uint32_t)err_q15 - (uint32_t)avg);
        }
        runner->scratch->rotor_ws.error_sum[bin] += err_q15;
        runner->scratch->rotor_ws.bins.samples[bin] = (uint16_t)(cnt + 1U);
    }

    int32_t clamped_travel = runner->angle_sum_q15 > 0 ? runner->angle_sum_q15 : 0;
    runner->progress_pct = (uint8_t)(35U + ((uint32_t)clamped_travel >> 13U));

    if (runner->angle_sum_q15 >= (int32_t)(target_turns * 65536U))
    {
        /* 校验整圈电周期一致性：丢失/多计电周期拒绝写表 */
        int32_t exp_turns = (int32_t)(target_turns * pp);
        if (d_turns < exp_turns - 1 || d_turns > exp_turns + 1)
        {
            goto fail_calib;
        }
        runner->completed_task = COMM_TASK_CALIB_ROTOR_LUT;
        runner->active_task = COMM_TASK_NONE;
        runner->needs_observer = false;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        out_drive->run_observer = false;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    if (++runner->stage_ticks >= 160000U) /* 8.0 s 采样超时 */
    {
        goto fail_calib;
    }
    return COMM_STEP_RUNNING;

fail_calib:
    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
    return COMM_STEP_FAILED;
}

#if CFG_ENABLE_SENSOR_LINEAR_HALL
/* 输出轴双编双向联标（CW/CCW 各预转 1.8 rad 越过迟滞过渡区，再各采 1.05 圈 256 点中心平均，0 额外 RAM） */
COMM_COLD CommissioningStepStatus Comm_StepCalibDualOutput(CommissioningRunner *runner,
                                                           const CommFastInput *in,
                                                           CommissioningDriveRequest *out_drive,
                                                           uint32_t *out_fault_bit)
{
    const float dt_s = in->dt_s;
    const SensorRaw *rotor_raw = in->rotor_raw;
    const SensorRaw *output_raw = in->output_raw;
    const AxisFeedback *fb = in->fb;
    if (rotor_raw == NULL || !rotor_raw->valid || fb == NULL)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }
    if (output_raw == NULL || !output_raw->valid || output_raw->kind != SENSOR_KIND_LINEAR_HALL)
    {
        *out_fault_bit = FAULT_BIT_OUTPUT_SENSOR;
        return COMM_STEP_FAILED;
    }

    float g = runner->load_copy.transmission.trans_ratio_rad_per_unit;
    float g_safe = g >= 1.0f ? g : 1.0f;
    float v_mag = fminf(1.5f, 40.0f / g_safe);
    bool is_ccw = (runner->stage >= 2U);
    Comm_DriveOutputVelPi(runner, is_ccw ? -v_mag : v_mag, fb->joint_vel_rad_s, dt_s, out_drive);

    const float preload_rotor_rad = 1.8f * g_safe; /* 输出轴预转 ~103°，充分跨越齿隙与大转角迟滞过渡区 */
    const uint32_t min_warmup_ticks = 4000U;       /* 至少 200 ms 稳速 */

    if (runner->stage == 0U || runner->stage == 2U)
    {
        if (runner->stage_ticks == 0U)
        {
            runner->dual_stage_start_rad = fb->rotor_pos_rad;
        }
        runner->stage_ticks++;
        float moved = fabsf(fb->rotor_pos_rad - runner->dual_stage_start_rad);
        float frac = MathFast_Clamp(moved / fmaxf(preload_rotor_rad, 0.5f), 0.0f, 1.0f);
        uint32_t base_pct = (runner->stage == 0U) ? 0U : 50U;
        runner->progress_pct = (uint8_t)(base_pct + (uint32_t)(frac * 8.0f));

        if (moved >= preload_rotor_rad && runner->stage_ticks >= min_warmup_ticks)
        {
            if (runner->stage == 0U)
            {
                runner->dual_start_rotor_rad = fb->rotor_pos_rad;
                runner->dual_start_rotor_q15 =
                    (uint16_t)(MathFast_Wrap2Pi(fb->rotor_pos_rad) * PLAT_RAD_TO_Q15);
                runner->dual_sample_idx = 0U;
            }
            runner->dual_stage_start_rad = fb->rotor_pos_rad;
            runner->dual_sin_sum = 0U;
            runner->dual_cos_sum = 0U;
            runner->dual_motor_sum = 0;
            runner->dual_bucket_cnt = 0U;
            runner->stage = (runner->stage == 0U) ? 1U : 3U;
            runner->stage_ticks = 0U;
        }
        if (runner->stage_ticks > 200000U)
        {
            *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
            return COMM_STEP_FAILED;
        }
        return COMM_STEP_RUNNING;
    }

    int32_t rel_from_origin_q15 =
        Comm_RoundI32((fb->rotor_pos_rad - runner->dual_start_rotor_rad) * PLAT_RAD_TO_Q15);
    runner->dual_sin_sum += (uint32_t)output_raw->sin_raw;
    runner->dual_cos_sum += (uint32_t)output_raw->cos_raw;
    runner->dual_motor_sum += (int64_t)rel_from_origin_q15;
    runner->dual_bucket_cnt++;

    /* 单向扫 1.05 圈均匀分 256 桶，CW 填 [0..255]、CCW 填 [256..511] */
    uint16_t half_start = is_ccw ? COMM_DUAL_HALF_SAMPLES : 0U;
    uint16_t local_idx = (uint16_t)(runner->dual_sample_idx - half_start);
    float total_stage_rad = g_safe * PLAT_TWO_PI * 1.05f;
    float abs_stage_moved = fabsf(fb->rotor_pos_rad - runner->dual_stage_start_rad);
    float target_moved =
        ((float)(local_idx + 1U) * total_stage_rad) / (float)COMM_DUAL_HALF_SAMPLES;

    if (abs_stage_moved >= target_moved && runner->dual_bucket_cnt > 0U)
    {
        uint32_t n = runner->dual_bucket_cnt;
        DualCalibSample *dst = &runner->scratch->dual_ws.samples[runner->dual_sample_idx];
        dst->motor_rel_q15 = (int32_t)(runner->dual_motor_sum / (int64_t)n);
        dst->sin_raw = (uint16_t)((runner->dual_sin_sum + (n >> 1U)) / n);
        dst->cos_raw = (uint16_t)((runner->dual_cos_sum + (n >> 1U)) / n);
        runner->dual_sin_sum = 0U;
        runner->dual_cos_sum = 0U;
        runner->dual_motor_sum = 0;
        runner->dual_bucket_cnt = 0U;
        runner->dual_sample_idx++;
        local_idx++;
    }

    runner->stage_ticks++;
    uint32_t base_pct = is_ccw ? 58U : 8U;
    runner->progress_pct =
        (uint8_t)(base_pct + ((uint32_t)local_idx * 42U) / COMM_DUAL_HALF_SAMPLES);

    if (!is_ccw && runner->dual_sample_idx >= COMM_DUAL_HALF_SAMPLES)
    {
        runner->load_vel_integral = 0.0f;
        runner->stage = 2U;
        runner->stage_ticks = 0U;
        return COMM_STEP_RUNNING;
    }
    if (is_ccw && runner->dual_sample_idx >= COMM_DUAL_SAMPLES)
    {
        runner->completed_task = COMM_TASK_CALIB_DUAL_OUTPUT;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    if (runner->stage_ticks > 600000U) /* 单向 30 s 超时保护防堵转 */
    {
        *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
        return COMM_STEP_FAILED;
    }
    return COMM_STEP_RUNNING;
}
#endif

/*
 * 正反各 2 圈慢速高刚度闭环齿槽转矩标定（0.25 rev/s，512 点转子机械角分箱）：
 * - Stage 0 (0.4s 正转预启) -> Stage 1 (8.0s 正转 2 圈) -> Stage 2 (0.3s 折返稳停)
 *   -> Stage 3 (0.4s 反转预启) -> Stage 4 (8.0s 反转 2 圈)；
 * - 2 圈平均抑制随机噪底与减速机非整周期毛刺，正反转均值彻底抵消库仑与粘性摩擦。
 */
COMM_COLD CommissioningStepStatus Comm_StepCalibCogging(CommissioningRunner *runner,
                                                        const CommFastInput *in,
                                                        CommissioningDriveRequest *out_drive,
                                                        uint32_t *out_fault_bit)
{
    const float dt_s = in->dt_s;
    const float iq_a = in->iq_a;
    const AxisFeedback *fb = in->fb;
    if (fb == NULL || (fb->health_flags & SENSOR_HEALTH_ROTOR_ONLINE) == 0U ||
        fb->active_source == SENSOR_KIND_FLUX_OBSERVER)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    const float omega_cal = PLAT_TWO_PI * 0.25f; /* 0.25 rev/s -> 8.0 s 完整 2 圈 (24槽=6.0 Hz) */
    const uint32_t lead_ticks = 8000U;           /* 0.40 s 消除静摩擦起动瞬态 */
    const uint32_t sweep_ticks = 160000U;        /* 8.00 s 精确 2 圈，每分箱 ~156 样本 < 255 */
    const uint32_t turn_ticks = 6000U;           /* 0.30 s 折返稳停 */

    if (runner->stage == 0U && runner->stage_ticks == 0U)
    {
        runner->angle_rad = fb->rotor_pos_rad;
        runner->load_vel_integral = 0.0f;
    }

    float vel_ref = 0.0f;
    if (runner->stage == 0U || runner->stage == 1U)
    {
        vel_ref = omega_cal;
    }
    else if (runner->stage == 3U || runner->stage == 4U)
    {
        vel_ref = -omega_cal;
    }
    runner->angle_rad += vel_ref * dt_s;

    const MotorConfig *cfg = &runner->cfg_copy;
    float kp_i = runner->cog_kp_i;
    float kd_i = runner->cog_kd_i;
    float ki_i = 2.0f * kp_i;
    float i_lim = fminf(cfg->limits.current_limit_a, 6.0f);

    float pos_err = runner->angle_rad - fb->rotor_pos_rad;
    if (fabsf(pos_err) > 0.50f) /* 位置跟随误差 >28° 判为堵转/失步，立即安全终止 */
    {
        *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
        return COMM_STEP_FAILED;
    }
    float vel_err = vel_ref - fb->rotor_vel_rad_s;
    runner->load_vel_integral =
        MathFast_Clamp(runner->load_vel_integral + ki_i * pos_err * dt_s, -i_lim, i_lim);

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = false;
    out_drive->d_ref = 0.0f;
    out_drive->q_ref =
        MathFast_Clamp(kp_i * pos_err + kd_i * vel_err + runner->load_vel_integral, -i_lim, i_lim);

    /* 每 2 拍（10 kHz）采样一次，每分箱 ~98 点 < 255；+64 Q15 中心对齐查表节点消除半箱相移 */
    if ((runner->stage == 1U || runner->stage == 4U) && ((runner->stage_ticks & 1U) == 0U))
    {
        uint32_t bin = (uint32_t)((uint16_t)(fb->rotor_mech_q15 + 64U) >> 7U);
        int32_t iq_ma = Comm_RoundI32(iq_a * 1000.0f);
        if (runner->stage == 1U)
        {
            if (runner->scratch->cog_ws.fwd_cnt[bin] < 255U)
            {
                runner->scratch->cog_ws.fwd_sum[bin] += iq_ma;
                runner->scratch->cog_ws.fwd_cnt[bin]++;
            }
        }
        else if (runner->scratch->cog_ws.rev_cnt[bin] < 255U)
        {
            runner->scratch->cog_ws.rev_sum[bin] += iq_ma;
            runner->scratch->cog_ws.rev_cnt[bin]++;
        }
    }

    runner->stage_ticks++;
    uint32_t stage_len = (runner->stage == 1U || runner->stage == 4U)
                             ? sweep_ticks
                             : (runner->stage == 2U ? turn_ticks : lead_ticks);
    if (runner->stage == 0U)
    {
        runner->progress_pct = (uint8_t)((runner->stage_ticks * 4U) / lead_ticks);
    }
    else if (runner->stage == 1U)
    {
        runner->progress_pct = (uint8_t)(4U + (runner->stage_ticks * 44U) / sweep_ticks);
    }
    else if (runner->stage == 2U || runner->stage == 3U)
    {
        runner->progress_pct = 50U;
    }
    else
    {
        runner->progress_pct = (uint8_t)(52U + (runner->stage_ticks * 48U) / sweep_ticks);
    }

    if (runner->stage_ticks >= stage_len)
    {
        runner->stage_ticks = 0U;
        if (runner->stage < 4U)
        {
            runner->stage++;
            return COMM_STEP_RUNNING;
        }
        runner->completed_task = COMM_TASK_CALIB_COGGING;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    return COMM_STEP_RUNNING;
}

COMM_COLD bool Comm_FinalizeRotorLut(CommissioningRunner *runner)
{
    int32_t *sum_buf = runner->scratch->rotor_ws.error_sum;
    uint16_t *cnt_buf = runner->scratch->rotor_ws.bins.samples;
    int16_t *lut_out = runner->scratch->rotor_ws.bins.lut_out;
    uint32_t valid_bins = 0U;
    int32_t prev_q15 = 0;
    int32_t total_q15 = 0;

    /* Pass 1：逐分箱求均值并沿圆周连续展开至 error_sum[]，不削去编码器真实 p 阶及高阶非线性 */
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        uint16_t cnt = cnt_buf[i];
        if (cnt > 0U)
        {
            int32_t corr = Comm_RoundI32((float)sum_buf[i] / (float)cnt);
            if (valid_bins > 0U)
            {
                corr = prev_q15 + (int16_t)(uint16_t)((uint32_t)corr - (uint32_t)prev_q15);
            }
            sum_buf[i] = corr;
            prev_q15 = corr;
            total_q15 += corr;
            valid_bins++;
        }
        else
        {
            sum_buf[i] = INT32_MIN;
        }
    }
    if (valid_bins < (COMM_LUT_OUTPUT_LEN - 16U))
    {
        return false;
    }

    int32_t mean_i = Comm_RoundI32((float)total_q15 / (float)valid_bins);
    /* Pass 2：零星缺失分箱邻域填补、去均值并放大至 Q4 (×16) 供无截断圆周高斯去噪 */
    const uint32_t mask = COMM_LUT_OUTPUT_LEN - 1U;
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        int32_t val = sum_buf[i];
        if (val == INT32_MIN)
        {
            for (uint32_t d = 1U; d < COMM_LUT_OUTPUT_LEN; ++d)
            {
                int32_t cand = sum_buf[(i + d) & mask];
                if (cand != INT32_MIN)
                {
                    val = cand;
                    break;
                }
            }
        }
        int32_t centered = val - mean_i;
        if (centered < -8192 || centered > 8192)
        {
            return false;
        }
        sum_buf[i] = centered << 4;
    }
    /* 6 遍 Q4 [1,2,1]/4 圆周微平滑（σ≈1.7 bin）：滤除高频分箱采样噪防 600 Hz PLL 微分放大，
     * 同时保留 98.9% 的 14 阶与 97.5% 的 21 阶编码器真实非线性。 */
    for (uint32_t pass = 0U; pass < 6U; ++pass)
    {
        int32_t first = sum_buf[0];
        int32_t prev = sum_buf[COMM_LUT_OUTPUT_LEN - 1U];
        for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
        {
            int32_t curr = sum_buf[i];
            int32_t next = (i + 1U < COMM_LUT_OUTPUT_LEN) ? sum_buf[i + 1U] : first;
            sum_buf[i] = (prev + 2 * curr + next + 2) >> 2;
            prev = curr;
        }
    }
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        lut_out[i] = (int16_t)((sum_buf[i] + 8) >> 4);
    }

    /* 由精确恒等式 z_e = (start_q15 + mean_err) * p - theta_corr(t0) 一步解算无静摩擦电零位 */
    uint16_t true_start_mech = (uint16_t)((int32_t)runner->angle_anchor_q15 + mean_i);
    uint16_t start_elec_q15 =
        (uint16_t)(MathFast_Wrap2Pi(runner->rotor_start_theta_rad) * PLAT_RAD_TO_Q15 + 0.5f);
    uint32_t pp =
        runner->cfg_copy.electrical.pole_pairs > 0U ? runner->cfg_copy.electrical.pole_pairs : 1U;
    runner->result.elec_zero_q15 =
        (uint16_t)((uint32_t)true_start_mech * pp - (uint32_t)start_elec_q15);
    runner->result.rotor_direction = runner->detected_dir;
    runner->result.has_elec_zero = true;
    runner->result.has_rotor_lut = true;
    runner->result.rotor_lut_ptr = lut_out;
    runner->result.rotor_lut_count = COMM_LUT_OUTPUT_LEN;
    return true;
}

#if CFG_ENABLE_SENSOR_LINEAR_HALL
typedef struct
{
    float sin_off;
    float cos_off;
    float sin_amp;
    float cos_amp;
    bool inverted;
    int8_t dir;
    float g;
} DualHallParams;

static COMM_COLD float hall_raw_rad_from_sample(const DualCalibSample *smp,
                                      const DualHallParams *hp,
                                      bool use_invert)
{
    float s = MathFast_Clamp(((float)smp->sin_raw - hp->sin_off) / hp->sin_amp, -1.0f, 1.0f);
    float c = MathFast_Clamp(((float)smp->cos_raw - hp->cos_off) / hp->cos_amp, -1.0f, 1.0f);
    float a = MathFast_Atan2(s, c);
    return MathFast_Wrap2Pi((use_invert && hp->inverted) ? -a : a);
}

/*
 * 将 1.05 圈采样重采样到 1024 点均匀霍尔 LUT：
 * - blend_overlap=false（首遍）：测量重叠区 1 圈闭合漂移 closure_sum/cnt；
 * - blend_overlap=true （二遍）：扣除线性闭合漂移并在重叠区做线性渐融，彻底消除接缝台阶。
 */
static bool dual_resample_lut(const DualCalibSample *samples,
                              uint32_t sample_count,
                              const DualHallParams *hp,
                              bool blend_overlap,
                              float closure_rad,
                              float travel_sign,
                              float overlap_span,
                              int16_t *lut_out,
                              uint8_t covered[COMM_LUT_OUTPUT_LEN / 8U],
                              uint32_t *out_cov_cnt,
                              int64_t *out_closure_sum,
                              uint32_t *out_closure_cnt,
                              float *out_unwrapped_end)
{
    uint8_t overlap_seen[COMM_LUT_OUTPUT_LEN / 8U];
    memset(covered, 0, COMM_LUT_OUTPUT_LEN / 8U);
    memset(overlap_seen, 0, sizeof(overlap_seen));
    memset(lut_out, 0, COMM_LUT_OUTPUT_LEN * sizeof(int16_t));

    const float step = PLAT_TWO_PI / (float)COMM_LUT_OUTPUT_LEN;
    uint32_t cov_cnt = 0U;
    int64_t closure_sum = 0;
    uint32_t closure_cnt = 0U;

    float h0 = hall_raw_rad_from_sample(&samples[0], hp, true);
    float prev_h = h0;
    float prev_unwrapped = h0;
    float prev_err = 0.0f;

    for (uint32_t k = 1U; k < sample_count; ++k)
    {
        float h = hall_raw_rad_from_sample(&samples[k], hp, true);
        float unwrapped = prev_unwrapped + MathFast_WrapPi(h - prev_h);
        float ref = (float)hp->dir * (float)(samples[k].motor_rel_q15 - samples[0].motor_rel_q15) *
                    PLAT_Q15_TO_RAD / hp->g;
        float err = ref - (unwrapped - h0);
        if (blend_overlap)
        {
            err -= closure_rad * (travel_sign * (unwrapped - h0) / PLAT_TWO_PI);
        }

        if (fabsf(unwrapped - prev_unwrapped) > 1e-6f)
        {
            int b_lo = (int)ceilf(fminf(prev_unwrapped, unwrapped) / step);
            int b_hi = (int)floorf(fmaxf(prev_unwrapped, unwrapped) / step);
            for (int b = b_lo; b <= b_hi; ++b)
            {
                uint32_t idx = (uint32_t)b & (COMM_LUT_OUTPUT_LEN - 1U);
                uint8_t bit = (uint8_t)(1U << (idx & 7U));
                float u_b = (float)b * step;
                float frac = (u_b - prev_unwrapped) / (unwrapped - prev_unwrapped);
                int32_t corr = Comm_RoundI32((prev_err + frac * (err - prev_err)) * PLAT_RAD_TO_Q15);
                if (corr < INT16_MIN || corr > INT16_MAX)
                {
                    return false;
                }
                if ((covered[idx >> 3U] & bit) == 0U)
                {
                    lut_out[idx] = (int16_t)corr;
                    covered[idx >> 3U] |= bit;
                    cov_cnt++;
                }
                else if ((overlap_seen[idx >> 3U] & bit) == 0U && fabsf(u_b - h0) > PLAT_PI)
                {
                    if (!blend_overlap)
                    {
                        closure_sum += (int64_t)(corr - (int32_t)lut_out[idx]);
                        closure_cnt++;
                    }
                    else
                    {
                        float u_rel = travel_sign * (u_b - h0);
                        float t = MathFast_Clamp((u_rel - PLAT_TWO_PI) / overlap_span, 0.0f, 1.0f);
                        lut_out[idx] =
                            (int16_t)Comm_RoundI32((1.0f - t) * (float)corr + t * (float)lut_out[idx]);
                    }
                    overlap_seen[idx >> 3U] |= bit;
                }
            }
        }
        prev_h = h;
        prev_unwrapped = unwrapped;
        prev_err = err;
    }

    *out_cov_cnt = cov_cnt;
    if (out_closure_sum != NULL)
    {
        *out_closure_sum = closure_sum;
    }
    if (out_closure_cnt != NULL)
    {
        *out_closure_cnt = closure_cnt;
    }
    if (out_unwrapped_end != NULL)
    {
        *out_unwrapped_end = prev_unwrapped;
    }
    return true;
}

static COMM_COLD bool build_one_dir_dual_lut(const DualCalibSample *samples,
                                   uint32_t sample_count,
                                   uint16_t start_rotor_q15,
                                   const DualHallParams *hp,
                                   int16_t *lut_out,
                                   float *out_phi_rad)
{
    uint8_t covered[COMM_LUT_OUTPUT_LEN / 8U];
    uint32_t cov_cnt = 0U;
    int64_t closure_sum = 0;
    uint32_t closure_cnt = 0U;
    float unwrapped_end = 0.0f;
    if (!dual_resample_lut(samples,
                           sample_count,
                           hp,
                           false,
                           0.0f,
                           1.0f,
                           1.0f,
                           lut_out,
                           covered,
                           &cov_cnt,
                           &closure_sum,
                           &closure_cnt,
                           &unwrapped_end))
    {
        return false;
    }
    float h0 = hall_raw_rad_from_sample(&samples[0], hp, true);
    float travel_sign = (unwrapped_end >= h0) ? 1.0f : -1.0f;
    float overlap_span = fmaxf(fabsf(unwrapped_end - h0) - PLAT_TWO_PI,
                               PLAT_TWO_PI / (float)COMM_LUT_OUTPUT_LEN);
    float closure_rad =
        (closure_cnt > 0U) ? (((float)closure_sum / (float)closure_cnt) * PLAT_Q15_TO_RAD) : 0.0f;
    if (!dual_resample_lut(samples,
                           sample_count,
                           hp,
                           true,
                           closure_rad,
                           travel_sign,
                           overlap_span,
                           lut_out,
                           covered,
                           &cov_cnt,
                           NULL,
                           NULL,
                           NULL) ||
        cov_cnt < (COMM_LUT_OUTPUT_LEN - 32U))
    {
        return false;
    }

    int32_t sum_lut = 0;
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        if ((covered[i >> 3U] & (uint8_t)(1U << (i & 7U))) == 0U)
        {
            for (uint32_t d = 1U; d < COMM_LUT_OUTPUT_LEN; ++d)
            {
                uint32_t j = (i + d) & (COMM_LUT_OUTPUT_LEN - 1U);
                if ((covered[j >> 3U] & (uint8_t)(1U << (j & 7U))) != 0U)
                {
                    lut_out[i] = lut_out[j];
                    break;
                }
            }
        }
        sum_lut += (int32_t)lut_out[i];
    }
    int32_t mean_lut = Comm_RoundI32((float)sum_lut / (float)COMM_LUT_OUTPUT_LEN);
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        int32_t v = (int32_t)lut_out[i] - mean_lut;
        if (v < INT16_MIN || v > INT16_MAX)
        {
            return false;
        }
        lut_out[i] = (int16_t)v;
    }

    float sum_sin = 0.0f;
    float sum_cos = 0.0f;
    for (uint32_t k = 0U; k < sample_count; ++k)
    {
        float raw_h = hall_raw_rad_from_sample(&samples[k], hp, true);
        uint16_t q15 = (uint16_t)(raw_h * PLAT_RAD_TO_Q15);
        uint32_t scaled = (uint32_t)q15 * COMM_LUT_OUTPUT_LEN;
        uint32_t i0 = scaled >> 16U;
        uint32_t i1 = (i0 + 1U) & (COMM_LUT_OUTPUT_LEN - 1U);
        uint32_t frac = scaled & 0xFFFFU;
        int32_t corr = lut_out[i0] + (((int32_t)(lut_out[i1] - lut_out[i0]) * (int32_t)frac) >> 16);
        float corr_h = (float)(uint16_t)((int32_t)q15 + corr) * PLAT_Q15_TO_RAD;
        uint16_t m_q15 = (uint16_t)((int32_t)start_rotor_q15 + samples[k].motor_rel_q15);
        float m_rad = (float)m_q15 * PLAT_Q15_TO_RAD;
        float phi = MathFast_Wrap2Pi(m_rad - (float)hp->dir * hp->g * corr_h);
        float s_phi = 0.0f;
        float c_phi = 1.0f;
        MathFast_SinCosQ15((uint16_t)(phi * PLAT_RAD_TO_Q15), &s_phi, &c_phi);
        sum_sin += s_phi;
        sum_cos += c_phi;
    }
    float coherence = sqrtf(sum_sin * sum_sin + sum_cos * sum_cos) / (float)sample_count;
    if (!isfinite(coherence) || coherence < 0.70f)
    {
        return false;
    }
    *out_phi_rad = MathFast_Wrap2Pi(MathFast_Atan2(sum_sin, sum_cos));
    return true;
}

COMM_COLD bool Comm_FinalizeDualOutput(CommissioningRunner *runner)
{
    const DualCalibSample *samples = runner->scratch->dual_ws.samples;
    const DualCalibSample *cw_samples = &samples[0];
    const DualCalibSample *ccw_samples = &samples[COMM_DUAL_HALF_SAMPLES];
    int16_t *lut_out = runner->scratch->dual_ws.lut_out;
    DualHallParams hp;
    memset(&hp, 0, sizeof(hp));
    hp.g = runner->load_copy.transmission.trans_ratio_rad_per_unit;
    hp.dir = runner->load_copy.transmission.output_direction == -1 ? -1 : 1;

    /* Pass 0: 跨 CW+CCW 全部 512 点提取双向中心对称的霍尔零偏与幅值 */
    uint16_t sin_min = 4095U;
    uint16_t sin_max = 0U;
    uint16_t cos_min = 4095U;
    uint16_t cos_max = 0U;
    for (uint32_t k = 0U; k < COMM_DUAL_SAMPLES; ++k)
    {
        if (samples[k].sin_raw < sin_min)
        {
            sin_min = samples[k].sin_raw;
        }
        if (samples[k].sin_raw > sin_max)
        {
            sin_max = samples[k].sin_raw;
        }
        if (samples[k].cos_raw < cos_min)
        {
            cos_min = samples[k].cos_raw;
        }
        if (samples[k].cos_raw > cos_max)
        {
            cos_max = samples[k].cos_raw;
        }
    }
    hp.sin_amp = 0.5f * (float)(sin_max - sin_min);
    hp.cos_amp = 0.5f * (float)(cos_max - cos_min);
    if (sin_min <= 10U || sin_max >= 4085U || cos_min <= 10U || cos_max >= 4085U ||
        hp.sin_amp < 300.0f || hp.cos_amp < 300.0f || hp.g < 1.0f)
    {
        return false;
    }
    hp.sin_off = 0.5f * (float)(sin_max + sin_min);
    hp.cos_off = 0.5f * (float)(cos_max + cos_min);

    /* Pass 1: 共用逻辑校验 CW/CCW 两圈行程、减速比与霍尔极性一致性 */
    const DualCalibSample *halves[2] = {cw_samples, ccw_samples};
    float motor_tr[2] = {0.0f, 0.0f};
    bool inv_dir[2] = {false, false};
    for (unsigned h = 0U; h < 2U; ++h)
    {
        const DualCalibSample *s = halves[h];
        motor_tr[h] =
            (float)(s[COMM_DUAL_HALF_SAMPLES - 1U].motor_rel_q15 - s[0].motor_rel_q15) *
            PLAT_Q15_TO_RAD;
        float hall_tr = 0.0f;
        float prev_h = hall_raw_rad_from_sample(&s[0], &hp, false);
        for (uint32_t k = 1U; k < COMM_DUAL_HALF_SAMPLES; ++k)
        {
            float cur = hall_raw_rad_from_sample(&s[k], &hp, false);
            hall_tr += MathFast_WrapPi(cur - prev_h);
            prev_h = cur;
        }
        inv_dir[h] = (hall_tr * ((float)hp.dir * motor_tr[h])) < 0.0f;
        if (fabsf(hall_tr) < 6.0f || fabsf(fabsf(hall_tr) - fabsf(motor_tr[h]) / hp.g) > 0.25f)
        {
            return false;
        }
    }
    if (inv_dir[0] != inv_dir[1] || (motor_tr[0] * motor_tr[1]) >= 0.0f)
    {
        return false;
    }
    hp.inverted = inv_dir[0];

    /* Pass 2: 先建 CW LUT 与相位 phi_cw，复用已用完的 cw_samples[0..255] 槽 (2048 B) 零 RAM 暂存 */
    float phi_cw = 0.0f;
    if (!build_one_dir_dual_lut(
            cw_samples, COMM_DUAL_HALF_SAMPLES, runner->dual_start_rotor_q15, &hp, lut_out, &phi_cw))
    {
        return false;
    }
    int16_t *lut_cw_tmp = (int16_t *)runner->scratch->raw_bytes;
    memcpy(lut_cw_tmp, lut_out, COMM_LUT_OUTPUT_LEN * sizeof(int16_t));

    /* Pass 3: 再建 CCW LUT 与相位 phi_ccw，双向中心平均抵消单边磁滞/游隙偏置 */
    float phi_ccw = 0.0f;
    if (!build_one_dir_dual_lut(ccw_samples,
                                COMM_DUAL_HALF_SAMPLES,
                                runner->dual_start_rotor_q15,
                                &hp,
                                lut_out,
                                &phi_ccw))
    {
        return false;
    }

    float d_phi = MathFast_WrapPi(phi_ccw - phi_cw);
    if (fabsf(d_phi) >= 0.85f * PLAT_PI)
    {
        return false;
    }
    float phase_mid = MathFast_Wrap2Pi(phi_cw + 0.5f * d_phi);
    float dc_hyst_rad = ((float)hp.dir * d_phi) / hp.g;
    float max_hyst_rad = 0.0f;
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        int32_t c_cw = (int32_t)lut_cw_tmp[i];
        int32_t c_ccw = (int32_t)lut_out[i];
        float hyst_i = fabsf((float)(c_ccw - c_cw) * PLAT_Q15_TO_RAD - dc_hyst_rad);
        if (hyst_i > max_hyst_rad)
        {
            max_hyst_rad = hyst_i;
        }
        /* 两单向 LUT 均已零均值且合法 int16，直接取算术中点即可保证零均值与无溢出 */
        lut_out[i] = (int16_t)((c_cw + c_ccw) >> 1);
    }
    Comm_SmoothCircularLut(lut_out, COMM_LUT_OUTPUT_LEN);
    Comm_SmoothCircularLut(lut_out, COMM_LUT_OUTPUT_LEN);

    runner->result.has_dual_output = true;
    runner->result.hall_sin_offset = hp.sin_off;
    runner->result.hall_cos_offset = hp.cos_off;
    runner->result.hall_sin_amp = hp.sin_amp;
    runner->result.hall_cos_amp = hp.cos_amp;
    runner->result.hall_inverted = hp.inverted;
    runner->result.dual_phase_offset_rad = phase_mid;
    runner->result.dual_hysteresis_rad = max_hyst_rad;
    runner->result.output_direction = hp.dir;
    runner->result.output_lut_ptr = lut_out;
    runner->result.output_lut_count = COMM_LUT_OUTPUT_LEN;
    return true;
}
#endif

COMM_COLD bool Comm_FinalizeCoggingLut(CommissioningRunner *runner)
{
    const int32_t *fwd_sum = runner->scratch->cog_ws.fwd_sum;
    const int32_t *rev_sum = runner->scratch->cog_ws.rev_sum;
    const uint8_t *fwd_cnt = runner->scratch->cog_ws.fwd_cnt;
    const uint8_t *rev_cnt = runner->scratch->cog_ws.rev_cnt;
    int16_t *lut_out = runner->scratch->cog_ws.lut_out;

    uint32_t valid_bins = 0U;
    float mean_sum = 0.0f;
    for (uint32_t i = 0U; i < COMM_COGGING_BINS; ++i)
    {
        if (fwd_cnt[i] > 0U && rev_cnt[i] > 0U)
        {
            float avg_ma = 0.5f * ((float)fwd_sum[i] / (float)fwd_cnt[i] +
                                   (float)rev_sum[i] / (float)rev_cnt[i]);
            int32_t q = Comm_RoundI32(avg_ma);
            if (q <= INT16_MIN || q > INT16_MAX)
            {
                return false;
            }
            lut_out[i] = (int16_t)q;
            mean_sum += avg_ma;
            valid_bins++;
        }
        else
        {
            lut_out[i] = INT16_MIN;
        }
    }
    if (valid_bins < (COMM_COGGING_BINS - 16U))
    {
        return false;
    }

    int32_t mean_i = Comm_RoundI32(mean_sum / (float)valid_bins);
    int32_t max_allowed_ma =
        Comm_RoundI32(fminf(runner->cfg_copy.limits.current_limit_a, 15.0f) * 800.0f);
    if (!Comm_FillAndZeroMeanI16(lut_out, COMM_COGGING_BINS, mean_i, max_allowed_ma))
    {
        return false;
    }
    /* 单遍 3 点圆周平滑：抑制分箱量化抖动，对 24 槽齿槽基波保留 97.8% 幅值且零相移 */
    Comm_SmoothCircularLut(lut_out, COMM_COGGING_BINS);

    runner->result.has_cogging_lut = true;
    runner->result.cogging_lut_ptr = lut_out;
    runner->result.cogging_lut_count = COMM_COGGING_BINS;
    return true;
}


/*
 * 首板安全自检（Bring-up Self-Test，AT32/STM32 双芯片通用，零 Flash 写操作）：
 * - Stage 0 (100 ms 关波): 母线电压窗、三相零偏噪声峰值、编码器有效帧率与跨零免疫静止抖动；
 * - Stage 1..3 (每相 10 ms 低压开环微脉冲 + 5 ms 退磁，0°/120°/240° 对称 SVPWM):
 *   同时兼容相线分流与低侧分流，逐相核对驱动桥通断、相序、采样极性与 KCL 平衡。
 */
COMM_COLD CommissioningStepStatus Comm_StepFactoryHwCheck(CommissioningRunner *runner,
                                                          const CommFastInput *in,
                                                          CommissioningDriveRequest *out_drive,
                                                          uint32_t *out_fault_bit)
{
    (void)out_fault_bit;
    const float ia_a = in->ia_a;
    const float ib_a = in->ib_a;
    const float ic_a = in->ic_a;
    const float vbus_v = in->vbus_v;
    const SensorRaw *rotor_raw = in->rotor_raw;
    static const uint16_t s_phase_angles[3] = {0U, 21845U, 43691U};
    HwSelfTestReport *rep = &runner->result.hw_check;
    const float i_abc[3] = {ia_a, ib_a, ic_a};

    out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
    out_drive->phase_mask_abc = 0x7U;

    if (runner->stage == 0U)
    {
        runner->accum_v += vbus_v;
        for (uint8_t k = 0U; k < 3U; ++k)
        {
            float a = fabsf(i_abc[k]);
            if (a > runner->accum_i)
            {
                runner->accum_i = a;
            }
        }
        if (rotor_raw != NULL && rotor_raw->valid)
        {
            int16_t rel = (runner->sample_count == 0U)
                              ? 0
                              : (int16_t)(rotor_raw->angle_q15 - runner->angle_anchor_q15);
            if (runner->sample_count == 0U)
            {
                runner->angle_anchor_q15 = rotor_raw->angle_q15;
                runner->hw_rotor_min_rel = 0;
                runner->hw_rotor_max_rel = 0;
            }
            if (rel < runner->hw_rotor_min_rel)
            {
                runner->hw_rotor_min_rel = rel;
            }
            if (rel > runner->hw_rotor_max_rel)
            {
                runner->hw_rotor_max_rel = rel;
            }
            runner->sample_count++;
        }

        if (++runner->stage_ticks >= 2000U)
        {
            float vbus = runner->accum_v * 0.0005f;
            uint16_t valid_pm = (uint16_t)(runner->sample_count >> 1U);
            uint16_t span = (runner->sample_count > 0U)
                                ? (uint16_t)((int32_t)runner->hw_rotor_max_rel -
                                             (int32_t)runner->hw_rotor_min_rel)
                                : 65535U;
            rep->vbus_10mv = Comm_ClampU16Pos(vbus * 100.0f);
            rep->noise_peak_ma = Comm_ClampU16Pos(runner->accum_i * 1000.0f);
            rep->rotor_valid_permille = valid_pm;
            rep->rotor_span_q15 = span;
            uint16_t mask = 0U;
            if (vbus >= 6.0f && vbus <= 60.0f)
            {
                mask |= HW_CHECK_BIT_VBUS;
            }
            if (rep->noise_peak_ma <= 600U)
            {
                mask |= HW_CHECK_BIT_CURRENT_NOISE;
            }
            if (valid_pm >= 980U)
            {
                mask |= HW_CHECK_BIT_ROTOR_VALID;
            }
            if (span <= 512U)
            {
                mask |= HW_CHECK_BIT_ROTOR_STABLE;
            }
            rep->pass_mask = mask;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
            runner->accum_v = 0.0f;
            runner->sample_count = 0U;
            memset(runner->hw_accum_abc, 0, sizeof(runner->hw_accum_abc));
        }
        runner->progress_pct = (uint8_t)(runner->stage_ticks / 50U);
        return COMM_STEP_RUNNING;
    }

    uint8_t p = (uint8_t)(runner->stage - 1U);
    if (runner->stage_ticks < 60U)
    {
        out_drive->primitive = DRIVE_PRIM_OPEN_VOLTAGE;
        out_drive->override_elec_angle = true;
        out_drive->elec_angle_q15 = s_phase_angles[p];
        out_drive->d_ref = runner->test_voltage_v;
        out_drive->q_ref = 0.0f;
        if (runner->stage_ticks >= 30U)
        {
            for (uint8_t k = 0U; k < 3U; ++k)
            {
                runner->hw_accum_abc[k] += i_abc[k];
            }
            runner->sample_count++;
        }
    }

    if (++runner->stage_ticks >= 160U)
    {
        float inv_n = runner->sample_count > 0U ? (1.0f / (float)runner->sample_count) : 0.0f;
        float main_i = runner->hw_accum_abc[p] * inv_n;
        float kcl_sum = 0.0f;
        float other_sum = 0.0f;
        bool phase_ok = (main_i > 0.25f);
        for (uint8_t k = 0U; k < 3U; ++k)
        {
            float mk = runner->hw_accum_abc[k] * inv_n;
            kcl_sum += mk;
            if (k != p)
            {
                other_sum += mk;
                phase_ok = phase_ok && (mk < 0.20f * main_i);
            }
            runner->hw_accum_abc[k] = 0.0f;
        }
        rep->phase_resp_ma[p] =
            (int16_t)Comm_RoundI32(MathFast_Clamp(main_i * 1000.0f, -32000.0f, 32000.0f));
        if (phase_ok && other_sum < -0.20f)
        {
            rep->pass_mask |= (uint16_t)(HW_CHECK_BIT_PHASE_A << p);
        }
        float kcl = fabsf(kcl_sum);
        if (kcl > runner->accum_v)
        {
            runner->accum_v = kcl;
        }
        runner->sample_count = 0U;
        runner->stage_ticks = 0U;
        if (++runner->stage >= 4U)
        {
            rep->kcl_err_ma = Comm_ClampU16Pos(runner->accum_v * 1000.0f);
            if ((rep->pass_mask & 0x70U) != 0U && rep->kcl_err_ma <= 350U)
            {
                rep->pass_mask |= HW_CHECK_BIT_KCL_BALANCE;
            }
            rep->completed = 1U;
            rep->passed = (rep->pass_mask == HW_CHECK_ALL_MASK) ? 1U : 0U;
            runner->completed_task = COMM_TASK_FACTORY_HW_CHECK;
            runner->active_task = COMM_TASK_NONE;
            runner->progress_pct = 100U;
            return COMM_STEP_DONE_NO_SAVE;
        }
    }
    runner->progress_pct = (uint8_t)(40U + (uint32_t)p * 20U + (runner->stage_ticks / 8U));
    return COMM_STEP_RUNNING;
}

