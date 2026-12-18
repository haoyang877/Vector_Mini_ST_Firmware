#include "commissioning_internal.h"

#include <math.h>
#include <stddef.h>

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
        runner->task.elec_zero.anchor_q15 = elec_q15;
        runner->task.elec_zero.sum_q15 = 0;
    }
    runner->task.elec_zero.sum_q15 += (int16_t)(elec_q15 - runner->task.elec_zero.anchor_q15);
    runner->sample_count++;
    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)(60U + (runner->stage_ticks * 40U) / sample_ticks);

    if (runner->stage_ticks >= sample_ticks)
    {
        int32_t avg_offset = runner->task.elec_zero.sum_q15 / (int32_t)runner->sample_count;
        runner->result.elec_zero_q15 =
            (uint16_t)((int32_t)runner->task.elec_zero.anchor_q15 + avg_offset);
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

static inline CommissioningStepStatus fail_rotor_calib(uint32_t *out_fault_bit)
{
    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
    return COMM_STEP_FAILED;
}

/*
 * 无感磁链观测器闭环构建 1024 点转子线性化 LUT（同步求方向与无静摩擦偏置电零位）：
 * - Stage 0..1：复用 d 轴对齐与单电周期判向，免先验标定即获得方向与粗电零位；
 * - Stage 2：以原始编码器粗换相执行零 Id 闭环平滑升速至满速 w_e_tgt，消除开环 I/F 猎振与大 Id 压降污染，
 *            等观测器在满反电势下零扰锁相后无缝切换至纯无感闭环；
 * - Stage 3：纯无感低带宽稳速 + 整电周期直流偏置归心收敛，冻结 b_hat 后先冲刷 1 块再锁定 1 个整数机械圈稳态块；
 * - Stage 4：全程锁死 b_hat 与 (cx, cy, W) + 整数电周期取模采样 8 圈 1024 分箱（消 1p/2p/6p 且保留真实 p 阶）。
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
        return fail_rotor_calib(out_fault_bit);
    }

    if (runner->stage < 2U)
    {
        int st = Comm_StepAlignAndProbeDir(runner, rotor_raw, out_drive, out_fault_bit);
        runner->progress_pct = (uint8_t)(runner->stage == 0U ? 4U : 10U);
        if (st > 0)
        {
            const MotorConfig *cfg = &runner->cfg_copy;
            uint32_t pp = cfg->electrical.pole_pairs > 0U ? cfg->electrical.pole_pairs : 1U;
            float pp_f = (float)pp;
            float vbus_use = (vbus_v > 6.0f && vbus_v < 120.0f) ? vbus_v : 24.0f;
            float w_e_tgt = MathFast_Clamp(
                (0.18f * vbus_use) / fmaxf(cfg->electrical.flux_wb, 0.002f), 160.0f, 420.0f);
            runner->task.rotor.we_tgt = MathFast_Clamp(w_e_tgt, 10.0f * pp_f, 35.0f * pp_f);
            runner->task.rotor.we_enc = 0.0f;
            runner->task.rotor.speed_ref_e = 0.0f;
            runner->task.rotor.spd_integral = 0.0f;
            runner->task.rotor.start_anchor_q15 = runner->align_anchor_q15;
            runner->task.rotor.prev_dir_q15 = runner->align_anchor_q15;
            out_drive->reset_observer = true;
            out_drive->observer_geom_mode = OBS_GEOM_FREEZE_ALL;
        }
        return st < 0 ? COMM_STEP_FAILED : COMM_STEP_RUNNING;
    }

    const MotorConfig *cfg = &runner->cfg_copy;
    uint32_t pp = cfg->electrical.pole_pairs > 0U ? cfg->electrical.pole_pairs : 1U;
    float pp_f = (float)pp;
    float w_e_tgt = runner->task.rotor.we_tgt;
    float i_cl_lim = fminf(fmaxf(runner->test_current_a * 2.0f, 2.5f), cfg->limits.current_limit_a);
    uint16_t directed_q15 =
        (runner->detected_dir < 0) ? (uint16_t)(0U - rotor_raw->angle_q15) : rotor_raw->angle_q15;

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;
    out_drive->run_observer = true;
    out_drive->d_ref = 0.0f;

    /* Stage 2：粗电零位 Id=0 闭环平滑升速至满速 w_e_tgt，等观测器在满反电势下零扰锁相 */
    if (runner->stage == 2U)
    {
        int16_t d_dir = (int16_t)(directed_q15 - runner->task.rotor.prev_dir_q15);
        runner->task.rotor.prev_dir_q15 = directed_q15;
        float raw_we = ((float)d_dir * PLAT_Q15_TO_RAD * pp_f) / dt_s;
        runner->task.rotor.we_enc += 0.025f * (raw_we - runner->task.rotor.we_enc);
        runner->task.rotor.speed_ref_e =
            Comm_SlewToward(runner->task.rotor.speed_ref_e, w_e_tgt, (w_e_tgt * 1.3333333f) * dt_s);
        float v_err = runner->task.rotor.speed_ref_e - runner->task.rotor.we_enc;
        runner->task.rotor.spd_integral = MathFast_Clamp(
            runner->task.rotor.spd_integral + runner->task.rotor.spd_ki * v_err * dt_s,
            -i_cl_lim,
            i_cl_lim);

        uint16_t coarse_ez = (uint16_t)((uint32_t)runner->task.rotor.start_anchor_q15 * pp);
        out_drive->elec_angle_q15 = (uint16_t)((uint32_t)directed_q15 * pp - (uint32_t)coarse_ez);
        out_drive->q_ref = MathFast_Clamp(
            runner->task.rotor.spd_kp * v_err + runner->task.rotor.spd_integral,
            -i_cl_lim,
            i_cl_lim);
        out_drive->observer_geom_mode = OBS_GEOM_FREEZE_ALL;

        uint32_t st2 = ++runner->stage_ticks;
        runner->progress_pct = (uint8_t)(10U + (st2 < 30720U ? (st2 >> 11U) : 15U));
        if (runner->task.rotor.speed_ref_e >= 0.98f * w_e_tgt && obs->valid &&
            fabsf(runner->task.rotor.we_enc - w_e_tgt) <= 0.12f * w_e_tgt &&
            obs->elec_vel_rad_s >= 0.45f * w_e_tgt)
        {
            if (++runner->sample_count >= 1000U) /* 50 ms 满速观测器零扰锁相 */
            {
                runner->task.rotor.bias_frozen = false;
                runner->task.rotor.freeze_block = obs->geom_blocks;
                runner->stage = 3U;
                runner->stage_ticks = 0U;
                runner->sample_count = 0U;
            }
        }
        else
        {
            runner->sample_count = 0U;
        }
        if (st2 >= 50000U) /* 2.5 s 满速锁定超时 */
        {
            return fail_rotor_calib(out_fault_bit);
        }
        return COMM_STEP_RUNNING;
    }

    /* Stage 3（纯无感归心 + 冻结几何锁）与 Stage 4（1024 分箱采样）共用纯无感低带宽稳速驱动 */
    if (!obs->valid || obs->elec_vel_rad_s < 0.25f * w_e_tgt)
    {
        return fail_rotor_calib(out_fault_bit);
    }

    float v_err = w_e_tgt - obs->elec_vel_rad_s;
    runner->task.rotor.spd_integral = MathFast_Clamp(
        runner->task.rotor.spd_integral + runner->task.rotor.spd_ki * v_err * dt_s,
        -i_cl_lim,
        i_cl_lim);
    out_drive->elec_angle_q15 = (uint16_t)(obs->elec_rad * PLAT_RAD_TO_Q15);
    out_drive->q_ref = MathFast_Clamp(
        runner->task.rotor.spd_kp * v_err + runner->task.rotor.spd_integral, -i_cl_lim, i_cl_lim);

    bool spd_ok = fabsf(obs->elec_vel_rad_s - w_e_tgt) <= 0.12f * w_e_tgt;

    if (runner->stage == 3U)
    {
        uint32_t st3 = ++runner->stage_ticks;
        runner->progress_pct = (uint8_t)(25U + (st3 < 20480U ? (st3 >> 11U) : 10U));
        if (!runner->task.rotor.bias_frozen)
        {
            out_drive->observer_geom_mode = OBS_GEOM_ADAPT_ALL;
            uint16_t done_blks = (uint16_t)(obs->geom_blocks - runner->task.rotor.freeze_block);
            if (spd_ok && obs->geom_valid && done_blks >= 1U &&
                (obs->center_norm < 0.02f || done_blks >= 6U))
            {
                runner->task.rotor.bias_frozen = true;
                runner->task.rotor.freeze_block = obs->geom_blocks;
                out_drive->observer_geom_mode = OBS_GEOM_FREEZE_BIAS;
            }
        }
        else
        {
            out_drive->observer_geom_mode = OBS_GEOM_FREEZE_BIAS;
            if (spd_ok && obs->geom_valid &&
                (uint16_t)(obs->geom_blocks - runner->task.rotor.freeze_block) >= 2U)
            {
                /* 冻结偏置后先冲刷 1 块再锁定 1 个整数机械圈(≥2圈)稳态块，随后在 Stage 4 锁死 (cx,cy,W) */
                runner->task.rotor.obs_epoch = obs->epoch;
                runner->task.rotor.start_turns = obs->elec_turns;
                runner->task.rotor.start_theta_rad = obs->elec_rad + obs->corr_delta_rad;
                runner->task.rotor.start_anchor_q15 = directed_q15;
                runner->task.rotor.prev_dir_q15 = directed_q15;
                runner->task.rotor.travel_q15 = 0;
                runner->stage = 4U;
                runner->stage_ticks = 0U;
                out_drive->observer_geom_mode = OBS_GEOM_FREEZE_ALL;
                return COMM_STEP_RUNNING;
            }
        }
        if (st3 >= 80000U) /* 4.0 s 归心与几何锁定超时 */
        {
            return fail_rotor_calib(out_fault_bit);
        }
        return COMM_STEP_RUNNING;
    }

    /* Stage 4：全分辨率 1024 分箱采样（全程锁定 b_hat 与 (cx,cy,W) 消除块边界跳变） */
    out_drive->observer_geom_mode = OBS_GEOM_FREEZE_ALL;
    const uint32_t target_turns = 8U;
    if (!obs->geom_valid || obs->epoch != runner->task.rotor.obs_epoch)
    {
        return fail_rotor_calib(out_fault_bit);
    }

    runner->task.rotor.travel_q15 += (int16_t)(directed_q15 - runner->task.rotor.prev_dir_q15);
    runner->task.rotor.prev_dir_q15 = directed_q15;
    if (runner->task.rotor.travel_q15 < -65536)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    int32_t d_turns = obs->elec_turns - runner->task.rotor.start_turns;
    if (spd_ok)
    {
        float rem_elec = (float)(d_turns % (int32_t)pp) * PLAT_TWO_PI +
                         (obs->elec_rad + obs->corr_delta_rad - runner->task.rotor.start_theta_rad);
        uint16_t ref_q15 =
            (uint16_t)((int32_t)runner->task.rotor.start_anchor_q15 +
                       Comm_RoundI32((rem_elec * PLAT_RAD_TO_Q15) / pp_f));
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

    int32_t clamped_travel = runner->task.rotor.travel_q15 > 0 ? runner->task.rotor.travel_q15 : 0;
    runner->progress_pct = (uint8_t)(35U + ((uint32_t)clamped_travel >> 13U));

    if (runner->task.rotor.travel_q15 >= (int32_t)(target_turns * 65536U))
    {
        /* 校验整圈电周期一致性：丢失/多计电周期拒绝写表 */
        int32_t exp_turns = (int32_t)(target_turns * pp);
        if (d_turns < exp_turns - 1 || d_turns > exp_turns + 1)
        {
            return fail_rotor_calib(out_fault_bit);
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
        return fail_rotor_calib(out_fault_bit);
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
        /* 使用乘法而非有符号左移，避免 C11 负数左移未定义行为 */
        sum_buf[i] = centered * 16;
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
    uint16_t true_start_mech = (uint16_t)((int32_t)runner->task.rotor.start_anchor_q15 + mean_i);
    uint16_t start_elec_q15 =
        (uint16_t)(MathFast_Wrap2Pi(runner->task.rotor.start_theta_rad) * PLAT_RAD_TO_Q15 + 0.5f);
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
