#include "commissioning_internal.h"

#include <math.h>
#include <stddef.h>

#define COMM_COLD PLAT_COLD_FUNC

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
        runner->task.cog.ref_angle_rad = fb->rotor_pos_rad;
        runner->task.cog.pos_integral = 0.0f;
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
    runner->task.cog.ref_angle_rad += vel_ref * dt_s;

    const MotorConfig *cfg = &runner->cfg_copy;
    float kp_i = runner->task.cog.kp_i;
    float kd_i = runner->task.cog.kd_i;
    float ki_i = 2.0f * kp_i;
    float i_lim = fminf(cfg->limits.current_limit_a, 6.0f);

    float pos_err = runner->task.cog.ref_angle_rad - fb->rotor_pos_rad;
    if (fabsf(pos_err) > 0.50f) /* 位置跟随误差 >28° 判为堵转/失步，立即安全终止 */
    {
        *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
        return COMM_STEP_FAILED;
    }
    float vel_err = vel_ref - fb->rotor_vel_rad_s;
    runner->task.cog.pos_integral =
        MathFast_Clamp(runner->task.cog.pos_integral + ki_i * pos_err * dt_s, -i_lim, i_lim);

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = false;
    out_drive->d_ref = 0.0f;
    out_drive->q_ref = MathFast_Clamp(
        kp_i * pos_err + kd_i * vel_err + runner->task.cog.pos_integral, -i_lim, i_lim);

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
