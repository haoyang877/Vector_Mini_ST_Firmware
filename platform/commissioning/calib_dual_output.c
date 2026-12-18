#include "commissioning_internal.h"

#if CFG_ENABLE_SENSOR_LINEAR_HALL

#include <math.h>
#include <stddef.h>
#include <string.h>

#define COMM_COLD PLAT_COLD_FUNC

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
            runner->task.dual.stage_start_rad = fb->rotor_pos_rad;
        }
        runner->stage_ticks++;
        float moved = fabsf(fb->rotor_pos_rad - runner->task.dual.stage_start_rad);
        float frac = MathFast_Clamp(moved / fmaxf(preload_rotor_rad, 0.5f), 0.0f, 1.0f);
        uint32_t base_pct = (runner->stage == 0U) ? 0U : 50U;
        runner->progress_pct = (uint8_t)(base_pct + (uint32_t)(frac * 8.0f));

        if (moved >= preload_rotor_rad && runner->stage_ticks >= min_warmup_ticks)
        {
            if (runner->stage == 0U)
            {
                runner->task.dual.start_rotor_rad = fb->rotor_pos_rad;
                runner->task.dual.start_rotor_q15 =
                    (uint16_t)(MathFast_Wrap2Pi(fb->rotor_pos_rad) * PLAT_RAD_TO_Q15);
                runner->task.dual.sample_idx = 0U;
            }
            runner->task.dual.stage_start_rad = fb->rotor_pos_rad;
            runner->task.dual.sin_sum = 0U;
            runner->task.dual.cos_sum = 0U;
            runner->task.dual.motor_sum = 0;
            runner->task.dual.bucket_cnt = 0U;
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
        Comm_RoundI32((fb->rotor_pos_rad - runner->task.dual.start_rotor_rad) * PLAT_RAD_TO_Q15);
    runner->task.dual.sin_sum += (uint32_t)output_raw->sin_raw;
    runner->task.dual.cos_sum += (uint32_t)output_raw->cos_raw;
    runner->task.dual.motor_sum += (int64_t)rel_from_origin_q15;
    runner->task.dual.bucket_cnt++;

    /* 单向扫 1.05 圈均匀分 256 桶，CW 填 [0..255]、CCW 填 [256..511] */
    uint16_t half_start = is_ccw ? COMM_DUAL_HALF_SAMPLES : 0U;
    uint16_t local_idx = (uint16_t)(runner->task.dual.sample_idx - half_start);
    float total_stage_rad = g_safe * PLAT_TWO_PI * 1.05f;
    float abs_stage_moved = fabsf(fb->rotor_pos_rad - runner->task.dual.stage_start_rad);
    float target_moved =
        ((float)(local_idx + 1U) * total_stage_rad) / (float)COMM_DUAL_HALF_SAMPLES;

    if (abs_stage_moved >= target_moved && runner->task.dual.bucket_cnt > 0U)
    {
        uint32_t n = runner->task.dual.bucket_cnt;
        DualCalibSample *dst = &runner->scratch->dual_ws.samples[runner->task.dual.sample_idx];
        dst->motor_rel_q15 = (int32_t)(runner->task.dual.motor_sum / (int64_t)n);
        dst->sin_raw = (uint16_t)((runner->task.dual.sin_sum + (n >> 1U)) / n);
        dst->cos_raw = (uint16_t)((runner->task.dual.cos_sum + (n >> 1U)) / n);
        runner->task.dual.sin_sum = 0U;
        runner->task.dual.cos_sum = 0U;
        runner->task.dual.motor_sum = 0;
        runner->task.dual.bucket_cnt = 0U;
        runner->task.dual.sample_idx++;
        local_idx++;
    }

    runner->stage_ticks++;
    uint32_t base_pct = is_ccw ? 58U : 8U;
    runner->progress_pct =
        (uint8_t)(base_pct + ((uint32_t)local_idx * 42U) / COMM_DUAL_HALF_SAMPLES);

    if (!is_ccw && runner->task.dual.sample_idx >= COMM_DUAL_HALF_SAMPLES)
    {
        runner->vel_pi_integral = 0.0f;
        runner->stage = 2U;
        runner->stage_ticks = 0U;
        return COMM_STEP_RUNNING;
    }
    if (is_ccw && runner->task.dual.sample_idx >= COMM_DUAL_SAMPLES)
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
    if (!build_one_dir_dual_lut(cw_samples,
                                COMM_DUAL_HALF_SAMPLES,
                                runner->task.dual.start_rotor_q15,
                                &hp,
                                lut_out,
                                &phi_cw))
    {
        return false;
    }
    int16_t *lut_cw_tmp = (int16_t *)runner->scratch->raw_bytes;
    memcpy(lut_cw_tmp, lut_out, COMM_LUT_OUTPUT_LEN * sizeof(int16_t));

    /* Pass 3: 再建 CCW LUT 与相位 phi_ccw，双向中心平均抵消单边磁滞/游隙偏置 */
    float phi_ccw = 0.0f;
    if (!build_one_dir_dual_lut(ccw_samples,
                                COMM_DUAL_HALF_SAMPLES,
                                runner->task.dual.start_rotor_q15,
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

#else
typedef int calib_dual_output_unused_t;
#endif /* CFG_ENABLE_SENSOR_LINEAR_HALL */
