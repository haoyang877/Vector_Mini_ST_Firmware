#include "foc_internal.h"
#include "math_fast.h"

#include <math.h>

#define FOC_COLD PLAT_COLD_FUNC

/*
 * FOC 逆变器调制与运行包络子阶段：
 * - 调制侧：SVPWM / 高调制平底 DPWM_MIN / 保相位六边形缩放、同步帧死区补偿与标定双相发波；
 * - 包络侧：比例缩放电压圆防饱和、IPM 凸极 MTPA + 电压圆弱磁、无泄放电阻主动母线泵升钳位；
 * - 热函数在 LTO 热集内零开销内联至 DriveFoc_StepFast，冷函数标 PLAT_COLD_FUNC 驻留 Flash。
 */

PLAT_MINSIZE_FUNC float FocMod_ComputeVmaxScale(const MotorConfig *cfg)
{
#if CFG_ENABLE_FIELD_WEAKENING
    return FOC_INV_SQRT3 * MathFast_ClampFast(cfg->tuning.overmod_max_ratio, 0.80f, 1.08f);
#else
    (void)cfg;
    return FOC_INV_SQRT3 * FOC_LINEAR_CIRCLE_MARGIN;
#endif
}

PLAT_MINSIZE_FUNC float
FocMod_ComputeDeadtimeDuty(const MotorConfig *cfg, const BoardSpec *board, float dt_s)
{
#if CFG_ENABLE_DEADTIME_COMP
    return fmaxf(cfg->tuning.deadtime_comp_gain, 0.0f) *
           ((float)board->deadtime_ns * 1e-9f / dt_s);
#else
    (void)cfg;
    (void)board;
    (void)dt_s;
    return 0.0f;
#endif
}

PLAT_FAST_FUNC void FocMod_SvmModulate(
    float mod_alpha, float mod_beta, float min_duty, float max_duty, float out_duty[3])
{
    /* 标准中点钳位 SVPWM + 高调制平底不连续调制（DPWM_MIN）+ 保相位六边形缩放 */
    float va = mod_alpha;
    float vb = -0.5f * mod_alpha + FOC_SQRT3_HALF * mod_beta;
    float vc = -0.5f * mod_alpha - FOC_SQRT3_HALF * mod_beta;

    float v_max = fmaxf(va, fmaxf(vb, vc));
    float v_min = fminf(va, fminf(vb, vc));
    float span = 0.5f * (v_max - v_min);
    float duty_span = max_duty - min_duty;
    float scale = 1.0f;
    if (span > duty_span && span > 1e-6f)
    {
        /* 过调制触及占空比硬限时同比例收缩三相，保持电压矢量相位零畸变 */
        scale = duty_span / span;
        v_max *= scale;
        v_min *= scale;
        span = duty_span;
    }

    float v_zero = -0.5f * (v_max + v_min);
    if (span > 0.78f)
    {
        /* 高调制区平滑切入平底钳位 DPWM_MIN（span 0.78..0.88 线性过渡）：降低 33% 开关损耗并扩宽下桥采样窗 */
        float blend = MathFast_ClampFast((span - 0.78f) * 10.0f, 0.0f, 1.0f);
        float v_zero_min = (2.0f * min_duty - 1.0f) - v_min;
        v_zero += blend * (v_zero_min - v_zero);
    }

    float half_s = 0.5f * scale;
    float mid = 0.5f + 0.5f * v_zero;
    const float v_abc[3] = {va, vb, vc};
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    for (unsigned k = 0U; k < 3U; ++k)
    {
        out_duty[k] = MathFast_ClampFast(mid + half_s * v_abc[k], min_duty, max_duty);
    }
}

#if CFG_ENABLE_FIELD_WEAKENING
static FOC_COLD float compute_ipm_mtpa(float dl, float psi, float iq_ref_a)
{
    float iq_sq = iq_ref_a * iq_ref_a;
    return (2.0f * dl * iq_sq) / (psi + sqrtf(psi * psi + 4.0f * dl * dl * iq_sq));
}

static FOC_COLD void step_field_weakening(FocKernelState *foc,
                                          const MotorConfig *cfg,
                                          float elec_vel_rad_s,
                                          float i_lim_a,
                                          float v_norm_v,
                                          float v_fw_thr,
                                          float dt_s)
{
    float abs_we = fabsf(elec_vel_rad_s);
    float we_ld = abs_we * cfg->electrical.ld_h;
    float rs = cfg->electrical.rs_ohm;
    float denom = rs * rs + we_ld * we_ld;
    float id_opt_max = (denom > 1e-6f) ? ((we_ld * abs_we * cfg->electrical.flux_wb) / denom) : 0.0f;
    float fw_lim = fminf(fminf(cfg->tuning.fw_max_id_a, i_lim_a * 0.85f), id_opt_max);
    float v_err = v_norm_v - v_fw_thr;
    float fw_rate = 40.0f / fmaxf(cfg->tuning.id_kp, 0.2f);
    foc->fw_id_ref_a = MathFast_Clamp(foc->fw_id_ref_a - fw_rate * v_err * dt_s, -fw_lim, 0.0f);
}

PLAT_FAST_FUNC float FocMod_ComputeMtpaFwRef(const FocKernelState *foc,
                                             const MotorConfig *cfg,
                                             float d_ref_cmd,
                                             float iq_ref_a)
{
    float id_mtpa_a = 0.0f;
    float dl = cfg->electrical.ld_h - cfg->electrical.lq_h;
    /* 凸极 IPM 电机（Lq != Ld）解析 MTPA 最优 d 轴轨迹（冷函数脱离热 SRAM，SPMSM 零开销） */
    if (fabsf(d_ref_cmd) < 1e-6f && fabsf(dl) > 1e-6f && cfg->electrical.flux_wb > 1e-6f)
    {
        id_mtpa_a = compute_ipm_mtpa(dl, cfg->electrical.flux_wb, iq_ref_a);
    }
    return d_ref_cmd + id_mtpa_a + foc->fw_id_ref_a;
}

PLAT_FAST_FUNC void FocMod_UpdateFieldWeakening(FocKernelState *foc,
                                                const MotorConfig *cfg,
                                                bool direct_dq_raw,
                                                float elec_vel_rad_s,
                                                float i_lim_a,
                                                float v_fw_thr,
                                                float v_sq,
                                                float v_norm_hint,
                                                bool v_norm_ready,
                                                float dt_s)
{
    /* 电压圆外环弱磁：未接近线性圆上限且当前未弱磁时短路跳过 sqrtf 与冷弱磁函数 */
    if (!direct_dq_raw && cfg->tuning.fw_max_id_a > 0.01f)
    {
        if (foc->fw_id_ref_a < -1e-4f || v_sq > v_fw_thr * v_fw_thr)
        {
            float v_norm_v = v_norm_ready ? v_norm_hint : sqrtf(v_sq);
            step_field_weakening(foc, cfg, elec_vel_rad_s, i_lim_a, v_norm_v, v_fw_thr, dt_s);
            return;
        }
    }
    foc->fw_id_ref_a = 0.0f;
}
#else
PLAT_FAST_FUNC float FocMod_ComputeMtpaFwRef(const FocKernelState *foc,
                                             const MotorConfig *cfg,
                                             float d_ref_cmd,
                                             float iq_ref_a)
{
    (void)foc;
    (void)cfg;
    (void)iq_ref_a;
    return d_ref_cmd;
}

PLAT_FAST_FUNC void FocMod_UpdateFieldWeakening(FocKernelState *foc,
                                                const MotorConfig *cfg,
                                                bool direct_dq_raw,
                                                float elec_vel_rad_s,
                                                float i_lim_a,
                                                float v_fw_thr,
                                                float v_sq,
                                                float v_norm_hint,
                                                bool v_norm_ready,
                                                float dt_s)
{
    (void)foc;
    (void)cfg;
    (void)direct_dq_raw;
    (void)elec_vel_rad_s;
    (void)i_lim_a;
    (void)v_fw_thr;
    (void)v_sq;
    (void)v_norm_hint;
    (void)v_norm_ready;
    (void)dt_s;
}
#endif

PLAT_FAST_FUNC void FocMod_ApplyDeadtimeComp(const FocKernelState *foc,
                                             const BoardSpec *board,
                                             uint8_t primitive,
                                             float id_a,
                                             float iq_a,
                                             float cos_out,
                                             float sin_out,
                                             float out_duty[3])
{
#if CFG_ENABLE_DEADTIME_COMP
    /* 逆变器死区非线性电压补偿：采用同步帧超前-滞后融合电流 0.5*(i_dq + i_dq_filt) 经 (cos_out, sin_out)
     * 超前反变换判极性，并使用预计算 dt_duty 消除 20 kHz 除法与常数乘法。 */
    float dt_duty = foc->coeffs.dt_duty;
    if (primitive == DRIVE_PRIM_CURRENT_DQ && dt_duty > 0.0f)
    {
        float id_dt = 0.5f * (id_a + foc->id_filtered_a);
        float iq_dt = 0.5f * (iq_a + foc->iq_filtered_a);
        float ia_dt = id_dt * cos_out - iq_dt * sin_out;
        float ib_alpha = -0.5f * ia_dt;
        float ib_beta = FOC_SQRT3_HALF * (id_dt * sin_out + iq_dt * cos_out);
        const float i_abc[3] = {ia_dt, ib_alpha + ib_beta, ib_alpha - ib_beta};
        float lo = board->min_duty;
        float hi = board->max_duty;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
        for (unsigned k = 0U; k < 3U; ++k)
        {
            float sgn = MathFast_ClampSymFast(i_abc[k] * 4.0f, 1.0f);
            out_duty[k] = MathFast_ClampFast(out_duty[k] + dt_duty * sgn, lo, hi);
        }
    }
#else
    (void)foc;
    (void)board;
    (void)primitive;
    (void)id_a;
    (void)iq_a;
    (void)cos_out;
    (void)sin_out;
    (void)out_duty;
#endif
}

FOC_COLD void FocMod_ApplyBusPumpClamp(FocKernelState *foc,
                                       float v_over,
                                       float we_flux,
                                       float i_lim_a,
                                       float *id_ref_a,
                                       float *iq_ref_a)
{
    /* 无硬件泄放电阻时的软件主动母线泵升钳位（50 us 瞬时响应）：
     * Vbus 越过 (V_OVP - 3.5 V) 后两级介入：① 注入 +Id 定子铜耗泄放动能；② 削减再生 Iq */
    float alpha = MathFast_Clamp(v_over * 0.4f, 0.0f, 1.0f);
    bool regen = (*iq_ref_a * we_flux) < 0.0f;
    if (regen || alpha > 0.30f)
    {
        *id_ref_a = fmaxf(*id_ref_a, alpha * 0.70f * i_lim_a);
        foc->fw_id_ref_a = 0.0f;
    }
    if (regen)
    {
        *iq_ref_a *= (1.0f - 0.90f * alpha);
    }
}

/* 电压圆限幅 + 比例缩放条件积分防饱和（零栈参纯寄存器冷函数，驻留 Flash）：
 * - 按实际施加电压比 (v_max/v_norm) 缩放本拍积分增量，彻底杜绝大阶跃 P 饱和将积分器抽负或僵死；
 * - 严格按反电势剩余可用电压余量 (v_max - ff_q) 钳位积分器，保证高反电势退饱和零滞后恢复。 */
FOC_COLD float FocMod_ClampVoltageCircle(FocKernelState *foc,
                                         float raw_vd_v,
                                         float raw_vq_v,
                                         float di_d_v,
                                         float di_q_v,
                                         float ff_q_v,
                                         float v_max_v)
{
    float v_norm_v = sqrtf(raw_vd_v * raw_vd_v + raw_vq_v * raw_vq_v);
    float scale = v_max_v / v_norm_v;
    float vd_v = raw_vd_v * scale;
    float vq_v = raw_vq_v * scale;
    float q_lo = MathFast_Clamp(-v_max_v - ff_q_v, -v_max_v, 0.0f);
    float q_hi = MathFast_Clamp(v_max_v - ff_q_v, 0.0f, v_max_v);
    foc->id_integral_v = MathFast_Clamp(foc->id_integral_v + scale * di_d_v, -v_max_v, v_max_v);
    foc->iq_integral_v = MathFast_Clamp(foc->iq_integral_v + scale * di_q_v, q_lo, q_hi);
    foc->prev_vd_v = vd_v;
    foc->prev_vq_v = vq_v;
    return v_norm_v;
}

FOC_COLD void
FocMod_ApplyTwoPhaseDuty(float vd_v, float vbus_v, uint8_t phase_mask_abc, float out_duty[3])
{
    float half_norm = MathFast_Clamp(vd_v / (vbus_v > 1.0f ? vbus_v : 24.0f), -0.45f, 0.45f);
    out_duty[0] = 0.5f;
    out_duty[1] = 0.5f;
    out_duty[2] = 0.5f;
    if (phase_mask_abc == 0x3U) /* A-B */
    {
        out_duty[0] = 0.5f + 0.5f * half_norm;
        out_duty[1] = 0.5f - 0.5f * half_norm;
    }
    else if (phase_mask_abc == 0x6U) /* B-C */
    {
        out_duty[1] = 0.5f + 0.5f * half_norm;
        out_duty[2] = 0.5f - 0.5f * half_norm;
    }
    else if (phase_mask_abc == 0x5U) /* C-A */
    {
        out_duty[2] = 0.5f + 0.5f * half_norm;
        out_duty[0] = 0.5f - 0.5f * half_norm;
    }
}
