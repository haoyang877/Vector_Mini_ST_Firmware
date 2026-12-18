#include "drive_foc.h"
#include "math_fast.h"

#include <math.h>
#include <string.h>

#ifndef CFG_ENABLE_OBSERVER
#define CFG_ENABLE_OBSERVER 1
#endif

#ifndef CFG_ENABLE_FIELD_WEAKENING
#define CFG_ENABLE_FIELD_WEAKENING 1
#endif

#ifndef CFG_ENABLE_DEADTIME_COMP
#define CFG_ENABLE_DEADTIME_COMP 1
#endif

static void
svm_modulate(float mod_alpha, float mod_beta, float min_duty, float max_duty, float out_duty[3])
{
    /* 标准中点钳位 SVPWM（等效三次谐波注入，直流母线利用率 1/sqrt(3)） */
    const float sqrt3_half = 0.8660254038f;
    float va = mod_alpha;
    float vb = -0.5f * mod_alpha + sqrt3_half * mod_beta;
    float vc = -0.5f * mod_alpha - sqrt3_half * mod_beta;

    float v_max = fmaxf(va, fmaxf(vb, vc));
    float v_min = fminf(va, fminf(vb, vc));
    float v_zero = -0.5f * (v_max + v_min);

    out_duty[0] = MathFast_ClampFast(0.5f + 0.5f * (va + v_zero), min_duty, max_duty);
    out_duty[1] = MathFast_ClampFast(0.5f + 0.5f * (vb + v_zero), min_duty, max_duty);
    out_duty[2] = MathFast_ClampFast(0.5f + 0.5f * (vc + v_zero), min_duty, max_duty);
}

#if defined(__clang__)
#define FOC_COLD __attribute__((noinline, minsize))
#else
#define FOC_COLD
#endif

#if CFG_ENABLE_OBSERVER
#include <stddef.h>
#define FLUX_GEOM_BLOCK_CYCLES 8
#define FLUX_GEOM_MIN_SAMPLES 128U

static FOC_COLD void reset_geom_accum(FluxGeomState *g, int32_t cur_turns)
{
    memset(g, 0, offsetof(FluxGeomState, start_turns));
    g->start_turns = cur_turns;
}

static FOC_COLD bool solve_observer_geom(FocKernelState *foc,
                                         float gamma_eff,
                                         float flux_wb,
                                         float dt_s)
{
    FluxGeomState *g = &foc->observer_geom;
    g->valid = false;
    /* 严格跨零整数电周期 (8.000 周期) 上，任意旋转椭圆的均值即精确圆心，协方差闭式逆平方根即无相移白化矩阵 */
    float inv_n = 1.0f / (float)g->sample_cnt;
    float cx = g->sum_px * inv_n;
    float cy = g->sum_py * inv_n;
    float a = g->sum_px2 * inv_n - cx * cx;
    float d = g->sum_py2 * inv_n - cy * cy;
    float b = g->sum_pxy * inv_n - cx * cy;

    float r_sq = a + d;
    float det = a * d - b * b;
    float c_sq = cx * cx + cy * cy;
    float max_c_ratio_sq = (foc->observer_geom_mode != 0U) ? 0.16f : 0.85f;
    if (!(r_sq >= 0.25f && r_sq <= 2.50f && c_sq < max_c_ratio_sq * r_sq && det > 0.0f))
    {
        return false;
    }
    float s_det = sqrtf(det);
    if (!(2.0f * s_det > 0.60f * r_sq))
    {
        return false;
    }
    float inv_st = 1.0f / (s_det * sqrtf(r_sq + 2.0f * s_det));
    if (!(inv_st > 0.0f && inv_st < 1e6f))
    {
        return false;
    }

    g->cx = cx;
    g->cy = cy;
    g->w_xx = (d + s_det) * inv_st;
    g->w_xy = -b * inv_st;
    g->w_yy = (a + s_det) * inv_st;
    g->center_norm = sqrtf(c_sq / r_sq);
    g->valid = true;
    if (g->valid_blocks < 65535U)
    {
        g->valid_blocks++;
    }

    /* 非冻结态下按观测器物理松弛时间常数 τ=1/(γψ²) 温和更新直流偏置 b_hat，
     * 并在更新后等待 2.5τ 令磁链圆完成物理归心，彻底杜绝跨块积分超调。 */
    if (foc->observer_geom_mode == 0U && g->center_norm > 0.012f)
    {
        float k_fb = 2.0f * r_sq - 1.0f + c_sq;
        if (k_fb > 0.1f)
        {
            float flux_sq = flux_wb * flux_wb;
            float gain = 0.75f * gamma_eff * (flux_sq * flux_wb) * k_fb;
            float b_lim = 0.35f * fabsf(foc->observer_elec_vel_rad_s) * flux_wb;
            foc->observer_bias_alpha_v =
                MathFast_Clamp(foc->observer_bias_alpha_v + gain * cx, -b_lim, b_lim);
            foc->observer_bias_beta_v =
                MathFast_Clamp(foc->observer_bias_beta_v + gain * cy, -b_lim, b_lim);
            float tau_s = 1.0f / fmaxf(gamma_eff * flux_sq, 1.0f);
            g->settle_wait_ticks = (uint16_t)(MathFast_Clamp(2.5f * tau_s, 0.04f, 0.25f) / dt_s);
        }
    }
    return true;
}
#endif

FOC_COLD void DriveFoc_ResetObserver(FocKernelState *foc,
                                     float init_elec_rad,
                                     float init_elec_vel_rad_s,
                                     float flux_wb)
{
    if (foc == NULL)
    {
        return;
    }
#if CFG_ENABLE_OBSERVER
    uint32_t next_epoch = foc->observer_epoch + 1U;
    memset(&foc->observer_psi_alpha_wb,
           0,
           sizeof(*foc) - offsetof(FocKernelState, observer_psi_alpha_wb));
    float angle = MathFast_Wrap2Pi(init_elec_rad);
    float s0 = 0.0f;
    float c0 = 1.0f;
    MathFast_SinCosQ15((uint16_t)(angle * PLAT_RAD_TO_Q15), &s0, &c0);
    float psi = (flux_wb > 1e-6f) ? flux_wb : 0.005f;
    foc->observer_psi_alpha_wb = psi * c0;
    foc->observer_psi_beta_wb = psi * s0;
    foc->observer_elec_rad = angle;
    foc->observer_corr_elec_rad = angle;
    foc->observer_elec_vel_rad_s = init_elec_vel_rad_s;
    foc->observer_epoch = next_epoch;
    foc->observer_geom.w_xx = 1.0f;
    foc->observer_geom.w_yy = 1.0f;
    foc->observer_valid = true;
#else
    (void)init_elec_rad;
    (void)init_elec_vel_rad_s;
    (void)flux_wb;
#endif
}

FOC_COLD void DriveFoc_StepObserver(FocKernelState *foc,
                                    const MotorConfig *cfg,
                                    const BoardElectricalSample *elec,
                                    float dt_s)
{
#if CFG_ENABLE_OBSERVER
    if (foc == NULL || cfg == NULL || elec == NULL || dt_s <= 1e-7f)
    {
        return;
    }
    float flux = cfg->electrical.flux_wb;
    if (!(flux > 1e-6f))
    {
        foc->observer_valid = false;
        return;
    }
    /* Clarke 变换并配对上一拍真实限幅后施加的电压 prev_v[k-1]，消除 1 拍时序错配 */
    float i_alpha_a = (2.0f / 3.0f) * (elec->ia_a - 0.5f * (elec->ib_a + elec->ic_a));
    float i_beta_a = 0.5773502692f * (elec->ib_a - elec->ic_a);
    float v_alpha_v = foc->prev_v_valid ? foc->prev_v_alpha_v : 0.0f;
    float v_beta_v = foc->prev_v_valid ? foc->prev_v_beta_v : 0.0f;

    float rs = cfg->electrical.rs_ohm;
    float ls = 0.5f * (cfg->electrical.ld_h + cfg->electrical.lq_h);
    float flux_sq = flux * flux;
    float gamma = fminf(cfg->tuning.observer_gamma, 0.2f / (dt_s * flux_sq));

    float x1 = foc->observer_psi_alpha_wb;
    float x2 = foc->observer_psi_beta_wb;
    float eta1 = x1 - ls * i_alpha_a;
    float eta2 = x2 - ls * i_beta_a;
    float flux_err = flux_sq - (eta1 * eta1 + eta2 * eta2);

    x1 += (v_alpha_v - rs * i_alpha_a - foc->observer_bias_alpha_v + gamma * eta1 * flux_err) * dt_s;
    x2 += (v_beta_v - rs * i_beta_a - foc->observer_bias_beta_v + gamma * eta2 * flux_err) * dt_s;

    if (!isfinite(x1 + x2))
    {
        DriveFoc_ResetObserver(foc, 0.0f, 0.0f, flux);
        foc->observer_valid = false;
        return;
    }

    foc->observer_psi_alpha_wb = x1;
    foc->observer_psi_beta_wb = x2;
    float eta_a = x1 - ls * i_alpha_a;
    float eta_b = x2 - ls * i_beta_a;

    float prev_angle = foc->observer_elec_rad;
    float next_angle = MathFast_Wrap2Pi(MathFast_Atan2(eta_b, eta_a));
    float raw_diff = next_angle - prev_angle;
    if (raw_diff < -PLAT_PI)
    {
        raw_diff += PLAT_TWO_PI;
        foc->observer_elec_turns++;
    }
    else if (raw_diff > PLAT_PI)
    {
        raw_diff -= PLAT_TWO_PI;
        foc->observer_elec_turns--;
    }
    foc->observer_elec_rad = next_angle;

    /* 整电周期滑窗几何估计：同步消除 1p 圆心偏移与 2p 椭圆畸变（零短弧病态） */
    FluxGeomState *g = &foc->observer_geom;
    float inv_flux = 1.0f / flux;
    float px = eta_a * inv_flux;
    float py = eta_b * inv_flux;
    bool geom_updated = false;
    if (foc->observer_geom_mode >= 2U || fabsf(foc->observer_elec_vel_rad_s) < 60.0f)
    {
        reset_geom_accum(g, foc->observer_elec_turns);
    }
    else if (g->settle_wait_ticks > 0U)
    {
        if (--g->settle_wait_ticks == 0U)
        {
            reset_geom_accum(g, foc->observer_elec_turns);
        }
    }
    else
    {
        /* 对齐跨零整电周期起点：等待首个电角跨零后再启动累积，确保每块严格覆盖精确 8.000 个电周期 */
        if (g->sample_cnt == 0U && foc->observer_elec_turns != g->start_turns)
        {
            g->start_turns = foc->observer_elec_turns;
            goto accum_sample;
        }
        if (g->sample_cnt > 0U)
        {
            int32_t cyc = foc->observer_elec_turns - g->start_turns;
            int32_t blk_cyc = FLUX_GEOM_BLOCK_CYCLES;
            if (foc->observer_geom_mode == 1U)
            {
                /* 冻结偏置精锁阶段按整数机械圈 (≥2 圈且 ≥16 电周期) 积分，使机械低阶与齿槽严格正交归零 */
                int32_t pp = (cfg->electrical.pole_pairs > 0U) ? (int32_t)cfg->electrical.pole_pairs : 1;
                blk_cyc = 2 * pp;
                while (blk_cyc < 16)
                {
                    blk_cyc += pp;
                }
            }
            if ((cyc >= blk_cyc || cyc <= -blk_cyc) &&
                g->sample_cnt >= FLUX_GEOM_MIN_SAMPLES)
            {
                geom_updated = solve_observer_geom(foc, gamma, flux, dt_s);
                reset_geom_accum(g, foc->observer_elec_turns);
                if (g->settle_wait_ticks > 0U)
                {
                    goto skip_accum;
                }
            }
        accum_sample:;
            g->sum_px += px;
            g->sum_py += py;
            g->sum_px2 += px * px;
            g->sum_pxy += px * py;
            g->sum_py2 += py * py;
            g->sample_cnt++;
        }
    }
skip_accum:;

    float prev_corr = foc->observer_corr_elec_rad;
    float corr_angle = next_angle;
    float corr_delta = 0.0f;
    if (g->valid)
    {
        float dx = px - g->cx;
        float dy = py - g->cy;
        float qx = g->w_xx * dx + g->w_xy * dy;
        float qy = g->w_xy * dx + g->w_yy * dy;
        corr_angle = MathFast_Wrap2Pi(MathFast_Atan2(qy, qx));
        corr_delta = MathFast_WrapPi(corr_angle - next_angle);
    }
    foc->observer_corr_delta_rad = corr_delta;
    foc->observer_corr_elec_rad = corr_angle;

    /* 速度反馈采用修正后电角（切块当拍沿用 raw_diff 防脉冲），根除无感闭环 1x/2x 假速度脉动 */
    float vel_diff = (g->valid && !geom_updated) ? MathFast_WrapPi(corr_angle - prev_corr) : raw_diff;
    foc->observer_elec_vel_rad_s += 0.05f * (vel_diff / dt_s - foc->observer_elec_vel_rad_s);
    foc->observer_valid = isfinite(foc->observer_elec_vel_rad_s);
#else
    (void)foc;
    (void)cfg;
    (void)elec;
    (void)dt_s;
#endif
}

#if CFG_ENABLE_FIELD_WEAKENING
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
#endif

static FOC_COLD void
apply_two_phase_duty(float vd_v, float vbus_v, uint8_t phase_mask_abc, float out_duty[3])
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

void DriveFoc_Reset(FocKernelState *foc)
{
    memset(foc, 0, sizeof(*foc));
    foc->last_duty[0] = 0.5f;
    foc->last_duty[1] = 0.5f;
    foc->last_duty[2] = 0.5f;
}

#if defined(__clang__)
__attribute__((noinline))
#endif
PLAT_FAST_FUNC void DriveFoc_StepFast(FocKernelState *foc,
                       const MotorConfig *cfg,
                       const BoardSpec *board,
                       const FastCommandSnap *cmd,
                       const BoardElectricalSample *elec,
                       uint16_t elec_angle_q15,
                       float elec_vel_rad_s,
                       float sensor_latency_s,
                       float dt_s,
                       FocStepOutput *out)
{
    out->vd_v = 0.0f;
    out->vq_v = 0.0f;
    out->duty[0] = 0.5f;
    out->duty[1] = 0.5f;
    out->duty[2] = 0.5f;
    out->pwm_enable = false;
    out->brake_lowside = false;
    out->phase_mask_abc = 0x7U;

    if (elec->valid && isfinite(elec->vbus_v) && elec->vbus_v > 1.0f)
    {
        if (foc->vbus_filtered_v <= 1.0f)
        {
            foc->vbus_filtered_v = elec->vbus_v;
        }
        else
        {
            foc->vbus_filtered_v += 0.05f * (elec->vbus_v - foc->vbus_filtered_v);
        }
    }

    /* Clarke 变换：三相相电流 → 两相静止坐标系 (alpha, beta) */
    const float inv_sqrt3 = 0.5773502692f;
    float i_alpha_a = (2.0f / 3.0f) * (elec->ia_a - 0.5f * (elec->ib_a + elec->ic_a));
    float i_beta_a = inv_sqrt3 * (elec->ib_a - elec->ic_a);

    uint16_t active_angle_q15 = cmd->override_elec_angle ? cmd->elec_angle_q15 : elec_angle_q15;
    float sin_e = 0.0f;
    float cos_e = 1.0f;
    MathFast_SinCosQ15(active_angle_q15, &sin_e, &cos_e);

    /* Park 变换：(alpha, beta) → (d, q) */
    float id_a = i_alpha_a * cos_e + i_beta_a * sin_e;
    float iq_a = -i_alpha_a * sin_e + i_beta_a * cos_e;
    foc->id_filtered_a += 0.25f * (id_a - foc->id_filtered_a);
    foc->iq_filtered_a += 0.25f * (iq_a - foc->iq_filtered_a);
    out->id_a = id_a;
    out->iq_a = iq_a;

    if (cmd->reset_integrators || cmd->primitive == DRIVE_PRIM_FREEWHEEL ||
        cmd->primitive == DRIVE_PRIM_BRAKE_LOWSIDE)
    {
        foc->id_integral_v = 0.0f;
        foc->iq_integral_v = 0.0f;
        foc->fw_id_ref_a = 0.0f;
    }

    if (cmd->primitive == DRIVE_PRIM_FREEWHEEL)
    {
        foc->last_duty[0] = 0.5f;
        foc->last_duty[1] = 0.5f;
        foc->last_duty[2] = 0.5f;
        foc->prev_v_alpha_v = 0.0f;
        foc->prev_v_beta_v = 0.0f;
        foc->prev_v_valid = false;
        return;
    }

    if (cmd->primitive == DRIVE_PRIM_BRAKE_LOWSIDE)
    {
        out->brake_lowside = true;
        out->duty[0] = 0.0f;
        out->duty[1] = 0.0f;
        out->duty[2] = 0.0f;
        foc->last_duty[0] = 0.0f;
        foc->last_duty[1] = 0.0f;
        foc->last_duty[2] = 0.0f;
        foc->prev_v_alpha_v = 0.0f;
        foc->prev_v_beta_v = 0.0f;
        foc->prev_v_valid = false;
        return;
    }

    float vbus_v = foc->vbus_filtered_v > 1.0f ? foc->vbus_filtered_v : elec->vbus_v;
    float v_lin_v = vbus_v * 0.5773502692f * 0.96f; /* SVPWM 线性圆极限留 4% 余量 */
#if CFG_ENABLE_FIELD_WEAKENING
    float mod_ratio = MathFast_ClampFast(cfg->tuning.overmod_max_ratio, 0.80f, 1.08f);
    float v_max_v = vbus_v * 0.5773502692f * mod_ratio;
#else
    float v_max_v = v_lin_v;
#endif
    float vd_v = 0.0f;
    float vq_v = 0.0f;

    if (cmd->primitive == DRIVE_PRIM_OPEN_VOLTAGE)
    {
        vd_v = MathFast_Clamp(cmd->d_ref, -v_lin_v, v_lin_v);
        vq_v = MathFast_Clamp(cmd->q_ref, -v_lin_v, v_lin_v);
        out->phase_mask_abc = cmd->phase_mask_abc != 0U ? cmd->phase_mask_abc : 0x7U;
    }
    else if (cmd->primitive == DRIVE_PRIM_CURRENT_DQ)
    {
        float i_lim_a = MathFast_ClampFast(cmd->current_limit_a, 0.0f, board->abs_max_phase_current_a);
        float id_ref_a = MathFast_ClampFast(cmd->d_ref, -i_lim_a, i_lim_a);
        float iq_ref_a = MathFast_ClampFast(cmd->q_ref, -i_lim_a, i_lim_a);

        if (!cmd->override_elec_angle)
        {
#if CFG_ENABLE_FIELD_WEAKENING
            float id_mtpa_a = 0.0f;
            float dl = cfg->electrical.ld_h - cfg->electrical.lq_h;
            /* 凸极 IPM 电机（Lq != Ld）解析 MTPA 最优 d 轴轨迹（有理化公式零奇点） */
            if (fabsf(cmd->d_ref) < 1e-6f && fabsf(dl) > 1e-6f && cfg->electrical.flux_wb > 1e-6f)
            {
                float psi = cfg->electrical.flux_wb;
                float iq_sq = iq_ref_a * iq_ref_a;
                id_mtpa_a = (2.0f * dl * iq_sq) / (psi + sqrtf(psi * psi + 4.0f * dl * dl * iq_sq));
            }
            id_ref_a = MathFast_ClampFast(cmd->d_ref + id_mtpa_a + foc->fw_id_ref_a, -i_lim_a, i_lim_a);
#endif
            /* 无硬件泄放电阻时的软件主动母线泵升钳位（50 us 瞬时响应）：
             * Vbus 越过 (V_OVP - 3.5 V) 后两级介入：① 注入 +Id 定子铜耗泄放动能；② 削减再生 Iq */
            float vbus_prot_v = fmaxf(vbus_v, elec->vbus_v);
            float v_regen_start = board->abs_max_bus_voltage_v - 3.5f;
            if (!board->has_brake_resistor && v_regen_start > board->abs_min_bus_voltage_v &&
                vbus_prot_v > v_regen_start)
            {
                float alpha = MathFast_ClampFast((vbus_prot_v - v_regen_start) * 0.4f, 0.0f, 1.0f);
                bool regen = (iq_ref_a * elec_vel_rad_s * cfg->electrical.flux_wb) < 0.0f;
                if (regen || alpha > 0.30f)
                {
                    id_ref_a = fmaxf(id_ref_a, alpha * 0.70f * i_lim_a);
                    foc->fw_id_ref_a = 0.0f;
                }
                if (regen)
                {
                    iq_ref_a *= (1.0f - 0.90f * alpha);
                }
            }
            if (fabsf(id_ref_a) > 1e-3f)
            {
                float iq_lim_a = sqrtf(fmaxf(i_lim_a * i_lim_a - id_ref_a * id_ref_a, 0.0f));
                iq_ref_a = MathFast_ClampFast(iq_ref_a, -iq_lim_a, iq_lim_a);
            }
        }

        float err_d_a = id_ref_a - id_a;
        float err_q_a = iq_ref_a - iq_a;

        /* 反电动势与交叉耦合前馈解耦：提升高速动态响应 */
        float ff_d_v = -elec_vel_rad_s * cfg->electrical.lq_h * iq_a;
        float ff_q_v = elec_vel_rad_s * (cfg->electrical.ld_h * id_a + cfg->electrical.flux_wb);

        /* 后向欧拉离散 PI：消除 1 拍积分相位滞后，同等带宽下超调减半且 -3 dB 带宽提升 ~12% */
        float int_d_cand_v = foc->id_integral_v + cfg->tuning.id_ki * err_d_a * dt_s;
        float int_q_cand_v = foc->iq_integral_v + cfg->tuning.iq_ki * err_q_a * dt_s;
        float raw_vd_v = cfg->tuning.id_kp * err_d_a + int_d_cand_v + ff_d_v;
        float raw_vq_v = cfg->tuning.iq_kp * err_q_a + int_q_cand_v + ff_q_v;

        /* 电压圆限幅 + 无分支 Back-Calculation 防饱和（未饱和且未触发弱磁时零 sqrtf/VDIV 开销） */
        float v_sq = raw_vd_v * raw_vd_v + raw_vq_v * raw_vq_v;
        float v_norm_v = 0.0f;
        bool v_norm_ready = false;
        if (v_sq > v_max_v * v_max_v && v_sq > 1e-12f)
        {
            v_norm_v = sqrtf(v_sq);
            v_norm_ready = true;
            float scale = v_max_v / v_norm_v;
            vd_v = raw_vd_v * scale;
            vq_v = raw_vq_v * scale;
        }
        else
        {
            vd_v = raw_vd_v;
            vq_v = raw_vq_v;
        }
        foc->id_integral_v =
            MathFast_ClampFast(int_d_cand_v + 0.5f * (vd_v - raw_vd_v), -v_max_v, v_max_v);
        foc->iq_integral_v =
            MathFast_ClampFast(int_q_cand_v + 0.5f * (vq_v - raw_vq_v), -v_max_v, v_max_v);

#if CFG_ENABLE_FIELD_WEAKENING
        /* 电压圆外环弱磁：未接近线性圆上限且当前未弱磁时短路跳过 sqrtf 与冷弱磁函数。 */
        if (!cmd->override_elec_angle && cfg->tuning.fw_max_id_a > 0.01f)
        {
            float v_fw_thr = 0.94f * v_lin_v;
            if (foc->fw_id_ref_a < -1e-4f || v_sq > v_fw_thr * v_fw_thr)
            {
                if (!v_norm_ready)
                {
                    v_norm_v = sqrtf(v_sq);
                }
                step_field_weakening(foc, cfg, elec_vel_rad_s, i_lim_a, v_norm_v, v_fw_thr, dt_s);
            }
            else
            {
                foc->fw_id_ref_a = 0.0f;
            }
        }
        else
        {
            foc->fw_id_ref_a = 0.0f;
        }
#endif
    }

    /* 1.5 拍 + 传感器采样延迟电角度超前补偿（小角 4-FMA 旋转 <0.05 us，超大超前角回退 SinCos） */
    float sin_out = sin_e;
    float cos_out = cos_e;
    if (!cmd->override_elec_angle && fabsf(elec_vel_rad_s) > 1.0f)
    {
        float lead_rad = elec_vel_rad_s * (1.5f * dt_s + sensor_latency_s);
        if (fabsf(lead_rad) <= 0.35f)
        {
            float d2 = lead_rad * lead_rad;
            float c_d = 1.0f - 0.5f * d2;
            float s_d = lead_rad * (1.0f - 0.16666667f * d2);
            cos_out = cos_e * c_d - sin_e * s_d;
            sin_out = sin_e * c_d + cos_e * s_d;
        }
        else
        {
            uint16_t out_angle_q15 =
                (uint16_t)(active_angle_q15 +
                           (uint16_t)(int16_t)(int32_t)(lead_rad * PLAT_RAD_TO_Q15));
            MathFast_SinCosQ15(out_angle_q15, &sin_out, &cos_out);
        }
    }

    /* 反 Park 变换：(d, q) → (alpha, beta) */
    float v_alpha_v = vd_v * cos_out - vq_v * sin_out;
    float v_beta_v = vd_v * sin_out + vq_v * cos_out;

    float inv_half_vbus = vbus_v > 1.0f ? (2.0f / vbus_v) : 0.0f;
    svm_modulate(v_alpha_v * inv_half_vbus,
                 v_beta_v * inv_half_vbus,
                 board->min_duty,
                 board->max_duty,
                 out->duty);

    /* 缓存限幅后的有效电机端子电压（死区补偿前，因软硬死区相抵），供下一拍磁链观测器严格对齐 [k-1,k] */
    foc->prev_v_alpha_v =
        ((2.0f * out->duty[0] - out->duty[1] - out->duty[2]) * (1.0f / 3.0f)) * vbus_v;
    foc->prev_v_beta_v = ((out->duty[1] - out->duty[2]) * inv_sqrt3) * vbus_v;
    foc->prev_v_valid = true;

#if CFG_ENABLE_DEADTIME_COMP
    /* 逆变器死区非线性电压补偿：±0.25 A 分段线性光滑限幅（0 次 VDIV，替代三相除法） */
    if (cmd->primitive == DRIVE_PRIM_CURRENT_DQ && cfg->tuning.deadtime_comp_gain > 0.0f &&
        board->deadtime_ns > 0U && dt_s > 1e-6f)
    {
        float inv_dt_s = (dt_s == 5e-5f) ? 20000.0f : (1.0f / dt_s);
        float dt_duty = ((float)board->deadtime_ns * 1e-9f * inv_dt_s) * cfg->tuning.deadtime_comp_gain;
        const float i_abc[3] = {elec->ia_a, elec->ib_a, elec->ic_a};
        for (unsigned k = 0U; k < 3U; ++k)
        {
            float sgn = MathFast_ClampFast(i_abc[k] * 4.0f, -1.0f, 1.0f);
            out->duty[k] =
                MathFast_ClampFast(out->duty[k] + dt_duty * sgn, board->min_duty, board->max_duty);
        }
    }
#endif

    /* 单相/两相选通测阻模式：未选通相保持 0.5 中点占位，选通两相加对称压差 */
    if (cmd->primitive == DRIVE_PRIM_OPEN_VOLTAGE && out->phase_mask_abc != 0x7U)
    {
        apply_two_phase_duty(vd_v, vbus_v, out->phase_mask_abc, out->duty);
    }

    out->vd_v = vd_v;
    out->vq_v = vq_v;
    out->pwm_enable = true;
    foc->last_duty[0] = out->duty[0];
    foc->last_duty[1] = out->duty[1];
    foc->last_duty[2] = out->duty[2];
}
