#include "flux_observer.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if CFG_ENABLE_OBSERVER

#define OBS_COLD PLAT_COLD_FUNC
#define FLUX_GEOM_BLOCK_CYCLES 8
#define FLUX_GEOM_MIN_SAMPLES 128U

static OBS_COLD void reset_geom_accum(FluxGeomState *g, int32_t cur_turns)
{
    memset(g, 0, offsetof(FluxGeomState, start_turns));
    g->start_turns = cur_turns;
}

static OBS_COLD bool solve_observer_geom(FluxObserverState *obs,
                                         float gamma_eff,
                                         float flux_wb,
                                         float dt_s)
{
    FluxGeomState *g = &obs->geom;
    g->valid = false;
    /* 严格跨零整数电周期上，任意旋转椭圆的均值即精确圆心，协方差闭式逆平方根即无相移白化矩阵 */
    float inv_n = 1.0f / (float)g->sample_cnt;
    float cx = g->sum_px * inv_n;
    float cy = g->sum_py * inv_n;
    float a = g->sum_px2 * inv_n - cx * cx;
    float d = g->sum_py2 * inv_n - cy * cy;
    float b = g->sum_pxy * inv_n - cx * cy;

    float r_sq = a + d;
    float det = a * d - b * b;
    float c_sq = cx * cx + cy * cy;
    float max_c_ratio_sq = (obs->geom_mode != (uint8_t)OBS_GEOM_ADAPT_ALL) ? 0.16f : 0.85f;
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
    if (obs->geom_mode == (uint8_t)OBS_GEOM_ADAPT_ALL && g->center_norm > 0.012f)
    {
        float k_fb = 2.0f * r_sq - 1.0f + c_sq;
        if (k_fb > 0.1f)
        {
            float flux_sq = flux_wb * flux_wb;
            float gain = 0.75f * gamma_eff * (flux_sq * flux_wb) * k_fb;
            float b_lim = 0.35f * fabsf(obs->elec_vel_rad_s) * flux_wb;
            obs->bias_alpha_v = MathFast_Clamp(obs->bias_alpha_v + gain * cx, -b_lim, b_lim);
            obs->bias_beta_v = MathFast_Clamp(obs->bias_beta_v + gain * cy, -b_lim, b_lim);
            float g_fsq = gamma_eff * flux_sq;
            float tau_s = 1.0f / (g_fsq > 1.0f ? g_fsq : 1.0f);
            g->settle_wait_ticks = (uint16_t)(MathFast_Clamp(2.5f * tau_s, 0.04f, 0.25f) / dt_s);
        }
    }
    return true;
}

OBS_COLD void FluxObserver_Reset(FluxObserverState *obs,
                                 float init_elec_rad,
                                 float init_elec_vel_rad_s,
                                 float flux_wb,
                                 bool start_open_loop)
{
    if (obs == NULL)
    {
        return;
    }
    uint32_t next_epoch = obs->epoch + 1U;
    memset(obs, 0, sizeof(*obs));
    float angle = MathFast_Wrap2Pi(init_elec_rad);
    float s0 = 0.0f;
    float c0 = 1.0f;
    MathFast_SinCosQ15((uint16_t)(angle * PLAT_RAD_TO_Q15), &s0, &c0);
    float psi = (flux_wb > 1e-6f) ? flux_wb : 0.005f;
    obs->psi_alpha_wb = psi * c0;
    obs->psi_beta_wb = psi * s0;
    obs->elec_rad = angle;
    obs->corr_elec_rad = angle;
    obs->elec_vel_rad_s = init_elec_vel_rad_s;
    obs->epoch = next_epoch;
    obs->geom.w_xx = 1.0f;
    obs->geom.w_yy = 1.0f;
    obs->valid = true;
    obs->open_loop = start_open_loop;
}

OBS_COLD void FluxObserver_StepFast(FluxObserverState *obs,
                                    const MotorConfig *cfg,
                                    float v_alpha_v,
                                    float v_beta_v,
                                    const BoardElectricalSample *elec,
                                    float dt_s)
{
    if (obs == NULL || cfg == NULL || elec == NULL || dt_s <= 1e-7f)
    {
        return;
    }
    float flux = cfg->electrical.flux_wb;
    if (!(flux > 1e-6f))
    {
        obs->valid = false;
        return;
    }
    /* Clarke 变换并配对上一拍真实限幅后施加的电压 prev_v[k-1]，消除 1 拍时序错配 */
    float i_alpha_a = (2.0f / 3.0f) * (elec->ia_a - 0.5f * (elec->ib_a + elec->ic_a));
    float i_beta_a = 0.5773502692f * (elec->ib_a - elec->ic_a);

    float rs = cfg->electrical.rs_ohm;
    float ls = 0.5f * (cfg->electrical.ld_h + cfg->electrical.lq_h);
    float flux_sq = flux * flux;
    float gamma_max = 0.2f / (dt_s * flux_sq);
    float gamma = cfg->tuning.observer_gamma < gamma_max ? cfg->tuning.observer_gamma : gamma_max;

    float x1 = obs->psi_alpha_wb;
    float x2 = obs->psi_beta_wb;
    float eta1 = x1 - ls * i_alpha_a;
    float eta2 = x2 - ls * i_beta_a;
    float flux_err = flux_sq - (eta1 * eta1 + eta2 * eta2);

    x1 += (v_alpha_v - rs * i_alpha_a - obs->bias_alpha_v + gamma * eta1 * flux_err) * dt_s;
    x2 += (v_beta_v - rs * i_beta_a - obs->bias_beta_v + gamma * eta2 * flux_err) * dt_s;

    if (!isfinite(x1 + x2))
    {
        FluxObserver_Reset(obs, 0.0f, 0.0f, flux, obs->open_loop);
        obs->valid = false;
        return;
    }

    obs->psi_alpha_wb = x1;
    obs->psi_beta_wb = x2;
    float eta_a = x1 - ls * i_alpha_a;
    float eta_b = x2 - ls * i_beta_a;

    float prev_angle = obs->elec_rad;
    float next_angle = MathFast_Wrap2Pi(MathFast_Atan2(eta_b, eta_a));
    float raw_diff = next_angle - prev_angle;
    if (raw_diff < -PLAT_PI)
    {
        raw_diff += PLAT_TWO_PI;
        obs->elec_turns++;
    }
    else if (raw_diff > PLAT_PI)
    {
        raw_diff -= PLAT_TWO_PI;
        obs->elec_turns--;
    }
    obs->elec_rad = next_angle;

    /* 整电周期滑窗几何估计：同步消除 1p 圆心偏移与 2p 椭圆畸变（零短弧病态） */
    FluxGeomState *g = &obs->geom;
    float inv_flux = 1.0f / flux;
    float px = eta_a * inv_flux;
    float py = eta_b * inv_flux;
    bool geom_updated = false;
    if (obs->geom_mode >= (uint8_t)OBS_GEOM_FREEZE_ALL || fabsf(obs->elec_vel_rad_s) < 60.0f)
    {
        reset_geom_accum(g, obs->elec_turns);
    }
    else if (g->settle_wait_ticks > 0U)
    {
        if (--g->settle_wait_ticks == 0U)
        {
            reset_geom_accum(g, obs->elec_turns);
        }
    }
    else
    {
        bool do_accum = false;
        if (g->sample_cnt == 0U)
        {
            if (obs->elec_turns != g->start_turns)
            {
                g->start_turns = obs->elec_turns;
                do_accum = true;
            }
        }
        else
        {
            int32_t cyc = obs->elec_turns - g->start_turns;
            int32_t blk_cyc = FLUX_GEOM_BLOCK_CYCLES;
            if (obs->geom_mode == (uint8_t)OBS_GEOM_FREEZE_BIAS)
            {
                /* 冻结偏置精锁阶段按整数机械圈 (≥2 圈且 ≥16 电周期) 积分，使机械低阶与齿槽严格正交归零 */
                int32_t pp =
                    (cfg->electrical.pole_pairs > 0U) ? (int32_t)cfg->electrical.pole_pairs : 1;
                blk_cyc = 2 * pp;
                while (blk_cyc < 16)
                {
                    blk_cyc += pp;
                }
            }
            if ((cyc >= blk_cyc || cyc <= -blk_cyc) && g->sample_cnt >= FLUX_GEOM_MIN_SAMPLES)
            {
                geom_updated = solve_observer_geom(obs, gamma, flux, dt_s);
                reset_geom_accum(g, obs->elec_turns);
            }
            do_accum = (g->settle_wait_ticks == 0U);
        }
        if (do_accum)
        {
            g->sum_px += px;
            g->sum_py += py;
            g->sum_px2 += px * px;
            g->sum_pxy += px * py;
            g->sum_py2 += py * py;
            g->sample_cnt++;
        }
    }

    float prev_corr = obs->corr_elec_rad;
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
    obs->corr_delta_rad = corr_delta;
    obs->corr_elec_rad = corr_angle;

    /* 速度反馈采用修正后电角（切块当拍沿用 raw_diff 防脉冲），根除无感闭环 1x/2x 假速度脉动 */
    float vel_diff = (g->valid && !geom_updated) ? MathFast_WrapPi(corr_angle - prev_corr) : raw_diff;
    obs->elec_vel_rad_s += 0.05f * (vel_diff / dt_s - obs->elec_vel_rad_s);
    obs->valid = isfinite(obs->elec_vel_rad_s);
}

OBS_COLD bool FluxObserver_StepOpenLoopStartup(FluxObserverState *obs,
                                               const MotorConfig *cfg,
                                               float dir_sign,
                                               float eff_limit_a,
                                               float outer_dt_s,
                                               float *out_d_ref,
                                               uint16_t *out_elec_angle_q15)
{
    if (obs == NULL || cfg == NULL || out_d_ref == NULL || out_elec_angle_q15 == NULL)
    {
        return false;
    }
    float w_req = cfg->tuning.sensorless_handoff_speed_rad_s * (float)cfg->electrical.pole_pairs;
    float w_handoff_elec = w_req < 120.0f ? w_req : 120.0f;
    float i_open = cfg->tuning.sensorless_open_current_a < eff_limit_a
                       ? cfg->tuning.sensorless_open_current_a
                       : eff_limit_a;
    bool handed_off = false;

    if (obs->align_ticks < 400U)
    {
        obs->align_ticks++;
        *out_d_ref = i_open * ((float)obs->align_ticks / 400.0f);
    }
    else
    {
        if (obs->align_ticks < 60000U)
        {
            obs->align_ticks++;
        }
        float target_w = dir_sign * w_handoff_elec;
        float step_w = 400.0f * outer_dt_s;
        obs->open_elec_vel =
            MathFast_Clamp(target_w, obs->open_elec_vel - step_w, obs->open_elec_vel + step_w);
        obs->open_elec_rad = MathFast_Wrap2Pi(obs->open_elec_rad + obs->open_elec_vel * outer_dt_s);
        *out_d_ref = i_open;
        if (obs->align_ticks >= 900U && fabsf(obs->open_elec_vel) >= 0.99f * w_handoff_elec &&
            fabsf(obs->elec_vel_rad_s) >= 0.60f * w_handoff_elec)
        {
            obs->open_loop = false;
            handed_off = true;
        }
    }
    *out_elec_angle_q15 = (uint16_t)(obs->open_elec_rad * PLAT_RAD_TO_Q15);
    return handed_off;
}

#endif /* CFG_ENABLE_OBSERVER */
