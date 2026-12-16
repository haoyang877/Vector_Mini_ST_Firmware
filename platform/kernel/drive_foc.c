#include "drive_foc.h"
#include "math_fast.h"

#include <math.h>
#include <string.h>

#ifndef CFG_ENABLE_OBSERVER
#define CFG_ENABLE_OBSERVER 1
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

    out_duty[0] = MathFast_Clamp(0.5f + 0.5f * (va + v_zero), min_duty, max_duty);
    out_duty[1] = MathFast_Clamp(0.5f + 0.5f * (vb + v_zero), min_duty, max_duty);
    out_duty[2] = MathFast_Clamp(0.5f + 0.5f * (vc + v_zero), min_duty, max_duty);
}

#if CFG_ENABLE_OBSERVER
static void update_flux_observer(FocKernelState *foc,
                                 const MotorConfig *cfg,
                                 float i_alpha_a,
                                 float i_beta_a,
                                 float v_alpha_v,
                                 float v_beta_v,
                                 float dt_s)
{
    /* Ortega 非线性磁链观测器（纯静态计算，无感运行与标定热备份共享） */
    float rs = cfg->electrical.rs_ohm;
    float ls = 0.5f * (cfg->electrical.ld_h + cfg->electrical.lq_h);
    float flux = cfg->electrical.flux_wb;
    float gamma = cfg->tuning.observer_gamma;

    float x1 = foc->observer_psi_alpha_wb;
    float x2 = foc->observer_psi_beta_wb;
    float eta1 = x1 - ls * i_alpha_a;
    float eta2 = x2 - ls * i_beta_a;
    float flux_err = flux * flux - (eta1 * eta1 + eta2 * eta2);

    float dx1 = (v_alpha_v - rs * i_alpha_a + 0.5f * gamma * eta1 * flux_err) * dt_s;
    float dx2 = (v_beta_v - rs * i_beta_a + 0.5f * gamma * eta2 * flux_err) * dt_s;

    x1 += dx1;
    x2 += dx2;

    if (!isfinite(x1) || !isfinite(x2))
    {
        foc->observer_psi_alpha_wb = flux;
        foc->observer_psi_beta_wb = 0.0f;
        foc->observer_valid = false;
        return;
    }

    foc->observer_psi_alpha_wb = x1;
    foc->observer_psi_beta_wb = x2;

    float prev_angle = foc->observer_elec_rad;
    float next_angle = MathFast_Wrap2Pi(atan2f(x2 - ls * i_beta_a, x1 - ls * i_alpha_a));
    float delta_angle = MathFast_WrapPi(next_angle - prev_angle);
    float raw_vel = delta_angle / dt_s;

    foc->observer_elec_rad = next_angle;
    foc->observer_elec_vel_rad_s += 0.05f * (raw_vel - foc->observer_elec_vel_rad_s);
    foc->observer_valid = isfinite(foc->observer_elec_vel_rad_s);
}
#endif

void DriveFoc_Reset(FocKernelState *foc)
{
    memset(foc, 0, sizeof(*foc));
    foc->last_duty[0] = 0.5f;
    foc->last_duty[1] = 0.5f;
    foc->last_duty[2] = 0.5f;
}

void DriveFoc_StepFast(FocKernelState *foc,
                       const MotorConfig *cfg,
                       const BoardSpec *board,
                       const FastCommandSnap *cmd,
                       const BoardElectricalSample *elec,
                       uint16_t elec_angle_q15,
                       float elec_vel_rad_s,
                       float dt_s,
                       FocStepOutput *out)
{
    memset(out, 0, sizeof(*out));
    out->duty[0] = 0.5f;
    out->duty[1] = 0.5f;
    out->duty[2] = 0.5f;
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
    }

    if (cmd->primitive == DRIVE_PRIM_FREEWHEEL)
    {
        foc->last_duty[0] = 0.5f;
        foc->last_duty[1] = 0.5f;
        foc->last_duty[2] = 0.5f;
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
        return;
    }

    float vbus_v = foc->vbus_filtered_v > 1.0f ? foc->vbus_filtered_v : elec->vbus_v;
    float v_max_v = vbus_v * 0.5773502692f * 0.96f; /* SVPWM 线性圆极限留 4% 余量 */
    float vd_v = 0.0f;
    float vq_v = 0.0f;

    if (cmd->primitive == DRIVE_PRIM_OPEN_VOLTAGE)
    {
        vd_v = MathFast_Clamp(cmd->d_ref, -v_max_v, v_max_v);
        vq_v = MathFast_Clamp(cmd->q_ref, -v_max_v, v_max_v);
        out->phase_mask_abc = cmd->phase_mask_abc != 0U ? cmd->phase_mask_abc : 0x7U;
    }
    else if (cmd->primitive == DRIVE_PRIM_CURRENT_DQ)
    {
        float i_lim_a = MathFast_Clamp(cmd->current_limit_a, 0.0f, board->abs_max_phase_current_a);
        float id_ref_a = MathFast_Clamp(cmd->d_ref, -i_lim_a, i_lim_a);
        float iq_ref_a = MathFast_Clamp(cmd->q_ref, -i_lim_a, i_lim_a);

        float err_d_a = id_ref_a - id_a;
        float err_q_a = iq_ref_a - iq_a;

        /* 反电动势与交叉耦合前馈解耦：提升高速动态响应 */
        float ff_d_v = -elec_vel_rad_s * cfg->electrical.lq_h * iq_a;
        float ff_q_v = elec_vel_rad_s * (cfg->electrical.ld_h * id_a + cfg->electrical.flux_wb);

        float raw_vd_v = cfg->tuning.id_kp * err_d_a + foc->id_integral_v + ff_d_v;
        float raw_vq_v = cfg->tuning.iq_kp * err_q_a + foc->iq_integral_v + ff_q_v;

        /* 电压圆限幅 + 无分支 Back-Calculation 防饱和（杜绝高反电势积分锁死） */
        float v_norm_v = sqrtf(raw_vd_v * raw_vd_v + raw_vq_v * raw_vq_v);
        float scale = (v_norm_v > v_max_v && v_norm_v > 1e-6f) ? (v_max_v / v_norm_v) : 1.0f;
        vd_v = raw_vd_v * scale;
        vq_v = raw_vq_v * scale;
        foc->id_integral_v = MathFast_Clamp(
            foc->id_integral_v + cfg->tuning.id_ki * err_d_a * dt_s + 0.5f * (vd_v - raw_vd_v),
            -v_max_v,
            v_max_v);
        foc->iq_integral_v = MathFast_Clamp(
            foc->iq_integral_v + cfg->tuning.iq_ki * err_q_a * dt_s + 0.5f * (vq_v - raw_vq_v),
            -v_max_v,
            v_max_v);
    }

    /* 反 Park 变换：(d, q) → (alpha, beta) */
    float v_alpha_v = vd_v * cos_e - vq_v * sin_e;
    float v_beta_v = vd_v * sin_e + vq_v * cos_e;

#if CFG_ENABLE_OBSERVER
    if (cmd->run_observer)
    {
        update_flux_observer(foc, cfg, i_alpha_a, i_beta_a, v_alpha_v, v_beta_v, dt_s);
    }
#endif

    float inv_half_vbus = vbus_v > 1.0f ? (2.0f / vbus_v) : 0.0f;
    svm_modulate(v_alpha_v * inv_half_vbus,
                 v_beta_v * inv_half_vbus,
                 board->min_duty,
                 board->max_duty,
                 out->duty);

    /* 单相/两相选通测阻模式：未选通相保持 0.5 中点占位，选通两相加对称压差 */
    if (cmd->primitive == DRIVE_PRIM_OPEN_VOLTAGE && out->phase_mask_abc != 0x7U)
    {
        float half_norm = MathFast_Clamp(vd_v / (vbus_v > 1.0f ? vbus_v : 24.0f), -0.45f, 0.45f);
        out->duty[0] = 0.5f;
        out->duty[1] = 0.5f;
        out->duty[2] = 0.5f;
        if (out->phase_mask_abc == 0x3U) /* A-B */
        {
            out->duty[0] = 0.5f + 0.5f * half_norm;
            out->duty[1] = 0.5f - 0.5f * half_norm;
        }
        else if (out->phase_mask_abc == 0x6U) /* B-C */
        {
            out->duty[1] = 0.5f + 0.5f * half_norm;
            out->duty[2] = 0.5f - 0.5f * half_norm;
        }
        else if (out->phase_mask_abc == 0x5U) /* C-A */
        {
            out->duty[2] = 0.5f + 0.5f * half_norm;
            out->duty[0] = 0.5f - 0.5f * half_norm;
        }
    }

    out->vd_v = vd_v;
    out->vq_v = vq_v;
    out->pwm_enable = true;
    foc->last_duty[0] = out->duty[0];
    foc->last_duty[1] = out->duty[1];
    foc->last_duty[2] = out->duty[2];
}
