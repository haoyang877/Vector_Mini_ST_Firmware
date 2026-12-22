#include "foc_internal.h"
#include "math_fast.h"

#include <math.h>
#include <string.h>

#define FOC_COLD PLAT_COLD_FUNC

/*
 * 底层 3 原语纯 FOC 电流环主核（全文件零 #if）：
 * - 专注 Clarke/Park 变换、0.25 拍 Smith 预测复矢量电流 PI、1.5 拍+传感器延迟电角超前旋转与母线归一化；
 * - 逆变器调制（SVPWM/DPWM_MIN、死区补偿、双相发波）与运行包络（电压圆、MTPA/弱磁、泵升钳位）已解耦至 foc_modulation.c。
 */

static FOC_COLD void handle_inactive_primitive_cold(FocKernelState *foc,
                                                  FocStepOutput *out,
                                                  bool brake_lowside)
{
    float d = brake_lowside ? 0.0f : 0.5f;
    foc->id_integral_v = 0.0f;
    foc->iq_integral_v = 0.0f;
    foc->fw_id_ref_a = 0.0f;
    out->vd_v = 0.0f;
    out->vq_v = 0.0f;
    out->duty[0] = d;
    out->duty[1] = d;
    out->duty[2] = d;
    out->pwm_enable = false;
    out->brake_lowside = brake_lowside;
    out->phase_mask_abc = 0x7U;
    foc->last_duty[0] = d;
    foc->last_duty[1] = d;
    foc->last_duty[2] = d;
    foc->prev_v_alpha_v = 0.0f;
    foc->prev_v_beta_v = 0.0f;
    foc->prev_v_valid = false;
}

FOC_COLD void DriveFoc_Reset(FocKernelState *foc)
{
    memset(foc, 0, sizeof(*foc));
    foc->last_duty[0] = 0.5f;
    foc->last_duty[1] = 0.5f;
    foc->last_duty[2] = 0.5f;
}

FOC_COLD void DriveFoc_Configure(FocKernelState *foc,
                                 const MotorConfig *cfg,
                                 const BoardSpec *board,
                                 float dt_s)
{
    if (foc == NULL || cfg == NULL || board == NULL || dt_s <= 1e-6f)
    {
        return;
    }
    FocDerivedCoeffs *c = &foc->coeffs;
    c->dt_s = dt_s;
    c->v_max_scale = FocMod_ComputeVmaxScale(cfg);
    c->k_pred_inv_ld = (0.25f * dt_s) * cfg->electrical.inv_ld_h;
    c->k_pred_inv_lq = (0.25f * dt_s) * cfg->electrical.inv_lq_h;
    c->id_ki_dt = cfg->tuning.id_ki * dt_s;
    c->iq_ki_dt = cfg->tuning.iq_ki * dt_s;
    c->dt_duty = FocMod_ComputeDeadtimeDuty(cfg, board, dt_s);
}

PLAT_FAST_NOINLINE void DriveFoc_StepFast(FocKernelState *foc,
                                          const MotorConfig *cfg,
                                          const BoardSpec *board,
                                          const FastCommandSnap *cmd,
                                          const BoardElectricalSample *elec,
                                          uint16_t elec_angle_q15,
                                          float elec_vel_rad_s,
                                          float sensor_latency_s,
                                          float iq_ff_a,
                                          float dt_s,
                                          FocStepOutput *out)
{
    if (foc->coeffs.dt_s != dt_s)
    {
        DriveFoc_Configure(foc, cfg, board, dt_s);
    }
    const FocDerivedCoeffs *c = &foc->coeffs;

    /* 1. 母线滤波 + Clarke / Park 变换 */
    bool vbus_ok = (elec->valid && isfinite(elec->vbus_v) && elec->vbus_v > 1.0f);
    if (vbus_ok)
    {
        foc->vbus_filtered_v = (foc->vbus_filtered_v <= 1.0f)
                                   ? elec->vbus_v
                                   : (foc->vbus_filtered_v + 0.05f * (elec->vbus_v - foc->vbus_filtered_v));
    }

    float i_alpha_a = (2.0f / 3.0f) * (elec->ia_a - 0.5f * (elec->ib_a + elec->ic_a));
    float i_beta_a = FOC_INV_SQRT3 * (elec->ib_a - elec->ic_a);

    uint16_t active_angle_q15 = cmd->override_elec_angle ? cmd->elec_angle_q15 : elec_angle_q15;
    float sin_e = 0.0f;
    float cos_e = 1.0f;
    MathFast_SinCosQ15(active_angle_q15, &sin_e, &cos_e);

    float id_a = i_alpha_a * cos_e + i_beta_a * sin_e;
    float iq_a = -i_alpha_a * sin_e + i_beta_a * cos_e;
    foc->id_filtered_a += 0.25f * (id_a - foc->id_filtered_a);
    foc->iq_filtered_a += 0.25f * (iq_a - foc->iq_filtered_a);
    out->id_a = id_a;
    out->iq_a = iq_a;

    if (cmd->primitive == DRIVE_PRIM_FREEWHEEL || cmd->primitive == DRIVE_PRIM_BRAKE_LOWSIDE)
    {
        handle_inactive_primitive_cold(foc, out, cmd->primitive == DRIVE_PRIM_BRAKE_LOWSIDE);
        return;
    }
    if (cmd->reset_integrators)
    {
        foc->id_integral_v = 0.0f;
        foc->iq_integral_v = 0.0f;
        foc->fw_id_ref_a = 0.0f;
    }

    /* 2. 瞬时母线电压前馈 + 0.25 拍 Smith 预测复矢量电流环 + 比例缩放电压圆防饱和 */
    float vbus_v = foc->vbus_filtered_v > 1.0f ? foc->vbus_filtered_v : elec->vbus_v;
    float vbus_mod_v =
        vbus_ok ? MathFast_ClampFast(elec->vbus_v, 0.6f * vbus_v, 1.4f * vbus_v) : vbus_v;
    float v_lin_v = vbus_mod_v * (FOC_INV_SQRT3 * FOC_LINEAR_CIRCLE_MARGIN);
    float v_max_v = vbus_mod_v * c->v_max_scale;
    float vd_v = 0.0f;
    float vq_v = 0.0f;
    out->phase_mask_abc = 0x7U;
    out->brake_lowside = false;

    if (cmd->primitive == DRIVE_PRIM_OPEN_VOLTAGE)
    {
        vd_v = MathFast_ClampSymFast(cmd->d_ref, v_lin_v);
        vq_v = MathFast_ClampSymFast(cmd->q_ref, v_lin_v);
        out->phase_mask_abc = cmd->phase_mask_abc != 0U ? cmd->phase_mask_abc : 0x7U;
    }
    else if (cmd->primitive == DRIVE_PRIM_CURRENT_DQ)
    {
        float i_lim_a = MathFast_ClampFast(cmd->current_limit_a, 0.0f, board->abs_max_phase_current_a);
        float iq_ref_a = MathFast_ClampSymFast(cmd->q_ref + iq_ff_a, i_lim_a);
        float raw_id_ref = cmd->direct_dq_raw
                               ? cmd->d_ref
                               : FocMod_ComputeMtpaFwRef(foc, cfg, cmd->d_ref, iq_ref_a);
        float id_ref_a = MathFast_ClampSymFast(raw_id_ref, i_lim_a);

        if (!cmd->direct_dq_raw)
        {
            float vbus_prot_v = fmaxf(vbus_v, elec->vbus_v);
            float v_regen_start = board->abs_max_bus_voltage_v - FOC_REGEN_CLAMP_HEADROOM_V;
            if (!board->has_brake_resistor && v_regen_start > board->abs_min_bus_voltage_v &&
                vbus_prot_v > v_regen_start)
            {
                FocMod_ApplyBusPumpClamp(foc,
                                         vbus_prot_v - v_regen_start,
                                         elec_vel_rad_s * cfg->electrical.flux_wb,
                                         i_lim_a,
                                         &id_ref_a,
                                         &iq_ref_a);
            }
            if (fabsf(id_ref_a) > 1e-3f)
            {
                float iq_lim_a = sqrtf(fmaxf(i_lim_a * i_lim_a - id_ref_a * id_ref_a, 0.0f));
                iq_ref_a = MathFast_ClampSymFast(iq_ref_a, iq_lim_a);
            }
        }

        float we_dt = MathFast_ClampSymFast(elec_vel_rad_s * dt_s, 0.35f);
        float ff_q_v = elec_vel_rad_s * cfg->electrical.flux_wb;

        float err_d_a = id_ref_a - id_a;
        float err_q_a = iq_ref_a - iq_a;
        if (!cmd->direct_dq_raw && foc->prev_v_valid)
        {
            err_d_a -= (foc->prev_vd_v - foc->id_integral_v) * c->k_pred_inv_ld;
            err_q_a -= (foc->prev_vq_v - foc->iq_integral_v - ff_q_v) * c->k_pred_inv_lq;
        }

        float di_d_v = c->id_ki_dt * err_d_a;
        float di_q_v = c->iq_ki_dt * err_q_a;
        float int_d_cand_v = foc->id_integral_v + di_d_v;
        float int_q_cand_v = foc->iq_integral_v + di_q_v;
        float raw_vd_v = cfg->tuning.id_kp * err_d_a + int_d_cand_v;
        float raw_vq_v = cfg->tuning.iq_kp * err_q_a + int_q_cand_v + ff_q_v;

        float v_sq = raw_vd_v * raw_vd_v + raw_vq_v * raw_vq_v;
        float v_norm_v = 0.0f;
        bool v_norm_ready = false;
        if (v_sq > v_max_v * v_max_v && v_sq > 1e-12f)
        {
            v_norm_v = FocMod_ClampVoltageCircle(
                foc, raw_vd_v, raw_vq_v, di_d_v, di_q_v, ff_q_v, v_max_v);
            v_norm_ready = true;
            vd_v = foc->prev_vd_v;
            vq_v = foc->prev_vq_v;
        }
        else
        {
            vd_v = raw_vd_v;
            vq_v = raw_vq_v;
            foc->id_integral_v =
                MathFast_ClampSymFast(int_d_cand_v - cfg->tuning.iq_kp * we_dt * err_q_a, v_max_v);
            foc->iq_integral_v =
                MathFast_ClampSymFast(int_q_cand_v + cfg->tuning.id_kp * we_dt * err_d_a, v_max_v);
            foc->prev_vd_v = vd_v;
            foc->prev_vq_v = vq_v;
        }

        FocMod_UpdateFieldWeakening(foc,
                                    cfg,
                                    cmd->direct_dq_raw,
                                    elec_vel_rad_s,
                                    i_lim_a,
                                    FOC_FW_ENGAGE_RATIO * v_lin_v,
                                    v_sq,
                                    v_norm_v,
                                    v_norm_ready,
                                    dt_s);
    }

    /* 3. 1.5 拍 + 传感器采样延迟电角度超前补偿（小角 4-FMA 旋转，超大角回退 SinCos） */
    float sin_out = sin_e;
    float cos_out = cos_e;
    if (!cmd->direct_dq_raw && fabsf(elec_vel_rad_s) > 1.0f)
    {
        float lead_rad = elec_vel_rad_s * (PLAT_PWM_ZOH_DELAY_TICKS * dt_s + sensor_latency_s);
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

    /* 4. 反 Park + 单步 Newton-Raphson 母线归一化（正常路径零 VDIV.F32）+ 混合 SVPWM/DPWM */
    float v_alpha_v = vd_v * cos_out - vq_v * sin_out;
    float v_beta_v = vd_v * sin_out + vq_v * cos_out;

    float inv_vbus = 0.0f;
    if (vbus_mod_v > 1.0f)
    {
        float est = foc->inv_vbus_est;
        float resid = 1.0f - vbus_mod_v * est;
        inv_vbus = (fabsf(resid) <= 0.05f) ? (est * (1.0f + resid)) : (1.0f / vbus_mod_v);
        foc->inv_vbus_est = inv_vbus;
    }
    float inv_half_vbus = 2.0f * inv_vbus;
    FocMod_SvmModulate(v_alpha_v * inv_half_vbus,
                       v_beta_v * inv_half_vbus,
                       board->min_duty,
                       board->max_duty,
                       out->duty);

    /* 5. 缓存死区补偿前有效端子电压（供磁链观测器对齐 [k-1,k]）并叠加同步帧死区补偿 */
    foc->prev_v_alpha_v =
        ((2.0f * out->duty[0] - out->duty[1] - out->duty[2]) * (1.0f / 3.0f)) * vbus_mod_v;
    foc->prev_v_beta_v = ((out->duty[1] - out->duty[2]) * FOC_INV_SQRT3) * vbus_mod_v;
    foc->prev_v_valid = true;

    FocMod_ApplyDeadtimeComp(foc, board, cmd->primitive, id_a, iq_a, cos_out, sin_out, out->duty);

    if (cmd->primitive == DRIVE_PRIM_OPEN_VOLTAGE && out->phase_mask_abc != 0x7U)
    {
        FocMod_ApplyTwoPhaseDuty(vd_v, vbus_v, out->phase_mask_abc, out->duty);
    }

    out->vd_v = vd_v;
    out->vq_v = vq_v;
    out->pwm_enable = true;
    foc->last_duty[0] = out->duty[0];
    foc->last_duty[1] = out->duty[1];
    foc->last_duty[2] = out->duty[2];
}
