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
static FOC_COLD void update_flux_observer(FocKernelState *foc,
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
    float next_angle =
        MathFast_Wrap2Pi(MathFast_Atan2(x2 - ls * i_beta_a, x1 - ls * i_alpha_a));
    float delta_angle = MathFast_WrapPi(next_angle - prev_angle);
    float raw_vel = delta_angle / dt_s;

    foc->observer_elec_rad = next_angle;
    foc->observer_elec_vel_rad_s += 0.05f * (raw_vel - foc->observer_elec_vel_rad_s);
    foc->observer_valid = isfinite(foc->observer_elec_vel_rad_s);
}
#endif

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
