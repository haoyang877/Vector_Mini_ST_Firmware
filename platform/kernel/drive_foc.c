#include "drive_foc.h"
#include "math_fast.h"

#include <math.h>
#include <string.h>

static void
svm_modulate(float mod_alpha, float mod_beta, float min_duty, float max_duty, float out_duty[3])
{
    /* 标准中点钳位 SVPWM + 高调制平底不连续调制（DPWM_MIN）+ 保相位六边形缩放 */
    const float sqrt3_half = 0.8660254038f;
    float va = mod_alpha;
    float vb = -0.5f * mod_alpha + sqrt3_half * mod_beta;
    float vc = -0.5f * mod_alpha - sqrt3_half * mod_beta;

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
        float blend = MathFast_Clamp((span - 0.78f) * 10.0f, 0.0f, 1.0f);
        float v_zero_min = (2.0f * min_duty - 1.0f) - v_min;
        v_zero += blend * (v_zero_min - v_zero);
    }

    float half_s = 0.5f * scale;
    float mid = 0.5f + 0.5f * v_zero;
    out_duty[0] = MathFast_Clamp(mid + half_s * va, min_duty, max_duty);
    out_duty[1] = MathFast_Clamp(mid + half_s * vb, min_duty, max_duty);
    out_duty[2] = MathFast_Clamp(mid + half_s * vc, min_duty, max_duty);
}

#define FOC_COLD PLAT_COLD_FUNC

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

static inline float foc_voltage_limit(const MotorConfig *cfg, float vbus_mod_v, float v_lin_v)
{
    (void)v_lin_v;
    float mod_ratio = MathFast_Clamp(cfg->tuning.overmod_max_ratio, 0.80f, 1.08f);
    return vbus_mod_v * 0.5773502692f * mod_ratio;
}

static inline float foc_apply_mtpa_fw_ref(const FocKernelState *foc,
                                          const MotorConfig *cfg,
                                          float d_ref_cmd,
                                          float iq_ref_a,
                                          float i_lim_a)
{
    float id_mtpa_a = 0.0f;
    float dl = cfg->electrical.ld_h - cfg->electrical.lq_h;
    /* 凸极 IPM 电机（Lq != Ld）解析 MTPA 最优 d 轴轨迹（冷函数脱离热 SRAM，SPMSM 零开销） */
    if (fabsf(d_ref_cmd) < 1e-6f && fabsf(dl) > 1e-6f && cfg->electrical.flux_wb > 1e-6f)
    {
        id_mtpa_a = compute_ipm_mtpa(dl, cfg->electrical.flux_wb, iq_ref_a);
    }
    return MathFast_Clamp(d_ref_cmd + id_mtpa_a + foc->fw_id_ref_a, -i_lim_a, i_lim_a);
}

static inline void foc_update_field_weakening(FocKernelState *foc,
                                              const MotorConfig *cfg,
                                              bool direct_dq_raw,
                                              float elec_vel_rad_s,
                                              float i_lim_a,
                                              float v_lin_v,
                                              float v_sq,
                                              float v_norm_hint,
                                              bool v_norm_ready,
                                              float dt_s)
{
    /* 电压圆外环弱磁：未接近线性圆上限且当前未弱磁时短路跳过 sqrtf 与冷弱磁函数 */
    if (!direct_dq_raw && cfg->tuning.fw_max_id_a > 0.01f)
    {
        float v_fw_thr = 0.94f * v_lin_v;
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
static inline float foc_voltage_limit(const MotorConfig *cfg, float vbus_mod_v, float v_lin_v)
{
    (void)cfg;
    (void)vbus_mod_v;
    return v_lin_v;
}

static inline float foc_apply_mtpa_fw_ref(const FocKernelState *foc,
                                          const MotorConfig *cfg,
                                          float d_ref_cmd,
                                          float iq_ref_a,
                                          float i_lim_a)
{
    (void)foc;
    (void)cfg;
    (void)iq_ref_a;
    return MathFast_Clamp(d_ref_cmd, -i_lim_a, i_lim_a);
}

static inline void foc_update_field_weakening(FocKernelState *foc,
                                              const MotorConfig *cfg,
                                              bool direct_dq_raw,
                                              float elec_vel_rad_s,
                                              float i_lim_a,
                                              float v_lin_v,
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
    (void)v_lin_v;
    (void)v_sq;
    (void)v_norm_hint;
    (void)v_norm_ready;
    (void)dt_s;
}
#endif

#if CFG_ENABLE_DEADTIME_COMP
static inline void foc_apply_deadtime_comp(const FocKernelState *foc,
                                           const MotorConfig *cfg,
                                           const BoardSpec *board,
                                           uint8_t primitive,
                                           float id_a,
                                           float iq_a,
                                           float cos_out,
                                           float sin_out,
                                           float dt_s,
                                           float out_duty[3])
{
    /* 逆变器死区非线性电压补偿：采用同步帧超前-滞后融合电流 0.5*(i_dq + i_dq_filt) 经 (cos_out, sin_out)
     * 超前反变换判极性：兼顾零基波相移、抑制过零区高频 ADC 噪声正反馈，并严格追踪饱和/标定工况真实电流方向。 */
    if (primitive == DRIVE_PRIM_CURRENT_DQ && cfg->tuning.deadtime_comp_gain > 0.0f &&
        board->deadtime_ns > 0U && dt_s > 1e-6f)
    {
        float inv_dt_s = (dt_s == 5e-5f) ? 20000.0f : (1.0f / dt_s);
        float dt_duty =
            ((float)board->deadtime_ns * 1e-9f * inv_dt_s) * cfg->tuning.deadtime_comp_gain;
        float id_dt = 0.5f * (id_a + foc->id_filtered_a);
        float iq_dt = 0.5f * (iq_a + foc->iq_filtered_a);
        float ia_dt = id_dt * cos_out - iq_dt * sin_out;
        float ib_alpha = -0.5f * ia_dt;
        float ib_beta = 0.8660254038f * (id_dt * sin_out + iq_dt * cos_out);
        const float i_abc[3] = {ia_dt, ib_alpha + ib_beta, ib_alpha - ib_beta};
        for (unsigned k = 0U; k < 3U; ++k)
        {
            float sgn = MathFast_Clamp(i_abc[k] * 4.0f, -1.0f, 1.0f);
            out_duty[k] =
                MathFast_Clamp(out_duty[k] + dt_duty * sgn, board->min_duty, board->max_duty);
        }
    }
}
#else
static inline void foc_apply_deadtime_comp(const FocKernelState *foc,
                                           const MotorConfig *cfg,
                                           const BoardSpec *board,
                                           uint8_t primitive,
                                           float id_a,
                                           float iq_a,
                                           float cos_out,
                                           float sin_out,
                                           float dt_s,
                                           float out_duty[3])
{
    (void)foc;
    (void)cfg;
    (void)board;
    (void)primitive;
    (void)id_a;
    (void)iq_a;
    (void)cos_out;
    (void)sin_out;
    (void)dt_s;
    (void)out_duty;
}
#endif

static FOC_COLD void apply_bus_pump_clamp(FocKernelState *foc,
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

/* 电压圆限幅 + 条件积分防饱和（零栈参纯寄存器冷函数，驻留 Flash）：
 * - 输入 int_d_cand/int_q_cand 通过 foc->prev_vd_v/prev_vq_v 暂存传递，返回 v_norm_v，
 *   并直接将饱和后的 (vd, vq) 写回 foc->prev_vd_v/prev_vq_v、防饱和积分写回 id/iq_integral_v。 */
static FOC_COLD float clamp_voltage_circle_cold(FocKernelState *foc,
                                                float raw_vd_v,
                                                float raw_vq_v,
                                                float err_d_a,
                                                float err_q_a,
                                                float ff_q_v,
                                                float v_max_v)
{
    float v_norm_v = sqrtf(raw_vd_v * raw_vd_v + raw_vq_v * raw_vq_v);
    float scale = v_max_v / v_norm_v;
    float vd_v = raw_vd_v * scale;
    float vq_v = raw_vq_v * scale;
    float int_d_v = ((raw_vd_v - vd_v) * err_d_a > 0.0f) ? foc->id_integral_v : foc->prev_vd_v;
    float int_q_v = ((raw_vq_v - vq_v) * err_q_a > 0.0f) ? foc->iq_integral_v : foc->prev_vq_v;
    float q_lo = MathFast_Clamp(-v_max_v - ff_q_v, -v_max_v, 0.0f);
    float q_hi = MathFast_Clamp(v_max_v - ff_q_v, 0.0f, v_max_v);
    foc->id_integral_v = MathFast_Clamp(int_d_v, -v_max_v, v_max_v);
    foc->iq_integral_v = MathFast_Clamp(int_q_v, q_lo, q_hi);
    foc->prev_vd_v = vd_v;
    foc->prev_vq_v = vq_v;
    return v_norm_v;
}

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

PLAT_FAST_NOINLINE void DriveFoc_StepFast(FocKernelState *foc,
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

    bool vbus_ok = (elec->valid && isfinite(elec->vbus_v) && elec->vbus_v > 1.0f);
    if (vbus_ok)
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
    /* 调制归一化吃限幅后的瞬时母线电压（50 us 实时抑制泵升/跌压纹波），阈值判定仍用慢滤波 vbus_v */
    float vbus_mod_v = vbus_ok ? MathFast_Clamp(elec->vbus_v, 0.6f * vbus_v, 1.4f * vbus_v) : vbus_v;
    float v_lin_v = vbus_mod_v * 0.5773502692f * 0.96f; /* SVPWM 线性圆极限留 4% 余量 */
    float v_max_v = foc_voltage_limit(cfg, vbus_mod_v, v_lin_v);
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
        float i_lim_a = MathFast_Clamp(cmd->current_limit_a, 0.0f, board->abs_max_phase_current_a);
        float id_ref_a = MathFast_Clamp(cmd->d_ref, -i_lim_a, i_lim_a);
        float iq_ref_a = MathFast_Clamp(cmd->q_ref, -i_lim_a, i_lim_a);

        if (!cmd->direct_dq_raw)
        {
            id_ref_a = foc_apply_mtpa_fw_ref(foc, cfg, cmd->d_ref, iq_ref_a, i_lim_a);
            float vbus_prot_v = fmaxf(vbus_v, elec->vbus_v);
            float v_regen_start = board->abs_max_bus_voltage_v - 3.5f;
            if (!board->has_brake_resistor && v_regen_start > board->abs_min_bus_voltage_v &&
                vbus_prot_v > v_regen_start)
            {
                apply_bus_pump_clamp(foc,
                                     vbus_prot_v - v_regen_start,
                                     elec_vel_rad_s * cfg->electrical.flux_wb,
                                     i_lim_a,
                                     &id_ref_a,
                                     &iq_ref_a);
            }
            if (fabsf(id_ref_a) > 1e-3f)
            {
                float iq_lim_a = sqrtf(fmaxf(i_lim_a * i_lim_a - id_ref_a * id_ref_a, 0.0f));
                iq_ref_a = MathFast_Clamp(iq_ref_a, -iq_lim_a, iq_lim_a);
            }
        }

        float we_dt = MathFast_Clamp(elec_vel_rad_s * dt_s, -0.35f, 0.35f);
        float ff_q_v = elec_vel_rad_s * cfg->electrical.flux_wb;

        float err_d_a = id_ref_a - id_a;
        float err_q_a = iq_ref_a - iq_a;

        /* 离散复矢量电流环 PI + 0.5 拍在途电压 Smith 预测（Kp * (0.5*dt/L) = pi*bw*dt 精确消元，
         * 适用于凸极/隐极全电机、零除法、稳态 prev_v==int+ff 严格无偏、积分吃真测误差保零静差） */
        float alpha = 0.0f;
        if (!cmd->direct_dq_raw && foc->prev_v_valid)
        {
            alpha = PLAT_PI * cfg->tuning.current_bandwidth_hz * dt_s;
            if (alpha > 0.45f)
            {
                alpha = 0.45f;
            }
        }
        float int_d_cand_v = foc->id_integral_v + cfg->tuning.id_ki * err_d_a * dt_s;
        float int_q_cand_v = foc->iq_integral_v + cfg->tuning.iq_ki * err_q_a * dt_s;
        float raw_vd_v = cfg->tuning.id_kp * err_d_a + int_d_cand_v -
                         alpha * (foc->prev_vd_v - foc->id_integral_v);
        float raw_vq_v = cfg->tuning.iq_kp * err_q_a + int_q_cand_v + ff_q_v -
                         alpha * (foc->prev_vq_v - foc->iq_integral_v - ff_q_v);

        /* 电压圆限幅 + 条件积分防饱和：
         * - 大阶跃 P 项触发电压圆限幅时仅冻结同向积分（绝不把积分器反向抽负拖慢上升沿）；
         * - 高反电势稳态饱和时把积分器钳回剩余可用电压余量 (v_max - ff_q)，确保退饱和零滞后恢复。 */
        float v_sq = raw_vd_v * raw_vd_v + raw_vq_v * raw_vq_v;
        float v_norm_v = 0.0f;
        bool v_norm_ready = false;
        if (v_sq > v_max_v * v_max_v && v_sq > 1e-12f)
        {
            foc->prev_vd_v = int_d_cand_v;
            foc->prev_vq_v = int_q_cand_v;
            v_norm_v = clamp_voltage_circle_cold(
                foc, raw_vd_v, raw_vq_v, err_d_a, err_q_a, ff_q_v, v_max_v);
            v_norm_ready = true;
            vd_v = foc->prev_vd_v;
            vq_v = foc->prev_vq_v;
        }
        else
        {
            vd_v = raw_vd_v;
            vq_v = raw_vq_v;
            foc->id_integral_v = MathFast_Clamp(
                int_d_cand_v - cfg->tuning.iq_kp * we_dt * err_q_a, -v_max_v, v_max_v);
            foc->iq_integral_v = MathFast_Clamp(
                int_q_cand_v + cfg->tuning.id_kp * we_dt * err_d_a, -v_max_v, v_max_v);
            foc->prev_vd_v = vd_v;
            foc->prev_vq_v = vq_v;
        }

        foc_update_field_weakening(foc,
                                   cfg,
                                   cmd->direct_dq_raw,
                                   elec_vel_rad_s,
                                   i_lim_a,
                                   v_lin_v,
                                   v_sq,
                                   v_norm_v,
                                   v_norm_ready,
                                   dt_s);
    }

    /* 1.5 拍 + 传感器采样延迟电角度超前补偿（小角 4-FMA 旋转 <0.05 us，超大超前角回退 SinCos） */
    float sin_out = sin_e;
    float cos_out = cos_e;
    if (!cmd->direct_dq_raw && fabsf(elec_vel_rad_s) > 1.0f)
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

    float inv_half_vbus = vbus_mod_v > 1.0f ? (2.0f / vbus_mod_v) : 0.0f;
    svm_modulate(v_alpha_v * inv_half_vbus,
                 v_beta_v * inv_half_vbus,
                 board->min_duty,
                 board->max_duty,
                 out->duty);

    /* 缓存限幅后的有效电机端子电压（死区补偿前，因软硬死区相抵），供下一拍磁链观测器严格对齐 [k-1,k] */
    foc->prev_v_alpha_v =
        ((2.0f * out->duty[0] - out->duty[1] - out->duty[2]) * (1.0f / 3.0f)) * vbus_mod_v;
    foc->prev_v_beta_v = ((out->duty[1] - out->duty[2]) * inv_sqrt3) * vbus_mod_v;
    foc->prev_v_valid = true;

    foc_apply_deadtime_comp(
        foc, cfg, board, cmd->primitive, id_a, iq_a, cos_out, sin_out, dt_s, out->duty);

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
