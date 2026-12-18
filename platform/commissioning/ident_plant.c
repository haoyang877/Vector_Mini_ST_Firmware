#include "commissioning_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define COMM_COLD PLAT_COLD_FUNC

COMM_COLD CommissioningStepStatus Comm_StepIdentifyRl(CommissioningRunner *runner,
                                                      const CommFastInput *in,
                                                      CommissioningDriveRequest *out_drive,
                                                      uint32_t *out_fault_bit)
{
    const float dt_s = in->dt_s;
    const float ia_a = in->ia_a;
    /*
     * 死区自抵消电参数辨识（适配真实逆变器 200 ns 死区与 MOS 管压降）：
     * - Stage 0 / Stage 1：两档稳态直流电流 (I_low, I_high) 斜率法求 Rs = (V_hi - V_lo)/(I_hi - I_lo)，
     *   同时提取等效死区压降 V_dead = V_hi - Rs * I_hi，彻底消除零偏与死区导致的阻值偏高。
     * - Stage 2：以 V_hi 为直流偏置叠加单极性方波，保持相电流全程 > 0 不过零（杜绝死区极性翻转），
     *   在避开 PWM/ADC 流水延迟后的窗口内做梯形积分求电感 L = ∫(V - V_dead - Rs*i)dt / Δi。
     */
    const uint32_t rs_settle_ticks = 3000U;
    const uint32_t rs_sample_ticks = 2000U;
    const uint32_t l_half_period_ticks = 6U;
    const uint32_t l_total_ticks = 4000U;

    out_drive->primitive = DRIVE_PRIM_OPEN_VOLTAGE;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;
    out_drive->elec_angle_q15 = 0U;
    out_drive->q_ref = 0.0f;

    if (runner->stage == 0U || runner->stage == 1U)
    {
        float i_target = (runner->stage == 0U) ? fmaxf(0.30f, 0.35f * runner->test_current_a)
                                               : runner->test_current_a;
        if (runner->stage_ticks < rs_settle_ticks)
        {
            float err_i = i_target - ia_a;
            float dv_step = MathFast_Clamp(0.004f * err_i, -0.004f, 0.004f);
            runner->test_voltage_v = MathFast_Clamp(runner->test_voltage_v + dv_step, 0.15f, 8.0f);
        }
        else
        {
            runner->task.rl.accum_v += runner->test_voltage_v;
            runner->task.rl.accum_i += ia_a;
            runner->sample_count++;
        }
        out_drive->d_ref = runner->test_voltage_v;
        runner->stage_ticks++;
        uint32_t stage_pct = (runner->stage_ticks * 25U) / (rs_settle_ticks + rs_sample_ticks);
        runner->progress_pct = (uint8_t)(runner->stage * 25U + stage_pct);

        if (runner->stage_ticks >= rs_settle_ticks + rs_sample_ticks)
        {
            float mean_v = runner->task.rl.accum_v / (float)runner->sample_count;
            float mean_i = runner->task.rl.accum_i / (float)runner->sample_count;
            if (!isfinite(mean_i) || mean_i < 0.05f)
            {
                *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                return COMM_STEP_FAILED;
            }
            if (runner->stage == 0U)
            {
                runner->task.rl.v_low_v = mean_v;
                runner->task.rl.i_low_a = mean_i;
                runner->stage = 1U;
            }
            else
            {
                float dv = mean_v - runner->task.rl.v_low_v;
                float di = mean_i - runner->task.rl.i_low_a;
                if (!isfinite(dv) || !isfinite(di) || di < 0.15f || dv <= 0.01f)
                {
                    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                    return COMM_STEP_FAILED;
                }
                runner->result.rs_ohm = dv / di;
                runner->task.rl.v_dead_v = mean_v - runner->result.rs_ohm * mean_i;
                runner->test_voltage_v = mean_v;
                runner->stage = 2U;
            }
            runner->stage_ticks = 0U;
            runner->task.rl.accum_v = 0.0f;
            runner->task.rl.accum_i = 0.0f;
            runner->task.rl.accum_di_dt = 0.0f;
            runner->sample_count = 0U;
            runner->task.rl.prev_i_a = ia_a;
        }
        return COMM_STEP_RUNNING;
    }

    uint32_t phase_in_half = runner->stage_ticks % l_half_period_ticks;
    bool pos_half = ((runner->stage_ticks / l_half_period_ticks) & 1U) == 0U;
    /* 严格约束方波谷值高于 v_low，确保高低阻/高低感电机全程单极性电流不过零 */
    float dv_span = fmaxf(0.15f, runner->test_voltage_v - runner->task.rl.v_low_v);
    float v_ac = fminf(3.0f, 0.85f * dv_span);
    float v_applied = runner->test_voltage_v + (pos_half ? v_ac : -v_ac);
    out_drive->d_ref = v_applied;

    /* 避开前 200 拍瞬态与每半周前 2 拍 PWM/ADC 流水延迟，采用梯形积分消除微分噪声与残余偏置 */
    if (runner->stage_ticks >= 200U && phase_in_half >= 2U && phase_in_half < l_half_period_ticks)
    {
        float i_mid = 0.5f * (ia_a + runner->task.rl.prev_i_a);
        float v_ind = v_applied - runner->task.rl.v_dead_v - runner->result.rs_ohm * i_mid;
        float di = ia_a - runner->task.rl.prev_i_a;
        float sign = pos_half ? 1.0f : -1.0f;
        runner->task.rl.accum_v += sign * v_ind * dt_s;
        runner->task.rl.accum_di_dt += sign * di;
        runner->sample_count++;
    }
    runner->task.rl.prev_i_a = ia_a;
    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)(50U + (runner->stage_ticks * 50U) / l_total_ticks);

    if (runner->stage_ticks >= l_total_ticks)
    {
        if (runner->sample_count < 40U || runner->task.rl.accum_di_dt <= 0.1f ||
            runner->task.rl.accum_v <= 0.0f)
        {
            *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
            return COMM_STEP_FAILED;
        }
        float l_est = runner->task.rl.accum_v / runner->task.rl.accum_di_dt;
        runner->result.ld_h = l_est;
        runner->result.lq_h = l_est;
        runner->result.has_rl = true;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_USER;
    }
    return COMM_STEP_RUNNING;
}

/*
 * 两档恒流同步拖转在线辨识极对数与永磁磁链（零电角零位依赖、死区与相阻压降自抵消）：
 * - Stage 0 (0.25s)：d 轴斜坡吸合锁相；
 * - Stage 1 (1.60s)：匀加速至 f1=15 Hz 同步稳转 1.2 s，采集机械位移与稳态 (vd1, vq1, id1, iq1)；
 * - Stage 2 (1.60s)：按母线余量自适应加速至 f2=35 Hz（或 24 Hz）同步稳转 1.2 s，两档作差消去
 *   逆变器死区与相阻偏置，取向量幅值消去负载角 δ 求得永磁磁链 Ψ，并互校验无失步后合算精确极对数 pp；
 * - Stage 3 (0.15s)：平滑减速停稳后释放关波并落盘 Page B。
 */
COMM_COLD CommissioningStepStatus Comm_StepIdentifyFluxPp(CommissioningRunner *runner,
                                                          const CommFastInput *in,
                                                          CommissioningDriveRequest *out_drive,
                                                          uint32_t *out_fault_bit)
{
    const float dt_s = in->dt_s;
    const float id_a = in->id_a;
    const float iq_a = in->iq_a;
    const float vd_v = in->vd_v;
    const float vq_v = in->vq_v;
    const float vbus_v = in->vbus_v;
    const SensorRaw *rotor_raw = in->rotor_raw;
    const uint32_t align_ticks = 5000U;   /* 0.25 s */
    const uint32_t ramp_ticks = 6000U;    /* 0.30 s */
    const uint32_t settle_ticks = 2000U;  /* 0.10 s */
    const uint32_t sample_ticks = 24000U; /* 1.20 s */
    const uint32_t decel_ticks = 3000U;   /* 0.15 s */
    const uint32_t run_stage_total = ramp_ticks + settle_ticks + sample_ticks;

    if (rotor_raw == NULL || !rotor_raw->valid)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;
    out_drive->q_ref = 0.0f;

    if (runner->stage == 0U)
    {
        float ramp = runner->stage_ticks < 1000U ? ((float)(runner->stage_ticks + 1U) * 0.001f)
                                                 : 1.0f;
        out_drive->d_ref = runner->test_current_a * ramp;
        out_drive->elec_angle_q15 = 0U;
        runner->stage_ticks++;
        runner->progress_pct = (uint8_t)((runner->stage_ticks * 8U) / align_ticks);
        if (runner->stage_ticks >= align_ticks)
        {
            runner->task.flux.phase_u32 = 0U;
            runner->task.flux.phase_start_u32 = 0U;
            runner->task.flux.elec_wraps = 0U;
            runner->task.flux.prev_raw_q15 = rotor_raw->angle_q15;
            runner->task.flux.mech_sum = 0;
            runner->task.flux.vd_sum = 0.0f;
            runner->task.flux.vq_sum = 0.0f;
            runner->task.flux.id_sum = 0.0f;
            runner->task.flux.iq_sum = 0.0f;
            runner->sample_count = 0U;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
        }
        return COMM_STEP_RUNNING;
    }

    if (runner->stage == 1U || runner->stage == 2U)
    {
        float f_start = (runner->stage == 1U) ? 0.0f : runner->task.flux.freq1_hz;
        float f_target =
            (runner->stage == 1U) ? runner->task.flux.freq1_hz : runner->task.flux.freq2_hz;
        float f_now = f_target;
        if (runner->stage_ticks < ramp_ticks)
        {
            float frac = (float)runner->stage_ticks / (float)ramp_ticks;
            f_now = f_start + (f_target - f_start) * frac;
        }
        uint32_t step_u32 = (uint32_t)(f_now * dt_s * 4294967296.0f + 0.5f);
        uint32_t prev_phase = runner->task.flux.phase_u32;
        runner->task.flux.phase_u32 += step_u32;
        out_drive->d_ref = runner->test_current_a;
        out_drive->elec_angle_q15 = (uint16_t)(runner->task.flux.phase_u32 >> 16U);

        int16_t d_mech = (int16_t)(rotor_raw->angle_q15 - runner->task.flux.prev_raw_q15);
        runner->task.flux.prev_raw_q15 = rotor_raw->angle_q15;

        if (runner->stage_ticks >= ramp_ticks + settle_ticks)
        {
            if (runner->sample_count == 0U)
            {
                runner->task.flux.phase_start_u32 = prev_phase;
                runner->task.flux.elec_wraps = 0U;
            }
            if (runner->task.flux.phase_u32 < prev_phase)
            {
                runner->task.flux.elec_wraps++;
            }
            runner->task.flux.mech_sum += (int32_t)d_mech;
            runner->task.flux.vd_sum += vd_v;
            runner->task.flux.vq_sum += vq_v;
            runner->task.flux.id_sum += id_a;
            runner->task.flux.iq_sum += iq_a;
            runner->sample_count++;
        }

        runner->stage_ticks++;
        uint32_t base_pct = (runner->stage == 1U) ? 8U : 52U;
        runner->progress_pct =
            (uint8_t)(base_pct + (runner->stage_ticks * 44U) / run_stage_total);

        if (runner->stage_ticks >= run_stage_total)
        {
            if (runner->sample_count < 1000U)
            {
                *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                return COMM_STEP_FAILED;
            }
            float inv_n = 1.0f / (float)runner->sample_count;
            float vd_m = runner->task.flux.vd_sum * inv_n;
            float vq_m = runner->task.flux.vq_sum * inv_n;
            float id_m = runner->task.flux.id_sum * inv_n;
            float iq_m = runner->task.flux.iq_sum * inv_n;
            int32_t abs_mech = runner->task.flux.mech_sum >= 0 ? runner->task.flux.mech_sum
                                                               : -runner->task.flux.mech_sum;
            if (abs_mech < 4096)
            {
                *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                return COMM_STEP_FAILED;
            }
            float elec_revs =
                (float)runner->task.flux.elec_wraps +
                ((float)runner->task.flux.phase_u32 - (float)runner->task.flux.phase_start_u32) *
                    (1.0f / 4294967296.0f);
            float mech_revs = (float)abs_mech / 65536.0f;
            float pp_stage = elec_revs / mech_revs;
            float f_actual = elec_revs / ((float)runner->sample_count * dt_s);
            float v_max = (vbus_v > 1.0f ? vbus_v : 24.0f) * 0.5773502692f * 0.96f;
            float v_mag = sqrtf(vd_m * vd_m + vq_m * vq_m);

            if (runner->stage == 1U)
            {
                if (!isfinite(pp_stage) || pp_stage < 0.7f || pp_stage > 66.0f ||
                    v_mag >= 0.90f * v_max)
                {
                    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                    return COMM_STEP_FAILED;
                }
                runner->task.flux.vd1 = vd_m;
                runner->task.flux.vq1 = vq_m;
                runner->task.flux.id1 = id_m;
                runner->task.flux.iq1 = iq_m;
                runner->task.flux.pp1 = pp_stage;
                runner->task.flux.mech_sum1 = runner->task.flux.mech_sum;
                runner->task.flux.elec_revs1 = elec_revs;
                runner->task.flux.freq1_hz = f_actual;
                if (v_mag > 0.55f * v_max)
                {
                    runner->task.flux.freq2_hz = 24.0f;
                }
                runner->task.flux.mech_sum = 0;
                runner->task.flux.elec_wraps = 0U;
                runner->task.flux.vd_sum = 0.0f;
                runner->task.flux.vq_sum = 0.0f;
                runner->task.flux.id_sum = 0.0f;
                runner->task.flux.iq_sum = 0.0f;
                runner->sample_count = 0U;
                runner->stage = 2U;
                runner->stage_ticks = 0U;
            }
            else
            {
                bool same_dir = (runner->task.flux.mech_sum1 > 0 && runner->task.flux.mech_sum > 0) ||
                                (runner->task.flux.mech_sum1 < 0 && runner->task.flux.mech_sum < 0);
                float pp_tol = fmaxf(0.5f, 0.08f * runner->task.flux.pp1);
                if (!same_dir || fabsf(pp_stage - runner->task.flux.pp1) > pp_tol ||
                    v_mag >= 0.94f * v_max)
                {
                    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                    return COMM_STEP_FAILED;
                }
                int32_t abs_m1 = runner->task.flux.mech_sum1 >= 0 ? runner->task.flux.mech_sum1
                                                                  : -runner->task.flux.mech_sum1;
                float pp_comb = (runner->task.flux.elec_revs1 + elec_revs) /
                                ((float)(abs_m1 + abs_mech) / 65536.0f);
                int32_t pp_int = Comm_RoundI32(pp_comb);
                if (pp_int < 1 || pp_int > 64 || fabsf(pp_comb - (float)pp_int) > 0.25f)
                {
                    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                    return COMM_STEP_FAILED;
                }

                float w1 = PLAT_TWO_PI * runner->task.flux.freq1_hz;
                float w2 = PLAT_TWO_PI * f_actual;
                float dw = w2 - w1;
                if (dw < 10.0f)
                {
                    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                    return COMM_STEP_FAILED;
                }
                /* 补偿 1.5 拍 PWM/采样等效相位延迟，提升高阻电机两档差分磁链精度 */
                float lag1 = 1.5f * dt_s * w1;
                float lag2 = 1.5f * dt_s * w2;
                float vd1_c = runner->task.flux.vd1 + lag1 * runner->task.flux.vq1;
                float vq1_c = runner->task.flux.vq1 - lag1 * runner->task.flux.vd1;
                float vd2_c = vd_m + lag2 * vq_m;
                float vq2_c = vq_m - lag2 * vd_m;

                float rs = runner->cfg_copy.electrical.rs_ohm;
                float ld = runner->cfg_copy.electrical.ld_h;
                float dvd = (vd2_c - vd1_c) - rs * (id_m - runner->task.flux.id1);
                float dvq = (vq2_c - vq1_c) - rs * (iq_m - runner->task.flux.iq1) -
                            ld * (w2 * id_m - w1 * runner->task.flux.id1);
                float flux_wb = sqrtf(dvd * dvd + dvq * dvq) / dw;
                if (!isfinite(flux_wb) || flux_wb < 0.0001f || flux_wb > 0.5f)
                {
                    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                    return COMM_STEP_FAILED;
                }
                runner->result.pole_pairs = (uint8_t)pp_int;
                runner->result.flux_wb = flux_wb;
                runner->result.has_flux = true;
                runner->stage = 3U;
                runner->stage_ticks = 0U;
            }
        }
        return COMM_STEP_RUNNING;
    }

    /* Stage 3: 平滑减速停转后安全释放 */
    float dec_frac = 1.0f - ((float)runner->stage_ticks / (float)decel_ticks);
    float f_dec = runner->task.flux.freq2_hz * MathFast_Clamp(dec_frac, 0.0f, 1.0f);
    uint32_t step_u32 = (uint32_t)(f_dec * dt_s * 4294967296.0f + 0.5f);
    runner->task.flux.phase_u32 += step_u32;
    out_drive->d_ref = runner->test_current_a * MathFast_Clamp(dec_frac, 0.0f, 1.0f);
    out_drive->elec_angle_q15 = (uint16_t)(runner->task.flux.phase_u32 >> 16U);
    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)(96U + (runner->stage_ticks * 4U) / decel_ticks);

    if (runner->stage_ticks >= decel_ticks)
    {
        runner->completed_task = COMM_TASK_IDENTIFY_FLUX_PP;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_USER;
    }
    return COMM_STEP_RUNNING;
}

COMM_COLD CommissioningStepStatus Comm_StepIdentifyLoad(CommissioningRunner *runner,
                                                        const CommFastInput *in,
                                                        CommissioningDriveRequest *out_drive,
                                                        uint32_t *out_fault_bit)
{
    const float dt_s = in->dt_s;
    const float iq_a = in->iq_a;
    const AxisFeedback *fb = in->fb;
    /*
     * 离线一键负载自辨识（复用 DRIVE_PRIM_CURRENT_DQ 闭环换向，绝不破坏运行态稳定性）：
     *   Stage 0..3: 四档恒速 (+v1, +v2, -v1, -v2) 稳态回归 → 精确解出 B (粘性阻尼)、tau_c (库仑摩擦)、tau_bias (静态偏置)
     *   Stage 4:    对称交替方波力矩激励（行程有界）→ 扣除摩擦与偏置后最小二乘解出等效总惯量 J_eq
     */
    if (fb == NULL || (fb->health_flags & SENSOR_HEALTH_ROTOR_ONLINE) == 0U)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    const MotorConfig *cfg = &runner->cfg_copy;
    const LoadModel *load = &runner->load_copy;
    float g = load->transmission.trans_ratio_rad_per_unit;
    float v1 = 8.0f / g;
    float v2 = 18.0f / g;
    float v_targets[4] = {v1, v2, -v1, -v2};

    float motor_tau = iq_a * cfg->electrical.torque_constant_nm_per_a;
    float out_effort = LoadModel_MotorTorqueToOutputEffort(load, motor_tau, fb->joint_vel_rad_s);

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = false;
    out_drive->d_ref = 0.0f;

    if (runner->stage < 4U)
    {
        const uint32_t settle_ticks = 8000U; /* 400 ms 充分稳速 */
        const uint32_t sample_ticks = 3000U; /* 150 ms 采集均值 */
        Comm_DriveOutputVelPi(runner, v_targets[runner->stage], fb->joint_vel_rad_s, dt_s, out_drive);

        if (runner->stage_ticks >= settle_ticks)
        {
            runner->task.load.accum_effort += out_effort;
            runner->sample_count++;
        }
        runner->stage_ticks++;
        runner->progress_pct = (uint8_t)((runner->stage * 18U) + (runner->stage_ticks * 18U) /
                                                                     (settle_ticks + sample_ticks));

        if (runner->stage_ticks >= settle_ticks + sample_ticks)
        {
            runner->task.load.steady_effort[runner->stage] =
                runner->task.load.accum_effort /
                (float)(runner->sample_count > 0U ? runner->sample_count : 1U);
            runner->stage++;
            runner->stage_ticks = 0U;
            runner->task.load.accum_effort = 0.0f;
            runner->sample_count = 0U;

            if (runner->stage == 4U)
            {
                /* 联立 4 档稳态出力解出 B, tau_bias, tau_c */
                float e_p1 = runner->task.load.steady_effort[0];
                float e_p2 = runner->task.load.steady_effort[1];
                float e_n1 = runner->task.load.steady_effort[2];
                float e_n2 = runner->task.load.steady_effort[3];

                float b_est = ((e_p2 - e_p1) + (e_n1 - e_n2)) / (2.0f * (v2 - v1));
                if (b_est < 0.0f)
                {
                    b_est = 0.0f;
                }
                float bias_est = 0.5f * (e_p1 + e_n1);
                float coulomb_est = 0.5f * (e_p1 - e_n1) - b_est * v1;
                if (coulomb_est < 0.0f)
                {
                    coulomb_est = 0.0f;
                }

                runner->result.load_viscous_damping = b_est;
                runner->result.load_static_bias_effort = bias_est;
                runner->result.load_coulomb_friction = coulomb_est;
                runner->task.load.prev_vel = fb->joint_vel_rad_s;
                runner->task.load.acc_num = 0.0f;
                runner->task.load.acc_den = 0.0f;
            }
        }
        return COMM_STEP_RUNNING;
    }

    /* Stage 4: 对称交替加减速脉冲辨识等效总惯量 J_eq（每 40 ms 翻转方向，行程与速度双重有界） */
    const uint32_t half_cycle = 800U;   /* 40 ms */
    const uint32_t total_ticks = 6400U; /* 320 ms (4 个完整周期) */
    const uint32_t diff_window = 80U;   /* 4 ms 差分窗口抑制 PLL 与量化噪声 */
    bool pos_pulse = ((runner->stage_ticks / half_cycle) & 1U) == 0U;
    float i_exc = fminf(2.0f, 0.45f * cfg->limits.current_limit_a);
    float v_cap = fminf(0.80f * cfg->limits.max_speed, 24.0f / g);
    float dir = (float)load->transmission.output_direction;
    /* 叠加静态偏置补偿，使往返速度对称；触及安全速度包络时退回偏置滑行防反电势饱和 */
    float bias_iq =
        LoadModel_OutputEffortToMotorTorque(load, runner->result.load_static_bias_effort, 0.0f) /
        cfg->electrical.torque_constant_nm_per_a;
    bool hit_vcap =
        (pos_pulse && fb->joint_vel_rad_s > v_cap) || (!pos_pulse && fb->joint_vel_rad_s < -v_cap);
    float exc_cmd = hit_vcap ? 0.0f : (pos_pulse ? i_exc : -i_exc);
    out_drive->q_ref = MathFast_Clamp(
        exc_cmd * dir + bias_iq, -cfg->limits.current_limit_a, cfg->limits.current_limit_a);

    if ((runner->stage_ticks % diff_window) == 0U && runner->stage_ticks >= half_cycle)
    {
        float phase_in_half = (float)(runner->stage_ticks % half_cycle);
        float alpha =
            (fb->joint_vel_rad_s - runner->task.load.prev_vel) / ((float)diff_window * dt_s);
        runner->task.load.prev_vel = fb->joint_vel_rad_s;

        /* 避开换向瞬态、零速过零点与速度饱和区，提取纯加速度主导样本做最小二乘 */
        if (!hit_vcap && phase_in_half >= 240.0f && phase_in_half < (float)(half_cycle - 40U) &&
            fabsf(fb->joint_vel_rad_s) > (0.5f / g) && fabsf(fb->joint_vel_rad_s) < v_cap * 0.95f &&
            fabsf(alpha) > (1.0f / g))
        {
            float sign_v = fb->joint_vel_rad_s >= 0.0f ? 1.0f : -1.0f;
            float modeled_drag = runner->result.load_static_bias_effort +
                                 runner->result.load_viscous_damping * fb->joint_vel_rad_s +
                                 runner->result.load_coulomb_friction * sign_v;
            float net_effort = out_effort - modeled_drag;
            /* 工具变量回归 J = sum(tau^2)/sum(tau*alpha)：消除带噪差分 alpha 平方导致的 EIV 向下衰减偏置 */
            if (net_effort * alpha > 0.0f)
            {
                runner->task.load.acc_num += net_effort * net_effort;
                runner->task.load.acc_den += net_effort * alpha;
            }
        }
    }

    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)(72U + (runner->stage_ticks * 28U) / total_ticks);

    if (runner->stage_ticks >= total_ticks)
    {
        if (runner->task.load.acc_den <= 1e-6f || runner->task.load.acc_num <= 0.0f)
        {
            *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
            return COMM_STEP_FAILED;
        }
        runner->result.load_inertia_eq = runner->task.load.acc_num / runner->task.load.acc_den;
        runner->result.has_load_id = true;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_USER;
    }
    return COMM_STEP_RUNNING;
}
