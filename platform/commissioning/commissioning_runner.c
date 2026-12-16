#include "commissioning_port.h"
#include "axis_runtime.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

PlatformStatus Commissioning_Start(CommissioningRunner *runner,
                                   CommissioningTaskId task_id,
                                   ServiceScratch *scratch,
                                   const MotorConfig *cfg,
                                   const LoadModel *load)
{
    if (runner == NULL || scratch == NULL || cfg == NULL || load == NULL ||
        task_id == COMM_TASK_NONE)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    memset(runner, 0, sizeof(*runner));
    runner->active_task = task_id;
    runner->scratch = scratch;
    runner->cfg_copy = *cfg;
    runner->load_copy = *load;
    runner->detected_dir = 1;
    runner->dual_sin_min = 4095U;
    runner->dual_cos_min = 4095U;
    runner->test_current_a = fminf(2.0f, 0.5f * cfg->limits.current_limit_a);
    float i_low_target = fmaxf(0.30f, 0.35f * runner->test_current_a);
    runner->test_voltage_v = fminf(3.0f, i_low_target * cfg->electrical.rs_ohm);
    if (runner->test_voltage_v < 0.25f)
    {
        runner->test_voltage_v = 0.25f;
    }
    if (task_id == COMM_TASK_CALIB_ROTOR_LUT)
    {
        memset(&scratch->rotor_ws, 0, sizeof(scratch->rotor_ws));
    }
    return PLAT_OK;
}

/* 复用的高刚度稳速 PI（供 ID_LOAD 与双编标定共用，保持输出轴恒速且零重复代码） */
static void drive_output_vel_pi(CommissioningRunner *runner,
                                float v_ref,
                                float vel_fb,
                                float dt_s,
                                CommissioningDriveRequest *out_drive)
{
    const MotorConfig *cfg = &runner->cfg_copy;
    const LoadModel *load = &runner->load_copy;
    float g = load->transmission.trans_ratio_rad_per_unit;
    float v_err = v_ref - vel_fb;
    float kp_i = 0.50f * g;
    float ki_i = 8.0f * g;
    float i_lim = fminf(cfg->limits.current_limit_a, 6.0f);
    runner->load_vel_integral =
        MathFast_Clamp(runner->load_vel_integral + ki_i * v_err * dt_s, -i_lim, i_lim);
    float dir = (float)load->transmission.output_direction;
    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = false;
    out_drive->d_ref = 0.0f;
    out_drive->q_ref =
        MathFast_Clamp((kp_i * v_err + runner->load_vel_integral) * dir, -i_lim, i_lim);
}

/* 原地 3 点圆周平滑 [1, 2, 1]/4（仅占 6 B 栈，供转子 LUT 与霍尔 LUT 共用） */
static void smooth_circular_lut(int16_t *lut, uint32_t n)
{
    if (lut == NULL || n < 4U)
    {
        return;
    }
    int32_t first = lut[0];
    int32_t prev = lut[n - 1U];
    for (uint32_t i = 0U; i < n; ++i)
    {
        int32_t curr = lut[i];
        int32_t next = (i + 1U < n) ? lut[i + 1U] : first;
        lut[i] = (int16_t)((prev + 2 * curr + next + 2) >> 2);
        prev = curr;
    }
}

static int32_t round_i32(float x)
{
    return (int32_t)(x >= 0.0f ? (x + 0.5f) : (x - 0.5f));
}

/* 复用 Stage 0(吸合对齐) + Stage 1(单电周期自动判向并稳停于 θe=0)，返回 0=运行 1=完成 -1=失败 */
static int step_align_and_probe_dir(CommissioningRunner *runner,
                                    const SensorRaw *rotor_raw,
                                    CommissioningDriveRequest *out_drive,
                                    uint32_t *out_fault_bit)
{
    const uint32_t align_ticks = 4000U;
    const uint32_t sweep_ticks = 3000U;
    const uint32_t settle_ticks = 1000U;

    if (rotor_raw == NULL || !rotor_raw->valid)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return -1;
    }

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;
    out_drive->d_ref = runner->test_current_a;
    out_drive->q_ref = 0.0f;

    if (runner->stage == 0U)
    {
        out_drive->elec_angle_q15 = 0U;
        runner->stage_ticks++;
        if (runner->stage_ticks >= align_ticks)
        {
            runner->prev_raw_q15 = rotor_raw->angle_q15;
            runner->angle_sum_q15 = 0;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
        }
        return 0;
    }

    if (runner->stage_ticks < sweep_ticks)
    {
        out_drive->elec_angle_q15 =
            (uint16_t)(((uint32_t)runner->stage_ticks * 65536U) / sweep_ticks);
        int16_t d = (int16_t)(rotor_raw->angle_q15 - runner->prev_raw_q15);
        runner->prev_raw_q15 = rotor_raw->angle_q15;
        runner->angle_sum_q15 += (int64_t)d;
    }
    else
    {
        out_drive->elec_angle_q15 = 0U;
    }

    runner->stage_ticks++;
    if (runner->stage_ticks >= sweep_ticks + settle_ticks)
    {
        uint32_t pp = runner->cfg_copy.electrical.pole_pairs > 0U
                          ? runner->cfg_copy.electrical.pole_pairs
                          : 1U;
        int64_t abs_move =
            runner->angle_sum_q15 >= 0 ? runner->angle_sum_q15 : -runner->angle_sum_q15;
        if (abs_move < (int64_t)(32768U / pp))
        {
            *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
            return -1;
        }
        runner->detected_dir = (runner->angle_sum_q15 >= 0) ? 1 : -1;
        uint16_t raw_q15 = rotor_raw->angle_q15;
        runner->angle_anchor_q15 =
            (runner->detected_dir < 0) ? (uint16_t)(0U - raw_q15) : raw_q15;
        runner->angle_sum_q15 = 0;
        runner->sample_count = 0U;
        runner->stage = 2U;
        runner->stage_ticks = 0U;
        return 1;
    }
    return 0;
}

static CommissioningStepStatus step_identify_rl(CommissioningRunner *runner,
                                                float dt_s,
                                                float ia_a,
                                                CommissioningDriveRequest *out_drive,
                                                uint32_t *out_fault_bit)
{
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
            runner->accum_v += runner->test_voltage_v;
            runner->accum_i += ia_a;
            runner->sample_count++;
        }
        out_drive->d_ref = runner->test_voltage_v;
        runner->stage_ticks++;
        uint32_t stage_pct = (runner->stage_ticks * 25U) / (rs_settle_ticks + rs_sample_ticks);
        runner->progress_pct = (uint8_t)(runner->stage * 25U + stage_pct);

        if (runner->stage_ticks >= rs_settle_ticks + rs_sample_ticks)
        {
            float mean_v = runner->accum_v / (float)runner->sample_count;
            float mean_i = runner->accum_i / (float)runner->sample_count;
            if (!isfinite(mean_i) || mean_i < 0.05f)
            {
                *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                return COMM_STEP_FAILED;
            }
            if (runner->stage == 0U)
            {
                runner->v_low_v = mean_v;
                runner->i_low_a = mean_i;
                runner->stage = 1U;
            }
            else
            {
                float dv = mean_v - runner->v_low_v;
                float di = mean_i - runner->i_low_a;
                if (!isfinite(dv) || !isfinite(di) || di < 0.15f || dv <= 0.01f)
                {
                    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                    return COMM_STEP_FAILED;
                }
                runner->result.rs_ohm = dv / di;
                runner->v_dead_v = mean_v - runner->result.rs_ohm * mean_i;
                runner->test_voltage_v = mean_v;
                runner->stage = 2U;
            }
            runner->stage_ticks = 0U;
            runner->accum_v = 0.0f;
            runner->accum_i = 0.0f;
            runner->accum_di_dt = 0.0f;
            runner->sample_count = 0U;
            runner->prev_i_a = ia_a;
        }
        return COMM_STEP_RUNNING;
    }

    uint32_t phase_in_half = runner->stage_ticks % l_half_period_ticks;
    bool pos_half = ((runner->stage_ticks / l_half_period_ticks) & 1U) == 0U;
    /* 严格约束方波谷值高于 v_low，确保高低阻/高低感电机全程单极性电流不过零 */
    float dv_span = fmaxf(0.15f, runner->test_voltage_v - runner->v_low_v);
    float v_ac = fminf(3.0f, 0.85f * dv_span);
    float v_applied = runner->test_voltage_v + (pos_half ? v_ac : -v_ac);
    out_drive->d_ref = v_applied;

    /* 避开前 200 拍瞬态与每半周前 2 拍 PWM/ADC 流水延迟，采用梯形积分消除微分噪声与残余偏置 */
    if (runner->stage_ticks >= 200U && phase_in_half >= 2U && phase_in_half < l_half_period_ticks)
    {
        float i_mid = 0.5f * (ia_a + runner->prev_i_a);
        float v_ind = v_applied - runner->v_dead_v - runner->result.rs_ohm * i_mid;
        float di = ia_a - runner->prev_i_a;
        float sign = pos_half ? 1.0f : -1.0f;
        runner->accum_v += sign * v_ind * dt_s;
        runner->accum_di_dt += sign * di;
        runner->sample_count++;
    }
    runner->prev_i_a = ia_a;
    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)(50U + (runner->stage_ticks * 50U) / l_total_ticks);

    if (runner->stage_ticks >= l_total_ticks)
    {
        if (runner->sample_count < 40U || runner->accum_di_dt <= 0.1f || runner->accum_v <= 0.0f)
        {
            *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
            return COMM_STEP_FAILED;
        }
        float l_est = runner->accum_v / runner->accum_di_dt;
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

static CommissioningStepStatus step_identify_load(CommissioningRunner *runner,
                                                  float dt_s,
                                                  float iq_a,
                                                  const AxisFeedback *fb,
                                                  CommissioningDriveRequest *out_drive,
                                                  uint32_t *out_fault_bit)
{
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
        drive_output_vel_pi(runner, v_targets[runner->stage], fb->joint_vel_rad_s, dt_s, out_drive);

        if (runner->stage_ticks >= settle_ticks)
        {
            runner->accum_v += out_effort;
            runner->sample_count++;
        }
        runner->stage_ticks++;
        runner->progress_pct = (uint8_t)((runner->stage * 18U) + (runner->stage_ticks * 18U) /
                                                                     (settle_ticks + sample_ticks));

        if (runner->stage_ticks >= settle_ticks + sample_ticks)
        {
            runner->load_steady_effort[runner->stage] =
                runner->accum_v / (float)(runner->sample_count > 0U ? runner->sample_count : 1U);
            runner->stage++;
            runner->stage_ticks = 0U;
            runner->accum_v = 0.0f;
            runner->sample_count = 0U;

            if (runner->stage == 4U)
            {
                /* 联立 4 档稳态出力解出 B, tau_bias, tau_c */
                float e_p1 = runner->load_steady_effort[0];
                float e_p2 = runner->load_steady_effort[1];
                float e_n1 = runner->load_steady_effort[2];
                float e_n2 = runner->load_steady_effort[3];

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
                runner->load_prev_vel = fb->joint_vel_rad_s;
                runner->load_acc_num = 0.0f;
                runner->load_acc_den = 0.0f;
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
        float alpha = (fb->joint_vel_rad_s - runner->load_prev_vel) / ((float)diff_window * dt_s);
        runner->load_prev_vel = fb->joint_vel_rad_s;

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
            runner->load_acc_num += net_effort * alpha;
            runner->load_acc_den += alpha * alpha;
        }
    }

    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)(72U + (runner->stage_ticks * 28U) / total_ticks);

    if (runner->stage_ticks >= total_ticks)
    {
        if (runner->load_acc_den <= 1e-6f || runner->load_acc_num <= 0.0f)
        {
            *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
            return COMM_STEP_FAILED;
        }
        runner->result.load_inertia_eq = runner->load_acc_num / runner->load_acc_den;
        runner->result.has_load_id = true;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_USER;
    }
    return COMM_STEP_RUNNING;
}

static CommissioningStepStatus step_calib_elec_zero(CommissioningRunner *runner,
                                                    const SensorRaw *rotor_raw,
                                                    CommissioningDriveRequest *out_drive,
                                                    uint32_t *out_fault_bit)
{
    const uint32_t sample_ticks = 2000U;

    if (runner->stage < 2U)
    {
        int st = step_align_and_probe_dir(runner, rotor_raw, out_drive, out_fault_bit);
        runner->progress_pct = (uint8_t)(runner->stage == 0U ? 25U : 60U);
        return st < 0 ? COMM_STEP_FAILED : COMM_STEP_RUNNING;
    }

    if (rotor_raw == NULL || !rotor_raw->valid)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;
    out_drive->elec_angle_q15 = 0U;
    out_drive->d_ref = runner->test_current_a;
    out_drive->q_ref = 0.0f;

    uint16_t directed_q15 =
        (runner->detected_dir < 0) ? (uint16_t)(0U - rotor_raw->angle_q15) : rotor_raw->angle_q15;
    uint16_t elec_q15 =
        (uint16_t)((uint32_t)directed_q15 * (uint32_t)runner->cfg_copy.electrical.pole_pairs);
    if (runner->sample_count == 0U)
    {
        runner->angle_anchor_q15 = elec_q15;
        runner->angle_sum_q15 = 0;
    }
    runner->angle_sum_q15 += (int16_t)(elec_q15 - runner->angle_anchor_q15);
    runner->sample_count++;
    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)(60U + (runner->stage_ticks * 40U) / sample_ticks);

    if (runner->stage_ticks >= sample_ticks)
    {
        int32_t avg_offset = (int32_t)(runner->angle_sum_q15 / (int64_t)runner->sample_count);
        runner->result.elec_zero_q15 = (uint16_t)((int32_t)runner->angle_anchor_q15 + avg_offset);
        runner->result.rotor_direction = runner->detected_dir;
        runner->result.has_elec_zero = true;
        runner->completed_task = COMM_TASK_CALIB_ELEC_ZERO;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    return COMM_STEP_RUNNING;
}

/* 转子编码器正反双圈开环标定（同步得方向 + 无滞后电角零位 + 1024 点非线性 LUT，零无感依赖） */
static CommissioningStepStatus step_calib_rotor_lut(CommissioningRunner *runner,
                                                    const SensorRaw *rotor_raw,
                                                    CommissioningDriveRequest *out_drive,
                                                    uint32_t *out_fault_bit)
{
    const uint32_t sweep_rev_ticks = 40000U; /* 单圈 2.0 s @ 20 kHz，每分箱 ~156 样本 */

    if (runner->stage < 2U)
    {
        int st = step_align_and_probe_dir(runner, rotor_raw, out_drive, out_fault_bit);
        runner->progress_pct = (uint8_t)(runner->stage == 0U ? 5U : 12U);
        return st < 0 ? COMM_STEP_FAILED : COMM_STEP_RUNNING;
    }

    if (rotor_raw == NULL || !rotor_raw->valid)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    if (runner->stage == 3U)
    {
        /* 正反转折返前在 θe=0 停稳 150 ms，消除换向惯性过冲与失步风险 */
        const uint32_t turn_hold_ticks = 3000U;
        out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
        out_drive->phase_mask_abc = 0x7U;
        out_drive->override_elec_angle = true;
        out_drive->elec_angle_q15 = 0U;
        out_drive->d_ref = runner->test_current_a;
        out_drive->q_ref = 0.0f;
        runner->stage_ticks++;
        if (runner->stage_ticks >= turn_hold_ticks)
        {
            runner->stage = 4U;
            runner->stage_ticks = 0U;
        }
        return COMM_STEP_RUNNING;
    }

    uint32_t pp =
        runner->cfg_copy.electrical.pole_pairs > 0U ? runner->cfg_copy.electrical.pole_pairs : 1U;
    uint32_t step_q15 =
        (uint32_t)(((uint64_t)runner->stage_ticks * 65536ULL) / (uint64_t)sweep_rev_ticks);
    uint16_t ideal_delta =
        (runner->stage == 2U) ? (uint16_t)step_q15 : (uint16_t)(65536U - step_q15);
    uint16_t ideal_mech = (uint16_t)(runner->angle_anchor_q15 + ideal_delta);

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;
    out_drive->elec_angle_q15 = (uint16_t)((uint32_t)ideal_delta * pp);
    out_drive->d_ref = runner->test_current_a;
    out_drive->q_ref = 0.0f;

    uint16_t directed_q15 =
        (runner->detected_dir < 0) ? (uint16_t)(0U - rotor_raw->angle_q15) : rotor_raw->angle_q15;
    int16_t err_q15 = (int16_t)(directed_q15 - ideal_mech);
    uint32_t bin = (uint32_t)(directed_q15 >> 8U);

    if (runner->stage == 2U)
    {
        runner->scratch->rotor_ws.fwd_sum[bin] += (int32_t)err_q15;
        if (runner->scratch->rotor_ws.fwd_cnt[bin] < 65535U)
        {
            runner->scratch->rotor_ws.fwd_cnt[bin]++;
        }
    }
    else
    {
        runner->scratch->rotor_ws.rev_sum[bin] += (int32_t)err_q15;
        if (runner->scratch->rotor_ws.rev_cnt[bin] < 65535U)
        {
            runner->scratch->rotor_ws.rev_cnt[bin]++;
        }
    }

    runner->stage_ticks++;
    uint32_t base_pct = (runner->stage == 2U) ? 12U : 56U;
    runner->progress_pct = (uint8_t)(base_pct + (runner->stage_ticks * 44U) / sweep_rev_ticks);

    if (runner->stage_ticks >= sweep_rev_ticks)
    {
        runner->stage_ticks = 0U;
        if (runner->stage == 2U)
        {
            runner->stage = 3U;
            return COMM_STEP_RUNNING;
        }
        runner->completed_task = COMM_TASK_CALIB_ROTOR_LUT;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    return COMM_STEP_RUNNING;
}

/* 输出轴双编联标（闭环匀速扫输出轴 1.02 圈采集 512 点，后处理在 Service 域完成） */
static CommissioningStepStatus step_calib_dual_output(CommissioningRunner *runner,
                                                      float dt_s,
                                                      const SensorRaw *rotor_raw,
                                                      const SensorRaw *output_raw,
                                                      const AxisFeedback *fb,
                                                      CommissioningDriveRequest *out_drive,
                                                      uint32_t *out_fault_bit)
{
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
    float v_ref = fminf(1.5f, 40.0f / (g >= 1.0f ? g : 1.0f));
    drive_output_vel_pi(runner, v_ref, fb->joint_vel_rad_s, dt_s, out_drive);

    if (runner->stage == 0U)
    {
        const uint32_t warmup_ticks = 5000U; /* 250 ms 平滑起速 */
        runner->stage_ticks++;
        runner->progress_pct = (uint8_t)((runner->stage_ticks * 5U) / warmup_ticks);
        if (runner->stage_ticks >= warmup_ticks)
        {
            runner->dual_start_rotor_rad = fb->rotor_pos_rad;
            runner->dual_start_rotor_q15 =
                (uint16_t)(MathFast_Wrap2Pi(fb->rotor_pos_rad) * PLAT_RAD_TO_Q15);
            runner->dual_sin_sum = 0U;
            runner->dual_cos_sum = 0U;
            runner->dual_motor_sum = 0;
            runner->dual_bucket_cnt = 0U;
            runner->dual_sample_idx = 0U;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
        }
        return COMM_STEP_RUNNING;
    }

    uint16_t s_raw = output_raw->sin_raw;
    uint16_t c_raw = output_raw->cos_raw;
    if (s_raw < runner->dual_sin_min)
    {
        runner->dual_sin_min = s_raw;
    }
    if (s_raw > runner->dual_sin_max)
    {
        runner->dual_sin_max = s_raw;
    }
    if (c_raw < runner->dual_cos_min)
    {
        runner->dual_cos_min = c_raw;
    }
    if (c_raw > runner->dual_cos_max)
    {
        runner->dual_cos_max = c_raw;
    }

    int32_t rel_q15 =
        round_i32((fb->rotor_pos_rad - runner->dual_start_rotor_rad) * PLAT_RAD_TO_Q15);
    runner->dual_sin_sum += (uint32_t)s_raw;
    runner->dual_cos_sum += (uint32_t)c_raw;
    runner->dual_motor_sum += (int64_t)rel_q15;
    runner->dual_bucket_cnt++;

    int64_t total_counts = (int64_t)(g * 65536.0f * 1.02f);
    int64_t abs_rel = rel_q15 >= 0 ? (int64_t)rel_q15 : -(int64_t)rel_q15;
    int64_t target_rel =
        ((int64_t)runner->dual_sample_idx * total_counts) / (int64_t)(COMM_DUAL_SAMPLES - 1U);

    if (abs_rel >= target_rel && runner->dual_bucket_cnt > 0U)
    {
        uint32_t n = runner->dual_bucket_cnt;
        DualCalibSample *dst = &runner->scratch->dual_ws.samples[runner->dual_sample_idx];
        dst->motor_rel_q15 = (int32_t)(runner->dual_motor_sum / (int64_t)n);
        dst->sin_raw = (uint16_t)((runner->dual_sin_sum + (n >> 1U)) / n);
        dst->cos_raw = (uint16_t)((runner->dual_cos_sum + (n >> 1U)) / n);
        runner->dual_sin_sum = 0U;
        runner->dual_cos_sum = 0U;
        runner->dual_motor_sum = 0;
        runner->dual_bucket_cnt = 0U;
        runner->dual_sample_idx++;
    }

    runner->stage_ticks++;
    runner->progress_pct =
        (uint8_t)(5U + ((uint32_t)runner->dual_sample_idx * 95U) / COMM_DUAL_SAMPLES);

    if (runner->dual_sample_idx >= COMM_DUAL_SAMPLES)
    {
        runner->completed_task = COMM_TASK_CALIB_DUAL_OUTPUT;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    if (runner->stage_ticks > 400000U) /* 20 s 超时保护防堵转 */
    {
        *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
        return COMM_STEP_FAILED;
    }
    return COMM_STEP_RUNNING;
}

static bool finalize_rotor_lut(CommissioningRunner *runner)
{
    int16_t *coarse = runner->scratch->rotor_ws.lut_coarse;
    int16_t *lut_out = runner->scratch->rotor_ws.lut_out;
    uint32_t valid_bins = 0U;
    float mean_sum = 0.0f;

    for (uint32_t i = 0U; i < COMM_ROTOR_BINS; ++i)
    {
        uint16_t fc = runner->scratch->rotor_ws.fwd_cnt[i];
        uint16_t rc = runner->scratch->rotor_ws.rev_cnt[i];
        if (fc > 0U && rc > 0U)
        {
            float ef = (float)runner->scratch->rotor_ws.fwd_sum[i] / (float)fc;
            float er = (float)runner->scratch->rotor_ws.rev_sum[i] / (float)rc;
            if (fabsf(ef - er) > 8192.0f) /* 往返拖滞超过 45° 判为打滑/失步 */
            {
                return false;
            }
            float avg = 0.5f * (ef + er);
            coarse[i] = (int16_t)round_i32(avg);
            mean_sum += avg;
            valid_bins++;
        }
        else
        {
            coarse[i] = INT16_MIN;
        }
    }
    if (valid_bins < (COMM_ROTOR_BINS - 16U))
    {
        return false;
    }

    /* 零星缺失分箱用最近有效邻点填补 */
    for (uint32_t i = 0U; i < COMM_ROTOR_BINS; ++i)
    {
        if (coarse[i] == INT16_MIN)
        {
            for (uint32_t d = 1U; d < COMM_ROTOR_BINS; ++d)
            {
                int16_t v = coarse[(i + d) & (COMM_ROTOR_BINS - 1U)];
                if (v != INT16_MIN)
                {
                    coarse[i] = v;
                    break;
                }
            }
        }
    }

    float mean_err = mean_sum / (float)valid_bins;
    int32_t mean_i = round_i32(mean_err);
    for (uint32_t i = 0U; i < COMM_ROTOR_BINS; ++i)
    {
        int32_t corr = (int32_t)coarse[i] - mean_i;
        if (corr < -4096 || corr > 4096) /* 单点非线性超过 ±22.5° 判为异常 */
        {
            return false;
        }
        coarse[i] = (int16_t)corr;
    }
    smooth_circular_lut(coarse, COMM_ROTOR_BINS);

    /* 256 -> 1024 线性插值上采样至固定尾段 lut_out[0..1023] */
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        uint32_t c0 = i >> 2U;
        uint32_t c1 = (c0 + 1U) & (COMM_ROTOR_BINS - 1U);
        int32_t frac = (int32_t)(i & 3U);
        lut_out[i] = (int16_t)(coarse[c0] + (((coarse[c1] - coarse[c0]) * frac) >> 2));
    }

    uint16_t true_mech_zero = (uint16_t)((int32_t)runner->angle_anchor_q15 + mean_i);
    uint32_t pp =
        runner->cfg_copy.electrical.pole_pairs > 0U ? runner->cfg_copy.electrical.pole_pairs : 1U;
    runner->result.elec_zero_q15 = (uint16_t)((uint32_t)true_mech_zero * pp);
    runner->result.rotor_direction = runner->detected_dir;
    runner->result.has_elec_zero = true;
    runner->result.has_rotor_lut = true;
    runner->result.rotor_lut_ptr = lut_out;
    runner->result.rotor_lut_count = COMM_LUT_OUTPUT_LEN;
    return true;
}

static float hall_raw_rad_from_sample(const DualCalibSample *smp,
                                      float sin_off,
                                      float cos_off,
                                      float sin_amp,
                                      float cos_amp,
                                      bool inverted)
{
    float s = MathFast_Clamp(((float)smp->sin_raw - sin_off) / sin_amp, -1.0f, 1.0f);
    float c = MathFast_Clamp(((float)smp->cos_raw - cos_off) / cos_amp, -1.0f, 1.0f);
    float a = atan2f(s, c);
    return MathFast_Wrap2Pi(inverted ? -a : a);
}

static bool finalize_dual_output(CommissioningRunner *runner)
{
    const DualCalibSample *samples = runner->scratch->dual_ws.samples;
    int16_t *lut_out = runner->scratch->dual_ws.lut_out;
    float g = runner->load_copy.transmission.trans_ratio_rad_per_unit;
    int8_t dir = runner->load_copy.transmission.output_direction == -1 ? -1 : 1;

    float sin_amp = 0.5f * (float)(runner->dual_sin_max - runner->dual_sin_min);
    float cos_amp = 0.5f * (float)(runner->dual_cos_max - runner->dual_cos_min);
    if (runner->dual_sin_min <= 10U || runner->dual_sin_max >= 4085U ||
        runner->dual_cos_min <= 10U || runner->dual_cos_max >= 4085U || sin_amp < 300.0f ||
        cos_amp < 300.0f || g < 1.0f)
    {
        return false;
    }
    float sin_off = 0.5f * (float)(runner->dual_sin_max + runner->dual_sin_min);
    float cos_off = 0.5f * (float)(runner->dual_cos_max + runner->dual_cos_min);

    /* Pass 1: 计算总行程，自动对齐霍尔极性（保持机械 output_direction 不变）并校验减速比 */
    float motor_travel =
        (float)(samples[COMM_DUAL_SAMPLES - 1U].motor_rel_q15 - samples[0].motor_rel_q15) *
        PLAT_Q15_TO_RAD;
    float hall_travel = 0.0f;
    float prev_h = hall_raw_rad_from_sample(&samples[0], sin_off, cos_off, sin_amp, cos_amp, false);
    for (uint32_t k = 1U; k < COMM_DUAL_SAMPLES; ++k)
    {
        float h = hall_raw_rad_from_sample(&samples[k], sin_off, cos_off, sin_amp, cos_amp, false);
        hall_travel += MathFast_WrapPi(h - prev_h);
        prev_h = h;
    }
    bool hall_inverted = (hall_travel * ((float)dir * motor_travel)) < 0.0f;
    if (fabsf(hall_travel) < 6.0f || fabsf(fabsf(hall_travel) - fabsf(motor_travel) / g) > 0.25f)
    {
        return false;
    }

    /* Pass 2: 将误差曲线线性重采样到 1024 点均匀霍尔 LUT（0 额外大缓存） */
    uint8_t covered[COMM_LUT_OUTPUT_LEN / 8U];
    memset(covered, 0, sizeof(covered));
    memset(lut_out, 0, COMM_LUT_OUTPUT_LEN * sizeof(int16_t));
    const float step = PLAT_TWO_PI / (float)COMM_LUT_OUTPUT_LEN;
    uint32_t cov_cnt = 0U;

    float h0 =
        hall_raw_rad_from_sample(&samples[0], sin_off, cos_off, sin_amp, cos_amp, hall_inverted);
    float prev_unwrapped = h0;
    float prev_err = 0.0f;
    prev_h = h0;
    for (uint32_t k = 1U; k < COMM_DUAL_SAMPLES; ++k)
    {
        float h = hall_raw_rad_from_sample(
            &samples[k], sin_off, cos_off, sin_amp, cos_amp, hall_inverted);
        float dh = MathFast_WrapPi(h - prev_h);
        float unwrapped = prev_unwrapped + dh;
        float ref = (float)dir * (float)(samples[k].motor_rel_q15 - samples[0].motor_rel_q15) *
                    PLAT_Q15_TO_RAD / g;
        float err = ref - (unwrapped - h0);

        if (fabsf(unwrapped - prev_unwrapped) > 1e-6f)
        {
            int b_lo = (int)ceilf(fminf(prev_unwrapped, unwrapped) / step);
            int b_hi = (int)floorf(fmaxf(prev_unwrapped, unwrapped) / step);
            for (int b = b_lo; b <= b_hi; ++b)
            {
                uint32_t idx = (uint32_t)b & (COMM_LUT_OUTPUT_LEN - 1U);
                uint8_t bit = (uint8_t)(1U << (idx & 7U));
                if ((covered[idx >> 3U] & bit) == 0U)
                {
                    float frac = ((float)b * step - prev_unwrapped) / (unwrapped - prev_unwrapped);
                    int32_t corr = round_i32((prev_err + frac * (err - prev_err)) * PLAT_RAD_TO_Q15);
                    if (corr < INT16_MIN || corr > INT16_MAX)
                    {
                        return false;
                    }
                    lut_out[idx] = (int16_t)corr;
                    covered[idx >> 3U] |= bit;
                    cov_cnt++;
                }
            }
        }
        prev_h = h;
        prev_unwrapped = unwrapped;
        prev_err = err;
    }
    if (cov_cnt < (COMM_LUT_OUTPUT_LEN - 32U))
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
    int32_t mean_lut = round_i32((float)sum_lut / (float)COMM_LUT_OUTPUT_LEN);
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        int32_t v = (int32_t)lut_out[i] - mean_lut;
        if (v < INT16_MIN || v > INT16_MAX)
        {
            return false;
        }
        lut_out[i] = (int16_t)v;
    }
    smooth_circular_lut(lut_out, COMM_LUT_OUTPUT_LEN);

    /* Pass 3: 圆周均值求双编绝对相位偏移 dual_phase_offset_rad，并校验相位一致性 R >= 0.70 */
    float sum_sin = 0.0f;
    float sum_cos = 0.0f;
    for (uint32_t k = 0U; k < COMM_DUAL_SAMPLES; ++k)
    {
        float raw_h = hall_raw_rad_from_sample(
            &samples[k], sin_off, cos_off, sin_amp, cos_amp, hall_inverted);
        uint16_t q15 = (uint16_t)(raw_h * PLAT_RAD_TO_Q15);
        uint32_t scaled = (uint32_t)q15 * COMM_LUT_OUTPUT_LEN;
        uint32_t i0 = scaled >> 16U;
        uint32_t i1 = (i0 + 1U) & (COMM_LUT_OUTPUT_LEN - 1U);
        uint32_t frac = scaled & 0xFFFFU;
        int32_t corr = lut_out[i0] + (((int32_t)(lut_out[i1] - lut_out[i0]) * (int32_t)frac) >> 16);
        float corr_h = (float)(uint16_t)((int32_t)q15 + corr) * PLAT_Q15_TO_RAD;
        uint16_t m_q15 = (uint16_t)((int32_t)runner->dual_start_rotor_q15 + samples[k].motor_rel_q15);
        float m_rad = (float)m_q15 * PLAT_Q15_TO_RAD;
        float phi = MathFast_Wrap2Pi(m_rad - (float)dir * g * corr_h);
        float s_phi = 0.0f;
        float c_phi = 1.0f;
        MathFast_SinCosQ15((uint16_t)(phi * PLAT_RAD_TO_Q15), &s_phi, &c_phi);
        sum_sin += s_phi;
        sum_cos += c_phi;
    }
    float coherence = sqrtf(sum_sin * sum_sin + sum_cos * sum_cos) / (float)COMM_DUAL_SAMPLES;
    if (!isfinite(coherence) || coherence < 0.70f)
    {
        return false;
    }

    runner->result.has_dual_output = true;
    runner->result.hall_sin_offset = sin_off;
    runner->result.hall_cos_offset = cos_off;
    runner->result.hall_sin_amp = sin_amp;
    runner->result.hall_cos_amp = cos_amp;
    runner->result.hall_inverted = hall_inverted;
    runner->result.dual_phase_offset_rad = MathFast_Wrap2Pi(atan2f(sum_sin, sum_cos));
    runner->result.output_direction = dir;
    runner->result.output_lut_ptr = lut_out;
    runner->result.output_lut_count = COMM_LUT_OUTPUT_LEN;
    return true;
}

bool Commissioning_Finalize(CommissioningRunner *runner)
{
    if (runner == NULL || runner->scratch == NULL)
    {
        return false;
    }
    if (runner->completed_task == COMM_TASK_CALIB_ROTOR_LUT)
    {
        return finalize_rotor_lut(runner);
    }
    if (runner->completed_task == COMM_TASK_CALIB_DUAL_OUTPUT)
    {
        return finalize_dual_output(runner);
    }
    return runner->completed_task == COMM_TASK_CALIB_ELEC_ZERO && runner->result.has_elec_zero;
}

CommissioningStepStatus Commissioning_StepFast(CommissioningRunner *runner,
                                               float dt_s,
                                               float ia_a,
                                               float ib_a,
                                               float ic_a,
                                               float iq_a,
                                               float vbus_v,
                                               const SensorRaw *rotor_raw,
                                               const SensorRaw *output_raw,
                                               const AxisFeedback *fb,
                                               CommissioningDriveRequest *out_drive,
                                               uint32_t *out_fault_bit)
{
    (void)ib_a;
    (void)ic_a;
    (void)vbus_v;
    if (runner == NULL || out_drive == NULL || out_fault_bit == NULL)
    {
        return COMM_STEP_FAILED;
    }
    *out_fault_bit = FAULT_BIT_NONE;

    if (runner->active_task == COMM_TASK_IDENTIFY_RL)
    {
        return step_identify_rl(runner, dt_s, ia_a, out_drive, out_fault_bit);
    }
    if (runner->active_task == COMM_TASK_IDENTIFY_LOAD)
    {
        return step_identify_load(runner, dt_s, iq_a, fb, out_drive, out_fault_bit);
    }
    if (runner->active_task == COMM_TASK_CALIB_ELEC_ZERO)
    {
        return step_calib_elec_zero(runner, rotor_raw, out_drive, out_fault_bit);
    }
    if (runner->active_task == COMM_TASK_CALIB_ROTOR_LUT)
    {
        return step_calib_rotor_lut(runner, rotor_raw, out_drive, out_fault_bit);
    }
    if (runner->active_task == COMM_TASK_CALIB_DUAL_OUTPUT)
    {
        return step_calib_dual_output(runner, dt_s, rotor_raw, output_raw, fb, out_drive, out_fault_bit);
    }
    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
    return COMM_STEP_FAILED;
}

void Commissioning_Cancel(CommissioningRunner *runner)
{
    if (runner != NULL)
    {
        runner->active_task = COMM_TASK_NONE;
        runner->scratch = NULL;
    }
}

const CommissioningResult *Commissioning_GetResult(const CommissioningRunner *runner)
{
    return runner != NULL ? &runner->result : NULL;
}
