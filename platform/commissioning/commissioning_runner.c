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
    runner->test_current_a = fminf(2.0f, 0.5f * cfg->limits.current_limit_a);
    runner->test_voltage_v = fminf(3.0f, runner->test_current_a * cfg->electrical.rs_ohm);
    if (runner->test_voltage_v < 0.5f)
    {
        runner->test_voltage_v = 0.5f;
    }
    return PLAT_OK;
}

static CommissioningStepStatus step_identify_rl(CommissioningRunner *runner,
                                                float dt_s,
                                                float ia_a,
                                                CommissioningDriveRequest *out_drive,
                                                uint32_t *out_fault_bit)
{
    const uint32_t rs_settle_ticks = 2000U;
    const uint32_t rs_sample_ticks = 2000U;
    const uint32_t l_half_period_ticks = 10U;
    const uint32_t l_total_ticks = 4000U;

    out_drive->primitive = DRIVE_PRIM_OPEN_VOLTAGE;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;
    out_drive->elec_angle_q15 = 0U;
    out_drive->q_ref = 0.0f;

    if (runner->stage == 0U)
    {
        float v_cmd = runner->test_voltage_v;
        if (runner->stage_ticks < rs_settle_ticks)
        {
            if (ia_a < runner->test_current_a * 0.9f && v_cmd < 6.0f)
            {
                runner->test_voltage_v += 0.002f;
            }
            else if (ia_a > runner->test_current_a * 1.1f && v_cmd > 0.2f)
            {
                runner->test_voltage_v -= 0.002f;
            }
        }
        else
        {
            runner->accum_v += v_cmd;
            runner->accum_i += ia_a;
            runner->sample_count++;
        }
        out_drive->d_ref = v_cmd;
        runner->stage_ticks++;
        runner->progress_pct =
            (uint8_t)((runner->stage_ticks * 50U) / (rs_settle_ticks + rs_sample_ticks));

        if (runner->stage_ticks >= rs_settle_ticks + rs_sample_ticks)
        {
            float mean_v = runner->accum_v / (float)runner->sample_count;
            float mean_i = runner->accum_i / (float)runner->sample_count;
            if (!isfinite(mean_i) || fabsf(mean_i) < 0.05f)
            {
                *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                return COMM_STEP_FAILED;
            }
            runner->result.rs_ohm = mean_v / mean_i;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
            runner->accum_v = 0.0f;
            runner->accum_di_dt = 0.0f;
            runner->sample_count = 0U;
            runner->prev_i_a = ia_a;
        }
        return COMM_STEP_RUNNING;
    }

    uint32_t phase_in_half = runner->stage_ticks % l_half_period_ticks;
    bool pos_half = ((runner->stage_ticks / l_half_period_ticks) & 1U) == 0U;
    float v_hf = fminf(4.0f, fmaxf(1.5f, runner->test_voltage_v * 2.0f));
    float v_applied = pos_half ? v_hf : -v_hf;
    out_drive->d_ref = v_applied;

    if (runner->stage_ticks > 200U && phase_in_half >= 2U &&
        phase_in_half < l_half_period_ticks - 1U)
    {
        float di_dt = (ia_a - runner->prev_i_a) / dt_s;
        float v_ind = v_applied - runner->result.rs_ohm * ia_a;
        float sign = pos_half ? 1.0f : -1.0f;
        if (sign * di_dt > 10.0f && sign * v_ind > 0.1f)
        {
            runner->accum_v += sign * v_ind;
            runner->accum_di_dt += sign * di_dt;
            runner->sample_count++;
        }
    }
    runner->prev_i_a = ia_a;
    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)(50U + (runner->stage_ticks * 50U) / l_total_ticks);

    if (runner->stage_ticks >= l_total_ticks)
    {
        if (runner->sample_count < 20U || runner->accum_di_dt <= 10.0f)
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
        float v_ref = v_targets[runner->stage];
        float v_err = v_ref - fb->joint_vel_rad_s;

        /* 内部高刚度稳速 PI：确保四档速度在采集窗口内真正收敛至零加速度稳态 */
        float kp_i = 0.50f * g;
        float ki_i = 8.0f * g;
        float i_lim = fminf(cfg->limits.current_limit_a, 6.0f);
        runner->load_vel_integral =
            MathFast_Clamp(runner->load_vel_integral + ki_i * v_err * dt_s, -i_lim, i_lim);
        float dir = (float)load->transmission.output_direction;
        out_drive->q_ref =
            MathFast_Clamp((kp_i * v_err + runner->load_vel_integral) * dir, -i_lim, i_lim);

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

    /* Stage 4: 对称交替加减速脉冲辨识等效总惯量 J_eq（每 40 ms 翻转方向，行程完全有界） */
    const uint32_t half_cycle = 800U;   /* 40 ms */
    const uint32_t total_ticks = 6400U; /* 320 ms (4 个完整周期) */
    const uint32_t diff_window = 80U;   /* 4 ms 差分窗口抑制 PLL 与量化噪声 */
    bool pos_pulse = ((runner->stage_ticks / half_cycle) & 1U) == 0U;
    float i_exc = fminf(3.0f, 0.5f * cfg->limits.current_limit_a);
    float dir = (float)load->transmission.output_direction;
    /* 叠加静态偏置补偿，使往返速度对称 */
    float bias_iq =
        LoadModel_OutputEffortToMotorTorque(load, runner->result.load_static_bias_effort, 0.0f) /
        cfg->electrical.torque_constant_nm_per_a;
    out_drive->q_ref = MathFast_Clamp((pos_pulse ? i_exc : -i_exc) * dir + bias_iq,
                                      -cfg->limits.current_limit_a,
                                      cfg->limits.current_limit_a);

    if ((runner->stage_ticks % diff_window) == 0U && runner->stage_ticks >= half_cycle)
    {
        float phase_in_half = (float)(runner->stage_ticks % half_cycle);
        float alpha = (fb->joint_vel_rad_s - runner->load_prev_vel) / ((float)diff_window * dt_s);
        runner->load_prev_vel = fb->joint_vel_rad_s;

        /* 避开换向瞬态与零速过零点，提取纯加速度主导样本做最小二乘 */
        if (phase_in_half >= 240.0f && phase_in_half < (float)(half_cycle - 40U) &&
            fabsf(fb->joint_vel_rad_s) > (0.5f / g) && fabsf(alpha) > (1.0f / g))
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
    const uint32_t align_ticks = 4000U;
    const uint32_t sample_ticks = 2000U;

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

    if (runner->stage_ticks >= align_ticks)
    {
        uint16_t elec_q15 = (uint16_t)((uint32_t)rotor_raw->angle_q15 *
                                       (uint32_t)runner->cfg_copy.electrical.pole_pairs);
        if (runner->sample_count == 0U)
        {
            runner->angle_anchor_q15 = elec_q15;
            runner->angle_sum_q15 = 0;
        }
        runner->angle_sum_q15 += (int16_t)(elec_q15 - runner->angle_anchor_q15);
        runner->sample_count++;
    }

    runner->stage_ticks++;
    runner->progress_pct = (uint8_t)((runner->stage_ticks * 100U) / (align_ticks + sample_ticks));

    if (runner->stage_ticks >= align_ticks + sample_ticks)
    {
        int32_t avg_offset = (int32_t)(runner->angle_sum_q15 / (int64_t)runner->sample_count);
        runner->result.elec_zero_q15 = (uint16_t)((int32_t)runner->angle_anchor_q15 + avg_offset);
        runner->result.rotor_direction = 1;
        runner->result.has_elec_zero = true;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    return COMM_STEP_RUNNING;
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
    (void)output_raw;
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
