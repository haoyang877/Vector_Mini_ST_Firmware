#include "commissioning_port.h"
#include "axis_runtime.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

PlatformStatus Commissioning_Start(CommissioningRunner *runner,
                                   CommissioningTaskId task_id,
                                   ServiceScratch *scratch,
                                   const MotorConfig *cfg)
{
    if (runner == NULL || scratch == NULL || cfg == NULL || task_id == COMM_TASK_NONE)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    memset(runner, 0, sizeof(*runner));
    runner->active_task = task_id;
    runner->scratch = scratch;
    runner->cfg_copy = *cfg;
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
    /*
     * 两阶段自动辨识 Rs & Ld/Lq（全部复用 DRIVE_PRIM_OPEN_VOLTAGE）：
     *   Stage 0: 施加固定直流电压 V_dc 到 d 轴，稳态测相电阻 Rs = V_dc / I_d；
     *   Stage 1: 叠加高频方波电压 ±V_hf（1 kHz），由斜率 di/dt 计算电感 L = V_hf / (di/dt)。
     */
    const uint32_t rs_settle_ticks = 2000U;   /* 100 ms @ 20 kHz */
    const uint32_t rs_sample_ticks = 2000U;   /* 100 ms 采样平均 */
    const uint32_t l_half_period_ticks = 10U; /* 500 us 半周期 (1 kHz 方波) */
    const uint32_t l_total_ticks = 4000U;     /* 200 ms */

    out_drive->primitive = DRIVE_PRIM_OPEN_VOLTAGE;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;
    out_drive->elec_angle_q15 = 0U;
    out_drive->q_ref = 0.0f;

    if (runner->stage == 0U)
    {
        /* 简单闭环电压步进，将稳态相电流稳在目标测阻电流附近 */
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

    /* Stage 1: 高频对称方波注入测电感 L */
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

static CommissioningStepStatus step_calib_elec_zero(CommissioningRunner *runner,
                                                    const SensorRaw *rotor_raw,
                                                    CommissioningDriveRequest *out_drive,
                                                    uint32_t *out_fault_bit)
{
    /* d 轴电流对准 + 环形角平均，求出电角度零位 */
    const uint32_t align_ticks = 4000U;  /* 200 ms 对准阻尼 */
    const uint32_t sample_ticks = 2000U; /* 100 ms 平均 */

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
                                               float vbus_v,
                                               const SensorRaw *rotor_raw,
                                               const SensorRaw *output_raw,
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
