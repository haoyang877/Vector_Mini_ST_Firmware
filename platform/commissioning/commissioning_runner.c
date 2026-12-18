#include "commissioning_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define COMM_COLD PLAT_COLD_FUNC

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
    runner->test_current_a = fminf(2.0f, 0.5f * cfg->limits.current_limit_a);
    if (task_id == COMM_TASK_CALIB_ELEC_ZERO || task_id == COMM_TASK_CALIB_ROTOR_LUT)
    {
        float cfg_cal_i = cfg->limits.calib_current_a > 0.0f ? cfg->limits.calib_current_a
                                                             : runner->test_current_a;
        runner->test_current_a = MathFast_Clamp(cfg_cal_i, 0.5f, cfg->limits.current_limit_a);
    }
    float i_low_target = fmaxf(0.30f, 0.35f * fminf(runner->test_current_a, 2.0f));
    runner->test_voltage_v = fminf(3.0f, i_low_target * cfg->electrical.rs_ohm);
    if (runner->test_voltage_v < 0.25f)
    {
        runner->test_voltage_v = 0.25f;
    }
    if (task_id == COMM_TASK_CALIB_ROTOR_LUT || task_id == COMM_TASK_CALIB_COGGING)
    {
        float kt = fmaxf(cfg->electrical.torque_constant_nm_per_a, 0.005f);
        float g = fmaxf(load->transmission.trans_ratio_rad_per_unit, 1.0f);
        float j_in = load->dynamics.inertia_eq / (g * g);
        if (task_id == COMM_TASK_CALIB_ROTOR_LUT)
        {
            memset(&scratch->rotor_ws, 0, sizeof(scratch->rotor_ws));
            runner->needs_observer = true;
            float j_rot = load->dynamics.inertia_eq > 1e-6f ? fmaxf(j_in, 1e-5f) : 2e-4f;
            float inv_pp = 1.0f / (float)(cfg->electrical.pole_pairs > 0U ? cfg->electrical.pole_pairs : 1U);
            /* 按电机侧等效惯量极点配置的临界阻尼低带宽稳速 PI（~3 Hz，远低于电频率防反激与 50 Hz 振荡） */
            const float w_spd = PLAT_TWO_PI * 3.0f;
            runner->task.rotor.spd_kp =
                MathFast_Clamp((1.6f * w_spd * j_rot) / kt, 0.003f, 1.5f) * inv_pp;
            runner->task.rotor.spd_ki =
                MathFast_Clamp((0.64f * w_spd * w_spd * j_rot) / kt, 0.03f, 12.0f) * inv_pp;
        }
        else
        {
            memset(&scratch->cog_ws, 0, sizeof(scratch->cog_ws));
            float j_rotor = load->dynamics.inertia_eq > 1e-6f ? fmaxf(j_in, 5e-5f) : 8e-5f;
            const float wn = PLAT_TWO_PI * 22.0f;
            runner->task.cog.kp_i = MathFast_Clamp((j_rotor * wn * wn) / kt, 15.0f, 90.0f);
            runner->task.cog.kd_i =
                MathFast_Clamp((1.8f * sqrtf(j_rotor * runner->task.cog.kp_i * kt)) / kt, 0.12f, 1.8f);
        }
    }
    else if (task_id == COMM_TASK_IDENTIFY_FLUX_PP)
    {
        float i_by_r = 4.5f / fmaxf(cfg->electrical.rs_ohm, 0.2f);
        runner->test_current_a = MathFast_Clamp(fminf(runner->test_current_a, i_by_r), 0.5f, 2.0f);
        runner->task.flux.freq1_hz = 15.0f;
        runner->task.flux.freq2_hz = 35.0f;
    }
    else if (task_id == COMM_TASK_FACTORY_HW_CHECK)
    {
        float i_safe = fminf(1.5f, 0.4f * cfg->limits.current_limit_a);
        runner->test_voltage_v =
            MathFast_Clamp(cfg->electrical.rs_ohm * i_safe + 0.65f, 0.85f, 2.5f);
    }
    return PLAT_OK;
}

/* 复用的高刚度稳速 PI（供 ID_LOAD 与双编标定共用，保持输出轴恒速且零重复代码） */
COMM_COLD void Comm_DriveOutputVelPi(CommissioningRunner *runner,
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
    runner->vel_pi_integral =
        MathFast_Clamp(runner->vel_pi_integral + ki_i * v_err * dt_s, -i_lim, i_lim);
    float dir = (float)load->transmission.output_direction;
    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = false;
    out_drive->d_ref = 0.0f;
    out_drive->q_ref =
        MathFast_Clamp((kp_i * v_err + runner->vel_pi_integral) * dir, -i_lim, i_lim);
}

/* 原地 3 点圆周平滑 [1, 2, 1]/4（仅占 6 B 栈，供霍尔 LUT 尾段微平滑） */
COMM_COLD void Comm_SmoothCircularLut(int16_t *lut, uint32_t n)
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


/* 零星缺失分箱用最近有效邻点填补并扣均值、校验幅值上限（转子/齿槽 LUT 共用） */
COMM_COLD bool Comm_FillAndZeroMeanI16(int16_t *bins, uint32_t n, int32_t mean_i, int32_t abs_limit)
{
    uint32_t mask = n - 1U;
    for (uint32_t i = 0U; i < n; ++i)
    {
        if (bins[i] == INT16_MIN)
        {
            for (uint32_t d = 1U; d < n; ++d)
            {
                int16_t v = bins[(i + d) & mask];
                if (v != INT16_MIN)
                {
                    bins[i] = v;
                    break;
                }
            }
        }
        int32_t v = (int32_t)bins[i] - mean_i;
        if (v < -abs_limit || v > abs_limit)
        {
            return false;
        }
        bins[i] = (int16_t)v;
    }
    return true;
}

/* 复用 Stage 0(吸合对齐) + Stage 1(单电周期自动判向并稳停于 θe=0)，返回 0=运行 1=完成 -1=失败 */
COMM_COLD int Comm_StepAlignAndProbeDir(CommissioningRunner *runner,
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
            runner->align_prev_raw_q15 = rotor_raw->angle_q15;
            runner->align_sum_q15 = 0;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
        }
        return 0;
    }

    if (runner->stage_ticks < sweep_ticks)
    {
        out_drive->elec_angle_q15 =
            (uint16_t)(((uint32_t)runner->stage_ticks * 65536U) / sweep_ticks);
        int16_t d = (int16_t)(rotor_raw->angle_q15 - runner->align_prev_raw_q15);
        runner->align_prev_raw_q15 = rotor_raw->angle_q15;
        runner->align_sum_q15 += (int32_t)d;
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
        int32_t abs_move =
            runner->align_sum_q15 >= 0 ? runner->align_sum_q15 : -runner->align_sum_q15;
        if (abs_move < (int32_t)(32768U / pp))
        {
            *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
            return -1;
        }
        runner->detected_dir = (runner->align_sum_q15 >= 0) ? 1 : -1;
        uint16_t raw_q15 = rotor_raw->angle_q15;
        runner->align_anchor_q15 =
            (runner->detected_dir < 0) ? (uint16_t)(0U - raw_q15) : raw_q15;
        runner->align_sum_q15 = 0;
        runner->sample_count = 0U;
        runner->stage = 2U;
        runner->stage_ticks = 0U;
        return 1;
    }
    return 0;
}


bool Commissioning_Finalize(CommissioningRunner *runner)
{
    if (runner == NULL || runner->scratch == NULL)
    {
        return false;
    }
    if (runner->completed_task == COMM_TASK_CALIB_ROTOR_LUT)
    {
        return Comm_FinalizeRotorLut(runner);
    }
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    if (runner->completed_task == COMM_TASK_CALIB_DUAL_OUTPUT)
    {
        return Comm_FinalizeDualOutput(runner);
    }
#endif
    if (runner->completed_task == COMM_TASK_CALIB_COGGING)
    {
        return Comm_FinalizeCoggingLut(runner);
    }
    return runner->completed_task == COMM_TASK_CALIB_ELEC_ZERO && runner->result.has_elec_zero;
}

CommissioningStepStatus Commissioning_StepFast(CommissioningRunner *runner,
                                               const CommissioningFastInput *in,
                                               CommissioningDriveRequest *out_drive,
                                               uint32_t *out_fault_bit)
{
    if (runner == NULL || in == NULL || out_drive == NULL || out_fault_bit == NULL)
    {
        return COMM_STEP_FAILED;
    }
    *out_fault_bit = FAULT_BIT_NONE;

    switch (runner->active_task)
    {
    case COMM_TASK_IDENTIFY_RL:
        return Comm_StepIdentifyRl(runner, in, out_drive, out_fault_bit);
    case COMM_TASK_IDENTIFY_FLUX_PP:
        return Comm_StepIdentifyFluxPp(runner, in, out_drive, out_fault_bit);
    case COMM_TASK_IDENTIFY_LOAD:
        return Comm_StepIdentifyLoad(runner, in, out_drive, out_fault_bit);
    case COMM_TASK_CALIB_ELEC_ZERO:
        return Comm_StepCalibElecZero(runner, in, out_drive, out_fault_bit);
    case COMM_TASK_CALIB_ROTOR_LUT:
        return Comm_StepCalibRotorLut(runner, in, out_drive, out_fault_bit);
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    case COMM_TASK_CALIB_DUAL_OUTPUT:
        return Comm_StepCalibDualOutput(runner, in, out_drive, out_fault_bit);
#endif
    case COMM_TASK_FACTORY_HW_CHECK:
        return Comm_StepFactoryHwCheck(runner, in, out_drive, out_fault_bit);
    case COMM_TASK_CALIB_COGGING:
        return Comm_StepCalibCogging(runner, in, out_drive, out_fault_bit);
    default:
        *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
        return COMM_STEP_FAILED;
    }
}

void Commissioning_Cancel(CommissioningRunner *runner)
{
    if (runner != NULL)
    {
        runner->active_task = COMM_TASK_NONE;
        runner->needs_observer = false;
        runner->scratch = NULL;
    }
}

const CommissioningResult *Commissioning_GetResult(const CommissioningRunner *runner)
{
    return runner != NULL ? &runner->result : NULL;
}
