#include "commissioning_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define COMM_COLD PLAT_COLD_FUNC

/*
 * 首板安全自检（Bring-up Self-Test，AT32/STM32 双芯片通用，零 Flash 写操作）：
 * - Stage 0 (100 ms 关波): 母线电压窗、三相零偏噪声峰值、编码器有效帧率与跨零免疫静止抖动；
 * - Stage 1..3 (每相 10 ms 低压开环微脉冲 + 5 ms 退磁，0°/120°/240° 对称 SVPWM):
 *   同时兼容相线分流与低侧分流，逐相核对驱动桥通断、相序、采样极性与 KCL 平衡。
 */
COMM_COLD CommissioningStepStatus Comm_StepFactoryHwCheck(CommissioningRunner *runner,
                                                          const CommFastInput *in,
                                                          CommissioningDriveRequest *out_drive,
                                                          uint32_t *out_fault_bit)
{
    (void)out_fault_bit;
    const float ia_a = in->ia_a;
    const float ib_a = in->ib_a;
    const float ic_a = in->ic_a;
    const float vbus_v = in->vbus_v;
    const SensorRaw *rotor_raw = in->rotor_raw;
    static const uint16_t s_phase_angles[3] = {0U, 21845U, 43691U};
    HwSelfTestReport *rep = &runner->result.hw_check;
    const float i_abc[3] = {ia_a, ib_a, ic_a};

    out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
    out_drive->phase_mask_abc = 0x7U;

    if (runner->stage == 0U)
    {
        runner->task.hw.vbus_sum += vbus_v;
        for (uint8_t k = 0U; k < 3U; ++k)
        {
            float a = fabsf(i_abc[k]);
            if (a > runner->task.hw.noise_peak_a)
            {
                runner->task.hw.noise_peak_a = a;
            }
        }
        if (rotor_raw != NULL && rotor_raw->valid)
        {
            int16_t rel = (runner->sample_count == 0U)
                              ? 0
                              : (int16_t)(rotor_raw->angle_q15 - runner->task.hw.rotor_anchor_q15);
            if (runner->sample_count == 0U)
            {
                runner->task.hw.rotor_anchor_q15 = rotor_raw->angle_q15;
                runner->task.hw.rotor_min_rel = 0;
                runner->task.hw.rotor_max_rel = 0;
            }
            if (rel < runner->task.hw.rotor_min_rel)
            {
                runner->task.hw.rotor_min_rel = rel;
            }
            if (rel > runner->task.hw.rotor_max_rel)
            {
                runner->task.hw.rotor_max_rel = rel;
            }
            runner->sample_count++;
        }

        if (++runner->stage_ticks >= 2000U)
        {
            float vbus = runner->task.hw.vbus_sum * 0.0005f;
            uint16_t valid_pm = (uint16_t)(runner->sample_count >> 1U);
            uint16_t span = (runner->sample_count > 0U)
                                ? (uint16_t)((int32_t)runner->task.hw.rotor_max_rel -
                                             (int32_t)runner->task.hw.rotor_min_rel)
                                : 65535U;
            rep->vbus_10mv = Comm_ClampU16Pos(vbus * 100.0f);
            rep->noise_peak_ma = Comm_ClampU16Pos(runner->task.hw.noise_peak_a * 1000.0f);
            rep->rotor_valid_permille = valid_pm;
            rep->rotor_span_q15 = span;
            uint16_t mask = 0U;
            if (vbus >= 6.0f && vbus <= 60.0f)
            {
                mask |= HW_CHECK_BIT_VBUS;
            }
            if (rep->noise_peak_ma <= 600U)
            {
                mask |= HW_CHECK_BIT_CURRENT_NOISE;
            }
            if (valid_pm >= 980U)
            {
                mask |= HW_CHECK_BIT_ROTOR_VALID;
            }
            if (span <= 512U)
            {
                mask |= HW_CHECK_BIT_ROTOR_STABLE;
            }
            rep->pass_mask = mask;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
            runner->task.hw.kcl_max = 0.0f;
            runner->sample_count = 0U;
            memset(runner->task.hw.phase_accum_abc, 0, sizeof(runner->task.hw.phase_accum_abc));
        }
        runner->progress_pct = (uint8_t)(runner->stage_ticks / 50U);
        return COMM_STEP_RUNNING;
    }

    uint8_t p = (uint8_t)(runner->stage - 1U);
    if (runner->stage_ticks < 60U)
    {
        out_drive->primitive = DRIVE_PRIM_OPEN_VOLTAGE;
        out_drive->override_elec_angle = true;
        out_drive->elec_angle_q15 = s_phase_angles[p];
        out_drive->d_ref = runner->test_voltage_v;
        out_drive->q_ref = 0.0f;
        if (runner->stage_ticks >= 30U)
        {
            for (uint8_t k = 0U; k < 3U; ++k)
            {
                runner->task.hw.phase_accum_abc[k] += i_abc[k];
            }
            runner->sample_count++;
        }
    }

    if (++runner->stage_ticks >= 160U)
    {
        float inv_n = runner->sample_count > 0U ? (1.0f / (float)runner->sample_count) : 0.0f;
        float main_i = runner->task.hw.phase_accum_abc[p] * inv_n;
        float kcl_sum = 0.0f;
        float other_sum = 0.0f;
        bool phase_ok = (main_i > 0.25f);
        for (uint8_t k = 0U; k < 3U; ++k)
        {
            float mk = runner->task.hw.phase_accum_abc[k] * inv_n;
            kcl_sum += mk;
            if (k != p)
            {
                other_sum += mk;
                phase_ok = phase_ok && (mk < 0.20f * main_i);
            }
            runner->task.hw.phase_accum_abc[k] = 0.0f;
        }
        rep->phase_resp_ma[p] =
            (int16_t)Comm_RoundI32(MathFast_Clamp(main_i * 1000.0f, -32000.0f, 32000.0f));
        if (phase_ok && other_sum < -0.20f)
        {
            rep->pass_mask |= (uint16_t)(HW_CHECK_BIT_PHASE_A << p);
        }
        float kcl = fabsf(kcl_sum);
        if (kcl > runner->task.hw.kcl_max)
        {
            runner->task.hw.kcl_max = kcl;
        }
        runner->sample_count = 0U;
        runner->stage_ticks = 0U;
        if (++runner->stage >= 4U)
        {
            rep->kcl_err_ma = Comm_ClampU16Pos(runner->task.hw.kcl_max * 1000.0f);
            if ((rep->pass_mask & 0x70U) != 0U && rep->kcl_err_ma <= 350U)
            {
                rep->pass_mask |= HW_CHECK_BIT_KCL_BALANCE;
            }
            rep->completed = 1U;
            rep->passed = (rep->pass_mask == HW_CHECK_ALL_MASK) ? 1U : 0U;
            runner->completed_task = COMM_TASK_FACTORY_HW_CHECK;
            runner->active_task = COMM_TASK_NONE;
            runner->progress_pct = 100U;
            return COMM_STEP_DONE_NO_SAVE;
        }
    }
    runner->progress_pct = (uint8_t)(40U + (uint32_t)p * 20U + (runner->stage_ticks / 8U));
    return COMM_STEP_RUNNING;
}
