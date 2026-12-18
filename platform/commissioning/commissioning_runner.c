#include "commissioning_port.h"
#include "axis_runtime.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef CFG_ENABLE_SENSOR_LINEAR_HALL
#define CFG_ENABLE_SENSOR_LINEAR_HALL 1
#endif

#if defined(__clang__)
#define COMM_COLD __attribute__((noinline, minsize))
#else
#define COMM_COLD
#endif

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
            float j_rot = load->dynamics.inertia_eq > 1e-6f ? fmaxf(j_in, 1e-4f) : 5e-4f;
            float inv_pp = 1.0f / (float)(cfg->electrical.pole_pairs > 0U ? cfg->electrical.pole_pairs : 1U);
            /* 低带宽（~3.5 Hz）无感稳速 PI（直接折算到电角速度空间），远低于电频率防反激 */
            const float w_spd = PLAT_TWO_PI * 3.5f;
            runner->rotor_spd_kp = MathFast_Clamp((w_spd * j_rot) / kt, 0.04f, 1.5f) * inv_pp;
            runner->rotor_spd_ki =
                MathFast_Clamp((0.25f * w_spd * w_spd * j_rot) / kt, 0.30f, 12.0f) * inv_pp;
        }
        else
        {
            memset(&scratch->cog_ws, 0, sizeof(scratch->cog_ws));
            float j_rotor = load->dynamics.inertia_eq > 1e-6f ? fmaxf(j_in, 5e-5f) : 8e-5f;
            const float wn = PLAT_TWO_PI * 22.0f;
            runner->cog_kp_i = MathFast_Clamp((j_rotor * wn * wn) / kt, 15.0f, 90.0f);
            runner->cog_kd_i =
                MathFast_Clamp((1.8f * sqrtf(j_rotor * runner->cog_kp_i * kt)) / kt, 0.12f, 1.8f);
        }
    }
    else if (task_id == COMM_TASK_IDENTIFY_FLUX_PP)
    {
        float i_by_r = 4.5f / fmaxf(cfg->electrical.rs_ohm, 0.2f);
        runner->test_current_a = MathFast_Clamp(fminf(runner->test_current_a, i_by_r), 0.5f, 2.0f);
        runner->flux_freq1_hz = 15.0f;
        runner->flux_freq2_hz = 35.0f;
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
static COMM_COLD void drive_output_vel_pi(CommissioningRunner *runner,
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

/* 原地 3 点圆周平滑 [1, 2, 1]/4（仅占 6 B 栈，供霍尔 LUT 尾段微平滑） */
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

static float slew_toward(float cur, float target, float step)
{
    float diff = target - cur;
    return cur + MathFast_Clamp(diff, -step, step);
}

static int32_t round_i32(float x)
{
    return (int32_t)(x >= 0.0f ? (x + 0.5f) : (x - 0.5f));
}

static uint16_t clamp_u16_pos(float value)
{
    int32_t q = round_i32(value);
    return q <= 0 ? 0U : (q >= 65000 ? 65000U : (uint16_t)q);
}

/* 零星缺失分箱用最近有效邻点填补并扣均值、校验幅值上限（转子/齿槽 LUT 共用） */
static bool fill_and_zero_mean_i16(int16_t *bins, uint32_t n, int32_t mean_i, int32_t abs_limit)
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
        runner->angle_sum_q15 += (int32_t)d;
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
            runner->angle_sum_q15 >= 0 ? runner->angle_sum_q15 : -runner->angle_sum_q15;
        if (abs_move < (int32_t)(32768U / pp))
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

/*
 * 两档恒流同步拖转在线辨识极对数与永磁磁链（零电角零位依赖、死区与相阻压降自抵消）：
 * - Stage 0 (0.25s)：d 轴斜坡吸合锁相；
 * - Stage 1 (1.60s)：匀加速至 f1=15 Hz 同步稳转 1.2 s，采集机械位移与稳态 (vd1, vq1, id1, iq1)；
 * - Stage 2 (1.60s)：按母线余量自适应加速至 f2=35 Hz（或 24 Hz）同步稳转 1.2 s，两档作差消去
 *   逆变器死区与相阻偏置，取向量幅值消去负载角 δ 求得永磁磁链 Ψ，并互校验无失步后合算精确极对数 pp；
 * - Stage 3 (0.15s)：平滑减速停稳后释放关波并落盘 Page B。
 */
static CommissioningStepStatus step_identify_flux_pp(CommissioningRunner *runner,
                                                     float dt_s,
                                                     float id_a,
                                                     float iq_a,
                                                     float vd_v,
                                                     float vq_v,
                                                     float vbus_v,
                                                     const SensorRaw *rotor_raw,
                                                     CommissioningDriveRequest *out_drive,
                                                     uint32_t *out_fault_bit)
{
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
            runner->flux_phase_u32 = 0U;
            runner->flux_phase_start_u32 = 0U;
            runner->flux_elec_wraps = 0U;
            runner->prev_raw_q15 = rotor_raw->angle_q15;
            runner->angle_sum_q15 = 0;
            runner->flux_vd_sum = 0.0f;
            runner->flux_vq_sum = 0.0f;
            runner->flux_id_sum = 0.0f;
            runner->flux_iq_sum = 0.0f;
            runner->sample_count = 0U;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
        }
        return COMM_STEP_RUNNING;
    }

    if (runner->stage == 1U || runner->stage == 2U)
    {
        float f_start = (runner->stage == 1U) ? 0.0f : runner->flux_freq1_hz;
        float f_target = (runner->stage == 1U) ? runner->flux_freq1_hz : runner->flux_freq2_hz;
        float f_now = f_target;
        if (runner->stage_ticks < ramp_ticks)
        {
            float frac = (float)runner->stage_ticks / (float)ramp_ticks;
            f_now = f_start + (f_target - f_start) * frac;
        }
        uint32_t step_u32 = (uint32_t)(f_now * dt_s * 4294967296.0f + 0.5f);
        uint32_t prev_phase = runner->flux_phase_u32;
        runner->flux_phase_u32 += step_u32;
        out_drive->d_ref = runner->test_current_a;
        out_drive->elec_angle_q15 = (uint16_t)(runner->flux_phase_u32 >> 16U);

        int16_t d_mech = (int16_t)(rotor_raw->angle_q15 - runner->prev_raw_q15);
        runner->prev_raw_q15 = rotor_raw->angle_q15;

        if (runner->stage_ticks >= ramp_ticks + settle_ticks)
        {
            if (runner->sample_count == 0U)
            {
                runner->flux_phase_start_u32 = prev_phase;
                runner->flux_elec_wraps = 0U;
            }
            if (runner->flux_phase_u32 < prev_phase)
            {
                runner->flux_elec_wraps++;
            }
            runner->angle_sum_q15 += (int32_t)d_mech;
            runner->flux_vd_sum += vd_v;
            runner->flux_vq_sum += vq_v;
            runner->flux_id_sum += id_a;
            runner->flux_iq_sum += iq_a;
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
            float vd_m = runner->flux_vd_sum * inv_n;
            float vq_m = runner->flux_vq_sum * inv_n;
            float id_m = runner->flux_id_sum * inv_n;
            float iq_m = runner->flux_iq_sum * inv_n;
            int32_t abs_mech =
                runner->angle_sum_q15 >= 0 ? runner->angle_sum_q15 : -runner->angle_sum_q15;
            if (abs_mech < 4096)
            {
                *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                return COMM_STEP_FAILED;
            }
            float elec_revs =
                (float)runner->flux_elec_wraps +
                ((float)runner->flux_phase_u32 - (float)runner->flux_phase_start_u32) *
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
                runner->flux_vd1 = vd_m;
                runner->flux_vq1 = vq_m;
                runner->flux_id1 = id_m;
                runner->flux_iq1 = iq_m;
                runner->flux_pp1 = pp_stage;
                runner->flux_mech_sum1 = runner->angle_sum_q15;
                runner->flux_elec_revs1 = elec_revs;
                runner->flux_freq1_hz = f_actual;
                if (v_mag > 0.55f * v_max)
                {
                    runner->flux_freq2_hz = 24.0f;
                }
                runner->angle_sum_q15 = 0;
                runner->flux_elec_wraps = 0U;
                runner->flux_vd_sum = 0.0f;
                runner->flux_vq_sum = 0.0f;
                runner->flux_id_sum = 0.0f;
                runner->flux_iq_sum = 0.0f;
                runner->sample_count = 0U;
                runner->stage = 2U;
                runner->stage_ticks = 0U;
            }
            else
            {
                bool same_dir = (runner->flux_mech_sum1 > 0 && runner->angle_sum_q15 > 0) ||
                                (runner->flux_mech_sum1 < 0 && runner->angle_sum_q15 < 0);
                float pp_tol = fmaxf(0.5f, 0.08f * runner->flux_pp1);
                if (!same_dir || fabsf(pp_stage - runner->flux_pp1) > pp_tol ||
                    v_mag >= 0.94f * v_max)
                {
                    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                    return COMM_STEP_FAILED;
                }
                int32_t abs_m1 = runner->flux_mech_sum1 >= 0 ? runner->flux_mech_sum1
                                                             : -runner->flux_mech_sum1;
                float pp_comb = (runner->flux_elec_revs1 + elec_revs) /
                                ((float)(abs_m1 + abs_mech) / 65536.0f);
                int32_t pp_int = round_i32(pp_comb);
                if (pp_int < 1 || pp_int > 64 || fabsf(pp_comb - (float)pp_int) > 0.25f)
                {
                    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
                    return COMM_STEP_FAILED;
                }

                float w1 = PLAT_TWO_PI * runner->flux_freq1_hz;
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
                float vd1_c = runner->flux_vd1 + lag1 * runner->flux_vq1;
                float vq1_c = runner->flux_vq1 - lag1 * runner->flux_vd1;
                float vd2_c = vd_m + lag2 * vq_m;
                float vq2_c = vq_m - lag2 * vd_m;

                float rs = runner->cfg_copy.electrical.rs_ohm;
                float ld = runner->cfg_copy.electrical.ld_h;
                float dvd = (vd2_c - vd1_c) - rs * (id_m - runner->flux_id1);
                float dvq =
                    (vq2_c - vq1_c) - rs * (iq_m - runner->flux_iq1) - ld * (w2 * id_m - w1 * runner->flux_id1);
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
    float f_dec = runner->flux_freq2_hz * MathFast_Clamp(dec_frac, 0.0f, 1.0f);
    uint32_t step_u32 = (uint32_t)(f_dec * dt_s * 4294967296.0f + 0.5f);
    runner->flux_phase_u32 += step_u32;
    out_drive->d_ref = runner->test_current_a * MathFast_Clamp(dec_frac, 0.0f, 1.0f);
    out_drive->elec_angle_q15 = (uint16_t)(runner->flux_phase_u32 >> 16U);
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
        int32_t avg_offset = runner->angle_sum_q15 / (int32_t)runner->sample_count;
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

/*
 * 无感磁链观测器闭环构建 1024 点转子线性化 LUT（同步求方向与无静摩擦偏置电零位）：
 * - Stage 0：d 轴预对齐并复位观测器；
 * - Stage 1：I/F 开环升速至交接电角速度，自动判向并无扰旋转切入观测器闭环；
 * - Stage 2：低带宽稳速 + 整电周期直流偏置归心收敛，随后冻结 b_hat 并锁定稳态 (cx, cy, W)；
 * - Stage 3：整电周期几何修正参考（消 1p/2p 干扰且保留编码器真实 p 阶）+ 整数圈取模无浮点漂移采样 8 圈。
 */
static COMM_COLD CommissioningStepStatus step_calib_rotor_lut(CommissioningRunner *runner,
                                                              float dt_s,
                                                              float vbus_v,
                                                              const SensorRaw *rotor_raw,
                                                              const CommissioningObserverView *obs,
                                                              CommissioningDriveRequest *out_drive,
                                                              uint32_t *out_fault_bit)
{
    if (rotor_raw == NULL || !rotor_raw->valid)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }
    if (obs == NULL)
    {
        goto fail_calib;
    }

    const MotorConfig *cfg = &runner->cfg_copy;
    uint32_t pp = cfg->electrical.pole_pairs > 0U ? cfg->electrical.pole_pairs : 1U;
    float pp_f = (float)pp;
    float i_cl_lim = fminf(fmaxf(runner->test_current_a * 2.0f, 2.5f), cfg->limits.current_limit_a);

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = true;

    if (runner->stage == 0U)
    {
        if (runner->stage_ticks == 0U)
        {
            float vbus_use = (vbus_v > 6.0f && vbus_v < 120.0f) ? vbus_v : 24.0f;
            float w_e_tgt =
                MathFast_Clamp((0.18f * vbus_use) / fmaxf(cfg->electrical.flux_wb, 0.002f),
                               160.0f,
                               420.0f);
            runner->rotor_we_tgt = MathFast_Clamp(w_e_tgt, 10.0f * pp_f, 35.0f * pp_f);
            runner->rotor_we_open = 0.0f;
            runner->angle_rad = 0.0f;
            runner->angle_sum_q15 = 0;
            out_drive->reset_observer = true;
        }
        const uint32_t align_ticks = 4000U; /* 0.20 s 软升流预对齐 */
        float ramp = fminf((float)(runner->stage_ticks + 1U) * 0.0004f, 1.0f);
        out_drive->elec_angle_q15 = 0U;
        out_drive->d_ref = runner->test_current_a * ramp;
        out_drive->q_ref = 0.0f;
        runner->prev_raw_q15 = rotor_raw->angle_q15;
        runner->progress_pct = (uint8_t)(++runner->stage_ticks >> 9U);
        if (runner->stage_ticks >= align_ticks)
        {
            out_drive->reset_observer = true;
            runner->stage = 1U;
            runner->stage_ticks = 0U;
            runner->sample_count = 0U;
            runner->angle_sum_q15 = 0;
        }
        return COMM_STEP_RUNNING;
    }

    if (runner->stage == 1U)
    {
        float w_handoff = 0.50f * runner->rotor_we_tgt;
        runner->rotor_we_open =
            slew_toward(runner->rotor_we_open, w_handoff, (w_handoff * 2.2222222f) * dt_s);
        runner->angle_rad = MathFast_Wrap2Pi(runner->angle_rad + runner->rotor_we_open * dt_s);
        runner->angle_sum_q15 += (int16_t)(rotor_raw->angle_q15 - runner->prev_raw_q15);
        runner->prev_raw_q15 = rotor_raw->angle_q15;

        out_drive->run_observer = true;
        out_drive->freeze_observer_bias = true; /* 开环升速期冻结 b_hat，避免非零均值 I/F 电流污染偏置估计 */
        out_drive->elec_angle_q15 = (uint16_t)(runner->angle_rad * PLAT_RAD_TO_Q15);
        out_drive->d_ref = runner->test_current_a;
        out_drive->q_ref = 0.0f;
        uint32_t st1 = ++runner->stage_ticks;
        runner->progress_pct = (uint8_t)(8U + (st1 < 24576U ? (st1 >> 11U) : 12U));

        if (runner->rotor_we_open >= 0.98f * w_handoff && obs->valid &&
            obs->elec_vel_rad_s >= 0.70f * w_handoff)
        {
            if (++runner->sample_count >= 1000U) /* 50 ms 观测器速度锁定 */
            {
                if (runner->angle_sum_q15 > -512 && runner->angle_sum_q15 < 512)
                {
                    *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
                    return COMM_STEP_FAILED;
                }
                runner->detected_dir = (runner->angle_sum_q15 >= 0) ? 1 : -1;
                /* 无扰切入观测器坐标系：将开环 (Id, 0) 旋转换算至 (handoff_id, init_iq) */
                float s_d = 0.0f;
                float c_d = 1.0f;
                uint16_t dq15 =
                    (uint16_t)(MathFast_Wrap2Pi(runner->angle_rad - obs->elec_rad) * PLAT_RAD_TO_Q15);
                MathFast_SinCosQ15(dq15, &s_d, &c_d);
                runner->rotor_handoff_id_a = runner->test_current_a * c_d;
                runner->load_vel_integral =
                    MathFast_Clamp(runner->test_current_a * s_d, 0.0f, i_cl_lim);
                runner->rotor_speed_ref_m = obs->elec_vel_rad_s;
                runner->rotor_bias_frozen = false;
                runner->rotor_freeze_block = 0U;
                runner->stage = 2U;
                runner->stage_ticks = 0U;
                runner->sample_count = 0U;
            }
        }
        else
        {
            runner->sample_count = 0U;
        }
        if (st1 >= 40000U) /* 2.0 s 锁定超时 */
        {
            goto fail_calib;
        }
        return COMM_STEP_RUNNING;
    }

    /* Stage 2（稳速 + 直流偏置归心 + 冻结几何锁）与 Stage 3（1024 分箱全分辨率采集）共用闭环驱动 */
    float w_e_tgt = runner->rotor_we_tgt;
    if (!obs->valid || obs->elec_vel_rad_s < 0.25f * w_e_tgt)
    {
        goto fail_calib;
    }

    runner->rotor_speed_ref_m =
        slew_toward(runner->rotor_speed_ref_m, w_e_tgt, (w_e_tgt * 4.0f) * dt_s);
    float v_err = runner->rotor_speed_ref_m - obs->elec_vel_rad_s;
    runner->load_vel_integral = MathFast_Clamp(
        runner->load_vel_integral + runner->rotor_spd_ki * v_err * dt_s, -i_cl_lim, i_cl_lim);
    runner->rotor_handoff_id_a =
        slew_toward(runner->rotor_handoff_id_a, 0.0f, (runner->test_current_a * 6.6666667f) * dt_s);

    /* 换相直接用瞬时物理磁链角 obs->elec_rad（已由 b_hat 物理归心至 <2%），杜绝跨块延迟耦合；
     * 标定构表参考角采用 obs->elec_rad + obs->corr_delta_rad（圆心+椭圆白化）。 */
    out_drive->run_observer = true;
    out_drive->elec_angle_q15 = (uint16_t)(obs->elec_rad * PLAT_RAD_TO_Q15);
    out_drive->d_ref = runner->rotor_handoff_id_a;
    out_drive->q_ref =
        MathFast_Clamp(runner->rotor_spd_kp * v_err + runner->load_vel_integral, -i_cl_lim, i_cl_lim);

    uint16_t directed_q15 =
        (runner->detected_dir < 0) ? (uint16_t)(0U - rotor_raw->angle_q15) : rotor_raw->angle_q15;
    bool spd_ok = fabsf(obs->elec_vel_rad_s - w_e_tgt) <= 0.15f * w_e_tgt &&
                  fabsf(runner->rotor_speed_ref_m - w_e_tgt) <= 0.02f * w_e_tgt;
    /* 仅在稳速且 handoff_id 归零的 Stage 2 归心期放开 b_hat 适应，其余阶段一律冻结 */
    bool adapt_bias = (runner->stage == 2U && !runner->rotor_bias_frozen && spd_ok &&
                       runner->rotor_handoff_id_a == 0.0f);
    out_drive->freeze_observer_bias = !adapt_bias;

    if (runner->stage == 2U)
    {
        uint32_t st2 = ++runner->stage_ticks;
        runner->progress_pct = (uint8_t)(20U + (st2 < 30720U ? (st2 >> 11U) : 15U));
        if (!runner->rotor_bias_frozen)
        {
            if (adapt_bias && obs->geom_valid && obs->geom_blocks >= 1U &&
                (obs->center_norm < 0.03f || obs->geom_blocks >= 8U))
            {
                runner->rotor_bias_frozen = true;
                runner->rotor_freeze_block = obs->geom_blocks;
                out_drive->freeze_observer_bias = true;
            }
        }
        else if (spd_ok && obs->geom_valid &&
                 (uint16_t)(obs->geom_blocks - runner->rotor_freeze_block) >= 1U)
        {
            /* 冻结偏置后已完成 1 个完整 8 电周期几何锁定块，正式锚定参考起点进入采样 */
            runner->rotor_obs_epoch = obs->epoch;
            runner->rotor_start_turns = obs->elec_turns;
            runner->rotor_start_theta_rad = obs->elec_rad + obs->corr_delta_rad;
            runner->angle_anchor_q15 = directed_q15;
            runner->prev_raw_q15 = directed_q15;
            runner->angle_sum_q15 = 0;
            runner->stage = 3U;
            runner->stage_ticks = 0U;
            return COMM_STEP_RUNNING;
        }
        if (st2 >= 70000U) /* 3.5 s 稳速/归心超时 */
        {
            goto fail_calib;
        }
        return COMM_STEP_RUNNING;
    }

    /* Stage 3：全分辨率 1024 分箱采样（采满 8 整机械圈，任一拍观测器复位或几何退化立即中止） */
    const uint32_t target_turns = 8U;
    if (!obs->geom_valid || obs->epoch != runner->rotor_obs_epoch)
    {
        goto fail_calib;
    }

    runner->angle_sum_q15 += (int16_t)(directed_q15 - runner->prev_raw_q15);
    runner->prev_raw_q15 = directed_q15;
    if (runner->angle_sum_q15 < -65536)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    int32_t d_turns = obs->elec_turns - runner->rotor_start_turns;
    if (spd_ok)
    {
        float rem_elec = (float)(d_turns % (int32_t)pp) * PLAT_TWO_PI +
                         (obs->elec_rad + obs->corr_delta_rad - runner->rotor_start_theta_rad);
        uint16_t ref_q15 =
            (uint16_t)((int32_t)runner->angle_anchor_q15 + round_i32((rem_elec * PLAT_RAD_TO_Q15) / pp_f));
        int32_t err_q15 = (int16_t)(directed_q15 - ref_q15);
        uint32_t bin = (uint32_t)((uint16_t)(directed_q15 + 32U) >> 6U);
        uint16_t cnt = runner->scratch->rotor_ws.bins.samples[bin];
        if (cnt > 0U)
        {
            int32_t avg = runner->scratch->rotor_ws.error_sum[bin] / (int32_t)cnt;
            err_q15 = avg + (int16_t)(uint16_t)((uint32_t)err_q15 - (uint32_t)avg);
        }
        runner->scratch->rotor_ws.error_sum[bin] += err_q15;
        runner->scratch->rotor_ws.bins.samples[bin] = (uint16_t)(cnt + 1U);
    }

    int32_t clamped_travel = runner->angle_sum_q15 > 0 ? runner->angle_sum_q15 : 0;
    runner->progress_pct = (uint8_t)(35U + ((uint32_t)clamped_travel >> 13U));

    if (runner->angle_sum_q15 >= (int32_t)(target_turns * 65536U))
    {
        /* 校验整圈电周期一致性：丢失/多计电周期拒绝写表 */
        int32_t exp_turns = (int32_t)(target_turns * pp);
        if (d_turns < exp_turns - 1 || d_turns > exp_turns + 1)
        {
            goto fail_calib;
        }
        runner->completed_task = COMM_TASK_CALIB_ROTOR_LUT;
        runner->active_task = COMM_TASK_NONE;
        runner->needs_observer = false;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        out_drive->run_observer = false;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    if (++runner->stage_ticks >= 160000U) /* 8.0 s 采样超时 */
    {
        goto fail_calib;
    }
    return COMM_STEP_RUNNING;

fail_calib:
    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
    return COMM_STEP_FAILED;
}

#if CFG_ENABLE_SENSOR_LINEAR_HALL
/* 输出轴双编双向联标（CW/CCW 各预转 1.8 rad 越过迟滞过渡区，再各采 1.05 圈 256 点中心平均，0 额外 RAM） */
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
    float g_safe = g >= 1.0f ? g : 1.0f;
    float v_mag = fminf(1.5f, 40.0f / g_safe);
    bool is_ccw = (runner->stage >= 2U);
    drive_output_vel_pi(runner, is_ccw ? -v_mag : v_mag, fb->joint_vel_rad_s, dt_s, out_drive);

    const float preload_rotor_rad = 1.8f * g_safe; /* 输出轴预转 ~103°，充分跨越齿隙与大转角迟滞过渡区 */
    const uint32_t min_warmup_ticks = 4000U;       /* 至少 200 ms 稳速 */

    if (runner->stage == 0U || runner->stage == 2U)
    {
        if (runner->stage_ticks == 0U)
        {
            runner->dual_stage_start_rad = fb->rotor_pos_rad;
        }
        runner->stage_ticks++;
        float moved = fabsf(fb->rotor_pos_rad - runner->dual_stage_start_rad);
        float frac = MathFast_Clamp(moved / fmaxf(preload_rotor_rad, 0.5f), 0.0f, 1.0f);
        uint32_t base_pct = (runner->stage == 0U) ? 0U : 50U;
        runner->progress_pct = (uint8_t)(base_pct + (uint32_t)(frac * 8.0f));

        if (moved >= preload_rotor_rad && runner->stage_ticks >= min_warmup_ticks)
        {
            if (runner->stage == 0U)
            {
                runner->dual_start_rotor_rad = fb->rotor_pos_rad;
                runner->dual_start_rotor_q15 =
                    (uint16_t)(MathFast_Wrap2Pi(fb->rotor_pos_rad) * PLAT_RAD_TO_Q15);
                runner->dual_sample_idx = 0U;
            }
            runner->dual_stage_start_rad = fb->rotor_pos_rad;
            runner->dual_sin_sum = 0U;
            runner->dual_cos_sum = 0U;
            runner->dual_motor_sum = 0;
            runner->dual_bucket_cnt = 0U;
            runner->stage = (runner->stage == 0U) ? 1U : 3U;
            runner->stage_ticks = 0U;
        }
        if (runner->stage_ticks > 200000U)
        {
            *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
            return COMM_STEP_FAILED;
        }
        return COMM_STEP_RUNNING;
    }

    int32_t rel_from_origin_q15 =
        round_i32((fb->rotor_pos_rad - runner->dual_start_rotor_rad) * PLAT_RAD_TO_Q15);
    runner->dual_sin_sum += (uint32_t)output_raw->sin_raw;
    runner->dual_cos_sum += (uint32_t)output_raw->cos_raw;
    runner->dual_motor_sum += (int64_t)rel_from_origin_q15;
    runner->dual_bucket_cnt++;

    /* 单向扫 1.05 圈均匀分 256 桶，CW 填 [0..255]、CCW 填 [256..511] */
    uint16_t half_start = is_ccw ? COMM_DUAL_HALF_SAMPLES : 0U;
    uint16_t local_idx = (uint16_t)(runner->dual_sample_idx - half_start);
    float total_stage_rad = g_safe * PLAT_TWO_PI * 1.05f;
    float abs_stage_moved = fabsf(fb->rotor_pos_rad - runner->dual_stage_start_rad);
    float target_moved =
        ((float)(local_idx + 1U) * total_stage_rad) / (float)COMM_DUAL_HALF_SAMPLES;

    if (abs_stage_moved >= target_moved && runner->dual_bucket_cnt > 0U)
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
        local_idx++;
    }

    runner->stage_ticks++;
    uint32_t base_pct = is_ccw ? 58U : 8U;
    runner->progress_pct =
        (uint8_t)(base_pct + ((uint32_t)local_idx * 42U) / COMM_DUAL_HALF_SAMPLES);

    if (!is_ccw && runner->dual_sample_idx >= COMM_DUAL_HALF_SAMPLES)
    {
        runner->load_vel_integral = 0.0f;
        runner->stage = 2U;
        runner->stage_ticks = 0U;
        return COMM_STEP_RUNNING;
    }
    if (is_ccw && runner->dual_sample_idx >= COMM_DUAL_SAMPLES)
    {
        runner->completed_task = COMM_TASK_CALIB_DUAL_OUTPUT;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    if (runner->stage_ticks > 600000U) /* 单向 30 s 超时保护防堵转 */
    {
        *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
        return COMM_STEP_FAILED;
    }
    return COMM_STEP_RUNNING;
}
#endif

/*
 * 正反各 2 圈慢速高刚度闭环齿槽转矩标定（0.25 rev/s，512 点转子机械角分箱）：
 * - Stage 0 (0.4s 正转预启) -> Stage 1 (8.0s 正转 2 圈) -> Stage 2 (0.3s 折返稳停)
 *   -> Stage 3 (0.4s 反转预启) -> Stage 4 (8.0s 反转 2 圈)；
 * - 2 圈平均抑制随机噪底与减速机非整周期毛刺，正反转均值彻底抵消库仑与粘性摩擦。
 */
static CommissioningStepStatus step_calib_cogging(CommissioningRunner *runner,
                                                  float dt_s,
                                                  float iq_a,
                                                  const AxisFeedback *fb,
                                                  CommissioningDriveRequest *out_drive,
                                                  uint32_t *out_fault_bit)
{
    if (fb == NULL || (fb->health_flags & SENSOR_HEALTH_ROTOR_ONLINE) == 0U ||
        fb->active_source == SENSOR_KIND_FLUX_OBSERVER)
    {
        *out_fault_bit = FAULT_BIT_ROTOR_SENSOR;
        return COMM_STEP_FAILED;
    }

    const float omega_cal = PLAT_TWO_PI * 0.25f; /* 0.25 rev/s -> 8.0 s 完整 2 圈 (24槽=6.0 Hz) */
    const uint32_t lead_ticks = 8000U;           /* 0.40 s 消除静摩擦起动瞬态 */
    const uint32_t sweep_ticks = 160000U;        /* 8.00 s 精确 2 圈，每分箱 ~156 样本 < 255 */
    const uint32_t turn_ticks = 6000U;           /* 0.30 s 折返稳停 */

    if (runner->stage == 0U && runner->stage_ticks == 0U)
    {
        runner->angle_rad = fb->rotor_pos_rad;
        runner->load_vel_integral = 0.0f;
    }

    float vel_ref = 0.0f;
    if (runner->stage == 0U || runner->stage == 1U)
    {
        vel_ref = omega_cal;
    }
    else if (runner->stage == 3U || runner->stage == 4U)
    {
        vel_ref = -omega_cal;
    }
    runner->angle_rad += vel_ref * dt_s;

    const MotorConfig *cfg = &runner->cfg_copy;
    float kp_i = runner->cog_kp_i;
    float kd_i = runner->cog_kd_i;
    float ki_i = 2.0f * kp_i;
    float i_lim = fminf(cfg->limits.current_limit_a, 6.0f);

    float pos_err = runner->angle_rad - fb->rotor_pos_rad;
    if (fabsf(pos_err) > 0.50f) /* 位置跟随误差 >28° 判为堵转/失步，立即安全终止 */
    {
        *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
        return COMM_STEP_FAILED;
    }
    float vel_err = vel_ref - fb->rotor_vel_rad_s;
    runner->load_vel_integral =
        MathFast_Clamp(runner->load_vel_integral + ki_i * pos_err * dt_s, -i_lim, i_lim);

    out_drive->primitive = DRIVE_PRIM_CURRENT_DQ;
    out_drive->phase_mask_abc = 0x7U;
    out_drive->override_elec_angle = false;
    out_drive->d_ref = 0.0f;
    out_drive->q_ref =
        MathFast_Clamp(kp_i * pos_err + kd_i * vel_err + runner->load_vel_integral, -i_lim, i_lim);

    /* 每 2 拍（10 kHz）采样一次，每分箱 ~98 点 < 255；+64 Q15 中心对齐查表节点消除半箱相移 */
    if ((runner->stage == 1U || runner->stage == 4U) && ((runner->stage_ticks & 1U) == 0U))
    {
        uint32_t bin = (uint32_t)((uint16_t)(fb->rotor_mech_q15 + 64U) >> 7U);
        int32_t iq_ma = round_i32(iq_a * 1000.0f);
        if (runner->stage == 1U)
        {
            if (runner->scratch->cog_ws.fwd_cnt[bin] < 255U)
            {
                runner->scratch->cog_ws.fwd_sum[bin] += iq_ma;
                runner->scratch->cog_ws.fwd_cnt[bin]++;
            }
        }
        else if (runner->scratch->cog_ws.rev_cnt[bin] < 255U)
        {
            runner->scratch->cog_ws.rev_sum[bin] += iq_ma;
            runner->scratch->cog_ws.rev_cnt[bin]++;
        }
    }

    runner->stage_ticks++;
    uint32_t stage_len = (runner->stage == 1U || runner->stage == 4U)
                             ? sweep_ticks
                             : (runner->stage == 2U ? turn_ticks : lead_ticks);
    if (runner->stage == 0U)
    {
        runner->progress_pct = (uint8_t)((runner->stage_ticks * 4U) / lead_ticks);
    }
    else if (runner->stage == 1U)
    {
        runner->progress_pct = (uint8_t)(4U + (runner->stage_ticks * 44U) / sweep_ticks);
    }
    else if (runner->stage == 2U || runner->stage == 3U)
    {
        runner->progress_pct = 50U;
    }
    else
    {
        runner->progress_pct = (uint8_t)(52U + (runner->stage_ticks * 48U) / sweep_ticks);
    }

    if (runner->stage_ticks >= stage_len)
    {
        runner->stage_ticks = 0U;
        if (runner->stage < 4U)
        {
            runner->stage++;
            return COMM_STEP_RUNNING;
        }
        runner->completed_task = COMM_TASK_CALIB_COGGING;
        runner->active_task = COMM_TASK_NONE;
        runner->progress_pct = 100U;
        out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
        return COMM_STEP_DONE_SAVE_CALIB;
    }
    return COMM_STEP_RUNNING;
}

static COMM_COLD bool finalize_rotor_lut(CommissioningRunner *runner)
{
    int32_t *sum_buf = runner->scratch->rotor_ws.error_sum;
    uint16_t *cnt_buf = runner->scratch->rotor_ws.bins.samples;
    int16_t *lut_out = runner->scratch->rotor_ws.bins.lut_out;
    uint32_t valid_bins = 0U;
    int32_t prev_q15 = 0;
    int32_t total_q15 = 0;

    /* Pass 1：逐分箱求均值并沿圆周连续展开至 error_sum[]，不削去编码器真实 p 阶及高阶非线性 */
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        uint16_t cnt = cnt_buf[i];
        if (cnt > 0U)
        {
            int32_t corr = round_i32((float)sum_buf[i] / (float)cnt);
            if (valid_bins > 0U)
            {
                corr = prev_q15 + (int16_t)(uint16_t)((uint32_t)corr - (uint32_t)prev_q15);
            }
            sum_buf[i] = corr;
            prev_q15 = corr;
            total_q15 += corr;
            valid_bins++;
        }
        else
        {
            sum_buf[i] = INT32_MIN;
        }
    }
    if (valid_bins < (COMM_LUT_OUTPUT_LEN - 16U))
    {
        return false;
    }

    int32_t mean_i = round_i32((float)total_q15 / (float)valid_bins);
    /* Pass 2：零星缺失分箱邻域填补、去均值并放大至 Q4 (×16) 供无截断圆周高斯去噪 */
    const uint32_t mask = COMM_LUT_OUTPUT_LEN - 1U;
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        int32_t val = sum_buf[i];
        if (val == INT32_MIN)
        {
            for (uint32_t d = 1U; d < COMM_LUT_OUTPUT_LEN; ++d)
            {
                int32_t cand = sum_buf[(i + d) & mask];
                if (cand != INT32_MIN)
                {
                    val = cand;
                    break;
                }
            }
        }
        int32_t centered = val - mean_i;
        if (centered < -8192 || centered > 8192)
        {
            return false;
        }
        sum_buf[i] = centered << 4;
    }
    /* 6 遍 Q4 [1,2,1]/4 圆周微平滑（σ≈1.7 bin）：滤除高频分箱采样噪防 600 Hz PLL 微分放大，
     * 同时保留 98.9% 的 14 阶与 97.5% 的 21 阶编码器真实非线性。 */
    for (uint32_t pass = 0U; pass < 6U; ++pass)
    {
        int32_t first = sum_buf[0];
        int32_t prev = sum_buf[COMM_LUT_OUTPUT_LEN - 1U];
        for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
        {
            int32_t curr = sum_buf[i];
            int32_t next = (i + 1U < COMM_LUT_OUTPUT_LEN) ? sum_buf[i + 1U] : first;
            sum_buf[i] = (prev + 2 * curr + next + 2) >> 2;
            prev = curr;
        }
    }
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        lut_out[i] = (int16_t)((sum_buf[i] + 8) >> 4);
    }

    /* 由精确恒等式 z_e = (start_q15 + mean_err) * p - theta_corr(t0) 一步解算无静摩擦电零位 */
    uint16_t true_start_mech = (uint16_t)((int32_t)runner->angle_anchor_q15 + mean_i);
    uint16_t start_elec_q15 =
        (uint16_t)(MathFast_Wrap2Pi(runner->rotor_start_theta_rad) * PLAT_RAD_TO_Q15 + 0.5f);
    uint32_t pp =
        runner->cfg_copy.electrical.pole_pairs > 0U ? runner->cfg_copy.electrical.pole_pairs : 1U;
    runner->result.elec_zero_q15 =
        (uint16_t)((uint32_t)true_start_mech * pp - (uint32_t)start_elec_q15);
    runner->result.rotor_direction = runner->detected_dir;
    runner->result.has_elec_zero = true;
    runner->result.has_rotor_lut = true;
    runner->result.rotor_lut_ptr = lut_out;
    runner->result.rotor_lut_count = COMM_LUT_OUTPUT_LEN;
    return true;
}

#if CFG_ENABLE_SENSOR_LINEAR_HALL
typedef struct
{
    float sin_off;
    float cos_off;
    float sin_amp;
    float cos_amp;
    bool inverted;
    int8_t dir;
    float g;
} DualHallParams;

static COMM_COLD float hall_raw_rad_from_sample(const DualCalibSample *smp,
                                      const DualHallParams *hp,
                                      bool use_invert)
{
    float s = MathFast_Clamp(((float)smp->sin_raw - hp->sin_off) / hp->sin_amp, -1.0f, 1.0f);
    float c = MathFast_Clamp(((float)smp->cos_raw - hp->cos_off) / hp->cos_amp, -1.0f, 1.0f);
    float a = MathFast_Atan2(s, c);
    return MathFast_Wrap2Pi((use_invert && hp->inverted) ? -a : a);
}

/*
 * 将 1.05 圈采样重采样到 1024 点均匀霍尔 LUT：
 * - blend_overlap=false（首遍）：测量重叠区 1 圈闭合漂移 closure_sum/cnt；
 * - blend_overlap=true （二遍）：扣除线性闭合漂移并在重叠区做线性渐融，彻底消除接缝台阶。
 */
static bool dual_resample_lut(const DualCalibSample *samples,
                              uint32_t sample_count,
                              const DualHallParams *hp,
                              bool blend_overlap,
                              float closure_rad,
                              float travel_sign,
                              float overlap_span,
                              int16_t *lut_out,
                              uint8_t covered[COMM_LUT_OUTPUT_LEN / 8U],
                              uint32_t *out_cov_cnt,
                              int64_t *out_closure_sum,
                              uint32_t *out_closure_cnt,
                              float *out_unwrapped_end)
{
    uint8_t overlap_seen[COMM_LUT_OUTPUT_LEN / 8U];
    memset(covered, 0, COMM_LUT_OUTPUT_LEN / 8U);
    memset(overlap_seen, 0, sizeof(overlap_seen));
    memset(lut_out, 0, COMM_LUT_OUTPUT_LEN * sizeof(int16_t));

    const float step = PLAT_TWO_PI / (float)COMM_LUT_OUTPUT_LEN;
    uint32_t cov_cnt = 0U;
    int64_t closure_sum = 0;
    uint32_t closure_cnt = 0U;

    float h0 = hall_raw_rad_from_sample(&samples[0], hp, true);
    float prev_h = h0;
    float prev_unwrapped = h0;
    float prev_err = 0.0f;

    for (uint32_t k = 1U; k < sample_count; ++k)
    {
        float h = hall_raw_rad_from_sample(&samples[k], hp, true);
        float unwrapped = prev_unwrapped + MathFast_WrapPi(h - prev_h);
        float ref = (float)hp->dir * (float)(samples[k].motor_rel_q15 - samples[0].motor_rel_q15) *
                    PLAT_Q15_TO_RAD / hp->g;
        float err = ref - (unwrapped - h0);
        if (blend_overlap)
        {
            err -= closure_rad * (travel_sign * (unwrapped - h0) / PLAT_TWO_PI);
        }

        if (fabsf(unwrapped - prev_unwrapped) > 1e-6f)
        {
            int b_lo = (int)ceilf(fminf(prev_unwrapped, unwrapped) / step);
            int b_hi = (int)floorf(fmaxf(prev_unwrapped, unwrapped) / step);
            for (int b = b_lo; b <= b_hi; ++b)
            {
                uint32_t idx = (uint32_t)b & (COMM_LUT_OUTPUT_LEN - 1U);
                uint8_t bit = (uint8_t)(1U << (idx & 7U));
                float u_b = (float)b * step;
                float frac = (u_b - prev_unwrapped) / (unwrapped - prev_unwrapped);
                int32_t corr = round_i32((prev_err + frac * (err - prev_err)) * PLAT_RAD_TO_Q15);
                if (corr < INT16_MIN || corr > INT16_MAX)
                {
                    return false;
                }
                if ((covered[idx >> 3U] & bit) == 0U)
                {
                    lut_out[idx] = (int16_t)corr;
                    covered[idx >> 3U] |= bit;
                    cov_cnt++;
                }
                else if ((overlap_seen[idx >> 3U] & bit) == 0U && fabsf(u_b - h0) > PLAT_PI)
                {
                    if (!blend_overlap)
                    {
                        closure_sum += (int64_t)(corr - (int32_t)lut_out[idx]);
                        closure_cnt++;
                    }
                    else
                    {
                        float u_rel = travel_sign * (u_b - h0);
                        float t = MathFast_Clamp((u_rel - PLAT_TWO_PI) / overlap_span, 0.0f, 1.0f);
                        lut_out[idx] =
                            (int16_t)round_i32((1.0f - t) * (float)corr + t * (float)lut_out[idx]);
                    }
                    overlap_seen[idx >> 3U] |= bit;
                }
            }
        }
        prev_h = h;
        prev_unwrapped = unwrapped;
        prev_err = err;
    }

    *out_cov_cnt = cov_cnt;
    if (out_closure_sum != NULL)
    {
        *out_closure_sum = closure_sum;
    }
    if (out_closure_cnt != NULL)
    {
        *out_closure_cnt = closure_cnt;
    }
    if (out_unwrapped_end != NULL)
    {
        *out_unwrapped_end = prev_unwrapped;
    }
    return true;
}

static COMM_COLD bool build_one_dir_dual_lut(const DualCalibSample *samples,
                                   uint32_t sample_count,
                                   uint16_t start_rotor_q15,
                                   const DualHallParams *hp,
                                   int16_t *lut_out,
                                   float *out_phi_rad)
{
    uint8_t covered[COMM_LUT_OUTPUT_LEN / 8U];
    uint32_t cov_cnt = 0U;
    int64_t closure_sum = 0;
    uint32_t closure_cnt = 0U;
    float unwrapped_end = 0.0f;
    if (!dual_resample_lut(samples,
                           sample_count,
                           hp,
                           false,
                           0.0f,
                           1.0f,
                           1.0f,
                           lut_out,
                           covered,
                           &cov_cnt,
                           &closure_sum,
                           &closure_cnt,
                           &unwrapped_end))
    {
        return false;
    }
    float h0 = hall_raw_rad_from_sample(&samples[0], hp, true);
    float travel_sign = (unwrapped_end >= h0) ? 1.0f : -1.0f;
    float overlap_span = fmaxf(fabsf(unwrapped_end - h0) - PLAT_TWO_PI,
                               PLAT_TWO_PI / (float)COMM_LUT_OUTPUT_LEN);
    float closure_rad =
        (closure_cnt > 0U) ? (((float)closure_sum / (float)closure_cnt) * PLAT_Q15_TO_RAD) : 0.0f;
    if (!dual_resample_lut(samples,
                           sample_count,
                           hp,
                           true,
                           closure_rad,
                           travel_sign,
                           overlap_span,
                           lut_out,
                           covered,
                           &cov_cnt,
                           NULL,
                           NULL,
                           NULL) ||
        cov_cnt < (COMM_LUT_OUTPUT_LEN - 32U))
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

    float sum_sin = 0.0f;
    float sum_cos = 0.0f;
    for (uint32_t k = 0U; k < sample_count; ++k)
    {
        float raw_h = hall_raw_rad_from_sample(&samples[k], hp, true);
        uint16_t q15 = (uint16_t)(raw_h * PLAT_RAD_TO_Q15);
        uint32_t scaled = (uint32_t)q15 * COMM_LUT_OUTPUT_LEN;
        uint32_t i0 = scaled >> 16U;
        uint32_t i1 = (i0 + 1U) & (COMM_LUT_OUTPUT_LEN - 1U);
        uint32_t frac = scaled & 0xFFFFU;
        int32_t corr = lut_out[i0] + (((int32_t)(lut_out[i1] - lut_out[i0]) * (int32_t)frac) >> 16);
        float corr_h = (float)(uint16_t)((int32_t)q15 + corr) * PLAT_Q15_TO_RAD;
        uint16_t m_q15 = (uint16_t)((int32_t)start_rotor_q15 + samples[k].motor_rel_q15);
        float m_rad = (float)m_q15 * PLAT_Q15_TO_RAD;
        float phi = MathFast_Wrap2Pi(m_rad - (float)hp->dir * hp->g * corr_h);
        float s_phi = 0.0f;
        float c_phi = 1.0f;
        MathFast_SinCosQ15((uint16_t)(phi * PLAT_RAD_TO_Q15), &s_phi, &c_phi);
        sum_sin += s_phi;
        sum_cos += c_phi;
    }
    float coherence = sqrtf(sum_sin * sum_sin + sum_cos * sum_cos) / (float)sample_count;
    if (!isfinite(coherence) || coherence < 0.70f)
    {
        return false;
    }
    *out_phi_rad = MathFast_Wrap2Pi(MathFast_Atan2(sum_sin, sum_cos));
    return true;
}

static bool finalize_dual_output(CommissioningRunner *runner)
{
    const DualCalibSample *samples = runner->scratch->dual_ws.samples;
    const DualCalibSample *cw_samples = &samples[0];
    const DualCalibSample *ccw_samples = &samples[COMM_DUAL_HALF_SAMPLES];
    int16_t *lut_out = runner->scratch->dual_ws.lut_out;
    DualHallParams hp;
    memset(&hp, 0, sizeof(hp));
    hp.g = runner->load_copy.transmission.trans_ratio_rad_per_unit;
    hp.dir = runner->load_copy.transmission.output_direction == -1 ? -1 : 1;

    /* Pass 0: 跨 CW+CCW 全部 512 点提取双向中心对称的霍尔零偏与幅值 */
    uint16_t sin_min = 4095U;
    uint16_t sin_max = 0U;
    uint16_t cos_min = 4095U;
    uint16_t cos_max = 0U;
    for (uint32_t k = 0U; k < COMM_DUAL_SAMPLES; ++k)
    {
        if (samples[k].sin_raw < sin_min)
        {
            sin_min = samples[k].sin_raw;
        }
        if (samples[k].sin_raw > sin_max)
        {
            sin_max = samples[k].sin_raw;
        }
        if (samples[k].cos_raw < cos_min)
        {
            cos_min = samples[k].cos_raw;
        }
        if (samples[k].cos_raw > cos_max)
        {
            cos_max = samples[k].cos_raw;
        }
    }
    hp.sin_amp = 0.5f * (float)(sin_max - sin_min);
    hp.cos_amp = 0.5f * (float)(cos_max - cos_min);
    if (sin_min <= 10U || sin_max >= 4085U || cos_min <= 10U || cos_max >= 4085U ||
        hp.sin_amp < 300.0f || hp.cos_amp < 300.0f || hp.g < 1.0f)
    {
        return false;
    }
    hp.sin_off = 0.5f * (float)(sin_max + sin_min);
    hp.cos_off = 0.5f * (float)(cos_max + cos_min);

    /* Pass 1: 共用逻辑校验 CW/CCW 两圈行程、减速比与霍尔极性一致性 */
    const DualCalibSample *halves[2] = {cw_samples, ccw_samples};
    float motor_tr[2] = {0.0f, 0.0f};
    bool inv_dir[2] = {false, false};
    for (unsigned h = 0U; h < 2U; ++h)
    {
        const DualCalibSample *s = halves[h];
        motor_tr[h] =
            (float)(s[COMM_DUAL_HALF_SAMPLES - 1U].motor_rel_q15 - s[0].motor_rel_q15) *
            PLAT_Q15_TO_RAD;
        float hall_tr = 0.0f;
        float prev_h = hall_raw_rad_from_sample(&s[0], &hp, false);
        for (uint32_t k = 1U; k < COMM_DUAL_HALF_SAMPLES; ++k)
        {
            float cur = hall_raw_rad_from_sample(&s[k], &hp, false);
            hall_tr += MathFast_WrapPi(cur - prev_h);
            prev_h = cur;
        }
        inv_dir[h] = (hall_tr * ((float)hp.dir * motor_tr[h])) < 0.0f;
        if (fabsf(hall_tr) < 6.0f || fabsf(fabsf(hall_tr) - fabsf(motor_tr[h]) / hp.g) > 0.25f)
        {
            return false;
        }
    }
    if (inv_dir[0] != inv_dir[1] || (motor_tr[0] * motor_tr[1]) >= 0.0f)
    {
        return false;
    }
    hp.inverted = inv_dir[0];

    /* Pass 2: 先建 CW LUT 与相位 phi_cw，复用已用完的 cw_samples[0..255] 槽 (2048 B) 零 RAM 暂存 */
    float phi_cw = 0.0f;
    if (!build_one_dir_dual_lut(
            cw_samples, COMM_DUAL_HALF_SAMPLES, runner->dual_start_rotor_q15, &hp, lut_out, &phi_cw))
    {
        return false;
    }
    int16_t *lut_cw_tmp = (int16_t *)runner->scratch->raw_bytes;
    memcpy(lut_cw_tmp, lut_out, COMM_LUT_OUTPUT_LEN * sizeof(int16_t));

    /* Pass 3: 再建 CCW LUT 与相位 phi_ccw，双向中心平均抵消单边磁滞/游隙偏置 */
    float phi_ccw = 0.0f;
    if (!build_one_dir_dual_lut(ccw_samples,
                                COMM_DUAL_HALF_SAMPLES,
                                runner->dual_start_rotor_q15,
                                &hp,
                                lut_out,
                                &phi_ccw))
    {
        return false;
    }

    float d_phi = MathFast_WrapPi(phi_ccw - phi_cw);
    if (fabsf(d_phi) >= 0.85f * PLAT_PI)
    {
        return false;
    }
    float phase_mid = MathFast_Wrap2Pi(phi_cw + 0.5f * d_phi);
    float dc_hyst_rad = ((float)hp.dir * d_phi) / hp.g;
    float max_hyst_rad = 0.0f;
    for (uint32_t i = 0U; i < COMM_LUT_OUTPUT_LEN; ++i)
    {
        int32_t c_cw = (int32_t)lut_cw_tmp[i];
        int32_t c_ccw = (int32_t)lut_out[i];
        float hyst_i = fabsf((float)(c_ccw - c_cw) * PLAT_Q15_TO_RAD - dc_hyst_rad);
        if (hyst_i > max_hyst_rad)
        {
            max_hyst_rad = hyst_i;
        }
        /* 两单向 LUT 均已零均值且合法 int16，直接取算术中点即可保证零均值与无溢出 */
        lut_out[i] = (int16_t)((c_cw + c_ccw) >> 1);
    }
    smooth_circular_lut(lut_out, COMM_LUT_OUTPUT_LEN);
    smooth_circular_lut(lut_out, COMM_LUT_OUTPUT_LEN);

    runner->result.has_dual_output = true;
    runner->result.hall_sin_offset = hp.sin_off;
    runner->result.hall_cos_offset = hp.cos_off;
    runner->result.hall_sin_amp = hp.sin_amp;
    runner->result.hall_cos_amp = hp.cos_amp;
    runner->result.hall_inverted = hp.inverted;
    runner->result.dual_phase_offset_rad = phase_mid;
    runner->result.dual_hysteresis_rad = max_hyst_rad;
    runner->result.output_direction = hp.dir;
    runner->result.output_lut_ptr = lut_out;
    runner->result.output_lut_count = COMM_LUT_OUTPUT_LEN;
    return true;
}
#endif

static bool finalize_cogging_lut(CommissioningRunner *runner)
{
    const int32_t *fwd_sum = runner->scratch->cog_ws.fwd_sum;
    const int32_t *rev_sum = runner->scratch->cog_ws.rev_sum;
    const uint8_t *fwd_cnt = runner->scratch->cog_ws.fwd_cnt;
    const uint8_t *rev_cnt = runner->scratch->cog_ws.rev_cnt;
    int16_t *lut_out = runner->scratch->cog_ws.lut_out;

    uint32_t valid_bins = 0U;
    float mean_sum = 0.0f;
    for (uint32_t i = 0U; i < COMM_COGGING_BINS; ++i)
    {
        if (fwd_cnt[i] > 0U && rev_cnt[i] > 0U)
        {
            float avg_ma = 0.5f * ((float)fwd_sum[i] / (float)fwd_cnt[i] +
                                   (float)rev_sum[i] / (float)rev_cnt[i]);
            int32_t q = round_i32(avg_ma);
            if (q <= INT16_MIN || q > INT16_MAX)
            {
                return false;
            }
            lut_out[i] = (int16_t)q;
            mean_sum += avg_ma;
            valid_bins++;
        }
        else
        {
            lut_out[i] = INT16_MIN;
        }
    }
    if (valid_bins < (COMM_COGGING_BINS - 16U))
    {
        return false;
    }

    int32_t mean_i = round_i32(mean_sum / (float)valid_bins);
    int32_t max_allowed_ma =
        round_i32(fminf(runner->cfg_copy.limits.current_limit_a, 15.0f) * 800.0f);
    if (!fill_and_zero_mean_i16(lut_out, COMM_COGGING_BINS, mean_i, max_allowed_ma))
    {
        return false;
    }
    /* 单遍 3 点圆周平滑：抑制分箱量化抖动，对 24 槽齿槽基波保留 97.8% 幅值且零相移 */
    smooth_circular_lut(lut_out, COMM_COGGING_BINS);

    runner->result.has_cogging_lut = true;
    runner->result.cogging_lut_ptr = lut_out;
    runner->result.cogging_lut_count = COMM_COGGING_BINS;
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
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    if (runner->completed_task == COMM_TASK_CALIB_DUAL_OUTPUT)
    {
        return finalize_dual_output(runner);
    }
#endif
    if (runner->completed_task == COMM_TASK_CALIB_COGGING)
    {
        return finalize_cogging_lut(runner);
    }
    return runner->completed_task == COMM_TASK_CALIB_ELEC_ZERO && runner->result.has_elec_zero;
}

/*
 * 首板安全自检（Bring-up Self-Test，AT32/STM32 双芯片通用，零 Flash 写操作）：
 * - Stage 0 (100 ms 关波): 母线电压窗、三相零偏噪声峰值、编码器有效帧率与跨零免疫静止抖动；
 * - Stage 1..3 (每相 10 ms 低压开环微脉冲 + 5 ms 退磁，0°/120°/240° 对称 SVPWM):
 *   同时兼容相线分流与低侧分流，逐相核对驱动桥通断、相序、采样极性与 KCL 平衡。
 */
static CommissioningStepStatus step_factory_hw_check(CommissioningRunner *runner,
                                                     float ia_a,
                                                     float ib_a,
                                                     float ic_a,
                                                     float vbus_v,
                                                     const SensorRaw *rotor_raw,
                                                     CommissioningDriveRequest *out_drive)
{
    static const uint16_t s_phase_angles[3] = {0U, 21845U, 43691U};
    HwSelfTestReport *rep = &runner->result.hw_check;
    const float i_abc[3] = {ia_a, ib_a, ic_a};

    out_drive->primitive = DRIVE_PRIM_FREEWHEEL;
    out_drive->phase_mask_abc = 0x7U;

    if (runner->stage == 0U)
    {
        runner->accum_v += vbus_v;
        for (uint8_t k = 0U; k < 3U; ++k)
        {
            float a = fabsf(i_abc[k]);
            if (a > runner->accum_i)
            {
                runner->accum_i = a;
            }
        }
        if (rotor_raw != NULL && rotor_raw->valid)
        {
            int16_t rel = (runner->sample_count == 0U)
                              ? 0
                              : (int16_t)(rotor_raw->angle_q15 - runner->angle_anchor_q15);
            if (runner->sample_count == 0U)
            {
                runner->angle_anchor_q15 = rotor_raw->angle_q15;
                runner->hw_rotor_min_rel = 0;
                runner->hw_rotor_max_rel = 0;
            }
            if (rel < runner->hw_rotor_min_rel)
            {
                runner->hw_rotor_min_rel = rel;
            }
            if (rel > runner->hw_rotor_max_rel)
            {
                runner->hw_rotor_max_rel = rel;
            }
            runner->sample_count++;
        }

        if (++runner->stage_ticks >= 2000U)
        {
            float vbus = runner->accum_v * 0.0005f;
            uint16_t valid_pm = (uint16_t)(runner->sample_count >> 1U);
            uint16_t span = (runner->sample_count > 0U)
                                ? (uint16_t)((int32_t)runner->hw_rotor_max_rel -
                                             (int32_t)runner->hw_rotor_min_rel)
                                : 65535U;
            rep->vbus_10mv = clamp_u16_pos(vbus * 100.0f);
            rep->noise_peak_ma = clamp_u16_pos(runner->accum_i * 1000.0f);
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
            runner->accum_v = 0.0f;
            runner->sample_count = 0U;
            memset(runner->hw_accum_abc, 0, sizeof(runner->hw_accum_abc));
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
                runner->hw_accum_abc[k] += i_abc[k];
            }
            runner->sample_count++;
        }
    }

    if (++runner->stage_ticks >= 160U)
    {
        float inv_n = runner->sample_count > 0U ? (1.0f / (float)runner->sample_count) : 0.0f;
        float main_i = runner->hw_accum_abc[p] * inv_n;
        float kcl_sum = 0.0f;
        float other_sum = 0.0f;
        bool phase_ok = (main_i > 0.25f);
        for (uint8_t k = 0U; k < 3U; ++k)
        {
            float mk = runner->hw_accum_abc[k] * inv_n;
            kcl_sum += mk;
            if (k != p)
            {
                other_sum += mk;
                phase_ok = phase_ok && (mk < 0.20f * main_i);
            }
            runner->hw_accum_abc[k] = 0.0f;
        }
        rep->phase_resp_ma[p] =
            (int16_t)round_i32(MathFast_Clamp(main_i * 1000.0f, -32000.0f, 32000.0f));
        if (phase_ok && other_sum < -0.20f)
        {
            rep->pass_mask |= (uint16_t)(HW_CHECK_BIT_PHASE_A << p);
        }
        float kcl = fabsf(kcl_sum);
        if (kcl > runner->accum_v)
        {
            runner->accum_v = kcl;
        }
        runner->sample_count = 0U;
        runner->stage_ticks = 0U;
        if (++runner->stage >= 4U)
        {
            rep->kcl_err_ma = clamp_u16_pos(runner->accum_v * 1000.0f);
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

CommissioningStepStatus Commissioning_StepFast(CommissioningRunner *runner,
                                               float dt_s,
                                               float ia_a,
                                               float ib_a,
                                               float ic_a,
                                               float id_a,
                                               float iq_a,
                                               float vd_v,
                                               float vq_v,
                                               float vbus_v,
                                               const SensorRaw *rotor_raw,
                                               const SensorRaw *output_raw,
                                               const AxisFeedback *fb,
                                               const CommissioningObserverView *obs,
                                               CommissioningDriveRequest *out_drive,
                                               uint32_t *out_fault_bit)
{
    if (runner == NULL || out_drive == NULL || out_fault_bit == NULL)
    {
        return COMM_STEP_FAILED;
    }
    *out_fault_bit = FAULT_BIT_NONE;

    if (runner->active_task == COMM_TASK_IDENTIFY_RL)
    {
        return step_identify_rl(runner, dt_s, ia_a, out_drive, out_fault_bit);
    }
    if (runner->active_task == COMM_TASK_IDENTIFY_FLUX_PP)
    {
        return step_identify_flux_pp(
            runner, dt_s, id_a, iq_a, vd_v, vq_v, vbus_v, rotor_raw, out_drive, out_fault_bit);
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
        return step_calib_rotor_lut(runner, dt_s, vbus_v, rotor_raw, obs, out_drive, out_fault_bit);
    }
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    if (runner->active_task == COMM_TASK_CALIB_DUAL_OUTPUT)
    {
        return step_calib_dual_output(runner, dt_s, rotor_raw, output_raw, fb, out_drive, out_fault_bit);
    }
#else
    (void)output_raw;
#endif
    if (runner->active_task == COMM_TASK_FACTORY_HW_CHECK)
    {
        return step_factory_hw_check(runner, ia_a, ib_a, ic_a, vbus_v, rotor_raw, out_drive);
    }
    if (runner->active_task == COMM_TASK_CALIB_COGGING)
    {
        return step_calib_cogging(runner, dt_s, iq_a, fb, out_drive, out_fault_bit);
    }
    *out_fault_bit = FAULT_BIT_CALIBRATION_FAIL;
    return COMM_STEP_FAILED;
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
