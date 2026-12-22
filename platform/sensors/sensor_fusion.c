#include "sensor_internal.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define SENSOR_COLD PLAT_COLD_FUNC

/*
 * 纯数学多圈追踪、20 kHz 三阶 ESO / 二阶 PLL 测速与双编锁定监护：
 * - 硬件编码器帧解析与 XIP LUT 线性化已解耦至 encoder_frontend.c；
 * - 20 kHz 热函数 SensorFusion_StepFast 零 memset/Flash 跳转、零 #if，所有导出字段按分支显式赋值。
 */

SENSOR_COLD void SensorFusion_ConfigureObserver(SensorFusionContext *ctx,
                                                float speed_pll_hz,
                                                float kt_nm_per_a,
                                                float load_inertia_eq,
                                                float fast_dt_s)
{
    if (ctx == NULL)
    {
        return;
    }
    float hz = speed_pll_hz > 10.0f ? speed_pll_hz : 300.0f;
    float dt = fast_dt_s > 1e-6f ? fast_dt_s : 5e-5f;
    ctx->speed_pll_hz = hz;

    float j_rotor = load_inertia_eq * (ctx->inv_gear_ratio * ctx->inv_gear_ratio);
    float accel = (kt_nm_per_a > 1e-6f && j_rotor >= 5e-6f) ? fminf(kt_nm_per_a / j_rotor, 1.0e5f)
                                                            : 0.0f;
    ctx->eso_accel_per_a = accel;

    /* 共用角频基准：有惯量模型启用三阶 ESO（纠偏极点限幅 15..60 Hz，转矩前馈零相移直通同时大幅压低高频量化噪），
     * 无惯量模型时零分支退化为二阶巴特沃斯 PLL */
    float obs_hz = (accel > 0.0f) ? MathFast_ClampFast(0.45f * hz, 15.0f, 60.0f) : hz;
    float w = PLAT_TWO_PI * obs_hz;
    float w_dt = w * dt;
    float w2_dt = w * w_dt;
    if (accel > 0.0f)
    {
        ctx->pll_kp_dt = 3.0f * w_dt;
        ctx->pll_ki_dt = 3.0f * w2_dt;
        ctx->eso_b3_dt = w * w2_dt;
    }
    else
    {
        ctx->pll_kp_dt = (2.0f * 0.70710678f) * w_dt;
        ctx->pll_ki_dt = w2_dt;
        ctx->eso_b3_dt = 0.0f;
        ctx->eso_dist_accel = 0.0f;
    }
}

SENSOR_COLD void SensorFusion_SetAbzCpr(SensorFusionContext *ctx, uint32_t abz_cpr)
{
#if CFG_ENABLE_SENSOR_ABZ
    if (ctx == NULL)
    {
        return;
    }
    uint32_t cpr = abz_cpr >= 64U ? abz_cpr : 4096U;
    ctx->abz_cpr = cpr;
    ctx->abz_q15_per_count = 65536.0f / (float)cpr;
#else
    (void)ctx;
    (void)abz_cpr;
#endif
}

SENSOR_COLD void SensorFusion_SetJointZero(SensorFusionContext *ctx,
                                           float joint_zero_rad,
                                           AxisFeedback *inout_fb)
{
    if (ctx == NULL)
    {
        return;
    }
    ctx->calib.joint_zero_rad = MathFast_Wrap2Pi(joint_zero_rad);
    ctx->calib.calib_flags |= SENSOR_CALIB_FLAG_JOINT_ZERO;
    ctx->joint_anchor_rad = 0.0f;
    ctx->joint_anchor_turns = ctx->rotor_turns;
    ctx->joint_anchor_u21 = ctx->prev_rotor_u21;
    ctx->multiturn_locked = true;
    ctx->dual_mismatch_streak = 0U;
    if (inout_fb != NULL)
    {
        inout_fb->joint_pos_rad = 0.0f;
        inout_fb->health_flags |= SENSOR_HEALTH_ZERO_SET | SENSOR_HEALTH_MULTITURN_READY;
    }
}

SENSOR_COLD void SensorFusion_ApplyCalib(SensorFusionContext *ctx,
                                         const SensorCalibView *new_calib,
                                         bool reset_rotor_tracking)
{
    if (ctx == NULL || new_calib == NULL)
    {
        return;
    }
    ctx->calib = *new_calib;
    ctx->multiturn_locked = false;
    ctx->lock_sin_sum = 0U;
    ctx->lock_cos_sum = 0U;
    ctx->lock_sample_cnt = 0U;
    ctx->dual_mismatch_streak = 0U;
    if (reset_rotor_tracking)
    {
        ctx->initialized = false;
    }
}

SENSOR_COLD void SensorFusion_Init(SensorFusionContext *ctx,
                                   SensorFusionMode mode,
                                   SensorKind rotor_kind,
                                   SensorKind output_kind,
                                   uint8_t pole_pairs,
                                   float gear_ratio,
                                   float speed_pll_hz,
                                   const SensorCalibView *calib)
{
    if (ctx == NULL)
    {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->mode = mode;
    ctx->rotor_kind = rotor_kind;
    ctx->output_kind = output_kind;
    ctx->pole_pairs = pole_pairs > 0U ? pole_pairs : 1U;
    ctx->inv_pole_pairs = 1.0f / (float)ctx->pole_pairs;
    ctx->gear_ratio = gear_ratio >= 1.0f ? gear_ratio : 1.0f;
    ctx->inv_gear_ratio = 1.0f / ctx->gear_ratio;
    SensorFusion_SetPllBandwidth(ctx, speed_pll_hz, 5e-5f);
    SensorFusion_SetAbzCpr(ctx, 4096U);
    ctx->spi_profile = SensorFrontend_DefaultSpiProfile();
    ctx->sensor_latency_s =
        (rotor_kind == SENSOR_KIND_SPI_ABS) ? ctx->spi_profile->sample_latency_s : 0.0f;
    if (calib != NULL)
    {
        ctx->calib = *calib;
    }
    else
    {
        ctx->calib.direction = 1;
        ctx->calib.output_direction = 1;
        ctx->calib.hall_sin_amp = 1.0f;
        ctx->calib.hall_cos_amp = 1.0f;
    }
}

PLAT_FAST_NOINLINE void SensorFusion_BeginFast(SensorFusionContext *ctx, uint8_t axis, bool prefetched)
{
#if CFG_ENABLE_SENSOR_SPI_ABS
    if (ctx->mode != FUSION_MODE_SENSORLESS && ctx->rotor_kind == SENSOR_KIND_SPI_ABS &&
        ctx->spi_profile != NULL)
    {
        Mcu_SpiBeginXfer(axis, ctx->spi_profile->tx_bytes, ctx->spi_profile->xfer_len);
        ctx->spi_pipeline_armed = true;
        ctx->spi_pipeline_prefetched = prefetched;
    }
#else
    (void)ctx;
    (void)axis;
    (void)prefetched;
#endif
}

PLAT_FAST_NOINLINE void SensorFusion_StepFast(SensorFusionContext *ctx,
                                              uint8_t axis,
                                              float dt_s,
                                              const uint16_t raw_adc[],
                                              float rotor_iq_eff_a,
                                              bool observer_valid,
                                              float observer_elec_rad,
                                              float observer_elec_vel_rad_s,
                                              AxisFeedback *out_fb)
{
    SensorRaw rotor_raw;
    rotor_raw.delta_counts = 0;
    rotor_raw.sin_raw = 0U;
    rotor_raw.cos_raw = 0U;
    rotor_raw.edge_period_cycles = 0U;
    SensorFrontend_ReadRotorFast(ctx, axis, dt_s, observer_valid, &rotor_raw);

    ctx->last_rotor_raw = rotor_raw;
    SensorFrontend_CaptureOutputHall(ctx, raw_adc);

    uint16_t health = 0U;
    if (ctx->mode != FUSION_MODE_SENSORLESS)
    {
        if (rotor_raw.valid)
        {
            ctx->rotor_err_streak = 0U;
            health |= SENSOR_HEALTH_ROTOR_ONLINE;
        }
        else
        {
            ctx->rotor_err_streak++;
        }
    }

    float inv_pp = ctx->inv_pole_pairs;

    /* 主传感 21-bit 连续追踪、XIP LUT 线性化与 20 kHz 模型前馈三阶 ESO / 二阶 PLL 测速 */
    if (ctx->mode != FUSION_MODE_SENSORLESS && rotor_raw.valid &&
        ctx->rotor_kind != SENSOR_KIND_FLUX_OBSERVER)
    {
        uint32_t directed_u21 = (ctx->calib.direction < 0)
                                    ? ((0U - rotor_raw.angle_u21) & PLAT_U21_MASK)
                                    : (rotor_raw.angle_u21 & PLAT_U21_MASK);
        uint32_t lin_u21 = SensorFrontend_IsHallSwitch(ctx)
                               ? directed_u21
                               : SensorFrontend_LinearizeU21(&ctx->calib, directed_u21);
        uint16_t lin_q15 = (uint16_t)(lin_u21 >> 5U);
        float lin_u21_rad = (float)lin_u21 * PLAT_U21_TO_RAD;

        int32_t delta_u21 = 0;
        if (!ctx->initialized)
        {
            ctx->prev_rotor_u21 = lin_u21;
            ctx->prev_rotor_q15 = lin_q15;
            ctx->rotor_turns = 0;
            ctx->obs_pos_err_rad = 0.0f;
            ctx->pll_pos_rad = lin_u21_rad * (SensorFrontend_IsHallSwitch(ctx) ? inv_pp : 1.0f);
            ctx->pll_vel_rad_s = 0.0f;
            ctx->eso_dist_accel = 0.0f;
            ctx->initialized = true;
        }
        else
        {
            int32_t diff_raw = (int32_t)lin_u21 - (int32_t)ctx->prev_rotor_u21;
            if (diff_raw > (int32_t)(PLAT_U21_COUNTS / 2U))
            {
                diff_raw -= (int32_t)PLAT_U21_COUNTS;
                ctx->rotor_turns--;
            }
            else if (diff_raw < -(int32_t)(PLAT_U21_COUNTS / 2U))
            {
                diff_raw += (int32_t)PLAT_U21_COUNTS;
                ctx->rotor_turns++;
            }
            delta_u21 = diff_raw;
            ctx->prev_rotor_u21 = lin_u21;
            ctx->prev_rotor_q15 = lin_q15;
        }

        if (!SensorFrontend_StepHallFeedback(ctx, lin_q15, inv_pp, out_fb))
        {
            /* 增量误差状态 + 零分支统一三阶 ESO / 二阶 PLL（eso_accel==0 && b3==0 精确退化为二阶 PLL） */
            float err_rad = ctx->obs_pos_err_rad + (float)delta_u21 * PLAT_U21_TO_RAD;
            float a_dt = (ctx->eso_accel_per_a * rotor_iq_eff_a + ctx->eso_dist_accel) * dt_s;
            float dtheta_hat =
                (ctx->pll_vel_rad_s + 0.5f * a_dt) * dt_s + ctx->pll_kp_dt * err_rad;
            ctx->pll_vel_rad_s += a_dt + ctx->pll_ki_dt * err_rad;
            ctx->eso_dist_accel =
                MathFast_ClampSymFast(ctx->eso_dist_accel + ctx->eso_b3_dt * err_rad, 2.0e5f);
            ctx->obs_pos_err_rad = err_rad - dtheta_hat;
            float rotor_pos_rad = (float)ctx->rotor_turns * PLAT_TWO_PI + lin_u21_rad;
            ctx->pll_pos_rad = rotor_pos_rad;

            uint16_t elec_q15 = (uint16_t)(((uint32_t)lin_q15 * (uint32_t)ctx->pole_pairs) -
                                           ctx->calib.elec_zero_q15);

            out_fb->elec_angle_q15 = elec_q15;
            out_fb->rotor_mech_q15 = lin_q15;
            out_fb->rotor_pos_rad = rotor_pos_rad;
            out_fb->rotor_vel_rad_s = ctx->pll_vel_rad_s;
            out_fb->elec_vel_rad_s = ctx->pll_vel_rad_s * (float)ctx->pole_pairs;
            out_fb->sensor_latency_s =
                ctx->sensor_latency_s +
                (ctx->spi_pipeline_prefetched ? (SENSOR_SPI_PREFETCH_LEAD_TICKS * dt_s) : 0.0f);
            ctx->spi_pipeline_prefetched = false;
            out_fb->active_source = ctx->rotor_kind;
            if (SensorFrontend_AbzIndexLocked(ctx))
            {
                health |= SENSOR_HEALTH_ZERO_SET;
            }
        }
    }
    else if ((ctx->mode == FUSION_MODE_SENSORLESS || ctx->mode == FUSION_MODE_HYBRID_FALLBACK) &&
             observer_valid)
    {
        /* 纯无感或主编掉线降级到磁链观测器 */
        float obs_rotor_vel = observer_elec_vel_rad_s * inv_pp;
        uint16_t obs_q15 = (uint16_t)(MathFast_Wrap2Pi(observer_elec_rad) * PLAT_RAD_TO_Q15);
        ctx->pll_vel_rad_s = obs_rotor_vel;
        ctx->pll_pos_rad += obs_rotor_vel * dt_s;
        if (rotor_raw.kind == SENSOR_KIND_FLUX_OBSERVER)
        {
            ctx->last_rotor_raw.angle_q15 = obs_q15;
        }
        out_fb->elec_angle_q15 = obs_q15;
        out_fb->rotor_mech_q15 = 0U;
        out_fb->elec_vel_rad_s = observer_elec_vel_rad_s;
        out_fb->rotor_vel_rad_s = obs_rotor_vel;
        out_fb->rotor_pos_rad = ctx->pll_pos_rad;
        out_fb->sensor_latency_s = 0.0f;
        out_fb->active_source = SENSOR_KIND_FLUX_OBSERVER;
        health |= SENSOR_HEALTH_ROTOR_ONLINE;
        if (ctx->mode == FUSION_MODE_HYBRID_FALLBACK)
        {
            health |= SENSOR_HEALTH_FALLBACK_ACTIVE;
        }
    }
    else
    {
        out_fb->elec_angle_q15 = 0U;
        out_fb->rotor_mech_q15 = 0U;
        out_fb->elec_vel_rad_s = 0.0f;
        out_fb->rotor_pos_rad = 0.0f;
        out_fb->rotor_vel_rad_s = 0.0f;
        out_fb->sensor_latency_s = 0.0f;
        out_fb->active_source = SENSOR_KIND_NONE;
    }

    /* 统一映射到关节空间（直驱 gear_ratio==1 与减速关节走完全相同的公式，零 20 kHz 浮点除法） */
    float dir_inv_g = (float)ctx->calib.output_direction * ctx->inv_gear_ratio;
    if (ctx->multiturn_locked && out_fb->active_source != SENSOR_KIND_FLUX_OBSERVER &&
        !SensorFrontend_IsHallSwitch(ctx))
    {
        float delta_rotor_rad =
            (float)(ctx->rotor_turns - ctx->joint_anchor_turns) * PLAT_TWO_PI +
            (float)((int32_t)ctx->prev_rotor_u21 - (int32_t)ctx->joint_anchor_u21) * PLAT_U21_TO_RAD;
        out_fb->joint_pos_rad = ctx->joint_anchor_rad + delta_rotor_rad * dir_inv_g;
        health |= SENSOR_HEALTH_MULTITURN_READY;
    }
    else
    {
        out_fb->joint_pos_rad = out_fb->rotor_pos_rad * dir_inv_g - ctx->calib.joint_zero_rad;
    }
    out_fb->joint_vel_rad_s = out_fb->rotor_vel_rad_s * dir_inv_g;

    if ((ctx->calib.calib_flags & SENSOR_CALIB_FLAG_JOINT_ZERO) != 0U)
    {
        health |= SENSOR_HEALTH_ZERO_SET;
    }
    if (ctx->last_output_valid)
    {
        health |= SENSOR_HEALTH_OUTPUT_ONLINE;
    }
    if (ctx->dual_mismatch_streak >= 200U)
    {
        health |= SENSOR_HEALTH_DUAL_MISMATCH;
    }
    out_fb->sample_cycles = Mcu_CyclesNow();
    out_fb->health_flags = health;
}

SENSOR_COLD void SensorFusion_StepOuter(SensorFusionContext *ctx,
                                        uint8_t axis,
                                        float dt_s,
                                        AxisFeedback *inout_fb)
{
    (void)axis;
    (void)dt_s;
    if (ctx == NULL || inout_fb == NULL || !ctx->initialized)
    {
        return;
    }

    if (ctx->mode != FUSION_MODE_DUAL_MULTITURN || ctx->output_kind != SENSOR_KIND_LINEAR_HALL)
    {
        if (!ctx->multiturn_locked && ctx->gear_ratio == 1.0f && !SensorFrontend_IsHallSwitch(ctx))
        {
            ctx->joint_anchor_rad = MathFast_Wrap2Pi((float)ctx->prev_rotor_u21 * PLAT_U21_TO_RAD -
                                                     ctx->calib.joint_zero_rad);
            ctx->joint_anchor_turns = ctx->rotor_turns;
            ctx->joint_anchor_u21 = ctx->prev_rotor_u21;
            ctx->multiturn_locked = true;
            inout_fb->health_flags |= SENSOR_HEALTH_MULTITURN_READY;
        }
        return;
    }

#if CFG_ENABLE_SENSOR_LINEAR_HALL
    float hall_angle_rad = 0.0f;
    bool hall_ok = SensorFrontend_ComputeLinearHallAngle(
        &ctx->calib, ctx->last_output_raw.sin_raw, ctx->last_output_raw.cos_raw, &hall_angle_rad);
    if (!hall_ok)
    {
        ctx->last_output_valid = false;
        if (!ctx->multiturn_locked)
        {
            ctx->lock_sin_sum = 0U;
            ctx->lock_cos_sum = 0U;
            ctx->lock_sample_cnt = 0U;
        }
        return;
    }
    ctx->last_output_angle_rad = hall_angle_rad;
    ctx->last_output_valid = true;
    inout_fb->health_flags |= SENSOR_HEALTH_OUTPUT_ONLINE;

    /* 首次上电连续采集 16 帧（4 ms）线性霍尔均值后再解算多圈整圈数，将 12-bit 单拍噪底压低 4x */
    if (!ctx->multiturn_locked)
    {
        ctx->lock_sin_sum += (uint32_t)ctx->last_output_raw.sin_raw;
        ctx->lock_cos_sum += (uint32_t)ctx->last_output_raw.cos_raw;
        if (++ctx->lock_sample_cnt < 16U)
        {
            return;
        }
        uint16_t avg_sin = (uint16_t)((ctx->lock_sin_sum + 8U) >> 4U);
        uint16_t avg_cos = (uint16_t)((ctx->lock_cos_sum + 8U) >> 4U);
        ctx->lock_sin_sum = 0U;
        ctx->lock_cos_sum = 0U;
        ctx->lock_sample_cnt = 0U;

        float lock_hall_rad = hall_angle_rad;
        if (!SensorFrontend_ComputeLinearHallAngle(&ctx->calib, avg_sin, avg_cos, &lock_hall_rad))
        {
            return;
        }
        ctx->last_output_angle_rad = lock_hall_rad;

        uint32_t primask = Mcu_CriticalEnter();
        uint32_t snap_rotor_u21 = ctx->prev_rotor_u21;
        int32_t snap_turns = ctx->rotor_turns;
        Mcu_CriticalExit(primask);

        float motor_rad = (float)snap_rotor_u21 * PLAT_U21_TO_RAD;
        float dir = (float)ctx->calib.output_direction;
        float est_turns = (dir * ctx->gear_ratio * lock_hall_rad +
                           ctx->calib.dual_phase_offset_rad - motor_rad) /
                          PLAT_TWO_PI;
        float rounded_turns = floorf(est_turns + 0.5f);
        float abs_joint_rad = MathFast_Wrap2Pi(
            dir * (motor_rad + rounded_turns * PLAT_TWO_PI - ctx->calib.dual_phase_offset_rad) /
                ctx->gear_ratio -
            ctx->calib.joint_zero_rad);
        primask = Mcu_CriticalEnter();
        ctx->joint_anchor_rad = abs_joint_rad;
        ctx->joint_anchor_turns = snap_turns;
        ctx->joint_anchor_u21 = snap_rotor_u21;
        ctx->multiturn_locked = true;
        ctx->dual_mismatch_streak = 0U;
        Mcu_CriticalExit(primask);
        inout_fb->joint_pos_rad = abs_joint_rad;
        inout_fb->health_flags |= SENSOR_HEALTH_MULTITURN_READY;
    }
    else
    {
        /* 运行期双编一致性连续监护：按调用步长换算等效 4 kHz 拍数，持续超过 50 ms (200) 置位预警 */
        uint16_t step = (dt_s >= 0.00075f) ? 4U : 1U;
        float dual_err = fabsf(MathFast_WrapPi(
            hall_angle_rad - MathFast_Wrap2Pi(inout_fb->joint_pos_rad + ctx->calib.joint_zero_rad)));
        float warn_thr_rad = 0.75f * PLAT_PI / fmaxf(ctx->gear_ratio, 1.0f);
        if (dual_err > warn_thr_rad)
        {
            uint32_t next = (uint32_t)ctx->dual_mismatch_streak + step;
            ctx->dual_mismatch_streak = (uint16_t)(next < 400U ? next : 400U);
        }
        else if (ctx->dual_mismatch_streak > 0U)
        {
            ctx->dual_mismatch_streak =
                (ctx->dual_mismatch_streak > step) ? (uint16_t)(ctx->dual_mismatch_streak - step) : 0U;
        }
        if (ctx->dual_mismatch_streak >= 200U)
        {
            inout_fb->health_flags |= SENSOR_HEALTH_DUAL_MISMATCH;
        }
    }
#endif
}

SENSOR_COLD void SensorFusion_ReadLastRaw(const SensorFusionContext *ctx,
                                          SensorRaw *out_rotor,
                                          SensorRaw *out_output)
{
    if (out_rotor != NULL)
    {
        *out_rotor = ctx->last_rotor_raw;
    }
    if (out_output != NULL)
    {
        *out_output = ctx->last_output_raw;
    }
}
