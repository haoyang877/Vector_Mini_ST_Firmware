#include "sensor_port.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__clang__)
#define SENSOR_COLD __attribute__((noinline, minsize))
#else
#define SENSOR_COLD
#endif

/* 通用 SPI 绝对编码器默认描述（示例：16-bit 高 14 位有效，支持替换任意芯片表） */
static const SpiAbsChipProfile s_default_spi_profile = {
    .tx_bytes = {0x83U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U},
    .xfer_len = 2U,
    .angle_shift = 2U,
    .angle_bits = 14U,
    .parity_mode = 0U,
    .mag_warn_mask = 0x02U,
};

/* MT6835 21-bit 磁编连续读帧描述：TX=0xA003+4B dummy，RX=[skip2][ANGLE20:5][ANGLE4:0|STS2:0][CRC8] */
static const SpiAbsChipProfile s_mt6835_spi_profile = {
    .tx_bytes = {0xA0U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U},
    .xfer_len = 6U,
    .angle_shift = 11U,
    .angle_bits = 16U,
    .parity_mode = 4U,
    .mag_warn_mask = 0x02U,
};

/* TLE5012B 15-bit 磁编半双工读帧描述：TX=0x8021（读角度寄存器），RX=16-bit 低 15 位有效 */
static const SpiAbsChipProfile s_tle5012_spi_profile = {
    .tx_bytes = {0x80U, 0x21U, 0x00U, 0x00U, 0x00U, 0x00U},
    .xfer_len = 2U,
    .angle_shift = 0U,
    .angle_bits = 15U,
    .parity_mode = 0U,
    .mag_warn_mask = 0U,
};

static uint8_t mt6835_crc8_frame(uint32_t frame)
{
    static const uint8_t s_crc_nibble[16] = {
        0U, 7U, 14U, 9U, 28U, 27U, 18U, 21U, 56U, 63U, 54U, 49U, 36U, 35U, 42U, 45U};
    uint8_t crc = 0U;
    for (int shift = 28; shift >= 8; shift -= 4)
    {
        crc =
            (uint8_t)((crc << 4U) ^ s_crc_nibble[(crc >> 4U) ^ ((frame >> (unsigned)shift) & 15U)]);
    }
    return crc;
}

const SpiAbsChipProfile *SensorFusion_GetMt6835Profile(void)
{
    return &s_mt6835_spi_profile;
}

const SpiAbsChipProfile *SensorFusion_GetTle5012Profile(void)
{
    return &s_tle5012_spi_profile;
}

void SensorFusion_SetSpiProfile(SensorFusionContext *ctx, const SpiAbsChipProfile *profile)
{
    if (ctx != NULL && profile != NULL)
    {
        ctx->spi_profile = profile;
    }
}

/* 3 路开关霍尔扇区中心角查表（1..6 有效） */
static const uint16_t s_hall_sector_q15[8] = {
    0U,
    0U,
    21845U,
    10923U,
    43691U,
    54613U,
    32768U,
    0U,
};

static uint16_t parse_spi_abs_raw(const SpiAbsChipProfile *profile,
                                  const uint8_t rx[6],
                                  bool spi_ok,
                                  uint16_t *out_diag)
{
    *out_diag = 0U;
    if (!spi_ok)
    {
        *out_diag |= SENSOR_DIAG_CRC_ERR;
        return 0U;
    }
    if (profile->parity_mode == 4U && profile->xfer_len >= 6U)
    {
        /* MT6835: rx[2..3]=ANGLE[20:5], rx[4]=ANGLE[4:0]<<3|STATUS[2:0], rx[5]=CRC-8(0x07) */
        uint32_t frame = ((uint32_t)rx[2] << 24U) | ((uint32_t)rx[3] << 16U) |
                         ((uint32_t)rx[4] << 8U) | (uint32_t)rx[5];
        uint8_t status = rx[4] & 0x07U;
        if ((status & 0x01U) != 0U)
        {
            *out_diag |= SENSOR_DIAG_OVERSPEED;
        }
        if ((status & 0x02U) != 0U)
        {
            *out_diag |= SENSOR_DIAG_MAG_WEAK;
        }
        if (status != 0U || mt6835_crc8_frame(frame) != rx[5])
        {
            *out_diag |= SENSOR_DIAG_CRC_ERR;
            return 0U;
        }
        return (uint16_t)(frame >> 16U);
    }
    uint32_t word = ((uint32_t)rx[0] << 8U) | (uint32_t)rx[1];
    if (profile->xfer_len >= 3U)
    {
        word = (word << 8U) | (uint32_t)rx[2];
    }
    if ((rx[1] & profile->mag_warn_mask) != 0U && profile->parity_mode != 0U)
    {
        *out_diag |= SENSOR_DIAG_MAG_WEAK;
    }
    uint32_t shifted = word >> profile->angle_shift;
    uint32_t mask = (1U << profile->angle_bits) - 1U;
    uint32_t code = shifted & mask;
    return (uint16_t)(code << (16U - profile->angle_bits));
}

/* 统一 XIP 分段线性插值（供转子表、霍尔表与齿槽前馈表共用，0 B RAM） */
static int32_t lut_interp_i16(const int16_t *lut, uint32_t lut_n, uint16_t angle_q15)
{
    uint32_t scaled = (uint32_t)angle_q15 * lut_n;
    uint32_t idx0 = scaled >> 16U;
    uint32_t frac = scaled & 0xFFFFU;
    uint32_t idx1 = (idx0 + 1U) & (lut_n - 1U);
    int32_t c0 = lut[idx0];
    int32_t c1 = lut[idx1];
    return c0 + (((c1 - c0) * (int32_t)frac) >> 16U);
}

static SENSOR_COLD bool compute_linear_hall_angle(const SensorCalibView *calib,
                                      uint16_t sin_raw,
                                      uint16_t cos_raw,
                                      float *out_angle_rad)
{
    if (sin_raw == 0U || sin_raw >= 4095U || cos_raw == 0U || cos_raw >= 4095U)
    {
        return false;
    }
    float s = ((float)sin_raw - calib->hall_sin_offset) / calib->hall_sin_amp;
    float c = ((float)cos_raw - calib->hall_cos_offset) / calib->hall_cos_amp;
    /* 兼容实机关节磁环偏心/气隙幅值衰减（r>=0.05 仍远高于 ADC 噪底），仅拒绝无磁/短路中心死区 */
    if ((s * s + c * c) < 0.0025f)
    {
        return false;
    }
    s = MathFast_Clamp(s, -1.0f, 1.0f);
    c = MathFast_Clamp(c, -1.0f, 1.0f);
    float raw_rad = atan2f(s, c);
    if ((calib->calib_flags & SENSOR_CALIB_FLAG_HALL_INVERTED) != 0U)
    {
        raw_rad = -raw_rad;
    }
    float angle = MathFast_Wrap2Pi(raw_rad);
    if (calib->output_lut_q15_xip != NULL && calib->output_lut_size >= 64U)
    {
        uint16_t q15 = (uint16_t)(angle * PLAT_RAD_TO_Q15);
        int32_t corr = lut_interp_i16(calib->output_lut_q15_xip, calib->output_lut_size, q15);
        q15 = (uint16_t)((int32_t)q15 + corr);
        angle = (float)q15 * PLAT_Q15_TO_RAD;
    }
    *out_angle_rad = angle;
    return true;
}

uint16_t SensorFusion_LinearizeQ15(const SensorCalibView *calib, uint16_t directed_q15)
{
    if (calib == NULL || calib->rotor_lut_q15_xip == NULL || calib->lut_size == 0U ||
        (calib->calib_flags & SENSOR_CALIB_FLAG_ROTOR_LUT) == 0U)
    {
        return directed_q15;
    }
    int32_t corr = lut_interp_i16(calib->rotor_lut_q15_xip, calib->lut_size, directed_q15);
    /* 与现役 Encoder_Linearize 一致：表项为测得误差，线性化角 = 方向校正原码 - 插值误差 */
    return (uint16_t)((int32_t)directed_q15 - corr);
}

float SensorFusion_EvalCoggingCurrentA(const SensorCalibView *calib,
                                       uint16_t rotor_mech_q15,
                                       float comp_gain)
{
    if (calib == NULL || calib->cogging_lut_ma_xip == NULL || calib->cogging_lut_size < 64U ||
        (calib->calib_flags & SENSOR_CALIB_FLAG_COGGING_LUT) == 0U || comp_gain <= 0.0f)
    {
        return 0.0f;
    }
    int32_t ma = lut_interp_i16(calib->cogging_lut_ma_xip, calib->cogging_lut_size, rotor_mech_q15);
    return ((float)ma * 0.001f) * comp_gain;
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
    ctx->gear_ratio = gear_ratio >= 1.0f ? gear_ratio : 1.0f;
    ctx->inv_gear_ratio = 1.0f / ctx->gear_ratio;
    ctx->speed_pll_hz = speed_pll_hz > 10.0f ? speed_pll_hz : 300.0f;
    ctx->abz_cpr = 4096U;
    ctx->spi_profile = &s_default_spi_profile;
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

void SensorFusion_BeginFast(SensorFusionContext *ctx, uint8_t axis)
{
    if (ctx->rotor_kind == SENSOR_KIND_SPI_ABS && ctx->spi_profile != NULL)
    {
        Mcu_SpiBeginXfer(axis, ctx->spi_profile->tx_bytes, ctx->spi_profile->xfer_len);
    }
}

void SensorFusion_StepFast(SensorFusionContext *ctx,
                           uint8_t axis,
                           float dt_s,
                           const uint16_t raw_adc[],
                           bool observer_valid,
                           float observer_elec_rad,
                           float observer_elec_vel_rad_s,
                           AxisFeedback *out_fb)
{
    SensorRaw rotor_raw;
    memset(&rotor_raw, 0, sizeof(rotor_raw));
    rotor_raw.kind = ctx->rotor_kind;

    if (ctx->rotor_kind == SENSOR_KIND_SPI_ABS)
    {
        uint8_t rx[6] = {0};
        bool ok = Mcu_SpiFinishXfer(axis, rx, ctx->spi_profile->xfer_len);
        rotor_raw.angle_q15 = parse_spi_abs_raw(ctx->spi_profile, rx, ok, &rotor_raw.diag_flags);
        rotor_raw.valid = ok && ((rotor_raw.diag_flags & SENSOR_DIAG_CRC_ERR) == 0U);
    }
    else if (ctx->rotor_kind == SENSOR_KIND_ABZ_QUAD)
    {
        uint32_t cnt = Mcu_AbzReadCounter(axis);
        uint32_t z_cap = 0U;
        if (Mcu_AbzPollIndexCapture(axis, &z_cap))
        {
            rotor_raw.diag_flags |= SENSOR_DIAG_INDEX_CAPTURED;
        }
        rotor_raw.delta_counts = (int32_t)(cnt - ctx->prev_abz_count);
        ctx->prev_abz_count = cnt;
        uint32_t mod = cnt % ctx->abz_cpr;
        rotor_raw.angle_q15 = (uint16_t)((mod * 65536U) / ctx->abz_cpr);
        rotor_raw.valid = true;
    }
    else if (ctx->rotor_kind == SENSOR_KIND_HALL_SWITCH)
    {
        uint32_t period = 0U;
        uint8_t state = Mcu_HallReadState(axis, &period);
        rotor_raw.edge_period_cycles = period;
        rotor_raw.valid = (state >= 1U && state <= 6U);
        rotor_raw.angle_q15 = rotor_raw.valid ? s_hall_sector_q15[state] : 0U;
    }
    else if (ctx->rotor_kind == SENSOR_KIND_FLUX_OBSERVER)
    {
        rotor_raw.angle_q15 = (uint16_t)(MathFast_Wrap2Pi(observer_elec_rad) * PLAT_RAD_TO_Q15);
        rotor_raw.valid = observer_valid;
    }

    ctx->last_rotor_raw = rotor_raw;

    /* 同步采样输出轴线性霍尔原码供外环双编融合 */
    if (ctx->output_kind == SENSOR_KIND_LINEAR_HALL && raw_adc != NULL)
    {
        ctx->last_output_raw.kind = SENSOR_KIND_LINEAR_HALL;
        ctx->last_output_raw.sin_raw = raw_adc[MCU_ADC_AUX_SIN];
        ctx->last_output_raw.cos_raw = raw_adc[MCU_ADC_AUX_COS];
        ctx->last_output_raw.valid = true;
    }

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

    /* 主传感连续追踪、XIP LUT 线性化与二阶 PLL 测速 */
    if (ctx->mode != FUSION_MODE_SENSORLESS && rotor_raw.valid &&
        ctx->rotor_kind != SENSOR_KIND_FLUX_OBSERVER)
    {
        uint16_t directed_q15 =
            ctx->calib.direction < 0 ? (uint16_t)(0U - rotor_raw.angle_q15) : rotor_raw.angle_q15;
        uint16_t lin_q15 = SensorFusion_LinearizeQ15(&ctx->calib, directed_q15);

        if (!ctx->initialized)
        {
            ctx->prev_rotor_q15 = lin_q15;
            ctx->rotor_accum_q15 = (int64_t)lin_q15;
            ctx->pll_pos_rad = (float)lin_q15 * PLAT_Q15_TO_RAD;
            ctx->pll_vel_rad_s = 0.0f;
            ctx->initialized = true;
        }
        else
        {
            int16_t delta_q15 = (int16_t)(lin_q15 - ctx->prev_rotor_q15);
            ctx->prev_rotor_q15 = lin_q15;
            ctx->rotor_accum_q15 += (int64_t)delta_q15;
        }

        float rotor_pos_rad = (float)(int32_t)ctx->rotor_accum_q15 * PLAT_Q15_TO_RAD;
        /* 二阶临界阻尼 PLL：兼顾低速噪声抑制与高速零相位滞后 */
        float omega = PLAT_TWO_PI * ctx->speed_pll_hz;
        float kp_pll = 2.0f * omega;
        float ki_pll = omega * omega;
        float err_rad = rotor_pos_rad - ctx->pll_pos_rad;
        ctx->pll_pos_rad += (ctx->pll_vel_rad_s + kp_pll * err_rad) * dt_s;
        ctx->pll_vel_rad_s += ki_pll * err_rad * dt_s;

        uint16_t elec_q15 =
            (uint16_t)(((uint32_t)lin_q15 * (uint32_t)ctx->pole_pairs) - ctx->calib.elec_zero_q15);

        out_fb->elec_angle_q15 = elec_q15;
        out_fb->rotor_mech_q15 = lin_q15;
        out_fb->rotor_pos_rad = rotor_pos_rad;
        out_fb->rotor_vel_rad_s = ctx->pll_vel_rad_s;
        out_fb->elec_vel_rad_s = ctx->pll_vel_rad_s * (float)ctx->pole_pairs;
        out_fb->active_source = ctx->rotor_kind;
    }
    else if ((ctx->mode == FUSION_MODE_SENSORLESS || ctx->mode == FUSION_MODE_HYBRID_FALLBACK) &&
             observer_valid)
    {
        /* 纯无感或主编掉线降级到磁链观测器 */
        float obs_rotor_vel = observer_elec_vel_rad_s / (float)ctx->pole_pairs;
        ctx->pll_vel_rad_s = obs_rotor_vel;
        ctx->pll_pos_rad += obs_rotor_vel * dt_s;
        out_fb->elec_angle_q15 = (uint16_t)(MathFast_Wrap2Pi(observer_elec_rad) * PLAT_RAD_TO_Q15);
        out_fb->elec_vel_rad_s = observer_elec_vel_rad_s;
        out_fb->rotor_vel_rad_s = obs_rotor_vel;
        out_fb->rotor_pos_rad = ctx->pll_pos_rad;
        out_fb->active_source = SENSOR_KIND_FLUX_OBSERVER;
        health |= SENSOR_HEALTH_ROTOR_ONLINE;
        if (ctx->mode == FUSION_MODE_HYBRID_FALLBACK)
        {
            health |= SENSOR_HEALTH_FALLBACK_ACTIVE;
        }
    }

    /* 统一映射到关节空间（直驱 gear_ratio==1 与减速关节走完全相同的公式，零 20 kHz 浮点除法） */
    float dir_inv_g =
        (float)ctx->calib.output_direction *
        (ctx->inv_gear_ratio > 0.0f ? ctx->inv_gear_ratio : (1.0f / ctx->gear_ratio));
    if (ctx->multiturn_locked && out_fb->active_source != SENSOR_KIND_FLUX_OBSERVER)
    {
        float delta_rotor_rad =
            (float)(int32_t)(ctx->rotor_accum_q15 - ctx->joint_anchor_rotor_q15) * PLAT_Q15_TO_RAD;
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
        if (!ctx->multiturn_locked && ctx->gear_ratio == 1.0f)
        {
            ctx->joint_anchor_rad = MathFast_Wrap2Pi((float)ctx->prev_rotor_q15 * PLAT_Q15_TO_RAD -
                                                     ctx->calib.joint_zero_rad);
            ctx->joint_anchor_rotor_q15 = ctx->rotor_accum_q15;
            ctx->multiturn_locked = true;
            inout_fb->health_flags |= SENSOR_HEALTH_MULTITURN_READY;
        }
        return;
    }

    float hall_angle_rad = 0.0f;
    bool hall_ok = compute_linear_hall_angle(
        &ctx->calib, ctx->last_output_raw.sin_raw, ctx->last_output_raw.cos_raw, &hall_angle_rad);
    if (!hall_ok)
    {
        return;
    }
    inout_fb->health_flags |= SENSOR_HEALTH_OUTPUT_ONLINE;

    /* 首次上电用输出轴绝对角 + 减速比解算电机多圈整圈数，之后由高分辨率电机编连续追踪 */
    if (!ctx->multiturn_locked)
    {
        uint32_t primask = Mcu_CriticalEnter();
        uint16_t snap_rotor_q15 = ctx->prev_rotor_q15;
        int64_t snap_accum_q15 = ctx->rotor_accum_q15;
        Mcu_CriticalExit(primask);

        float motor_rad = (float)snap_rotor_q15 * PLAT_Q15_TO_RAD;
        float dir = (float)ctx->calib.output_direction;
        float est_turns = (dir * ctx->gear_ratio * hall_angle_rad +
                           ctx->calib.dual_phase_offset_rad - motor_rad) /
                          PLAT_TWO_PI;
        float rounded_turns = floorf(est_turns + 0.5f);
        float abs_joint_rad = MathFast_Wrap2Pi(
            dir * (motor_rad + rounded_turns * PLAT_TWO_PI - ctx->calib.dual_phase_offset_rad) /
                ctx->gear_ratio -
            ctx->calib.joint_zero_rad);
        primask = Mcu_CriticalEnter();
        ctx->joint_anchor_rad = abs_joint_rad;
        ctx->joint_anchor_rotor_q15 = snap_accum_q15;
        ctx->multiturn_locked = true;
        Mcu_CriticalExit(primask);
        inout_fb->joint_pos_rad = abs_joint_rad;
        inout_fb->health_flags |= SENSOR_HEALTH_MULTITURN_READY;
    }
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
