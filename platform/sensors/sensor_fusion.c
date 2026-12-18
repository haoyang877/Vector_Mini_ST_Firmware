#include "sensor_port.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define SENSOR_COLD PLAT_COLD_FUNC

/* 通用 SPI 绝对编码器默认描述（示例：16-bit 高 14 位有效，支持替换任意芯片表） */
static const SpiAbsChipProfile s_default_spi_profile = {
    .tx_bytes = {0x83U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U},
    .xfer_len = 2U,
    .angle_shift = 2U,
    .angle_bits = 14U,
    .parity_mode = 0U,
    .mag_warn_mask = 0x02U,
    .sample_latency_s = 2.0e-6f,
};

/* MT6835 21-bit 磁编连续读帧描述：TX=0xA003+4B dummy，RX=[skip2][ANGLE20:5][ANGLE4:0|STS2:0][CRC8] */
static const SpiAbsChipProfile s_mt6835_spi_profile = {
    .tx_bytes = {0xA0U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U},
    .xfer_len = 6U,
    .angle_shift = 11U,
    .angle_bits = 21U,
    .parity_mode = 4U,
    .mag_warn_mask = 0x02U,
    .sample_latency_s = 2.5e-6f,
};

/* TLE5012B 15-bit 磁编半双工读帧描述：TX=0x8021（读角度寄存器），RX=16-bit 低 15 位有效 */
static const SpiAbsChipProfile s_tle5012_spi_profile = {
    .tx_bytes = {0x80U, 0x21U, 0x00U, 0x00U, 0x00U, 0x00U},
    .xfer_len = 2U,
    .angle_shift = 0U,
    .angle_bits = 15U,
    .parity_mode = 0U,
    .mag_warn_mask = 0U,
    .sample_latency_s = 4.5e-6f,
};

static inline uint8_t mt6835_crc8_frame(uint32_t frame)
{
    static const uint8_t s_crc_nibble[16] = {
        0U, 7U, 14U, 9U, 28U, 27U, 18U, 21U, 56U, 63U, 54U, 49U, 36U, 35U, 42U, 45U};
    uint8_t crc = 0U;
    for (int sh = 28; sh >= 8; sh -= 4)
    {
        crc = (uint8_t)((crc << 4U) ^ s_crc_nibble[(crc >> 4U) ^ ((frame >> (unsigned)sh) & 15U)]);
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
        if (ctx->rotor_kind == SENSOR_KIND_SPI_ABS)
        {
            ctx->sensor_latency_s = profile->sample_latency_s;
        }
    }
}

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

#if CFG_ENABLE_SENSOR_HALL_SWITCH
/* 3 路开关霍尔扇区中心角与 Gray 序号查表（1..6 有效：1->3->2->6->4->5） */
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
static const int8_t s_hall_sector_idx[8] = {-1, 0, 2, 1, 4, 5, 3, -1};
#endif

#if CFG_ENABLE_SENSOR_SPI_ABS
static uint32_t parse_spi_abs_raw_u21(const SpiAbsChipProfile *profile,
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
        /* 完整保留 MT6835 全部 21-bit 角度（较原 16-bit 截断提升 32 倍分辨率 / -30 dB 量化噪底） */
        return (frame >> 11U) & PLAT_U21_MASK;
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
    uint32_t bits = (profile->angle_bits > 0U && profile->angle_bits <= 21U) ? profile->angle_bits : 16U;
    uint32_t mask = (1UL << bits) - 1UL;
    uint32_t code = shifted & mask;
    return code << (21U - bits);
}
#endif

/* 统一 XIP 分段线性插值（返回放大 32 倍的 21-bit 精细值，调用方按需 >> 5 得 Q15，0 重复代码） */
static int32_t lut_interp_u21(const int16_t *lut, uint32_t lut_n, uint16_t angle_q15)
{
    uint32_t scaled = (uint32_t)angle_q15 * lut_n;
    uint32_t idx0 = scaled >> 16U;
    uint32_t frac = scaled & 0xFFFFU;
    uint32_t idx1 = (idx0 + 1U) & (lut_n - 1U);
    int32_t c0 = lut[idx0];
    int32_t c1 = lut[idx1];
    return (c0 * 32) + (((c1 - c0) * (int32_t)frac) >> 11);
}

static int32_t lut_interp_i16(const int16_t *lut, uint32_t lut_n, uint16_t angle_q15)
{
    return lut_interp_u21(lut, lut_n, angle_q15) >> 5;
}

static uint32_t linearize_u21(const SensorCalibView *calib, uint32_t directed_u21)
{
    if (calib == NULL || calib->rotor_lut_q15_xip == NULL || calib->lut_size == 0U ||
        (calib->calib_flags & SENSOR_CALIB_FLAG_ROTOR_LUT) == 0U)
    {
        return directed_u21 & PLAT_U21_MASK;
    }
    int32_t corr_u21 =
        lut_interp_u21(calib->rotor_lut_q15_xip, calib->lut_size, (uint16_t)(directed_u21 >> 5U));
    return (uint32_t)((int32_t)directed_u21 - corr_u21) & PLAT_U21_MASK;
}

#if CFG_ENABLE_SENSOR_LINEAR_HALL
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
    float raw_rad = MathFast_Atan2(s, c);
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
#endif

uint16_t SensorFusion_LinearizeQ15(const SensorCalibView *calib, uint16_t directed_q15)
{
    return (uint16_t)(linearize_u21(calib, (uint32_t)directed_q15 << 5U) >> 5U);
}

PLAT_FAST_FUNC float SensorFusion_EvalCoggingCurrentA(const SensorCalibView *calib,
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
    ctx->inv_pole_pairs = 1.0f / (float)ctx->pole_pairs;
    ctx->gear_ratio = gear_ratio >= 1.0f ? gear_ratio : 1.0f;
    ctx->inv_gear_ratio = 1.0f / ctx->gear_ratio;
    SensorFusion_SetPllBandwidth(ctx, speed_pll_hz, 5e-5f);
    SensorFusion_SetAbzCpr(ctx, 4096U);
    ctx->spi_profile = &s_default_spi_profile;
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

/* ─── 可裁剪传感前端边界封装（未启用时由编译器零字节折叠，主流程保持 0 #if） ─── */
static inline void read_spi_abs_fast(SensorFusionContext *ctx, uint8_t axis, SensorRaw *raw)
{
#if CFG_ENABLE_SENSOR_SPI_ABS
    uint8_t rx[6] = {0};
    bool ok = Mcu_SpiFinishXfer(axis, rx, ctx->spi_profile->xfer_len);
    ctx->spi_pipeline_armed = false;
    raw->angle_u21 = parse_spi_abs_raw_u21(ctx->spi_profile, rx, ok, &raw->diag_flags);
    raw->angle_q15 = (uint16_t)(raw->angle_u21 >> 5U);
    raw->valid = ok && ((raw->diag_flags & SENSOR_DIAG_CRC_ERR) == 0U);
#else
    (void)ctx;
    (void)axis;
    (void)raw;
#endif
}

static inline void read_abz_fast(SensorFusionContext *ctx, uint8_t axis, SensorRaw *raw)
{
#if CFG_ENABLE_SENSOR_ABZ
    uint32_t cnt = Mcu_AbzReadCounter(axis);
    uint32_t z_cap = 0U;
    bool z_just_locked = false;
    if (Mcu_AbzPollIndexCapture(axis, &z_cap))
    {
        z_just_locked = !ctx->abz_index_locked;
        ctx->abz_index_count = z_cap;
        ctx->abz_index_locked = true;
        raw->diag_flags |= SENSOR_DIAG_INDEX_CAPTURED;
    }
    raw->delta_counts = (int32_t)(cnt - ctx->prev_abz_count);
    ctx->prev_abz_count = cnt;
    int32_t cpr = (int32_t)(ctx->abz_cpr >= 64U ? ctx->abz_cpr : 4096U);
    int32_t rel = (int32_t)(cnt - (ctx->abz_index_locked ? ctx->abz_index_count : 0U));
    int32_t mod = rel % cpr;
    if (mod < 0)
    {
        mod += cpr;
    }
    float scale =
        ctx->abz_q15_per_count > 0.0f ? ctx->abz_q15_per_count : (65536.0f / (float)cpr);
    raw->angle_q15 = (uint16_t)(uint32_t)((float)mod * scale);
    raw->angle_u21 = (uint32_t)raw->angle_q15 << 5U;
    raw->valid = true;
    if (z_just_locked && ctx->initialized)
    {
        /* 首次捕获 Z 相索引时重对齐单圈基准，防止观测器产生虚假转速跳变 */
        uint32_t du21 =
            ctx->calib.direction < 0 ? ((0U - raw->angle_u21) & PLAT_U21_MASK) : raw->angle_u21;
        ctx->prev_rotor_u21 = linearize_u21(&ctx->calib, du21);
        ctx->prev_rotor_q15 = (uint16_t)(ctx->prev_rotor_u21 >> 5U);
    }
#else
    (void)ctx;
    (void)axis;
    (void)raw;
#endif
}

static inline void
read_hall_switch_fast(SensorFusionContext *ctx, uint8_t axis, float dt_s, SensorRaw *raw)
{
#if CFG_ENABLE_SENSOR_HALL_SWITCH
    uint32_t period = 0U;
    uint8_t state = Mcu_HallReadState(axis, &period);
    raw->edge_period_cycles = period;
    int8_t sec = (state < 8U) ? s_hall_sector_idx[state] : -1;
    raw->valid = (sec >= 0);
    if (!raw->valid)
    {
        return;
    }
    uint16_t center_q15 = s_hall_sector_q15[state];
    int8_t prev_sec = (ctx->hall_prev_state < 8U) ? s_hall_sector_idx[ctx->hall_prev_state] : -1;
    if (prev_sec >= 0 && sec != prev_sec)
    {
        int8_t step = (int8_t)((sec - prev_sec + 6) % 6);
        if (step == 1)
        {
            ctx->hall_dir = 1;
        }
        else if (step == 5)
        {
            ctx->hall_dir = -1;
        }
        float edge_dt_s = 0.0f;
        uint32_t cpu_us = Mcu_CyclesPerUs();
        if (period > 0U && cpu_us > 0U)
        {
            edge_dt_s = (float)period / ((float)cpu_us * 1e6f);
        }
        else if (ctx->hall_ticks_since_edge > 0U)
        {
            edge_dt_s = (float)ctx->hall_ticks_since_edge * dt_s;
        }
        if (edge_dt_s > 1e-5f && ctx->hall_dir != 0)
        {
            float raw_vel = (float)ctx->hall_dir * (PLAT_PI / 3.0f) / edge_dt_s;
            ctx->hall_elec_vel_rad_s += 0.35f * (raw_vel - ctx->hall_elec_vel_rad_s);
        }
        ctx->hall_ticks_since_edge = 0U;
    }
    else
    {
        ctx->hall_ticks_since_edge++;
        if ((float)ctx->hall_ticks_since_edge * dt_s > 0.05f)
        {
            ctx->hall_elec_vel_rad_s *= 0.95f;
            if (fabsf(ctx->hall_elec_vel_rad_s) < 1.0f)
            {
                ctx->hall_elec_vel_rad_s = 0.0f;
                ctx->hall_dir = 0;
            }
        }
    }
    ctx->hall_prev_state = state;

    int32_t offset_q15 = 0;
    if (ctx->hall_dir != 0)
    {
        float elapsed_s = (float)ctx->hall_ticks_since_edge * dt_s;
        float raw_off = (float)(-ctx->hall_dir) * 5461.0f +
                        ctx->hall_elec_vel_rad_s * elapsed_s * PLAT_RAD_TO_Q15;
        offset_q15 = (int32_t)MathFast_Clamp(raw_off, -5461.0f, 5461.0f);
    }
    raw->angle_q15 = (uint16_t)((int32_t)center_q15 + offset_q15);
    raw->angle_u21 = (uint32_t)raw->angle_q15 << 5U;
#else
    (void)ctx;
    (void)axis;
    (void)dt_s;
    (void)raw;
#endif
}

static inline void capture_output_hall_raw(SensorFusionContext *ctx, const uint16_t raw_adc[])
{
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    if (ctx->output_kind == SENSOR_KIND_LINEAR_HALL && raw_adc != NULL)
    {
        ctx->last_output_raw.kind = SENSOR_KIND_LINEAR_HALL;
        ctx->last_output_raw.sin_raw = raw_adc[MCU_ADC_AUX_SIN];
        ctx->last_output_raw.cos_raw = raw_adc[MCU_ADC_AUX_COS];
        ctx->last_output_raw.valid = true;
    }
#else
    (void)ctx;
    (void)raw_adc;
#endif
}

static inline bool step_hall_switch_feedback(SensorFusionContext *ctx,
                                             uint16_t lin_q15,
                                             float inv_pp,
                                             AxisFeedback *out_fb)
{
#if CFG_ENABLE_SENSOR_HALL_SWITCH
    if (ctx->rotor_kind != SENSOR_KIND_HALL_SWITCH)
    {
        return false;
    }
    /* 120° 开关霍尔直接输出电角度，机械位置与转速按极对数折算 */
    float rotor_pos_rad =
        ((float)ctx->rotor_turns * PLAT_TWO_PI + (float)ctx->prev_rotor_u21 * PLAT_U21_TO_RAD) *
        inv_pp;
    float elec_vel =
        (ctx->calib.direction < 0) ? -ctx->hall_elec_vel_rad_s : ctx->hall_elec_vel_rad_s;
    float rotor_vel = elec_vel * inv_pp;
    ctx->pll_pos_rad = rotor_pos_rad;
    ctx->pll_vel_rad_s = rotor_vel;
    out_fb->elec_angle_q15 = (uint16_t)(lin_q15 - ctx->calib.elec_zero_q15);
    out_fb->rotor_mech_q15 = (uint16_t)(int32_t)(MathFast_Wrap2Pi(rotor_pos_rad) * PLAT_RAD_TO_Q15);
    out_fb->rotor_pos_rad = rotor_pos_rad;
    out_fb->rotor_vel_rad_s = rotor_vel;
    out_fb->elec_vel_rad_s = elec_vel;
    out_fb->sensor_latency_s = 0.0f;
    out_fb->active_source = SENSOR_KIND_HALL_SWITCH;
    return true;
#else
    (void)ctx;
    (void)lin_q15;
    (void)inv_pp;
    (void)out_fb;
    return false;
#endif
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
    memset(out_fb, 0, sizeof(*out_fb));
    SensorRaw rotor_raw;
    rotor_raw.kind = ctx->rotor_kind;
    rotor_raw.angle_q15 = 0U;
    rotor_raw.angle_u21 = 0U;
    rotor_raw.delta_counts = 0;
    rotor_raw.sin_raw = 0U;
    rotor_raw.cos_raw = 0U;
    rotor_raw.edge_period_cycles = 0U;
    rotor_raw.diag_flags = 0U;
    rotor_raw.valid = false;

    if (ctx->mode == FUSION_MODE_SENSORLESS)
    {
        rotor_raw.kind = SENSOR_KIND_FLUX_OBSERVER;
        rotor_raw.angle_q15 = (uint16_t)(MathFast_Wrap2Pi(observer_elec_rad) * PLAT_RAD_TO_Q15);
        rotor_raw.valid = observer_valid;
    }
    else if (ctx->rotor_kind == SENSOR_KIND_SPI_ABS)
    {
        read_spi_abs_fast(ctx, axis, &rotor_raw);
    }
    else if (ctx->rotor_kind == SENSOR_KIND_ABZ_QUAD)
    {
        read_abz_fast(ctx, axis, &rotor_raw);
    }
    else if (ctx->rotor_kind == SENSOR_KIND_HALL_SWITCH)
    {
        read_hall_switch_fast(ctx, axis, dt_s, &rotor_raw);
    }
    else if (ctx->rotor_kind == SENSOR_KIND_FLUX_OBSERVER)
    {
        rotor_raw.angle_q15 = (uint16_t)(MathFast_Wrap2Pi(observer_elec_rad) * PLAT_RAD_TO_Q15);
        rotor_raw.valid = observer_valid;
    }
    else
    {
        (void)axis;
    }

    ctx->last_rotor_raw = rotor_raw;
    capture_output_hall_raw(ctx, raw_adc);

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
        uint32_t lin_u21 = (ctx->rotor_kind == SENSOR_KIND_HALL_SWITCH)
                               ? directed_u21
                               : linearize_u21(&ctx->calib, directed_u21);
        uint16_t lin_q15 = (uint16_t)(lin_u21 >> 5U);

        int32_t delta_u21 = 0;
        if (!ctx->initialized)
        {
            ctx->prev_rotor_u21 = lin_u21;
            ctx->prev_rotor_q15 = lin_q15;
            ctx->rotor_turns = 0;
            ctx->obs_pos_err_rad = 0.0f;
            ctx->pll_pos_rad = (float)lin_u21 * PLAT_U21_TO_RAD *
                               ((ctx->rotor_kind == SENSOR_KIND_HALL_SWITCH) ? inv_pp : 1.0f);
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

        if (!step_hall_switch_feedback(ctx, lin_q15, inv_pp, out_fb))
        {
            /* 增量误差状态 + 零分支统一三阶 ESO / 二阶 PLL（eso_accel==0 && b3==0 精确退化为二阶 PLL） */
            float err_rad = ctx->obs_pos_err_rad + (float)delta_u21 * PLAT_U21_TO_RAD;
            float a_dt = (ctx->eso_accel_per_a * rotor_iq_eff_a + ctx->eso_dist_accel) * dt_s;
            float dtheta_hat =
                (ctx->pll_vel_rad_s + 0.5f * a_dt) * dt_s + ctx->pll_kp_dt * err_rad;
            ctx->pll_vel_rad_s += a_dt + ctx->pll_ki_dt * err_rad;
            ctx->eso_dist_accel = MathFast_ClampFast(
                ctx->eso_dist_accel + ctx->eso_b3_dt * err_rad, -2.0e5f, 2.0e5f);
            ctx->obs_pos_err_rad = err_rad - dtheta_hat;
            float rotor_pos_rad =
                (float)ctx->rotor_turns * PLAT_TWO_PI + (float)lin_u21 * PLAT_U21_TO_RAD;
            ctx->pll_pos_rad = rotor_pos_rad;

            uint16_t elec_q15 = (uint16_t)(((uint32_t)lin_q15 * (uint32_t)ctx->pole_pairs) -
                                           ctx->calib.elec_zero_q15);

            out_fb->elec_angle_q15 = elec_q15;
            out_fb->rotor_mech_q15 = lin_q15;
            out_fb->rotor_pos_rad = rotor_pos_rad;
            out_fb->rotor_vel_rad_s = ctx->pll_vel_rad_s;
            out_fb->elec_vel_rad_s = ctx->pll_vel_rad_s * (float)ctx->pole_pairs;
            out_fb->sensor_latency_s =
                ctx->sensor_latency_s + (ctx->spi_pipeline_prefetched ? (0.85f * dt_s) : 0.0f);
            ctx->spi_pipeline_prefetched = false;
            out_fb->active_source = ctx->rotor_kind;
            if (ctx->rotor_kind == SENSOR_KIND_ABZ_QUAD && ctx->abz_index_locked)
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
        ctx->pll_vel_rad_s = obs_rotor_vel;
        ctx->pll_pos_rad += obs_rotor_vel * dt_s;
        out_fb->elec_angle_q15 = (uint16_t)(MathFast_Wrap2Pi(observer_elec_rad) * PLAT_RAD_TO_Q15);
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

    /* 统一映射到关节空间（直驱 gear_ratio==1 与减速关节走完全相同的公式，零 20 kHz 浮点除法） */
    float dir_inv_g = (float)ctx->calib.output_direction * ctx->inv_gear_ratio;
    if (ctx->multiturn_locked && out_fb->active_source != SENSOR_KIND_FLUX_OBSERVER &&
        ctx->rotor_kind != SENSOR_KIND_HALL_SWITCH)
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
        if (!ctx->multiturn_locked && ctx->gear_ratio == 1.0f &&
            ctx->rotor_kind != SENSOR_KIND_HALL_SWITCH)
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
    bool hall_ok = compute_linear_hall_angle(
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
        if (!compute_linear_hall_angle(&ctx->calib, avg_sin, avg_cos, &lock_hall_rad))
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
