#include "legacy_schema14_xip.h"
#include "byte_codec.h"
#include "legacy_schema14_layout.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if CFG_ENABLE_LEGACY_S14

/* 只读 XIP 校验并导入现役 schema14 (+OEN1/2/3) 产线标定，0 字节 RAM 拷贝、绝不擦写旧表 */
bool LegacySchema14_TryLoadXip(const uint8_t *base,
                               uint32_t page_bytes,
                               SensorCalibView *out_calib,
                               LegacyS14Seed *out_seed)
{
    if (base == NULL || out_calib == NULL || page_bytes < LEGACY_S14_BASE_BYTES)
    {
        return false;
    }
    if (ByteCodec_ReadU32Le(base + LEGACY_S14_OFF_MAGIC) != LEGACY_S14_MAGIC ||
        ByteCodec_ReadU32Le(base + LEGACY_S14_OFF_SCHEMA) != LEGACY_S14_VERSION)
    {
        return false;
    }
    uint32_t stored_crc = ByteCodec_ReadU32Le(base + LEGACY_S14_OFF_CRC32);
    uint32_t crc = MathFast_Crc32Update(0xFFFFFFFFU, base, LEGACY_S14_OFF_CRC32);
    crc = MathFast_Crc32Update(
        crc, base + LEGACY_S14_OFF_CRC32 + 4U, LEGACY_S14_BASE_BYTES - (LEGACY_S14_OFF_CRC32 + 4U));
    if (~crc != stored_crc)
    {
        return false;
    }

    float pp_f = ByteCodec_ReadF32Le(base + LEGACY_S14_OFF_PP);
    uint32_t seed_pp = (isfinite(pp_f) && pp_f >= 1.0f && pp_f <= 64.0f) ? (uint32_t)pp_f : 7U;
    uint16_t ez_mech = ByteCodec_ReadU16Le(base + LEGACY_S14_OFF_ELEC_ZERO);
    uint16_t mz_mech = ByteCodec_ReadU16Le(base + LEGACY_S14_OFF_MECH_ZERO);
    uint8_t cflag = base[LEGACY_S14_OFF_CALIB_FLAG];
    uint8_t rev = base[LEGACY_S14_OFF_REVERSE];
    /* 现役 schema14 存机械角零位且对应反相 PWM（相差 180° = 32768 Q15），折算至 5D 标准正相电角零位 */
    out_calib->elec_zero_q15 = (uint16_t)(((uint32_t)ez_mech * seed_pp) + 32768U);
    out_calib->direction = (rev == 1U) ? -1 : 1;
    out_calib->calib_flags =
        (uint8_t)(cflag & (SENSOR_CALIB_FLAG_ROTOR_LUT | SENSOR_CALIB_FLAG_ELEC_ZERO));
    if ((out_calib->calib_flags & SENSOR_CALIB_FLAG_ROTOR_LUT) != 0U)
    {
        out_calib->lut_size = LEGACY_S14_ROTOR_LUT_LEN;
        out_calib->rotor_lut_q15_xip = (const int16_t *)(base + LEGACY_S14_OFF_ROTOR_LUT);
    }

#if CFG_ENABLE_SENSOR_LINEAR_HALL
    /* 恢复线性霍尔零偏/幅值（仅当带 Hall v1 成功标签时采用） */
    uint32_t hall_sts = ByteCodec_ReadU32Le(base + LEGACY_S14_OFF_HALL_STATUS);
    bool hall_restored = false;
    if ((hall_sts & 0xFFFFFF00U) == LEGACY_HALL_V1_TAG && (hall_sts & LEGACY_HALL_OK_BIT) != 0U)
    {
        float sin_off = ByteCodec_ReadF32Le(base + LEGACY_S14_OFF_HALL_SIN_OFF);
        float cos_off = ByteCodec_ReadF32Le(base + LEGACY_S14_OFF_HALL_COS_OFF);
        float sin_amp = ByteCodec_ReadF32Le(base + LEGACY_S14_OFF_HALL_SIN_AMP);
        float cos_amp = ByteCodec_ReadF32Le(base + LEGACY_S14_OFF_HALL_COS_AMP);
        if (isfinite(sin_off) && isfinite(cos_off) && sin_amp >= 400.0f && cos_amp >= 400.0f)
        {
            out_calib->hall_sin_offset = sin_off;
            out_calib->hall_cos_offset = cos_off;
            out_calib->hall_sin_amp = sin_amp;
            out_calib->hall_cos_amp = cos_amp;
            out_calib->calib_flags |= SENSOR_CALIB_FLAG_HALL_INVERTED;
            hall_restored = true;
        }
    }
#endif

    if (out_seed != NULL)
    {
        static const uint16_t s_legacy_data_kbps[6] = {2000U, 500U, 1000U, 3000U, 4000U, 5000U};
        float node_f = ByteCodec_ReadF32Le(base + LEGACY_S14_OFF_NODE);
        out_seed->valid = true;
        out_seed->s14_base = base;
        out_seed->node_id = (node_f >= 1.0f && node_f <= 127.0f) ? (uint32_t)node_f : 1U;
        out_seed->pole_pairs = seed_pp;
        out_seed->has_gear_ratio = false;
        out_seed->gear_ratio = 1.0f;
        out_seed->mech_zero_q15 = mz_mech;
        out_seed->has_oen3 = false;
        uint32_t can_word = ByteCodec_ReadU32Le(base + LEGACY_S14_OFF_CAN_BITRATE);
        uint8_t profile = (uint8_t)(can_word & 0xFFU);
        if ((can_word & 0xFFFFFF00U) == LEGACY_CAN_BITRATE_V1 && profile < 12U)
        {
            out_seed->has_can_bitrate = true;
            out_seed->can_nominal_bps = (profile < 6U) ? 500000U : 1000000U;
            out_seed->can_data_bps = (uint32_t)s_legacy_data_kbps[profile % 6U] * 1000U;
        }
    }

    /* 可选恢复 OEN1 / OEN2 / OEN3 双编输出相位与 1024/128 点 Hall LUT（零 RAM 拷贝 XIP） */
    bool oen_loaded = false;
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    if (page_bytes >= LEGACY_OEN3_TOTAL_BYTES)
    {
        const uint8_t *oen = base + LEGACY_OEN_OFF_BASE;
        uint32_t oen_magic = ByteCodec_ReadU32Le(oen);
        uint32_t crc_off = 0U;
        uint16_t lut_len = 0U;
        if (oen_magic == LEGACY_OEN3_MAGIC)
        {
            crc_off = LEGACY_OEN3_CRC_OFF;
            lut_len = 1024U;
        }
        else if (oen_magic == LEGACY_OEN2_MAGIC)
        {
            crc_off = LEGACY_OEN2_CRC_OFF;
            lut_len = 128U;
        }
        else if (oen_magic == LEGACY_OEN1_MAGIC)
        {
            crc_off = LEGACY_OEN1_CRC_OFF;
        }
        if (crc_off != 0U && ByteCodec_ReadU32Le(oen + LEGACY_OEN_OFF_MOTOR_CRC) == stored_crc)
        {
            uint32_t oen_crc = MathFast_Crc32(oen, crc_off);
            if (oen_crc == ByteCodec_ReadU32Le(oen + crc_off))
            {
                float gear = ByteCodec_ReadF32Le(oen + LEGACY_OEN_OFF_GEAR);
                float phase = ByteCodec_ReadF32Le(oen + LEGACY_OEN_OFF_PHASE);
                float zero = ByteCodec_ReadF32Le(oen + LEGACY_OEN_OFF_ZERO);
                int32_t dir = (int32_t)ByteCodec_ReadU32Le(oen + LEGACY_OEN_OFF_DIR);
                uint32_t sts = ByteCodec_ReadU32Le(oen + LEGACY_OEN_OFF_STATUS);
                if (isfinite(gear) && gear >= 1.0f && isfinite(phase) && isfinite(zero) &&
                    (dir == 1 || dir == -1))
                {
                    out_calib->dual_phase_offset_rad = phase;
                    out_calib->joint_zero_rad = zero;
                    out_calib->output_direction = (int8_t)dir;
                    if (!hall_restored)
                    {
                        out_calib->hall_sin_offset = 1930.5f;
                        out_calib->hall_cos_offset = 1906.0f;
                        out_calib->hall_sin_amp = 1829.5f;
                        out_calib->hall_cos_amp = 1787.0f;
                        out_calib->calib_flags |= SENSOR_CALIB_FLAG_HALL_INVERTED;
                    }
                    if ((sts & 0x80U) != 0U)
                    {
                        out_calib->calib_flags |= SENSOR_CALIB_FLAG_DUAL_ALIGNED;
                    }
                    if ((sts & 0x100U) != 0U)
                    {
                        out_calib->calib_flags |= SENSOR_CALIB_FLAG_JOINT_ZERO;
                    }
                    if (lut_len > 0U && ByteCodec_ReadU32Le(oen + LEGACY_OEN_OFF_LUT_STATUS) == 0x80U)
                    {
                        out_calib->output_lut_size = lut_len;
                        out_calib->output_lut_q15_xip =
                            (const int16_t *)(oen + LEGACY_OEN_OFF_LUT_DATA);
                    }
                    if (out_seed != NULL)
                    {
                        out_seed->has_gear_ratio = true;
                        out_seed->gear_ratio = gear;
                        out_seed->has_oen3 = (oen_magic == LEGACY_OEN3_MAGIC);
                    }
                    oen_loaded = true;
                }
            }
        }
    }
#endif
    if (!oen_loaded && (cflag & LEGACY_CALIB_FLAG_MECH_ZERO) != 0U)
    {
        /* 直驱轴（如 Roll 0x05）无 OEN3 时，继承 schema14 基础段机械零位 */
        out_calib->joint_zero_rad = (float)mz_mech * PLAT_Q15_TO_RAD;
        out_calib->calib_flags |= SENSOR_CALIB_FLAG_JOINT_ZERO;
    }
    return true;
}

static float pick_s14_min(const uint8_t *base, uint16_t oa, uint16_t ob, float gear)
{
    float a = ByteCodec_ReadF32Le(base + oa);
    float b = ByteCodec_ReadF32Le(base + ob);
    if (!(a > 0.0f && a <= 1e7f))
    {
        a = b;
    }
    else if (b > 0.0f && b < a)
    {
        a = b;
    }
    return a / gear;
}

typedef struct
{
    uint16_t s14_off; /* bit15=1 表示乘以 gain_scale (Kt * G^2 * I_lim) */
    uint16_t ram_off;
    float lo;
    float hi;
} LegacyFloatRule;

/* 统一将现役 schema14 (+OEN3) 电磁模型、定制限流与外环整定折算到 5D 输出轴参数空间 */
void LegacySchema14_ApplySeed(UserParamRam *ram,
                              MotorPresetApplyFn preset_fn,
                              const LegacyS14Seed *seed,
                              const SensorCalibView *calib)
{
    static const LegacyFloatRule s_rules[] = {
        {LEGACY_S14_OFF_RS, (uint16_t)offsetof(UserParamRam, motor_rs_ohm), 0.005f, 50.0f},
        {LEGACY_S14_OFF_LD, (uint16_t)offsetof(UserParamRam, motor_ld_h), 5e-6f, 0.1f},
        {LEGACY_S14_OFF_LQ, (uint16_t)offsetof(UserParamRam, motor_lq_h), 5e-6f, 0.1f},
        {LEGACY_S14_OFF_FLUX, (uint16_t)offsetof(UserParamRam, motor_flux_wb), 1e-4f, 0.5f},
        {LEGACY_S14_OFF_CUR_LIMIT, (uint16_t)offsetof(UserParamRam, current_limit_a), 0.2f, 200.0f},
        {LEGACY_S14_OFF_CALIB_CUR, (uint16_t)offsetof(UserParamRam, calib_current_a), 0.5f, 15.0f},
        {(uint16_t)(LEGACY_S14_OFF_SPEED_KP | 0x8000U),
         (uint16_t)offsetof(UserParamRam, speed_kp),
         1e-6f,
         10000.0f},
        {(uint16_t)(LEGACY_S14_OFF_SPEED_KI | 0x8000U),
         (uint16_t)offsetof(UserParamRam, speed_ki),
         1e-6f,
         50000.0f},
    };
    const uint8_t *base = seed->s14_base;
    uint8_t *ram_bytes = (uint8_t *)ram;
    ram->can_node_id = seed->node_id;
    ram->motor_preset_id = seed->node_id;
    if (preset_fn != NULL)
    {
        (void)preset_fn(seed->node_id, ram);
    }
    ram->motor_pole_pairs = seed->pole_pairs;
    if (seed->has_gear_ratio && seed->gear_ratio >= 1.0f)
    {
        ram->load_trans_ratio = seed->gear_ratio;
        ram->load_output_direction = calib->output_direction;
    }
    if (seed->has_can_bitrate)
    {
        ram->can_nominal_bps = seed->can_nominal_bps;
        ram->can_data_bps = seed->can_data_bps;
    }
    /* 继承现役 schema14 整定时关闭未辨识台架默认负载前馈与非单位效率，严格还原 1:1 现役外环增益；
     * 若用户后续执行 ID_LOAD 或写入 Page B，将在其后覆盖生效。 */
    ram->load_drive_efficiency = 1.0f;
    ram->load_backdrive_efficiency = 1.0f;
    ram->load_inertia_eq = 0.0f;
    ram->load_viscous_damping = 0.0f;
    ram->load_coulomb_friction = 0.0f;
    float gear = ram->load_trans_ratio >= 1.0f ? ram->load_trans_ratio : 1.0f;
    for (size_t i = 0U; i < sizeof(s_rules) / sizeof(s_rules[0]); ++i)
    {
        uint16_t off = (uint16_t)(s_rules[i].s14_off & 0x7FFFU);
        float v = ByteCodec_ReadF32Le(base + off);
        if ((s_rules[i].s14_off & 0x8000U) != 0U)
        {
            float i_lim = ram->current_limit_a > 0.1f ? ram->current_limit_a : 1.0f;
            v *= 1.5f * (float)ram->motor_pole_pairs * ram->motor_flux_wb * gear * gear * i_lim;
        }
        if (v >= s_rules[i].lo && v <= s_rules[i].hi)
        {
            memcpy(ram_bytes + s_rules[i].ram_off, &v, sizeof(v));
        }
    }
    float pkp = ByteCodec_ReadF32Le(base + LEGACY_S14_OFF_POS_KP);
    if (pkp > 0.0f && pkp <= 500.0f)
    {
        ram->pos_kp = pkp;
        float pkd = ByteCodec_ReadF32Le(base + LEGACY_S14_OFF_POS_KD);
        if (pkd >= 0.0f && pkd <= 50.0f)
        {
            ram->pos_kd = pkd;
        }
    }
    float out_spd = pick_s14_min(base, LEGACY_S14_OFF_POS_MAX_SPD, LEGACY_S14_OFF_SPD_LIMIT, gear);
    if (out_spd >= 0.01f && out_spd <= 2000.0f)
    {
        ram->max_speed = out_spd;
    }
    float out_acc = pick_s14_min(base, LEGACY_S14_OFF_POS_ACCEL, LEGACY_S14_OFF_POS_DECEL, gear);
    if (out_acc >= 0.05f && out_acc <= 10000.0f)
    {
        ram->max_accel = out_acc;
        ram->max_jerk = out_acc * 10.0f;
    }
}

int LegacySchema14_ComputeCoordCrc(const ParamStoreContext *store,
                                   const SensorCalibView *calib,
                                   const uint8_t *base,
                                   uint32_t page_bytes,
                                   bool saved_only,
                                   uint32_t *out_crc)
{
    if (!store->legacy_calib_loaded || base == NULL)
    {
        return -1;
    }
    /* 严格对齐现役 Param_CoordinateCrc (schema14 + OEN3 ISO-HDLC CRC32 串接顺序) */
    if (store->legacy_oen3_valid && page_bytes >= LEGACY_OEN3_TOTAL_BYTES)
    {
        uint32_t crc = 0xFFFFFFFFU;
        crc = MathFast_Crc32Update(crc, base + LEGACY_S14_OFF_PP, 4U);
        crc = MathFast_Crc32Update(
            crc,
            base + LEGACY_S14_OFF_ELEC_ZERO,
            (LEGACY_S14_OFF_ROTOR_LUT + LEGACY_S14_ROTOR_LUT_LEN * 2U) - LEGACY_S14_OFF_ELEC_ZERO);
        crc = MathFast_Crc32Update(crc, base + LEGACY_S14_OFF_HALL_SIN_OFF, 20U);
        const uint8_t *oen = base + LEGACY_OEN_OFF_BASE;
        crc = MathFast_Crc32Update(crc, oen, 4U); /* output.magic */
        uint8_t oen_params[20];
        memcpy(oen_params, oen + LEGACY_OEN_OFF_GEAR, 20U);
        if (!saved_only && fabsf(store->ram.joint_zero_offset_rad) > 1e-6f)
        {
            float active_zero = calib->joint_zero_rad;
            memcpy(oen_params + 8U, &active_zero, 4U);
            uint32_t sts = ByteCodec_ReadU32Le(oen_params + 16U) | 0x100U;
            ByteCodec_WriteU32Le(oen_params + 16U, sts);
        }
        crc = MathFast_Crc32Update(crc, oen_params, 20U);
        crc = MathFast_Crc32Update(crc, oen + LEGACY_OEN_OFF_LUT_STATUS, 4U + 2048U);
        *out_crc = ~crc;
        return 1;
    }
    if (saved_only && page_bytes >= LEGACY_OEN3_TOTAL_BYTES)
    {
        uint32_t oen_magic = ByteCodec_ReadU32Le(base + LEGACY_OEN_OFF_BASE);
        if (oen_magic == LEGACY_OEN1_MAGIC || oen_magic == LEGACY_OEN2_MAGIC)
        {
            return 0; /* 现役契约：旧 OEN1/OEN2 未升 OEN3 前，保存指纹读回返回失败 */
        }
    }
    uint32_t crc = 0xFFFFFFFFU;
    crc = MathFast_Crc32Update(crc, base + LEGACY_S14_OFF_PP, 4U);
    crc = MathFast_Crc32Update(
        crc,
        base + LEGACY_S14_OFF_ELEC_ZERO,
        (LEGACY_S14_OFF_ROTOR_LUT + LEGACY_S14_ROTOR_LUT_LEN * 2U) - LEGACY_S14_OFF_ELEC_ZERO);
    crc = MathFast_Crc32Update(crc, base + LEGACY_S14_OFF_HALL_SIN_OFF, 20U);
    if (!saved_only && fabsf(store->ram.joint_zero_offset_rad) > 1e-6f)
    {
        float z = calib->joint_zero_rad;
        crc = MathFast_Crc32Update(crc, &z, 4U);
    }
    *out_crc = ~crc;
    return 1;
}

#endif /* CFG_ENABLE_LEGACY_S14 */
