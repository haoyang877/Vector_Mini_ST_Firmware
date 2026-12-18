#include "param_store.h"
#include "board_spec.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef CFG_ENABLE_LEGACY_HOST_COMPAT
#define CFG_ENABLE_LEGACY_HOST_COMPAT 0
#endif

#ifndef CFG_ENABLE_SENSOR_LINEAR_HALL
#define CFG_ENABLE_SENSOR_LINEAR_HALL 1
#endif

#ifndef CFG_ENABLE_LEGACY_S14
#define CFG_ENABLE_LEGACY_S14 (CFG_ENABLE_LEGACY_HOST_COMPAT || CFG_ENABLE_SENSOR_LINEAR_HALL)
#endif

#define SCALAR_PARAM_TYPE_U32(v) {.u32 = (uint32_t)(v)}
#define SCALAR_PARAM_TYPE_I32(v) {.i32 = (int32_t)(v)}
#define SCALAR_PARAM_TYPE_F32(v) {.f32 = (float)(v)}

/* 位于 Flash .rodata 的按 ID 升序元数据表（0 字节 RAM） */
static const ParamMeta s_param_table[] = {
#define PARAM_ENTRY(id, field, c_type, ptype, perm, flags, def_v, min_v, max_v, unit, desc)        \
    {(id),                                                                                         \
     (uint8_t)(ptype),                                                                             \
     (uint8_t)(perm),                                                                              \
     (uint16_t)offsetof(UserParamRam, field),                                                      \
     (uint16_t)(flags),                                                                            \
     SCALAR_##ptype(def_v),                                                                        \
     SCALAR_##ptype(min_v),                                                                        \
     SCALAR_##ptype(max_v)},
#include "params.def"
#undef PARAM_ENTRY
};

static uint32_t scalar_to_bits(ParamScalar value)
{
    return value.u32;
}

static ParamScalar bits_to_scalar(uint32_t bits)
{
    ParamScalar s;
    s.u32 = bits;
    return s;
}

static uint32_t read_field_bits(const UserParamRam *ram, const ParamMeta *meta)
{
    uint32_t bits = 0U;
    memcpy(&bits, ((const uint8_t *)ram) + meta->offset_bytes, sizeof(bits));
    return bits;
}

static void write_field_bits(UserParamRam *ram, const ParamMeta *meta, uint32_t bits)
{
    memcpy(((uint8_t *)ram) + meta->offset_bytes, &bits, sizeof(bits));
}

static bool validate_value(const ParamMeta *meta, const BoardSpec *board, uint32_t *inout_bits)
{
    ParamScalar val = bits_to_scalar(*inout_bits);
    if (meta->type == PARAM_TYPE_U32)
    {
        return val.u32 >= meta->min_val.u32 && val.u32 <= meta->max_val.u32;
    }
    if (meta->type == PARAM_TYPE_I32)
    {
        if (meta->id == 0x0605U && val.i32 != 1 && val.i32 != -1)
        {
            return false;
        }
        return val.i32 >= meta->min_val.i32 && val.i32 <= meta->max_val.i32;
    }
    if (!isfinite(val.f32) || val.f32 < meta->min_val.f32 || val.f32 > meta->max_val.f32)
    {
        return false;
    }
    if ((meta->flags & PARAM_FLAG_CLAMP_BOARD_CURRENT) != 0U && board != NULL &&
        val.f32 > board->abs_max_phase_current_a)
    {
        val.f32 = board->abs_max_phase_current_a;
        *inout_bits = scalar_to_bits(val);
    }
    return true;
}

static void apply_platform_defaults(UserParamRam *ram)
{
    memset(ram, 0, sizeof(*ram));
    for (size_t i = 0U; i < ParamStore_Count(); ++i)
    {
        const ParamMeta *meta = &s_param_table[i];
        write_field_bits(ram, meta, scalar_to_bits(meta->default_val));
    }
}

static uint32_t compute_user_page_crc(const UserParamPageHeader *hdr, const ParamKvRecord *records)
{
    UserParamPageHeader zeroed = *hdr;
    zeroed.crc32 = 0U;
    uint32_t crc = MathFast_Crc32Update(0xFFFFFFFFU, &zeroed, sizeof(zeroed));
    crc = MathFast_Crc32Update(crc, records, (size_t)hdr->record_count * sizeof(ParamKvRecord));
    return ~crc;
}

static bool validate_user_page(uint32_t page_addr,
                               uint32_t page_bytes,
                               UserParamPageHeader *out_hdr,
                               const ParamKvRecord **out_records)
{
    const uint8_t *base = (const uint8_t *)Mcu_FlashXipPtr(page_addr);
    if (base == NULL || page_bytes < sizeof(UserParamPageHeader))
    {
        return false;
    }
    UserParamPageHeader hdr;
    memcpy(&hdr, base, sizeof(hdr));
    if (hdr.magic != USER_PAGE_MAGIC)
    {
        return false;
    }
    size_t max_records = (page_bytes - sizeof(UserParamPageHeader)) / sizeof(ParamKvRecord);
    if (hdr.record_count > max_records)
    {
        return false;
    }
    const ParamKvRecord *records = (const ParamKvRecord *)(base + sizeof(UserParamPageHeader));
    if (compute_user_page_crc(&hdr, records) != hdr.crc32)
    {
        return false;
    }
    *out_hdr = hdr;
    *out_records = records;
    return true;
}

#if CFG_ENABLE_LEGACY_S14
/* 现役 schema14 (MotorAxisRecord = 2288 B InterfaceParam + 2084 B OEN3) 只读 XIP 兼容布局常量 */
#define LEGACY_S14_MAGIC 0x454E4332U /* "ENC2" */
#define LEGACY_S14_VERSION 14U
#define LEGACY_S14_BASE_BYTES 2288U
#define LEGACY_S14_OFF_NODE 0U
#define LEGACY_S14_OFF_PP 16U
#define LEGACY_S14_OFF_RS 20U
#define LEGACY_S14_OFF_LD 24U
#define LEGACY_S14_OFF_LQ 28U
#define LEGACY_S14_OFF_FLUX 32U
#define LEGACY_S14_OFF_ELEC_ZERO 36U
#define LEGACY_S14_OFF_MECH_ZERO 38U
#define LEGACY_S14_OFF_CALIB_FLAG 40U
#define LEGACY_S14_OFF_REVERSE 41U
#define LEGACY_S14_OFF_ROTOR_LUT 44U
#define LEGACY_S14_ROTOR_LUT_LEN 1024U
#define LEGACY_S14_OFF_SPEED_KP 2116U
#define LEGACY_S14_OFF_SPEED_KI 2120U
#define LEGACY_S14_OFF_POS_ACCEL 2124U
#define LEGACY_S14_OFF_POS_DECEL 2128U
#define LEGACY_S14_OFF_POS_MAX_SPD 2132U
#define LEGACY_S14_OFF_CRC32 2140U
#define LEGACY_S14_OFF_CALIB_CUR 2144U
#define LEGACY_S14_OFF_CUR_LIMIT 2148U
#define LEGACY_S14_OFF_SPD_LIMIT 2152U
#define LEGACY_S14_OFF_SCHEMA 2160U
#define LEGACY_S14_OFF_MAGIC 2164U
#define LEGACY_S14_OFF_CAN_BITRATE 2168U
#define LEGACY_S14_OFF_POS_KP 2180U
#define LEGACY_S14_OFF_POS_KD 2184U
#define LEGACY_S14_OFF_HALL_SIN_OFF 2188U
#define LEGACY_S14_OFF_HALL_COS_OFF 2192U
#define LEGACY_S14_OFF_HALL_SIN_AMP 2196U
#define LEGACY_S14_OFF_HALL_COS_AMP 2200U
#define LEGACY_S14_OFF_HALL_STATUS 2204U
#define LEGACY_HALL_V1_TAG 0x48410100U
#define LEGACY_HALL_OK_BIT 0x80U
#define LEGACY_CAN_BITRATE_V1 0x43420100U
#define LEGACY_CALIB_FLAG_MECH_ZERO 0x04U

#define LEGACY_OEN1_MAGIC 0x314E454FU
#define LEGACY_OEN2_MAGIC 0x324E454FU
#define LEGACY_OEN3_MAGIC 0x334E454FU
#define LEGACY_OEN_OFF_BASE 2288U
#define LEGACY_OEN_OFF_MOTOR_CRC 4U
#define LEGACY_OEN_OFF_GEAR 8U
#define LEGACY_OEN_OFF_PHASE 12U
#define LEGACY_OEN_OFF_ZERO 16U
#define LEGACY_OEN_OFF_DIR 20U
#define LEGACY_OEN_OFF_STATUS 24U
#define LEGACY_OEN_OFF_LUT_STATUS 28U
#define LEGACY_OEN_OFF_LUT_DATA 32U
#define LEGACY_OEN3_CRC_OFF 2080U
#define LEGACY_OEN2_CRC_OFF 288U
#define LEGACY_OEN1_CRC_OFF 28U
#define LEGACY_OEN3_TOTAL_BYTES (LEGACY_S14_BASE_BYTES + 2084U)

typedef struct
{
    bool valid;
    const uint8_t *s14_base;
    uint32_t node_id;
    uint32_t pole_pairs;
    bool has_gear_ratio;
    float gear_ratio;
    bool has_can_bitrate;
    uint32_t can_nominal_bps;
    uint32_t can_data_bps;
    uint16_t mech_zero_q15;
    bool has_oen3;
} LegacyS14Seed;

static uint32_t read_le_u32(const uint8_t *p)
{
    uint32_t v = 0U;
    memcpy(&v, p, sizeof(v));
    return v;
}

static uint16_t read_le_u16(const uint8_t *p)
{
    uint16_t v = 0U;
    memcpy(&v, p, sizeof(v));
    return v;
}

static float read_le_f32(const uint8_t *p)
{
    float v = 0.0f;
    memcpy(&v, p, sizeof(v));
    return v;
}

/* 只读 XIP 校验并导入现役 schema14 (+OEN1/2/3) 产线标定，0 字节 RAM 拷贝、绝不擦写旧表 */
static bool try_load_legacy_s14_xip(const uint8_t *base,
                                    uint32_t page_bytes,
                                    SensorCalibView *out_calib,
                                    LegacyS14Seed *out_seed)
{
    if (base == NULL || page_bytes < LEGACY_S14_BASE_BYTES)
    {
        return false;
    }
    if (read_le_u32(base + LEGACY_S14_OFF_MAGIC) != LEGACY_S14_MAGIC ||
        read_le_u32(base + LEGACY_S14_OFF_SCHEMA) != LEGACY_S14_VERSION)
    {
        return false;
    }
    uint32_t stored_crc = read_le_u32(base + LEGACY_S14_OFF_CRC32);
    uint32_t crc = MathFast_Crc32Update(0xFFFFFFFFU, base, LEGACY_S14_OFF_CRC32);
    crc = MathFast_Crc32Update(
        crc, base + LEGACY_S14_OFF_CRC32 + 4U, LEGACY_S14_BASE_BYTES - (LEGACY_S14_OFF_CRC32 + 4U));
    if (~crc != stored_crc)
    {
        return false;
    }

    float pp_f = read_le_f32(base + LEGACY_S14_OFF_PP);
    uint32_t seed_pp = (isfinite(pp_f) && pp_f >= 1.0f && pp_f <= 64.0f) ? (uint32_t)pp_f : 7U;
    uint16_t ez_mech = read_le_u16(base + LEGACY_S14_OFF_ELEC_ZERO);
    uint16_t mz_mech = read_le_u16(base + LEGACY_S14_OFF_MECH_ZERO);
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
    uint32_t hall_sts = read_le_u32(base + LEGACY_S14_OFF_HALL_STATUS);
    bool hall_restored = false;
    if ((hall_sts & 0xFFFFFF00U) == LEGACY_HALL_V1_TAG && (hall_sts & LEGACY_HALL_OK_BIT) != 0U)
    {
        float sin_off = read_le_f32(base + LEGACY_S14_OFF_HALL_SIN_OFF);
        float cos_off = read_le_f32(base + LEGACY_S14_OFF_HALL_COS_OFF);
        float sin_amp = read_le_f32(base + LEGACY_S14_OFF_HALL_SIN_AMP);
        float cos_amp = read_le_f32(base + LEGACY_S14_OFF_HALL_COS_AMP);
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
        float node_f = read_le_f32(base + LEGACY_S14_OFF_NODE);
        out_seed->valid = true;
        out_seed->s14_base = base;
        out_seed->node_id =
            (node_f >= 1.0f && node_f <= 127.0f) ? (uint32_t)node_f : 1U;
        out_seed->pole_pairs = seed_pp;
        out_seed->has_gear_ratio = false;
        out_seed->gear_ratio = 1.0f;
        out_seed->mech_zero_q15 = mz_mech;
        out_seed->has_oen3 = false;
        uint32_t can_word = read_le_u32(base + LEGACY_S14_OFF_CAN_BITRATE);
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
        uint32_t oen_magic = read_le_u32(oen);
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
        if (crc_off != 0U && read_le_u32(oen + LEGACY_OEN_OFF_MOTOR_CRC) == stored_crc)
        {
            uint32_t oen_crc = MathFast_Crc32(oen, crc_off);
            if (oen_crc == read_le_u32(oen + crc_off))
            {
                float gear = read_le_f32(oen + LEGACY_OEN_OFF_GEAR);
                float phase = read_le_f32(oen + LEGACY_OEN_OFF_PHASE);
                float zero = read_le_f32(oen + LEGACY_OEN_OFF_ZERO);
                int32_t dir = (int32_t)read_le_u32(oen + LEGACY_OEN_OFF_DIR);
                uint32_t sts = read_le_u32(oen + LEGACY_OEN_OFF_STATUS);
                if (isfinite(gear) && gear >= 1.0f && isfinite(phase) && isfinite(zero) &&
                    (dir == 1 || dir == -1))
                {
                    out_calib->dual_phase_offset_rad = phase;
                    out_calib->joint_zero_rad = zero;
                    out_calib->output_direction = (int8_t)dir;
                    if (!hall_restored)
                    {
                        /* 现役 LinearHall_Init 默认系数与反向 atan2 约定 */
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
                    if (lut_len > 0U && read_le_u32(oen + LEGACY_OEN_OFF_LUT_STATUS) == 0x80U)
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
#endif /* CFG_ENABLE_LEGACY_S14 */

static bool load_factory_calib_xip(uint8_t axis,
                                   SensorCalibView *out_calib,
#if CFG_ENABLE_LEGACY_S14
                                   LegacyS14Seed *out_legacy_seed,
#else
                                   void *out_legacy_seed,
#endif
                                   bool *out_is_legacy)
{
    (void)axis;
    memset(out_calib, 0, sizeof(*out_calib));
    out_calib->direction = 1;
    out_calib->output_direction = 1;
    out_calib->hall_sin_amp = 1.0f;
    out_calib->hall_cos_amp = 1.0f;
#if CFG_ENABLE_LEGACY_S14
    if (out_legacy_seed != NULL)
    {
        memset(out_legacy_seed, 0, sizeof(*out_legacy_seed));
    }
#else
    (void)out_legacy_seed;
#endif
    if (out_is_legacy != NULL)
    {
        *out_is_legacy = false;
    }

    const McuFlashLayout *layout = Mcu_FlashGetLayout();
    const uint8_t *base = (const uint8_t *)Mcu_FlashXipPtr(layout->factory_page_addr);
    if (base == NULL || layout->factory_page_bytes < sizeof(FactoryCalibBlobHeader))
    {
        return false;
    }

    FactoryCalibBlobHeader hdr;
    memcpy(&hdr, base, sizeof(hdr));
    if (hdr.magic != FACTORY_CALIB_MAGIC || hdr.version != FACTORY_CALIB_VERSION)
    {
#if CFG_ENABLE_LEGACY_S14
        /* 自动降级识别现役 schema14 (+OEN3) 已标定产线表，保证老关节免重标即插即用 */
        bool legacy_ok =
            try_load_legacy_s14_xip(base, layout->factory_page_bytes, out_calib, out_legacy_seed);
        if (out_is_legacy != NULL)
        {
            *out_is_legacy = legacy_ok;
        }
        return legacy_ok;
#else
        return false;
#endif
    }
    size_t lut_bytes = ((size_t)hdr.rotor_lut_count + (size_t)hdr.output_lut_count +
                        (size_t)hdr.cogging_lut_count) *
                       sizeof(int16_t);
    size_t total_bytes = sizeof(FactoryCalibBlobHeader) + lut_bytes;
    if (total_bytes > layout->factory_page_bytes)
    {
        return false;
    }

    FactoryCalibBlobHeader zeroed = hdr;
    zeroed.crc32 = 0U;
    const uint8_t *lut_raw = base + sizeof(FactoryCalibBlobHeader);
    uint32_t crc = MathFast_Crc32Update(0xFFFFFFFFU, &zeroed, sizeof(zeroed));
    crc = MathFast_Crc32Update(crc, lut_raw, lut_bytes);
    if (~crc != hdr.crc32)
    {
        return false;
    }

    out_calib->elec_zero_q15 = hdr.elec_zero_q15;
    out_calib->direction = hdr.rotor_direction == -1 ? -1 : 1;
    out_calib->calib_flags = hdr.calib_flags;
    out_calib->lut_size = hdr.rotor_lut_count;
    out_calib->rotor_lut_q15_xip = hdr.rotor_lut_count > 0U ? (const int16_t *)lut_raw : NULL;
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    out_calib->hall_sin_offset = hdr.hall_sin_offset;
    out_calib->hall_cos_offset = hdr.hall_cos_offset;
    out_calib->hall_sin_amp = hdr.hall_sin_amp > 1e-3f ? hdr.hall_sin_amp : 1.0f;
    out_calib->hall_cos_amp = hdr.hall_cos_amp > 1e-3f ? hdr.hall_cos_amp : 1.0f;
    out_calib->output_lut_size = hdr.output_lut_count;
    out_calib->output_lut_q15_xip =
        hdr.output_lut_count > 0U
            ? (const int16_t *)(lut_raw + (size_t)hdr.rotor_lut_count * sizeof(int16_t))
            : NULL;
    out_calib->dual_phase_offset_rad = hdr.dual_phase_offset_rad;
#endif
    out_calib->cogging_lut_size = hdr.cogging_lut_count;
    out_calib->cogging_lut_ma_xip =
        hdr.cogging_lut_count > 0U
            ? (const int16_t *)(lut_raw +
                                ((size_t)hdr.rotor_lut_count + (size_t)hdr.output_lut_count) *
                                    sizeof(int16_t))
            : NULL;
    out_calib->joint_zero_rad = hdr.joint_zero_rad;
    out_calib->output_direction = hdr.output_direction == -1 ? -1 : 1;
    return true;
}

size_t ParamStore_Count(void)
{
    return sizeof(s_param_table) / sizeof(s_param_table[0]);
}

const ParamMeta *ParamStore_MetaAt(size_t index)
{
    return index < ParamStore_Count() ? &s_param_table[index] : NULL;
}

const ParamMeta *ParamStore_FindMeta(uint16_t param_id)
{
    size_t low = 0U;
    size_t high = ParamStore_Count();
    while (low < high)
    {
        size_t mid = low + ((high - low) >> 1U);
        if (s_param_table[mid].id < param_id)
        {
            low = mid + 1U;
        }
        else if (s_param_table[mid].id > param_id)
        {
            high = mid;
        }
        else
        {
            return &s_param_table[mid];
        }
    }
    return NULL;
}

PlatformStatus ParamStore_ExportModels(const ParamStoreContext *store,
                                       const BoardSpec *board,
                                       MotorConfig *out_cfg,
                                       LoadModel *out_load)
{
    if (store == NULL || board == NULL || out_cfg == NULL || out_load == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    const UserParamRam *r = &store->ram;

    /* 1. 导出 [维5] 独立负载与传动模型 */
    LoadModel_InitDefault(out_load);
    out_load->transmission.motion_kind = (LoadMotionKind)r->load_motion_kind;
    out_load->transmission.trans_ratio_rad_per_unit = r->load_trans_ratio;
    out_load->transmission.drive_efficiency = r->load_drive_efficiency;
    out_load->transmission.backdrive_efficiency = r->load_backdrive_efficiency;
    out_load->transmission.output_direction = (int8_t)r->load_output_direction;

    out_load->dynamics.inertia_eq = r->load_inertia_eq;
    out_load->dynamics.viscous_damping = r->load_viscous_damping;
    out_load->dynamics.coulomb_friction = r->load_coulomb_friction;
    out_load->dynamics.friction_vel_smooth = r->load_friction_smooth_vel;
    out_load->dynamics.static_bias_effort = r->load_static_bias_effort;
    out_load->dynamics.gravity_amp_effort = r->load_gravity_amp_effort;
    out_load->dynamics.gravity_zero_phase = r->load_gravity_zero_phase;

    out_load->notch[0].enabled = (r->load_notch0_freq_hz > 1.0f);
    out_load->notch[0].center_freq_hz = r->load_notch0_freq_hz;
    out_load->notch[0].quality_factor = r->load_notch0_q;
    out_load->notch[0].notch_depth = 0.0f;

    out_load->notch[1].enabled = (r->load_notch1_freq_hz > 1.0f);
    out_load->notch[1].center_freq_hz = r->load_notch1_freq_hz;
    out_load->notch[1].quality_factor = r->load_notch1_q;
    out_load->notch[1].notch_depth = 0.0f;

    out_load->iq_lpf.enabled = (r->load_iq_lpf_hz > 1.0f);
    out_load->iq_lpf.center_freq_hz = r->load_iq_lpf_hz;
    out_load->iq_lpf.quality_factor = 0.70710678f;

    out_load->protection.dob_bandwidth_hz = r->load_dob_bandwidth_hz;
    out_load->protection.dob_comp_gain = r->load_dob_comp_gain;
    out_load->protection.max_output_effort = r->load_max_output_effort;
    out_load->protection.collision_effort_thr = r->load_collision_effort_thr;
    out_load->protection.collision_hold_ms = (uint16_t)r->load_collision_hold_ms;
    out_load->protection.stall_effort_thr = r->load_stall_effort_thr;
    out_load->protection.stall_vel_thr = r->load_stall_vel_thr;
    out_load->protection.stall_hold_ms = (uint16_t)r->load_stall_hold_ms;

    PlatformStatus load_st = LoadModel_Validate(out_load);
    if (load_st != PLAT_OK)
    {
        return load_st;
    }

    /* 2. 导出 [维3] 电机本体模型（电磁 + 热 + 整定 + 应用包络） */
    memset(out_cfg, 0, sizeof(*out_cfg));
    out_cfg->electrical.pole_pairs = (uint8_t)r->motor_pole_pairs;
    out_cfg->electrical.rs_ohm = r->motor_rs_ohm;
    out_cfg->electrical.ld_h = r->motor_ld_h;
    out_cfg->electrical.lq_h = r->motor_lq_h;
    out_cfg->electrical.flux_wb = r->motor_flux_wb;

    out_cfg->thermal.rated_current_a = r->rated_current_a;
    out_cfg->thermal.peak_current_a = r->peak_current_a;
    out_cfg->thermal.thermal_tau_s = r->thermal_tau_s;
    out_cfg->thermal.motor_temp_warn_c = r->motor_temp_warn_c;
    out_cfg->thermal.motor_temp_fault_c = r->motor_temp_fault_c;

    out_cfg->tuning.current_bandwidth_hz = r->current_bandwidth_hz;
    out_cfg->tuning.id_kp = r->id_kp;
    out_cfg->tuning.id_ki = r->id_ki;
    out_cfg->tuning.iq_kp = r->iq_kp;
    out_cfg->tuning.iq_ki = r->iq_ki;
    out_cfg->tuning.speed_kp = r->speed_kp;
    out_cfg->tuning.speed_ki = r->speed_ki;
    out_cfg->tuning.speed_bandwidth_hz = r->speed_bandwidth_hz;
    out_cfg->tuning.pos_kp = r->pos_kp;
    out_cfg->tuning.pos_kd = r->pos_kd;
    out_cfg->tuning.mit_kp_max = r->mit_kp_max;
    out_cfg->tuning.mit_kd_max = r->mit_kd_max;
    out_cfg->tuning.mit_effort_max = r->mit_effort_max;
    out_cfg->tuning.observer_gamma = r->observer_gamma;
    out_cfg->tuning.cogging_comp_gain = r->cogging_comp_gain;
    out_cfg->tuning.deadtime_comp_gain = r->deadtime_comp_gain;
    out_cfg->tuning.fw_max_id_a = r->fw_max_id_a;
    out_cfg->tuning.overmod_max_ratio = r->overmod_max_ratio;
    out_cfg->tuning.sensorless_align_current_a = fminf(2.0f, r->current_limit_a);
    out_cfg->tuning.sensorless_open_current_a = fminf(1.5f, r->current_limit_a);
    out_cfg->tuning.sensorless_handoff_speed_rad_s = 12.0f;

    out_cfg->limits.pos_limit_enabled = (r->pos_limit_enabled != 0U);
    out_cfg->limits.pos_min = r->pos_min;
    out_cfg->limits.pos_max = r->pos_max;
    out_cfg->limits.max_speed = r->max_speed;
    out_cfg->limits.max_accel = r->max_accel;
    out_cfg->limits.max_jerk = r->max_jerk;
    out_cfg->limits.current_limit_a = r->current_limit_a;
    out_cfg->limits.calib_current_a = r->calib_current_a;

    /* 3. 基于 ID_LOAD 辨识惯量 J_eq 与阻尼 B 的外环速度/位置一键极点配置自整定 */
    if (isfinite(out_cfg->tuning.speed_bandwidth_hz) && out_cfg->tuning.speed_bandwidth_hz > 0.0f &&
        isfinite(out_load->dynamics.inertia_eq) && out_load->dynamics.inertia_eq > 1e-6f)
    {
        const float zeta = 0.85f; /* 微过阻尼二阶极点，兼顾高抗扰刚度与近零超调 */
        float w_v = PLAT_TWO_PI * out_cfg->tuning.speed_bandwidth_hz;
        float j_eq = out_load->dynamics.inertia_eq;
        float b_visc = out_load->dynamics.viscous_damping;
        float kp_raw = 2.0f * zeta * w_v * j_eq - b_visc;
        out_cfg->tuning.speed_kp = fmaxf(kp_raw, 0.25f * w_v * j_eq);
        out_cfg->tuning.speed_ki = w_v * w_v * j_eq;
        if (out_cfg->tuning.pos_kp <= 0.0f)
        {
            out_cfg->tuning.pos_kp = 0.25f * w_v;
        }
    }

    /* 4. 计算减速机/结构极限出力折算到电机侧的最大相电流，执行 Board × Motor × Load 三重硬钳位 */
    float kt_est = 1.5f * (float)r->motor_pole_pairs * r->motor_flux_wb;
    float max_load_tau_nm = LoadModel_MaxMotorTorqueNm(out_load);
    float max_load_motor_i_a =
        (isfinite(max_load_tau_nm) && kt_est > 1e-6f) ? (max_load_tau_nm / kt_est) : INFINITY;

    return MotorModel_ResolveAndClamp(out_cfg, board->abs_max_phase_current_a, max_load_motor_i_a);
}

#if CFG_ENABLE_LEGACY_S14
static float pick_s14_min(const uint8_t *base, uint16_t oa, uint16_t ob, float gear)
{
    float a = read_le_f32(base + oa);
    float b = read_le_f32(base + ob);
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
    uint16_t s14_off; /* bit15=1 表示乘以 gain_scale (Kt * G^2) */
    uint16_t ram_off;
    float lo;
    float hi;
} LegacyFloatRule;

/* 统一将现役 schema14 (+OEN3) 电磁模型、定制限流与外环整定折算到 5D 输出轴参数空间 */
static void apply_legacy_seed(UserParamRam *ram,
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
        float v = read_le_f32(base + off);
        if ((s_rules[i].s14_off & 0x8000U) != 0U)
        {
            /* 与 proto_yg_ext 现役 ID 16/17 归一化分母 Kt * G^2 * I_lim 严格一致 */
            float i_lim = ram->current_limit_a > 0.1f ? ram->current_limit_a : 1.0f;
            v *= 1.5f * (float)ram->motor_pole_pairs * ram->motor_flux_wb * gear * gear * i_lim;
        }
        if (v >= s_rules[i].lo && v <= s_rules[i].hi)
        {
            memcpy(ram_bytes + s_rules[i].ram_off, &v, sizeof(v));
        }
    }
    float pkp = read_le_f32(base + LEGACY_S14_OFF_POS_KP);
    if (pkp > 0.0f && pkp <= 500.0f)
    {
        ram->pos_kp = pkp;
        float pkd = read_le_f32(base + LEGACY_S14_OFF_POS_KD);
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
#endif /* CFG_ENABLE_LEGACY_S14 */

PlatformStatus ParamStore_LoadAll(ParamStoreContext *store,
                                  uint8_t axis,
                                  const BoardSpec *board,
                                  MotorPresetApplyFn preset_fn,
                                  MotorConfig *out_cfg,
                                  LoadModel *out_load,
                                  SensorCalibView *out_calib)
{
    if (store == NULL || board == NULL || out_cfg == NULL || out_load == NULL || out_calib == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    memset(store, 0, sizeof(*store));

    apply_platform_defaults(&store->ram);
    if (preset_fn != NULL)
    {
        (void)preset_fn(store->ram.motor_preset_id, &store->ram);
    }

#if CFG_ENABLE_LEGACY_S14
    LegacyS14Seed legacy_seed;
    store->factory_calib_valid =
        load_factory_calib_xip(axis, out_calib, &legacy_seed, &store->legacy_calib_loaded);

    /* 若检测到现役已标定 schema14 记录，先按其节点与电机模型初始化（Page B 若已存新参数仍优先覆盖） */
    if (store->legacy_calib_loaded && legacy_seed.valid)
    {
        apply_legacy_seed(&store->ram, preset_fn, &legacy_seed, out_calib);
        store->legacy_mech_zero_q15 = legacy_seed.mech_zero_q15;
        store->legacy_oen3_valid = legacy_seed.has_oen3;
    }
#else
    store->factory_calib_valid =
        load_factory_calib_xip(axis, out_calib, NULL, &store->legacy_calib_loaded);
#endif

    const McuFlashLayout *layout = Mcu_FlashGetLayout();
    UserParamPageHeader hdr_a;
    UserParamPageHeader hdr_b;
    const ParamKvRecord *rec_a = NULL;
    const ParamKvRecord *rec_b = NULL;
    bool ok_a =
        validate_user_page(layout->user_page_a_addr, layout->user_page_bytes, &hdr_a, &rec_a);
    bool ok_b =
        validate_user_page(layout->user_page_b_addr, layout->user_page_bytes, &hdr_b, &rec_b);

    const UserParamPageHeader *chosen_hdr = NULL;
    const ParamKvRecord *chosen_rec = NULL;
    uint32_t chosen_addr = 0U;
    if (ok_a && (!ok_b || hdr_a.sequence >= hdr_b.sequence))
    {
        chosen_hdr = &hdr_a;
        chosen_rec = rec_a;
        chosen_addr = layout->user_page_a_addr;
    }
    else if (ok_b)
    {
        chosen_hdr = &hdr_b;
        chosen_rec = rec_b;
        chosen_addr = layout->user_page_b_addr;
    }

    if (chosen_hdr != NULL)
    {
        store->loaded_from_flash = true;
        store->active_page_addr = chosen_addr;
        store->active_sequence = chosen_hdr->sequence;

        for (uint16_t i = 0U; i < chosen_hdr->record_count; ++i)
        {
            if (chosen_rec[i].id == 0x0104U && preset_fn != NULL)
            {
                (void)preset_fn(chosen_rec[i].raw_bits, &store->ram);
                break;
            }
        }
        for (uint16_t i = 0U; i < chosen_hdr->record_count; ++i)
        {
            const ParamMeta *meta = ParamStore_FindMeta(chosen_rec[i].id);
            if (meta == NULL || meta->type != chosen_rec[i].type)
            {
                continue;
            }
            uint32_t bits = chosen_rec[i].raw_bits;
            if (validate_value(meta, board, &bits))
            {
                write_field_bits(&store->ram, meta, bits);
            }
        }
    }

    if (fabsf(store->ram.joint_zero_offset_rad) > 1e-6f)
    {
        out_calib->joint_zero_rad =
            MathFast_Wrap2Pi(out_calib->joint_zero_rad + store->ram.joint_zero_offset_rad);
        out_calib->calib_flags |= SENSOR_CALIB_FLAG_JOINT_ZERO;
    }

    store->ram_revision = 1U;
    store->saved_revision = (store->loaded_from_flash || store->legacy_calib_loaded) ? 1U : 0U;
    store->last_save_failed = false;

    return ParamStore_ExportModels(store, board, out_cfg, out_load);
}

PlatformStatus ParamStore_Read(const ParamStoreContext *store,
                               uint16_t param_id,
                               ParamType *out_type,
                               uint32_t *out_raw_bits)
{
    if (store == NULL || out_type == NULL || out_raw_bits == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    const ParamMeta *meta = ParamStore_FindMeta(param_id);
    if (meta == NULL)
    {
        return PLAT_ERR_UNSUPPORTED;
    }
    *out_type = (ParamType)meta->type;
    *out_raw_bits = read_field_bits(&store->ram, meta);
    return PLAT_OK;
}

PlatformStatus ParamStore_Write(ParamStoreContext *store,
                                const BoardSpec *board,
                                uint16_t param_id,
                                ParamType type,
                                uint32_t raw_bits,
                                AxisState current_state,
                                bool *out_needs_recompute)
{
    if (store == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    const ParamMeta *meta = ParamStore_FindMeta(param_id);
    if (meta == NULL)
    {
        return PLAT_ERR_UNSUPPORTED;
    }
    if (meta->perm == PARAM_PERM_RO)
    {
        return PLAT_ERR_DENIED_STATE;
    }
    if (meta->perm == PARAM_PERM_RW_IDLE && current_state != AXIS_STATE_OFF &&
        current_state != AXIS_STATE_FAULT)
    {
        return PLAT_ERR_DENIED_STATE;
    }
    if ((uint8_t)type != meta->type)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    uint32_t prev_bits = read_field_bits(&store->ram, meta);
    uint32_t checked_bits = raw_bits;
    if (!validate_value(meta, board, &checked_bits))
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }
    if (checked_bits != prev_bits)
    {
        write_field_bits(&store->ram, meta, checked_bits);
        if (store->ram_revision < 0xFFFFFFFFU)
        {
            store->ram_revision++;
        }
    }
    if (out_needs_recompute != NULL)
    {
        *out_needs_recompute = (meta->flags & PARAM_FLAG_RECOMPUTE_DERIVED) != 0U;
    }
    return PLAT_OK;
}

PlatformStatus ParamStore_SaveUser(ParamStoreContext *store, uint8_t axis)
{
    (void)axis;
    if (store == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    const McuFlashLayout *layout = Mcu_FlashGetLayout();
    uint32_t target_addr = (store->active_page_addr == layout->user_page_a_addr)
                               ? layout->user_page_b_addr
                               : layout->user_page_a_addr;
    size_t count = ParamStore_Count();
    size_t total_bytes = sizeof(UserParamPageHeader) + count * sizeof(ParamKvRecord);
    if (total_bytes > layout->user_page_bytes || count > 128U)
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }

    struct
    {
        UserParamPageHeader hdr;
        ParamKvRecord records[128];
    } page_buf;
    memset(&page_buf, 0, sizeof(page_buf));

    for (size_t i = 0U; i < count; ++i)
    {
        const ParamMeta *meta = &s_param_table[i];
        page_buf.records[i].id = meta->id;
        page_buf.records[i].type = meta->type;
        page_buf.records[i].flags = 0U;
        page_buf.records[i].raw_bits = read_field_bits(&store->ram, meta);
    }

    page_buf.hdr.magic = USER_PAGE_MAGIC;
    page_buf.hdr.sequence = store->active_sequence + 1U;
    page_buf.hdr.record_count = (uint16_t)count;
    page_buf.hdr.crc32 = compute_user_page_crc(&page_buf.hdr, page_buf.records);

    PlatformStatus st = Mcu_FlashErasePage(target_addr);
    if (st != PLAT_OK)
    {
        store->saved_revision = 0U;
        store->last_save_failed = true;
        return st;
    }
    st = Mcu_FlashWrite(target_addr, &page_buf, total_bytes);
    if (st != PLAT_OK)
    {
        store->saved_revision = 0U;
        store->last_save_failed = true;
        return st;
    }

    UserParamPageHeader verify_hdr;
    const ParamKvRecord *verify_rec = NULL;
    if (!validate_user_page(target_addr, layout->user_page_bytes, &verify_hdr, &verify_rec))
    {
        store->saved_revision = 0U;
        store->last_save_failed = true;
        return PLAT_ERR_CRC;
    }
    store->active_page_addr = target_addr;
    store->active_sequence = verify_hdr.sequence;
    store->loaded_from_flash = true;
    store->saved_revision = store->ram_revision;
    store->last_save_failed = false;
    return PLAT_OK;
}

PlatformStatus ParamStore_RestoreDefaults(ParamStoreContext *store,
                                          const BoardSpec *board,
                                          MotorPresetApplyFn preset_fn,
                                          MotorConfig *out_cfg,
                                          LoadModel *out_load)
{
    if (store == NULL || board == NULL || out_cfg == NULL || out_load == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    uint32_t preserved_node = store->ram.can_node_id;
    uint32_t preserved_preset = store->ram.motor_preset_id;
    apply_platform_defaults(&store->ram);
    store->ram.can_node_id = preserved_node;
    store->ram.motor_preset_id = preserved_preset;
    if (preset_fn != NULL)
    {
        (void)preset_fn(preserved_preset, &store->ram);
    }
    if (store->ram_revision < 0xFFFFFFFFU)
    {
        store->ram_revision++;
    }
    return ParamStore_ExportModels(store, board, out_cfg, out_load);
}

PlatformStatus ParamStore_SaveFactoryCalib(ParamStoreContext *store,
                                           uint8_t axis,
                                           const void *blob,
                                           size_t blob_bytes,
                                           SensorCalibView *out_calib)
{
    if (store == NULL || blob == NULL || out_calib == NULL ||
        blob_bytes < sizeof(FactoryCalibBlobHeader))
    {
        return PLAT_ERR_INVALID_ARG;
    }
    const McuFlashLayout *layout = Mcu_FlashGetLayout();
    if (blob_bytes > layout->factory_page_bytes)
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }
    PlatformStatus st = Mcu_FlashErasePage(layout->factory_page_addr);
    if (st != PLAT_OK)
    {
        return st;
    }
    st = Mcu_FlashWrite(layout->factory_page_addr, blob, blob_bytes);
    if (st != PLAT_OK)
    {
        return st;
    }
    store->factory_calib_valid =
        load_factory_calib_xip(axis, out_calib, NULL, &store->legacy_calib_loaded);
    store->legacy_oen3_valid = false;
    return store->factory_calib_valid ? PLAT_OK : PLAT_ERR_CRC;
}

PlatformStatus ParamStore_ReadSaved(const ParamStoreContext *store,
                                    MotorPresetApplyFn preset_fn,
                                    uint16_t param_id,
                                    ParamType *out_type,
                                    uint32_t *out_raw_bits)
{
    if (store == NULL || out_type == NULL || out_raw_bits == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    const ParamMeta *meta = ParamStore_FindMeta(param_id);
    if (meta == NULL)
    {
        return PLAT_ERR_UNSUPPORTED;
    }
    const McuFlashLayout *layout = Mcu_FlashGetLayout();
    UserParamPageHeader hdr_a;
    UserParamPageHeader hdr_b;
    const ParamKvRecord *rec_a = NULL;
    const ParamKvRecord *rec_b = NULL;
    bool ok_a =
        validate_user_page(layout->user_page_a_addr, layout->user_page_bytes, &hdr_a, &rec_a);
    bool ok_b =
        validate_user_page(layout->user_page_b_addr, layout->user_page_bytes, &hdr_b, &rec_b);

    const UserParamPageHeader *chosen_hdr = NULL;
    const ParamKvRecord *chosen_rec = NULL;
    if (ok_a && (!ok_b || hdr_a.sequence >= hdr_b.sequence))
    {
        chosen_hdr = &hdr_a;
        chosen_rec = rec_a;
    }
    else if (ok_b)
    {
        chosen_hdr = &hdr_b;
        chosen_rec = rec_b;
    }

    if (chosen_hdr != NULL)
    {
        for (uint16_t i = 0U; i < chosen_hdr->record_count; ++i)
        {
            if (chosen_rec[i].id == param_id && chosen_rec[i].type == meta->type)
            {
                *out_type = (ParamType)meta->type;
                *out_raw_bits = chosen_rec[i].raw_bits;
                return PLAT_OK;
            }
        }
        *out_type = (ParamType)meta->type;
        *out_raw_bits = scalar_to_bits(meta->default_val);
        return PLAT_OK;
    }

    /* 尚未写过 Page B 但存在有效现役 schema14 产线记录：从 Page A XIP + 预设重构真实落盘值，绝不回传未保存 RAM */
#if CFG_ENABLE_LEGACY_S14
    if (!store->legacy_calib_loaded)
    {
        return PLAT_ERR_IO;
    }
    const uint8_t *base = (const uint8_t *)Mcu_FlashXipPtr(layout->factory_page_addr);
    if (base == NULL)
    {
        return PLAT_ERR_IO;
    }
    SensorCalibView dummy_calib;
    LegacyS14Seed seed;
    memset(&dummy_calib, 0, sizeof(dummy_calib));
    memset(&seed, 0, sizeof(seed));
    if (!try_load_legacy_s14_xip(base, layout->factory_page_bytes, &dummy_calib, &seed))
    {
        return PLAT_ERR_IO;
    }
    UserParamRam tmp;
    apply_platform_defaults(&tmp);
    apply_legacy_seed(&tmp, preset_fn, &seed, &dummy_calib);
    *out_type = (ParamType)meta->type;
    *out_raw_bits = read_field_bits(&tmp, meta);
    return PLAT_OK;
#else
    (void)preset_fn;
    return PLAT_ERR_IO;
#endif
}

bool ParamStore_ComputeCoordinateCrc(const ParamStoreContext *store,
                                     const SensorCalibView *calib,
                                     bool saved_only,
                                     uint32_t *out_crc)
{
    if (store == NULL || calib == NULL || out_crc == NULL)
    {
        return false;
    }
#if CFG_ENABLE_LEGACY_S14
    const McuFlashLayout *layout = Mcu_FlashGetLayout();
    const uint8_t *base = (const uint8_t *)Mcu_FlashXipPtr(layout->factory_page_addr);

    if (store->legacy_calib_loaded && base != NULL)
    {
        /* 严格对齐现役 Param_CoordinateCrc (schema14 + OEN3 ISO-HDLC CRC32 串接顺序) */
        if (store->legacy_oen3_valid && layout->factory_page_bytes >= LEGACY_OEN3_TOTAL_BYTES)
        {
            uint32_t crc = 0xFFFFFFFFU;
            crc = MathFast_Crc32Update(crc, base + LEGACY_S14_OFF_PP, 4U);
            crc = MathFast_Crc32Update(
                crc, base + LEGACY_S14_OFF_ELEC_ZERO, (LEGACY_S14_OFF_ROTOR_LUT + 2048U) - LEGACY_S14_OFF_ELEC_ZERO);
            crc = MathFast_Crc32Update(crc, base + LEGACY_S14_OFF_HALL_SIN_OFF, 20U);
            const uint8_t *oen = base + LEGACY_OEN_OFF_BASE;
            crc = MathFast_Crc32Update(crc, oen, 4U); /* output.magic */
            uint8_t oen_params[20];
            memcpy(oen_params, oen + LEGACY_OEN_OFF_GEAR, 20U);
            if (!saved_only && fabsf(store->ram.joint_zero_offset_rad) > 1e-6f)
            {
                float active_zero = calib->joint_zero_rad;
                memcpy(oen_params + 8U, &active_zero, 4U);
                uint32_t sts = read_le_u32(oen_params + 16U) | 0x100U;
                memcpy(oen_params + 16U, &sts, 4U);
            }
            crc = MathFast_Crc32Update(crc, oen_params, 20U);
            crc = MathFast_Crc32Update(crc, oen + LEGACY_OEN_OFF_LUT_STATUS, 4U + 2048U);
            *out_crc = ~crc;
            return true;
        }
        if (saved_only && layout->factory_page_bytes >= LEGACY_OEN3_TOTAL_BYTES)
        {
            uint32_t oen_magic = read_le_u32(base + LEGACY_OEN_OFF_BASE);
            if (oen_magic == LEGACY_OEN1_MAGIC || oen_magic == LEGACY_OEN2_MAGIC)
            {
                return false; /* 现役契约：旧 OEN1/OEN2 未升 OEN3 前，保存指纹读回返回失败 */
            }
        }
        uint32_t crc = 0xFFFFFFFFU;
        crc = MathFast_Crc32Update(crc, base + LEGACY_S14_OFF_PP, 4U);
        crc = MathFast_Crc32Update(
            crc, base + LEGACY_S14_OFF_ELEC_ZERO, (LEGACY_S14_OFF_ROTOR_LUT + 2048U) - LEGACY_S14_OFF_ELEC_ZERO);
        crc = MathFast_Crc32Update(crc, base + LEGACY_S14_OFF_HALL_SIN_OFF, 20U);
        if (!saved_only && fabsf(store->ram.joint_zero_offset_rad) > 1e-6f)
        {
            float z = calib->joint_zero_rad;
            crc = MathFast_Crc32Update(crc, &z, 4U);
        }
        *out_crc = ~crc;
        return true;
    }
#endif

    if (!store->factory_calib_valid)
    {
        return false;
    }
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t pp = store->ram.motor_pole_pairs;
    float zero_v =
        saved_only ? MathFast_Wrap2Pi(calib->joint_zero_rad - store->ram.joint_zero_offset_rad)
                   : calib->joint_zero_rad;
    crc = MathFast_Crc32Update(crc, &pp, 4U);
    crc = MathFast_Crc32Update(crc, &calib->elec_zero_q15, 2U);
    crc = MathFast_Crc32Update(crc, &calib->direction, 1U);
    crc = MathFast_Crc32Update(crc, &calib->output_direction, 1U);
    crc = MathFast_Crc32Update(crc, &calib->dual_phase_offset_rad, 4U);
    crc = MathFast_Crc32Update(crc, &zero_v, 4U);
    if (calib->rotor_lut_q15_xip != NULL && calib->lut_size > 0U)
    {
        crc = MathFast_Crc32Update(crc, calib->rotor_lut_q15_xip, (size_t)calib->lut_size * 2U);
    }
    if (calib->output_lut_q15_xip != NULL && calib->output_lut_size > 0U)
    {
        crc = MathFast_Crc32Update(
            crc, calib->output_lut_q15_xip, (size_t)calib->output_lut_size * 2U);
    }
    *out_crc = ~crc;
    return true;
}
