#include "param_store.h"
#include "board_spec.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* 辅助宏：把 params.def 里的类型枚举映射到 ParamScalar 联合体初始化器 */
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
        if (meta->id == 0x0302U && val.i32 != 1 && val.i32 != -1)
        {
            return false;
        }
        return val.i32 >= meta->min_val.i32 && val.i32 <= meta->max_val.i32;
    }
    if (!isfinite(val.f32) || val.f32 < meta->min_val.f32 || val.f32 > meta->max_val.f32)
    {
        return false;
    }
    /* 板级硬件安全硬钳位：任何相电流参数绝不突破 BoardSpec 天花板 */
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
    /* 分段校验：先拷贝页头+KV 或依次计算；本平台单页记录 <= 64 条，栈上安全计算 */
    uint32_t crc = 0xFFFFFFFFU;
    const uint8_t *p = (const uint8_t *)&zeroed;
    for (size_t i = 0U; i < sizeof(zeroed); ++i)
    {
        crc ^= p[i];
        for (uint8_t b = 0U; b < 8U; ++b)
        {
            crc = (crc >> 1U) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    const uint8_t *r = (const uint8_t *)records;
    size_t r_bytes = (size_t)hdr->record_count * sizeof(ParamKvRecord);
    for (size_t i = 0U; i < r_bytes; ++i)
    {
        crc ^= r[i];
        for (uint8_t b = 0U; b < 8U; ++b)
        {
            crc = (crc >> 1U) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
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

static bool load_factory_calib_xip(uint8_t axis, SensorCalibView *out_calib)
{
    (void)axis;
    memset(out_calib, 0, sizeof(*out_calib));
    out_calib->direction = 1;
    out_calib->output_direction = 1;
    out_calib->hall_sin_amp = 1.0f;
    out_calib->hall_cos_amp = 1.0f;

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
        return false;
    }
    size_t lut_bytes =
        ((size_t)hdr.rotor_lut_count + (size_t)hdr.output_lut_count) * sizeof(int16_t);
    size_t total_bytes = sizeof(FactoryCalibBlobHeader) + lut_bytes;
    if (total_bytes > layout->factory_page_bytes)
    {
        return false;
    }

    /* 校验整块标定区 CRC32（头内 crc32 字段置零） */
    FactoryCalibBlobHeader zeroed = hdr;
    zeroed.crc32 = 0U;
    uint32_t crc = 0xFFFFFFFFU;
    const uint8_t *p = (const uint8_t *)&zeroed;
    for (size_t i = 0U; i < sizeof(zeroed); ++i)
    {
        crc ^= p[i];
        for (uint8_t b = 0U; b < 8U; ++b)
        {
            crc = (crc >> 1U) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    const uint8_t *lut_raw = base + sizeof(FactoryCalibBlobHeader);
    for (size_t i = 0U; i < lut_bytes; ++i)
    {
        crc ^= lut_raw[i];
        for (uint8_t b = 0U; b < 8U; ++b)
        {
            crc = (crc >> 1U) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    if (~crc != hdr.crc32)
    {
        return false;
    }

    /* 绑定 Flash XIP 只读指针（0 字节 RAM 拷贝！） */
    out_calib->elec_zero_q15 = hdr.elec_zero_q15;
    out_calib->direction = hdr.rotor_direction == -1 ? -1 : 1;
    out_calib->calib_flags = hdr.calib_flags;
    out_calib->lut_size = hdr.rotor_lut_count;
    out_calib->rotor_lut_q15_xip = hdr.rotor_lut_count > 0U ? (const int16_t *)lut_raw : NULL;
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

PlatformStatus ParamStore_ExportMotorConfig(const ParamStoreContext *store,
                                            const BoardSpec *board,
                                            MotorConfig *out_cfg)
{
    if (store == NULL || board == NULL || out_cfg == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    const UserParamRam *r = &store->ram;
    memset(out_cfg, 0, sizeof(*out_cfg));

    out_cfg->electrical.pole_pairs = (uint8_t)r->motor_pole_pairs;
    out_cfg->electrical.rs_ohm = r->motor_rs_ohm;
    out_cfg->electrical.ld_h = r->motor_ld_h;
    out_cfg->electrical.lq_h = r->motor_lq_h;
    out_cfg->electrical.flux_wb = r->motor_flux_wb;

    out_cfg->mechanics.gear_ratio = r->gear_ratio;
    out_cfg->mechanics.output_direction = (int8_t)r->output_direction;
    out_cfg->mechanics.rated_current_a = r->rated_current_a;
    out_cfg->mechanics.peak_current_a = r->peak_current_a;
    out_cfg->mechanics.thermal_tau_s = r->thermal_tau_s;
    out_cfg->mechanics.motor_temp_warn_c = r->motor_temp_warn_c;
    out_cfg->mechanics.motor_temp_fault_c = r->motor_temp_fault_c;

    out_cfg->tuning.current_bandwidth_hz = r->current_bandwidth_hz;
    out_cfg->tuning.id_kp = r->id_kp;
    out_cfg->tuning.id_ki = r->id_ki;
    out_cfg->tuning.iq_kp = r->iq_kp;
    out_cfg->tuning.iq_ki = r->iq_ki;
    out_cfg->tuning.speed_kp = r->speed_kp;
    out_cfg->tuning.speed_ki = r->speed_ki;
    out_cfg->tuning.speed_ff_gain_a_per_rad_s2 = r->speed_ff_gain;
    out_cfg->tuning.pos_kp = r->pos_kp;
    out_cfg->tuning.pos_kd = r->pos_kd;
    out_cfg->tuning.mit_kp_max = r->mit_kp_max;
    out_cfg->tuning.mit_kd_max = r->mit_kd_max;
    out_cfg->tuning.mit_tau_max_nm = r->mit_tau_max_nm;
    out_cfg->tuning.observer_gamma = r->observer_gamma;
    out_cfg->tuning.sensorless_align_current_a = fminf(2.0f, r->current_limit_a);
    out_cfg->tuning.sensorless_open_current_a = fminf(1.5f, r->current_limit_a);
    out_cfg->tuning.sensorless_handoff_speed_rad_s = 12.0f;

    out_cfg->limits.pos_limit_enabled = (r->pos_limit_enabled != 0U);
    out_cfg->limits.pos_min_rad = r->pos_min_rad;
    out_cfg->limits.pos_max_rad = r->pos_max_rad;
    out_cfg->limits.max_speed_rad_s = r->max_speed_rad_s;
    out_cfg->limits.max_accel_rad_s2 = r->max_accel_rad_s2;
    out_cfg->limits.max_jerk_rad_s3 = r->max_jerk_rad_s3;
    out_cfg->limits.current_limit_a = r->current_limit_a;

    return MotorModel_ResolveAndClamp(out_cfg, board->abs_max_phase_current_a);
}

PlatformStatus ParamStore_LoadAll(ParamStoreContext *store,
                                  uint8_t axis,
                                  const BoardSpec *board,
                                  MotorPresetApplyFn preset_fn,
                                  MotorConfig *out_cfg,
                                  SensorCalibView *out_calib)
{
    if (store == NULL || board == NULL || out_cfg == NULL || out_calib == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    memset(store, 0, sizeof(*store));

    /* Level 1: 平台兜底安全默认值 */
    apply_platform_defaults(&store->ram);

    /* Level 2: 产品预设（若提供默认模板 0） */
    if (preset_fn != NULL)
    {
        (void)preset_fn(store->ram.motor_preset_id, &store->ram);
    }

    /* Level 3a: Page A 出厂标定区（Flash XIP 原地只读） */
    store->factory_calib_valid = load_factory_calib_xip(axis, out_calib);

    /* Level 3b: Page B1/B2 用户 TLV 双页挑选有效且 sequence 更大的一页 */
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

        /* 先识别 preset_id（如有），再按 TLV 逐项覆盖，未知/废弃 ID 自动忽略 */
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
                continue; /* 废弃或旧版本不兼容条目静默跳过 */
            }
            uint32_t bits = chosen_rec[i].raw_bits;
            if (validate_value(meta, board, &bits))
            {
                write_field_bits(&store->ram, meta, bits);
            }
        }
    }

    /* Level 4 硬安检门：全量导出并经板级安全硬钳位 */
    return ParamStore_ExportMotorConfig(store, board, out_cfg);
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
    uint32_t checked_bits = raw_bits;
    if (!validate_value(meta, board, &checked_bits))
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }
    write_field_bits(&store->ram, meta, checked_bits);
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
    /* A/B 双页交替：始终擦写非当前活动页，任意时刻断电仍保留上一份完整 CRC 页 */
    uint32_t target_addr = (store->active_page_addr == layout->user_page_a_addr)
                               ? layout->user_page_b_addr
                               : layout->user_page_a_addr;
    size_t count = ParamStore_Count();
    size_t total_bytes = sizeof(UserParamPageHeader) + count * sizeof(ParamKvRecord);
    if (total_bytes > layout->user_page_bytes || count > 64U)
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }

    struct
    {
        UserParamPageHeader hdr;
        ParamKvRecord records[64];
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
        return st;
    }
    st = Mcu_FlashWrite(target_addr, &page_buf, total_bytes);
    if (st != PLAT_OK)
    {
        return st;
    }

    /* 回读校验新页 CRC 确认落盘完整，再切换活动页指针 */
    UserParamPageHeader verify_hdr;
    const ParamKvRecord *verify_rec = NULL;
    if (!validate_user_page(target_addr, layout->user_page_bytes, &verify_hdr, &verify_rec))
    {
        return PLAT_ERR_CRC;
    }
    store->active_page_addr = target_addr;
    store->active_sequence = verify_hdr.sequence;
    store->loaded_from_flash = true;
    return PLAT_OK;
}

PlatformStatus ParamStore_RestoreDefaults(ParamStoreContext *store,
                                          const BoardSpec *board,
                                          MotorPresetApplyFn preset_fn,
                                          MotorConfig *out_cfg)
{
    if (store == NULL || board == NULL || out_cfg == NULL)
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
    /* 绝不触碰 Page A 出厂标定区 */
    return ParamStore_ExportMotorConfig(store, board, out_cfg);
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
    store->factory_calib_valid = load_factory_calib_xip(axis, out_calib);
    return store->factory_calib_valid ? PLAT_OK : PLAT_ERR_CRC;
}
