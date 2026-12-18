#ifndef LEGACY_SCHEMA14_XIP_H
#define LEGACY_SCHEMA14_XIP_H

#include "param_store.h"
#include "platform_types.h"
#include "sensor_port.h"

/*
 * [Compat / 历史兼容隔离接口] 现役 schema14 (+OEN1/2/3) 只读 XIP 标定与参数种子导入：
 * - 仅在产品勾选 legacy_host_compat 或 linear_hall 时编译对应 .c；
 * - 未勾选时由本头文件提供零字节 static inline 空桩，保持 param_store.c 零条件编译污染。
 */

#ifndef CFG_ENABLE_LEGACY_HOST_COMPAT
#define CFG_ENABLE_LEGACY_HOST_COMPAT 0
#endif

#ifndef CFG_ENABLE_SENSOR_LINEAR_HALL
#define CFG_ENABLE_SENSOR_LINEAR_HALL 1
#endif

#ifndef CFG_ENABLE_LEGACY_S14
#define CFG_ENABLE_LEGACY_S14 (CFG_ENABLE_LEGACY_HOST_COMPAT || CFG_ENABLE_SENSOR_LINEAR_HALL)
#endif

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

#if CFG_ENABLE_LEGACY_S14
bool LegacySchema14_TryLoadXip(const uint8_t *base,
                               uint32_t page_bytes,
                               SensorCalibView *out_calib,
                               LegacyS14Seed *out_seed);

void LegacySchema14_ApplySeed(UserParamRam *ram,
                              MotorPresetApplyFn preset_fn,
                              const LegacyS14Seed *seed,
                              const SensorCalibView *calib);

/* 返回：1=已按 schema14/OEN3 计算 out_crc；0=明确拒回（如旧 OEN1/2 saved_only）；-1=不适用 */
int LegacySchema14_ComputeCoordCrc(const ParamStoreContext *store,
                                   const SensorCalibView *calib,
                                   const uint8_t *base,
                                   uint32_t page_bytes,
                                   bool saved_only,
                                   uint32_t *out_crc);
#else
static inline bool LegacySchema14_TryLoadXip(const uint8_t *base,
                                             uint32_t page_bytes,
                                             SensorCalibView *out_calib,
                                             LegacyS14Seed *out_seed)
{
    (void)base;
    (void)page_bytes;
    (void)out_calib;
    (void)out_seed;
    return false;
}

static inline void LegacySchema14_ApplySeed(UserParamRam *ram,
                                            MotorPresetApplyFn preset_fn,
                                            const LegacyS14Seed *seed,
                                            const SensorCalibView *calib)
{
    (void)ram;
    (void)preset_fn;
    (void)seed;
    (void)calib;
}

static inline int LegacySchema14_ComputeCoordCrc(const ParamStoreContext *store,
                                                 const SensorCalibView *calib,
                                                 const uint8_t *base,
                                                 uint32_t page_bytes,
                                                 bool saved_only,
                                                 uint32_t *out_crc)
{
    (void)store;
    (void)calib;
    (void)base;
    (void)page_bytes;
    (void)saved_only;
    (void)out_crc;
    return -1;
}
#endif

#endif /* LEGACY_SCHEMA14_XIP_H */
