#ifndef PARAM_STORE_H
#define PARAM_STORE_H

#include "platform_types.h"
#include "motor_model.h"
#include "sensor_port.h"

/* 前置声明 BoardSpec，避免上层协议传递依赖板级细节 */
struct BoardSpec;

/*
 * [横6] 分仓参数管理与 8B-TLV 持久化契约：
 * - Page A (FactoryCalib): 出厂标定只读区，Flash XIP 原地映射（0 B RAM），调参绝不擦写。
 * - Page B1/B2 (UserParam): 8 字节定长 KV + A/B 双页递增序号 + CRC32，任意断电安全回滚。
 * - 单一数据源 params.def 驱动固件元数据表、边界校验、权限控制与上位机 Schema 导出。
 */

typedef enum
{
    PARAM_PERM_RO = 0,      /* 只读 */
    PARAM_PERM_RW_IDLE = 1, /* 仅 OFF 态且关波可写（极对数/电阻/减速比/CAN ID） */
    PARAM_PERM_RW_LIVE = 2, /* 运行态可无扰热调（PID/限速/MIT 增益） */
} ParamPermission;

#define PARAM_FLAG_RECOMPUTE_DERIVED (1U << 0)
#define PARAM_FLAG_CLAMP_BOARD_CURRENT (1U << 1)
#define PARAM_FLAG_PERSISTENT (1U << 2)

typedef union
{
    uint32_t u32;
    int32_t i32;
    float f32;
} ParamScalar;

/* 编译期按 ID 升序排列的只读元数据描述符（位于 Flash，0 字节 RAM） */
typedef struct
{
    uint16_t id;
    uint8_t type; /* ParamType */
    uint8_t perm; /* ParamPermission */
    uint16_t offset_bytes;
    uint16_t flags;
    ParamScalar default_val;
    ParamScalar min_val;
    ParamScalar max_val;
} ParamMeta;

/* Page B1/B2 持久化单条定长 8 字节 KV 记录（增删字段零历史包袱） */
typedef struct
{
    uint16_t id;
    uint8_t type;
    uint8_t flags;
    uint32_t raw_bits;
} ParamKvRecord;

typedef char param_kv_size_check[(sizeof(ParamKvRecord) == 8U) ? 1 : -1];

#define USER_PAGE_MAGIC 0x55504B56U     /* "UPKV" */
#define FACTORY_CALIB_MAGIC 0x4643414CU /* "FCAL" */
#define FACTORY_CALIB_VERSION 1U

/* Page B1/B2 页头（紧跟 record_count 条 ParamKvRecord） */
typedef struct
{
    uint32_t magic;
    uint32_t sequence; /* 每次成功保存单调递增；加载时选有效且 sequence 更大的页 */
    uint16_t record_count;
    uint16_t reserved;
    uint32_t crc32; /* 覆盖本页头（crc32=0）及全部 KV 记录 */
} UserParamPageHeader;

/* Page A (FactoryCalib) 出厂标定只读头（直接 XIP 映射，0 字节 RAM） */
typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t board_serial;
    uint16_t elec_zero_q15;
    int8_t rotor_direction;
    uint8_t calib_flags;
    float hall_sin_offset;
    float hall_cos_offset;
    float hall_sin_amp;
    float hall_cos_amp;
    float dual_phase_offset_rad;
    float joint_zero_rad;
    int8_t output_direction;
    uint8_t reserved[3];
    uint16_t rotor_lut_count;  /* 0 或 1024 */
    uint16_t output_lut_count; /* 0 或 256 */
    uint32_t crc32;
    /* 紧随其后为 int16_t rotor_lut[] 与 output_lut[] */
} FactoryCalibBlobHeader;

/* 活动用户参数 RAM 镜像（对应 params.def 所有字段） */
typedef struct
{
    /* 0x01xx 系统与通信 */
    uint32_t can_node_id;
    uint32_t can_nominal_bps;
    uint32_t can_data_bps;
    uint32_t motor_preset_id;

    /* 0x02xx 电机电磁本体 */
    uint32_t motor_pole_pairs;
    float motor_rs_ohm;
    float motor_ld_h;
    float motor_lq_h;
    float motor_flux_wb;

    /* 0x03xx 机械传动与传感融合 */
    float gear_ratio;
    int32_t output_direction;
    uint32_t sensor_fusion_mode;
    float speed_pll_hz;
    uint32_t pos_limit_enabled;
    float pos_min_rad;
    float pos_max_rad;

    /* 0x04xx 控制环整定 */
    float current_bandwidth_hz;
    float id_kp;
    float id_ki;
    float iq_kp;
    float iq_ki;
    float speed_kp;
    float speed_ki;
    float speed_ff_gain;
    float pos_kp;
    float pos_kd;
    float max_speed_rad_s;
    float max_accel_rad_s2;
    float max_jerk_rad_s3;
    float mit_kp_max;
    float mit_kd_max;
    float mit_tau_max_nm;
    float observer_gamma;

    /* 0x05xx 电流与安全保护 */
    float current_limit_a;
    float rated_current_a;
    float peak_current_a;
    float thermal_tau_s;
    float motor_temp_warn_c;
    float motor_temp_fault_c;
    uint32_t comm_timeout_ms;
    uint32_t comm_timeout_action;
} UserParamRam;

typedef struct
{
    UserParamRam ram;
    uint32_t active_page_addr;
    uint32_t active_sequence;
    bool loaded_from_flash;
    bool factory_calib_valid;
} ParamStoreContext;

/* 产品预设回调函数（Level 2 覆盖；平台零产品硬编码） */
typedef bool (*MotorPresetApplyFn)(uint32_t preset_id, UserParamRam *ram);

size_t ParamStore_Count(void);
const ParamMeta *ParamStore_MetaAt(size_t index);
const ParamMeta *ParamStore_FindMeta(uint16_t param_id);

/* 4 级覆盖链装载：平台默认 → 产品预设 → Flash(Page A XIP + Page B TLV) → 板级硬钳位 */
PlatformStatus ParamStore_LoadAll(ParamStoreContext *store,
                                  uint8_t axis,
                                  const struct BoardSpec *board,
                                  MotorPresetApplyFn preset_fn,
                                  MotorConfig *out_cfg,
                                  SensorCalibView *out_calib); /* [INIT] */

PlatformStatus ParamStore_ExportMotorConfig(const ParamStoreContext *store,
                                            const struct BoardSpec *board,
                                            MotorConfig *out_cfg); /* [INIT/SERVICE] */

PlatformStatus ParamStore_Read(const ParamStoreContext *store,
                               uint16_t param_id,
                               ParamType *out_type,
                               uint32_t *out_raw_bits); /* [SERVICE] */

PlatformStatus ParamStore_Write(ParamStoreContext *store,
                                const struct BoardSpec *board,
                                uint16_t param_id,
                                ParamType type,
                                uint32_t raw_bits,
                                AxisState current_state,
                                bool *out_needs_recompute); /* [SERVICE] */

PlatformStatus ParamStore_SaveUser(ParamStoreContext *store,
                                   uint8_t axis); /* [SERVICE] A/B 交替写，绝不碰 Page A */

PlatformStatus ParamStore_RestoreDefaults(ParamStoreContext *store,
                                          const struct BoardSpec *board,
                                          MotorPresetApplyFn preset_fn,
                                          MotorConfig *out_cfg); /* [SERVICE] 保留 Page A 标定 */

PlatformStatus
ParamStore_SaveFactoryCalib(ParamStoreContext *store,
                            uint8_t axis,
                            const void *blob,
                            size_t blob_bytes,
                            SensorCalibView *out_calib); /* [SERVICE] 仅关波态写 Page A */

#endif /* PARAM_STORE_H */
