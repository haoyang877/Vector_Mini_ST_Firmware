#ifndef PARAM_STORE_H
#define PARAM_STORE_H

#include "platform_types.h"
#include "motor_model.h"
#include "load_model.h"
#include "sensor_port.h"

/* 前置声明 BoardSpec，避免上层协议传递依赖板级细节 */
struct BoardSpec;

/*
 * [横7] 分仓参数管理与 8B-TLV 持久化契约（5 维分组 0x01xx~0x06xx）：
 * - Page A (FactoryCalib): 出厂标定只读区，Flash XIP 原地映射（0 B RAM），调参/换负载绝不擦写。
 * - Page B1/B2 (UserParam): 8B 定长 KV + A/B 双页递增序号 + CRC32，任意断电安全回滚。
 */

typedef enum
{
    PARAM_PERM_RO = 0,
    PARAM_PERM_RW_IDLE = 1, /* 仅 OFF/FAULT 关波态可写 */
    PARAM_PERM_RW_LIVE = 2, /* 运行态无扰热调 */
} ParamPermission;

#define PARAM_FLAG_RECOMPUTE_DERIVED (1U << 0)
#define PARAM_FLAG_CLAMP_BOARD_CURRENT (1U << 1)
#define PARAM_FLAG_PERSISTENT (1U << 2)

/* 由单一数据源 params.def 自动派生的 71 项具名参数 ID 枚举（0 B ROM/RAM 开销，消除裸十六进制 ID） */
typedef enum
{
#define PARAM_ENTRY(id, field, ctype, ptype, perm, flags, defv, minv, maxv, unit, desc) \
    PARAM_ID_##field = (id),
#include "params.def"
#undef PARAM_ENTRY
} ParamId;

typedef union
{
    uint32_t u32;
    int32_t i32;
    float f32;
} ParamScalar;

/* 紧凑 16B 二次幂步长参数元数据（id + 4B 字偏移 + attr[type:2|perm:2|flags:4] + 3×标量，0 未对齐访问） */
typedef struct
{
    uint16_t id;
    uint8_t word_offset; /* offsetof(UserParamRam, field) / 4U */
    uint8_t attr;        /* bits[1:0]=type, bits[3:2]=perm, bits[7:4]=flags */
    ParamScalar default_val;
    ParamScalar min_val;
    ParamScalar max_val;
} ParamMeta;

typedef char param_meta_size_check[(sizeof(ParamMeta) == 16U) ? 1 : -1];

static inline uint8_t ParamMeta_Type(const ParamMeta *meta)
{
    return (uint8_t)(meta->attr & 0x03U);
}

static inline uint8_t ParamMeta_Perm(const ParamMeta *meta)
{
    return (uint8_t)((meta->attr >> 2U) & 0x03U);
}

static inline uint8_t ParamMeta_Flags(const ParamMeta *meta)
{
    return (uint8_t)(meta->attr >> 4U);
}

static inline size_t ParamMeta_OffsetBytes(const ParamMeta *meta)
{
    return (size_t)meta->word_offset * 4U;
}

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

typedef struct
{
    uint32_t magic;
    uint32_t sequence;
    uint16_t record_count;
    uint16_t reserved;
    uint32_t crc32;
} UserParamPageHeader;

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
    uint8_t reserved;
    uint16_t cogging_lut_count; /* 0 或 512，兼容旧 v1 头（原 reserved[1..2] 恒为 0） */
    uint16_t rotor_lut_count;
    uint16_t output_lut_count;
    uint32_t crc32;
    uint32_t reserved_pad; /* 保持 56 B 严格 8 字节对齐，兼容 STM32G4 双字写入 */
} FactoryCalibBlobHeader;

typedef char factory_calib_align_check[(sizeof(FactoryCalibBlobHeader) % 8U == 0U) ? 1 : -1];

/* 活动用户参数 RAM 镜像（0x01xx~0x06xx 与 params.def 一一对应） */
typedef struct
{
    /* 0x01xx 系统与通信 */
    uint32_t can_node_id;
    uint32_t can_nominal_bps;
    uint32_t can_data_bps;
    uint32_t motor_preset_id;

    /* 0x02xx 电机电磁本体与热特性 */
    uint32_t motor_pole_pairs;
    float motor_rs_ohm;
    float motor_ld_h;
    float motor_lq_h;
    float motor_flux_wb;
    float cogging_comp_gain;

    /* 0x03xx 传感融合与广义行程软限位 */
    uint32_t sensor_fusion_mode;
    float speed_pll_hz;
    uint32_t pos_limit_enabled;
    float pos_min;
    float pos_max;
    float joint_zero_offset_rad;
    uint32_t abz_cpr;

    /* 0x04xx 控制环整定 */
    float current_bandwidth_hz;
    float id_kp;
    float id_ki;
    float iq_kp;
    float iq_ki;
    float speed_kp;
    float speed_ki;
    float speed_bandwidth_hz;
    float pos_kp;
    float pos_kd;
    float max_speed;
    float max_accel;
    float max_jerk;
    float mit_kp_max;
    float mit_kd_max;
    float mit_effort_max;
    float observer_gamma;
    float deadtime_comp_gain;
    float fw_max_id_a;
    float overmod_max_ratio;
    float speed_ref_weight;

    /* 0x05xx 通用电流、热与通信看门狗保护 */
    float current_limit_a;
    float rated_current_a;
    float peak_current_a;
    float thermal_tau_s;
    float motor_temp_warn_c;
    float motor_temp_fault_c;
    uint32_t comm_timeout_ms;
    uint32_t comm_timeout_action;
    float calib_current_a;

    /* 0x06xx 独立机械负载、广义传动、Notch 陷波与 DOB/碰撞/堵转保护 */
    uint32_t load_motion_kind;
    float load_trans_ratio;
    float load_drive_efficiency;
    float load_backdrive_efficiency;
    int32_t load_output_direction;
    float load_inertia_eq;
    float load_viscous_damping;
    float load_coulomb_friction;
    float load_friction_smooth_vel;
    float load_static_bias_effort;
    float load_gravity_amp_effort;
    float load_gravity_zero_phase;
    float load_notch0_freq_hz;
    float load_notch0_q;
    float load_notch1_freq_hz;
    float load_notch1_q;
    float load_iq_lpf_hz;
    float load_dob_bandwidth_hz;
    float load_dob_comp_gain;
    float load_max_output_effort;
    float load_collision_effort_thr;
    uint32_t load_collision_hold_ms;
    float load_stall_effort_thr;
    float load_stall_vel_thr;
    uint32_t load_stall_hold_ms;
} UserParamRam;

typedef struct
{
    UserParamRam ram;
    uint32_t active_page_addr;
    uint32_t active_sequence;
    uint32_t ram_revision;
    uint32_t saved_revision;
    uint16_t legacy_mech_zero_q15;
    bool loaded_from_flash;
    bool factory_calib_valid;
    bool legacy_calib_loaded; /* true=从现役 schema14 Flash 无损 XIP 映射出厂标定 */
    bool legacy_oen3_valid;   /* true=Page A 含完整校验通过的现役 OEN3 扩展 */
    bool last_save_failed;
} ParamStoreContext;

typedef bool (*MotorPresetApplyFn)(uint32_t preset_id, UserParamRam *ram);

size_t ParamStore_Count(void);
const ParamMeta *ParamStore_MetaAt(size_t index);
const ParamMeta *ParamStore_FindMeta(uint16_t param_id);

/* 4 级覆盖链装载 + 导出 MotorConfig & LoadModel + 三重安全硬钳位 */
PlatformStatus ParamStore_LoadAll(ParamStoreContext *store,
                                  uint8_t axis,
                                  const struct BoardSpec *board,
                                  MotorPresetApplyFn preset_fn,
                                  MotorConfig *out_cfg,
                                  LoadModel *out_load,
                                  SensorCalibView *out_calib); /* [INIT] */

PlatformStatus ParamStore_ExportModels(const ParamStoreContext *store,
                                       const struct BoardSpec *board,
                                       MotorConfig *out_cfg,
                                       LoadModel *out_load); /* [INIT/SERVICE] */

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

PlatformStatus ParamStore_SaveUser(ParamStoreContext *store, uint8_t axis); /* [SERVICE] */

PlatformStatus ParamStore_RestoreDefaults(ParamStoreContext *store,
                                          const struct BoardSpec *board,
                                          MotorPresetApplyFn preset_fn,
                                          MotorConfig *out_cfg,
                                          LoadModel *out_load); /* [SERVICE] 保留 Page A */

PlatformStatus ParamStore_SaveFactoryCalib(ParamStoreContext *store,
                                           uint8_t axis,
                                           const void *blob,
                                           size_t blob_bytes,
                                           SensorCalibView *out_calib); /* [SERVICE] */

PlatformStatus ParamStore_ReadSaved(const ParamStoreContext *store,
                                    MotorPresetApplyFn preset_fn,
                                    uint16_t param_id,
                                    ParamType *out_type,
                                    uint32_t *out_raw_bits); /* [SERVICE] 真实读 Flash */

bool ParamStore_ComputeCoordinateCrc(const ParamStoreContext *store,
                                     const SensorCalibView *calib,
                                     bool saved_only,
                                     uint32_t *out_crc); /* [SERVICE] 0x70 坐标指纹 v1 */

#endif /* PARAM_STORE_H */
