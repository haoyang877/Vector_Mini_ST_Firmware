#ifndef SENSOR_PORT_H
#define SENSOR_PORT_H

#include "platform_types.h"

/*
 * [维4] 多传感器接入与统一融合契约：
 * - 第一层 SensorRaw：SPI磁编 / ABZ / 开关霍尔 / 线性霍尔 / 无感观测器统一原始输出。
 * - 第二层 SensorCalibView：直接指向 Page A Flash XIP 只读标定区（0 字节 RAM 拷贝）。
 * - 第三层 AxisFeedback：对控制内核和协议暴露唯一关节空间 SI 视图，彻底隔离双编/直驱差异。
 */

typedef enum
{
    SENSOR_KIND_NONE = 0,
    SENSOR_KIND_SPI_ABS,       /* 通用表驱动 SPI 绝对磁编 */
    SENSOR_KIND_ABZ_QUAD,      /* 正交 ABZ + Z 索引 */
    SENSOR_KIND_HALL_SWITCH,   /* 3 路开关霍尔 */
    SENSOR_KIND_LINEAR_HALL,   /* 模拟正余弦线性霍尔 */
    SENSOR_KIND_FLUX_OBSERVER, /* 无感磁链观测器 */
} SensorKind;

typedef enum
{
    FUSION_MODE_SINGLE_ROTOR = 0,    /* 单转子传感直出 */
    FUSION_MODE_DUAL_MULTITURN = 1,  /* 上电输出轴绝对角解算多圈 + 运行转子编追踪 */
    FUSION_MODE_SENSORLESS = 2,      /* 纯无感观测器 */
    FUSION_MODE_HYBRID_FALLBACK = 3, /* 主编掉线时平滑降级到观测器受控减速 */
} SensorFusionMode;

#define SENSOR_DIAG_CRC_ERR (1U << 0)
#define SENSOR_DIAG_MAG_WEAK (1U << 1)
#define SENSOR_DIAG_MAG_STRONG (1U << 2)
#define SENSOR_DIAG_OVERSPEED (1U << 3)
#define SENSOR_DIAG_INDEX_CAPTURED (1U << 4)

#define SENSOR_HEALTH_ROTOR_ONLINE (1U << 0)
#define SENSOR_HEALTH_OUTPUT_ONLINE (1U << 1)
#define SENSOR_HEALTH_MULTITURN_READY (1U << 2)
#define SENSOR_HEALTH_ZERO_SET (1U << 3)
#define SENSOR_HEALTH_FALLBACK_ACTIVE (1U << 4)
#define SENSOR_HEALTH_DUAL_MISMATCH (1U << 5) /* 双编残差持续超安全容限，提示磁环/游隙异常 */

#define SENSOR_CALIB_FLAG_ROTOR_LUT (1U << 0)
#define SENSOR_CALIB_FLAG_ELEC_ZERO (1U << 1)
#define SENSOR_CALIB_FLAG_DUAL_ALIGNED (1U << 2)
#define SENSOR_CALIB_FLAG_JOINT_ZERO (1U << 3)
#define SENSOR_CALIB_FLAG_HALL_INVERTED (1U << 4) /* 兼容现役线性霍尔 -atan2 极性 */
#define SENSOR_CALIB_FLAG_COGGING_LUT (1U << 5)   /* 512 点转子齿槽转矩前馈表有效 */

/* 通用 SPI 绝对编码器芯片描述符（1 个通用驱动通吃 MT6816/MT6835/MA730/AS5048/TLE5012） */
typedef struct
{
    uint8_t tx_bytes[6];
    uint8_t xfer_len;      /* 传输字节数 (2..6) */
    uint8_t angle_shift;   /* 有效角右移位数 */
    uint8_t angle_bits;    /* 有效角位宽 (14 / 15 / 16) */
    uint8_t parity_mode;    /* 0=无校验 1=偶 2=奇 3=4bCRC 4=MT6835(0x07) 5=TLE5012B 4B(0x1D) */
    uint8_t mag_warn_mask;  /* 弱磁标志掩码 */
    float sample_latency_s; /* 传感器通信/采样固有延迟 (s)，供 FOC 1.5 拍+延迟统一超前补偿 */
} SpiAbsChipProfile;

/* 20 kHz 尾端异步 SPI 预触发相对本拍 ADC 中心采样的固有提前量（拍数，单源共享） */
#define SENSOR_SPI_PREFETCH_LEAD_TICKS 0.85f

/* 底层原子传感器原始输出（驱动 → 融合层） */
typedef struct
{
    SensorKind kind;
    uint16_t angle_q15;   /* 单圈绝对角高 16 位 0..65535 = [0, 2*pi)（兼容标定与电角度） */
    uint32_t angle_u21;   /* 单圈绝对角完整 21 位 0..2097151 = [0, 2*pi)（保 MT6835 满分辨率） */
    int32_t delta_counts; /* 增量编码器本拍增量（ABZ） */
    uint16_t sin_raw;     /* 模拟正余弦原始码（LinearHall） */
    uint16_t cos_raw;
    uint32_t edge_period_cycles; /* 开关霍尔边沿周期 */
    uint16_t diag_flags;         /* SENSOR_DIAG_* */
    bool valid;
} SensorRaw;

/* 传感器只读标定视图（直接指向 Page A Flash XIP，运行期 0 字节 RAM 占用） */
typedef struct
{
    uint16_t elec_zero_q15;
    int8_t direction;    /* +1 / -1 */
    uint8_t calib_flags; /* SENSOR_CALIB_FLAG_* */
    uint16_t lut_size;   /* 0 或 1024 */
    const int16_t *rotor_lut_q15_xip;

    /* 输出轴标定（双编场景） */
    float hall_sin_offset;
    float hall_cos_offset;
    float hall_sin_amp;
    float hall_cos_amp;
    uint16_t output_lut_size;
    const int16_t *output_lut_q15_xip;
    float dual_phase_offset_rad;
    float joint_zero_rad;
    int8_t output_direction;

    /* 转子齿槽转矩前馈表（单位 mA，Flash XIP 原地映射，0 字节 RAM） */
    uint16_t cogging_lut_size;
    const int16_t *cogging_lut_ma_xip;
} SensorCalibView;

/* 融合层唯一出口（控制内核、安全护栏、协议层只认此结构） */
typedef struct
{
    uint16_t elec_angle_q15;  /* [FAST] 20 kHz FOC 唯一电角度 */
    uint16_t rotor_mech_q15;  /* [FAST] 线性化转子单圈机械角（齿槽前馈与标定共用） */
    float elec_vel_rad_s;     /* [FAST] 反电势前馈解耦用电角速度 */
    float rotor_pos_rad;      /* 连续电机轴机械角 */
    float rotor_vel_rad_s;    /* 电机轴机械角速度 */
    float joint_pos_rad;      /* 关节输出轴连续角（已融合减速比与零位） */
    float joint_vel_rad_s;    /* 关节输出轴角速度 */
    float sensor_latency_s;   /* 当前活跃传感源采样延迟 (s)，供 FOC 反 Park 超前补偿 */
    uint32_t sample_cycles;   /* 本拍采样时间戳 */
    SensorKind active_source; /* 当前主源（正常主编或观测器降级） */
    uint16_t health_flags;    /* SENSOR_HEALTH_* */
} AxisFeedback;

/* 传感器融合静态上下文（由 AxisRuntime 内嵌，零堆分配） */
typedef struct
{
    SensorFusionMode mode;
    SensorKind rotor_kind;
    SensorKind output_kind;
    uint8_t pole_pairs;
    float gear_ratio;
    float inv_gear_ratio;
    float inv_pole_pairs;
    float speed_pll_hz;
    float pll_kp_dt;
    float pll_ki_dt;
    float eso_accel_per_a; /* 转子等效电磁角加速度增益 Kt*G^2/J_eq（0=零分支退化为二阶 PLL） */
    float eso_b3_dt;       /* 三阶 ESO 扰动加速度积分增益（二阶 PLL 模式为 0.0） */
    float sensor_latency_s;
    uint32_t abz_cpr;
    float abz_q15_per_count;
    const SpiAbsChipProfile *spi_profile;
    SensorCalibView calib;

    /* 运行时连续追踪状态（纯 32-bit 圈数+21-bit 单圈角 + 增量误差状态，零 int64 库开销与零万圈精度退化） */
    bool initialized;
    bool multiturn_locked;
    bool abz_index_locked;
    uint16_t prev_rotor_q15;
    uint32_t prev_rotor_u21;
    int32_t rotor_turns;
    float joint_anchor_rad;
    int32_t joint_anchor_turns;
    uint32_t joint_anchor_u21;
    float obs_pos_err_rad;
    float pll_pos_rad;
    float pll_vel_rad_s;
    float eso_dist_accel; /* 三阶 ESO 估计的转子等效外扰/摩擦角加速度 (rad/s^2) */
    uint32_t prev_abz_count;
    uint32_t abz_index_count;
    uint8_t hall_prev_state;
    int8_t hall_dir;
    uint32_t hall_ticks_since_edge;
    float hall_elec_vel_rad_s;
    uint32_t rotor_err_streak;

    /* 供标定包与双编背隙计量采样的最近快照及上电多帧平均定圈状态 */
    SensorRaw last_rotor_raw;
    SensorRaw last_output_raw;
    float last_output_angle_rad;
    bool last_output_valid;
    uint32_t lock_sin_sum;
    uint32_t lock_cos_sum;
    uint8_t lock_sample_cnt;
    uint16_t dual_mismatch_streak;

    /* 20 kHz 异步 SPI 尾端预触发流水线状态（消除 ISR 内 DMA 同步空等） */
    bool spi_pipeline_armed;
    bool spi_pipeline_prefetched;
} SensorFusionContext;

const SpiAbsChipProfile *SensorFusion_GetMt6835Profile(void);  /* [ATOMIC] MT6835 21b CRC8 */
const SpiAbsChipProfile *SensorFusion_GetTle5012Profile(void); /* [ATOMIC] TLE5012B 15b SSC */
void SensorFusion_SetSpiProfile(SensorFusionContext *ctx,
                                const SpiAbsChipProfile *profile); /* [INIT] */

void SensorFusion_ConfigureObserver(SensorFusionContext *ctx,
                                    float speed_pll_hz,
                                    float kt_nm_per_a,
                                    float load_inertia_eq,
                                    float fast_dt_s); /* [INIT/CTRL_ISR] 统一配置 PLL/ESO 观测器 */

static inline void SensorFusion_SetPllBandwidth(SensorFusionContext *ctx,
                                                float speed_pll_hz,
                                                float fast_dt_s)
{
    SensorFusion_ConfigureObserver(ctx, speed_pll_hz, 0.0f, 0.0f, fast_dt_s);
}

void SensorFusion_SetAbzCpr(SensorFusionContext *ctx, uint32_t abz_cpr); /* [INIT/CTRL_ISR] */

void SensorFusion_SetJointZero(SensorFusionContext *ctx,
                               float joint_zero_rad,
                               AxisFeedback *inout_fb); /* [CTRL_ISR/CRITICAL] 原子设零并锁多圈 */

void SensorFusion_ApplyCalib(SensorFusionContext *ctx,
                             const SensorCalibView *new_calib,
                             bool reset_rotor_tracking); /* [SERVICE/CRITICAL] 热切换标定视图 */

void SensorFusion_Init(SensorFusionContext *ctx,
                       SensorFusionMode mode,
                       SensorKind rotor_kind,
                       SensorKind output_kind,
                       uint8_t pole_pairs,
                       float gear_ratio,
                       float speed_pll_hz,
                       const SensorCalibView *calib); /* [INIT/CTRL_ISR] */

void SensorFusion_BeginFast(SensorFusionContext *ctx,
                            uint8_t axis,
                            bool prefetched); /* [FAST_ISR] 同步或尾端异步预触发 SPI */

void SensorFusion_StepFast(SensorFusionContext *ctx,
                           uint8_t axis,
                           float dt_s,
                           const uint16_t raw_adc[],
                           float rotor_iq_eff_a,
                           bool observer_valid,
                           float observer_elec_rad,
                           float observer_elec_vel_rad_s,
                           AxisFeedback *out_fb); /* [FAST_ISR] */

void SensorFusion_StepOuter(SensorFusionContext *ctx,
                            uint8_t axis,
                            float dt_s,
                            AxisFeedback *inout_fb); /* [CTRL_ISR] 双编辨圈/滤波 */

void SensorFusion_ReadLastRaw(const SensorFusionContext *ctx,
                              SensorRaw *out_rotor,
                              SensorRaw *out_output); /* [FAST_ISR/CTRL_ISR] */

uint16_t SensorFusion_LinearizeQ15(const SensorCalibView *calib,
                                   uint16_t directed_q15); /* [FAST_ISR] Flash XIP LUT */

float SensorFusion_EvalCoggingCurrentA(const SensorCalibView *calib,
                                       uint16_t rotor_mech_q15,
                                       float comp_gain); /* [FAST_ISR] 齿槽前馈 XIP 查表 */

#endif /* SENSOR_PORT_H */
