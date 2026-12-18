#ifndef SAFETY_GUARD_H
#define SAFETY_GUARD_H

#include "platform_types.h"

/*
 * [横7] 正交安全护栏与精确 64 字节故障首因黑匣子契约：
 * - 三级保护：WARNING（限流降额）/ SOFT_STOP（受控停机）/ HARD_KILL（当拍硬关波）。
 * - 集成 I^2*t 绕组热积算、母线过欠压、双温度保护、通信看门狗与 64B 首因黑匣子。
 */

typedef enum
{
    FAULT_SEV_WARNING = 0,
    FAULT_SEV_SOFT_STOP = 1,
    FAULT_SEV_HARD_KILL = 2,
} FaultSeverity;

typedef enum
{
    COMM_TIMEOUT_FREEWHEEL = 0,
    COMM_TIMEOUT_DAMPING_BRAKE = 1,
    COMM_TIMEOUT_RAMP_TO_ZERO = 2,
} CommTimeoutAction;

#define FREEZE_FRAME_MAGIC_V1 0x46463031U /* "FF01" */

/* 精确 64 字节故障首因黑匣子快照（首次故障发生当拍冻结，支持 CAN 读取与复现） */
typedef struct
{
    uint32_t magic_version;
    uint32_t fault_mask;
    uint32_t first_fault_bit;
    uint32_t timestamp_ms;
    uint16_t state_and_mode; /* (state << 8) | control_mode */
    uint16_t elec_angle_q15;
    uint16_t vbus_10mv; /* 0.01 V，覆盖 0..655.35 V */
    int16_t ia_10ma;    /* 0.01 A，覆盖 ±327.67 A */
    int16_t ib_10ma;
    int16_t ic_10ma;
    int16_t id_10ma;
    int16_t iq_10ma;
    int16_t vd_10mv;
    int16_t vq_10mv;
    int16_t mosfet_temp_0p1c; /* 0.1 °C */
    int16_t motor_temp_0p1c;
    uint16_t duty_a_q15;
    uint16_t duty_b_q15;
    uint16_t duty_c_q15;
    uint16_t sensor_health;
    float joint_pos_rad;
    float joint_vel_rad_s;
    int16_t ibus_10ma;
    uint16_t hw_fault_detail; /* BKIN / 栅驱寄存器原始错误码 */
    uint32_t crc32;
} FaultFreezeFrame;

typedef char freeze_frame_size_check[(sizeof(FaultFreezeFrame) == 64U) ? 1 : -1];

typedef struct
{
    float max_phase_current_a;
    float max_bus_current_a;
    float max_bus_voltage_v;
    float min_bus_voltage_v;
    float mosfet_warn_c;
    float mosfet_fault_c;
    float motor_warn_c;
    float motor_fault_c;
    float rated_current_a;
    float thermal_tau_s;
    uint32_t comm_timeout_ms;
    CommTimeoutAction comm_timeout_action;
} SafetyLimits;

typedef struct
{
    SafetyLimits limits;
    uint32_t latched_faults;
    uint32_t warning_bits;
    float i2t_energy;         /* 归一化热能量 [0.0, 1.0+]，>=1.0 触发 FAULT_BIT_THERMAL_I2T */
    uint32_t last_comm_ms;    /* 最近一次合法控制命令时间戳 */
    bool comm_watchdog_armed; /* 仅 RUN 态启用看门狗 */
    uint8_t ov_debounce_ticks;
    uint8_t uv_debounce_ticks;
    uint8_t oc_debounce_ticks;

    /* 首因黑匣子 */
    bool freeze_valid;
    FaultFreezeFrame freeze_frame;
} SafetyGuard;

void Safety_Init(SafetyGuard *guard, const SafetyLimits *limits); /* [INIT/CTRL_ISR] */

uint32_t Safety_EvalFast(SafetyGuard *guard,
                         float ia_a,
                         float ib_a,
                         float ic_a,
                         float vbus_v,
                         float ibus_a,
                         bool sample_valid,
                         bool hw_bkin_active,
                         bool sensor_required,
                         bool sensor_valid); /* [FAST_ISR] 返回本拍新触发故障位 */

uint32_t Safety_EvalSlow(SafetyGuard *guard,
                         float i_rms_sq_a2,
                         float dt_s,
                         float mosfet_temp_c,
                         float motor_temp_c,
                         bool motor_temp_valid,
                         bool in_run_state,
                         uint32_t now_ms,
                         float *out_derate_ratio); /* [CTRL_ISR] 含 I2t、温度降额与通信超时 */

void Safety_FeedCommWatchdog(SafetyGuard *guard, uint32_t now_ms); /* [CTRL_ISR] */

void Safety_LatchAndFreeze(SafetyGuard *guard,
                           uint32_t fault_bits,
                           const FaultFreezeFrame *candidate); /* [FAST_ISR/CTRL_ISR] 首因冻结 */

FaultSeverity Safety_GetSeverity(uint32_t fault_bits); /* [ATOMIC] */

bool Safety_ReadFreezeFrame(const SafetyGuard *guard, FaultFreezeFrame *out); /* [ATOMIC] */

bool Safety_TryClearFaults(SafetyGuard *guard, uint32_t active_conditions); /* [CTRL_ISR] */

#endif /* SAFETY_GUARD_H */
