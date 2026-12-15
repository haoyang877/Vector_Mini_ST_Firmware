#ifndef AXIS_RUNTIME_H
#define AXIS_RUNTIME_H

#include "platform_types.h"
#include "board_spec.h"
#include "sensor_port.h"
#include "motor_model.h"
#include "safety_guard.h"
#include "commissioning_port.h"
#include "param_store.h"

/*
 * [维5] 单写者三域运行时契约：
 * - Fast 域 (20 kHz ISR)：只做采样、单点快保护与 3 原语 FOC 执行器；不碰状态机和 Flash。
 * - Control 域 (2~4 kHz ISR)：唯一 5 态状态机所有者，消费 CmdMailbox，发布 FastCommandSnap。
 * - Service 域 (主循环)：协议、参数、标定落盘与 OTA；只读遥测快照，不碰实时控制状态。
 * - 零全局单例：AxisRuntime g_axes[N] 天然支持一板单轴或双轴。
 */

typedef enum
{
    DRIVE_PRIM_FREEWHEEL = 0,     /* 高阻关波 */
    DRIVE_PRIM_BRAKE_LOWSIDE = 1, /* 三下桥主动阻尼 */
    DRIVE_PRIM_OPEN_VOLTAGE = 2,  /* 给定 vd/vq 与电角度（或单相选通） */
    DRIVE_PRIM_CURRENT_DQ = 3,    /* 唯一电流闭环（正常控制与标定共用） */
} DrivePrimitiveKind;

/* Control 域 → Fast 域（单写者快照，双缓冲防撕裂） */
typedef struct
{
    uint32_t seq;
    DrivePrimitiveKind primitive;
    uint8_t phase_mask_abc; /* 默认 0x7 */
    bool override_elec_angle;
    uint16_t elec_angle_q15;
    float d_ref; /* id_ref (A) 或 vd_ref (V) */
    float q_ref; /* iq_ref (A) 或 vq_ref (V) */
    float current_limit_a;
    bool reset_integrators;
    bool clear_hw_fault;
} FastCommandSnap;

/* Fast 域 → Control 域（单写者快照，双缓冲防撕裂） */
typedef struct
{
    uint32_t seq;
    float ia_a, ib_a, ic_a;
    float id_a, iq_a;
    float vd_v, vq_v;
    float vbus_v, ibus_a;
    float duty[3];
    AxisFeedback feedback;
    uint32_t fast_fault_bits;
    bool pwm_actually_off;
    bool offsets_ready;
    uint16_t isr_cycles;
} FastStatusSnap;

/* FOC 电流环内部状态（仅 Fast 域独占写） */
typedef struct
{
    float id_integral_v;
    float iq_integral_v;
    float id_filtered_a;
    float iq_filtered_a;
    float vbus_filtered_v;
    float last_duty[3];
    float observer_psi_alpha_wb;
    float observer_psi_beta_wb;
    float observer_elec_rad;
    float observer_elec_vel_rad_s;
    bool observer_valid;
} FocKernelState;

/* 外环运动控制状态（仅 Control 域独占写） */
typedef struct
{
    float speed_integral_a;
    float speed_ramped_rad_s;
    float prev_speed_ref_rad_s;
    float otg_pos_rad;
    float otg_vel_rad_s;
    float otg_acc_rad_s2;
    float otg_target_rad;
    bool otg_initialized;
} MotionKernelState;

/* 单轴完整运行时实例（纯静态分配，无堆分配，无全局单例） */
typedef struct AxisRuntime
{
    uint8_t axis_index;
    float fast_dt_s;
    float outer_dt_s;
    uint8_t outer_divider;
    uint8_t fast_tick_div;

    /* 硬件规格、活动参数与控制配置 */
    const BoardSpec *board;
    MotorPresetApplyFn preset_fn;
    ParamStoreContext param_store;
    MotorConfig active_cfg;
    MotorConfig staged_cfg;
    volatile uint32_t cfg_publish_seq;
    uint32_t cfg_applied_seq;

    /* 子系统状态 */
    BoardOffsetState offsets;
    SensorFusionContext fusion;
    FocKernelState foc;
    MotionKernelState motion;
    SafetyGuard safety;
    CommissioningRunner commissioning;
    ServiceScratch scratch;

    /* 唯一 5 态状态机（仅 Control 域写） */
    AxisState state;
    ControlMode active_mode;
    AxisCommand active_target;
    uint8_t pending_comm_save; /* 0=无 1=写PageB 2=写PageA */
    bool bootload_requested;
    uint32_t bootload_arg;

    /* 三域单写者双缓冲快照与命令邮箱 */
    FastCommandSnap fast_cmd_buf[2];
    volatile uint8_t fast_cmd_idx;
    FastStatusSnap fast_status_buf[2];
    volatile uint8_t fast_status_idx;

    AxisCommand cmd_mailbox[2];
    volatile uint8_t cmd_write_idx;
    volatile uint32_t cmd_published_seq;
    uint32_t cmd_consumed_seq;

    AxisTelemetry telemetry_buf[2];
    volatile uint8_t telemetry_idx;

    /* 温度缓存（Control 域更新） */
    float mosfet_temp_c;
    float motor_temp_c;
    bool motor_temp_valid;
} AxisRuntime;

typedef struct
{
    uint8_t axis_index;
    uint32_t pwm_freq_hz;
    uint32_t outer_freq_hz;
    SensorKind rotor_sensor;
    SensorKind output_sensor;
    SensorFusionMode default_fusion_mode;
    MotorPresetApplyFn preset_fn;
} AxisInitOptions;

PlatformStatus Axis_Init(AxisRuntime *axis, const AxisInitOptions *opt); /* [INIT] */
void Axis_FastTick20kHz(AxisRuntime *axis);                              /* [FAST_ISR] */
void Axis_ControlTickOuter(AxisRuntime *axis);                           /* [CTRL_ISR] */
void Axis_ServicePoll(AxisRuntime *axis);                                /* [SERVICE] */

bool Axis_PostCommand(AxisRuntime *axis, const AxisCommand *cmd);          /* [SERVICE] */
void Axis_ReadTelemetry(const AxisRuntime *axis, AxisTelemetry *out);      /* [ATOMIC] */
bool Axis_ReadFreezeFrame(const AxisRuntime *axis, FaultFreezeFrame *out); /* [ATOMIC] */
bool Axis_IsSafeForFlash(const AxisRuntime *axis);                         /* [SERVICE] */

PlatformStatus Axis_ReadParam(const AxisRuntime *axis,
                              uint16_t param_id,
                              ParamType *out_type,
                              uint32_t *out_raw_bits); /* [SERVICE] */
PlatformStatus Axis_WriteParam(AxisRuntime *axis,
                               uint16_t param_id,
                               ParamType type,
                               uint32_t raw_bits);          /* [SERVICE] */
PlatformStatus Axis_SaveUserParams(AxisRuntime *axis);      /* [SERVICE] */
PlatformStatus Axis_RestoreUserDefaults(AxisRuntime *axis); /* [SERVICE] */

#endif /* AXIS_RUNTIME_H */
