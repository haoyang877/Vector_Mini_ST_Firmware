#ifndef AXIS_RUNTIME_H
#define AXIS_RUNTIME_H

#include "platform_types.h"
#include "board_spec.h"
#include "sensor_port.h"
#include "motor_model.h"
#include "load_model.h"
#include "drive_foc.h"
#include "motion_ctrl.h"
#include "safety_guard.h"
#include "commissioning_port.h"
#include "param_store.h"

/*
 * [维6/运行时] 五维正交单写者三域运行时契约：
 * - Fast 域 (20 kHz ISR)：采编/采样、单点硬保护与唯一 3 原语 FOC 执行器；
 * - Control 域 (2~4 kHz ISR)：唯一 5 态机、传感器融合、广义运动控制、负载前馈、DOB 扰动观测、
 *   Notch/LPF 滤波链与慢保护（I^2*t / 温度 / 通信看门狗 / 无传感碰撞 / 堵转）；
 * - Service 域 (主循环)：协议、分仓参数、标定与辨识落盘、OTA 交接。
 */

#define CYCLIC_STREAM_CAPACITY 8U
#define CYCLIC_STREAM_TICKS_PER_MS 4U

typedef struct
{
    uint32_t seq;
    float ia_a, ib_a, ic_a;
    float id_a, iq_a;
    float iq_cog_ff_a; /* 本拍已叠加的 20 kHz 齿槽前馈电流，供外环 DOB 剥离免误扰 */
    float vd_v, vq_v;
    float vbus_v, ibus_a;
    float duty[3];
    AxisFeedback feedback;
    uint32_t fast_fault_bits;
    bool pwm_actually_off;
    bool offsets_ready;
    uint16_t isr_cycles;
} FastStatusSnap;

typedef struct
{
    float pos_rad;
    float vel_rad_s;
    float acc_rad_s2;
    float ff_nm;
    uint32_t tick;
    uint32_t master_ms;
    bool settled;
} CyclicStreamPoint;

typedef struct
{
    uint32_t tick;
    uint32_t master_ms;
    float pos_rad;
    float vel_rad_s;
} CyclicFeedbackSnap;

typedef struct
{
    CyclicStreamPoint points[CYCLIC_STREAM_CAPACITY];
    CyclicStreamPoint previous;
    CyclicMitCtrl mit;
    float ref_acc_rad_s2;
    uint32_t session;
    uint32_t epoch;
    uint32_t master_ms;
    uint32_t local_tick;
    uint32_t last_ms;
    uint32_t applied_ms;
    uint32_t sync_observed_ms;
    uint32_t received;
    uint32_t applied;
    uint32_t rejected;
    uint32_t missing;
    uint32_t max_late_us;
    uint16_t sequence;
    uint8_t mode;
    uint8_t head;
    uint8_t count;
    uint8_t period_ms;
    bool synchronized;
    bool braking;
    bool brake_started;
    bool disarming;
    bool terminal_handback;
    int8_t sync_error_ticks;
    float origin_out_rad;
    int32_t captured_output_urad;
    int32_t captured_iq_ma;
    CyclicFeedbackSnap feedback[2];
    uint8_t feedback_head;
    uint8_t feedback_count;
} CyclicStreamState;

typedef struct AxisRuntime
{
    uint8_t axis_index;
    float fast_dt_s;
    float outer_dt_s;
    uint8_t outer_divider;
    uint8_t fast_tick_div;

    /* 五维配置对象（Control 域原子切换） */
    const BoardSpec *board;
    MotorPresetApplyFn preset_fn;
    ParamStoreContext param_store;
    MotorConfig active_cfg;
    MotorConfig staged_cfg;
    LoadModel active_load;
    LoadModel staged_load;
    volatile uint32_t cfg_publish_seq;
    uint32_t cfg_applied_seq;

    /* 核心控制、负载滤波/DOB 与安全子系统 */
    BoardOffsetState offsets;
    SensorFusionContext fusion;
    FocKernelState foc;
    MotionKernelState motion;
    LoadFilterBank load_filters;
    LoadDobState load_dob;
    SafetyGuard safety;
    CommissioningRunner commissioning;
    ServiceScratch scratch;

    /* 唯一 5 态状态机（仅 Control 域写） */
    AxisState state;
    ControlMode active_mode;
    AxisCommand active_target;
    bool sensorless_open_loop;
    uint16_t sensorless_align_ticks;
    float sensorless_open_elec_rad;
    float sensorless_open_elec_vel;
    float last_expected_effort;
    float cog_lead_q15_per_rad_s; /* 1.5*dt_fast + 1/(2pi*bw) 预计算相位超前系数 */
    float cog_taper_start_rad_s;  /* 齿槽补偿高速渐出起始转子角速度 (rad/s) */
    float cog_taper_inv_span;     /* 1 / 渐出速度带宽 */
    float factory_joint_zero_rad; /* Page A 原始机械零位，用于与 Page B 用户偏置正交叠加 */
    uint8_t pending_comm_save;    /* 0=无 1=辨识写PageB 2=标定后处理并写PageA 3=置零写PageB */
    volatile uint32_t pending_comm_fault;
    uint32_t session_epoch;
    uint32_t outer_tick_count;
    uint32_t last_output_update_ms;
    uint32_t comm_epoch;
    float last_iq_ref_a;
#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
    float cyclic_vel_lpf_alpha;
#endif
    bool output_seen;
    bool host_pos_unlimited;
    uint8_t last_comm_result;
    uint8_t last_comm_committed;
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

    /* 温度缓存 */
    float mosfet_temp_c;
    float motor_temp_c;
    bool motor_temp_valid;

    /* DWT 实时周期统计与最近一次首板自检报告 */
    uint32_t fast_tick_count;
    uint32_t outer_budget_cycles;
    uint32_t fast_cycles_avg_q4;
    uint16_t fast_cycles_last;
    uint16_t fast_cycles_max;
    uint16_t fast_sensor_cycles_last;
    uint32_t outer_cycles_avg_q4;
    uint16_t outer_cycles_last;
    uint16_t outer_cycles_max;
    uint16_t outer_overrun_count;
    HwSelfTestReport last_hw_check;

    /* 零额外缓冲区片上高速录波控制块（复用 scratch.scope_ws，与标定严格互斥） */
    volatile uint8_t scope_state;
    uint8_t scope_trig_mode;
    uint8_t scope_ring_wrapped;
    uint16_t scope_decim;
    uint16_t scope_decim_cnt;
    uint16_t scope_target_count;
    volatile uint16_t scope_write_idx;
    int16_t scope_trig_ma;
    float scope_pos_anchor_rad;

#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
    /* 现役 5 轴向日葵周期位置 / 4 kHz MIT 实时点队列（仅声明式启用时占 RAM） */
    CyclicStreamState cyclic;
#endif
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
    const SpiAbsChipProfile *spi_profile; /* NULL=默认2B通用配置；实板传入 MT6835 等芯片表 */
} AxisInitOptions;

PlatformStatus Axis_Init(AxisRuntime *axis, const AxisInitOptions *opt); /* [INIT] */
void Axis_FastTick20kHz(AxisRuntime *axis);                              /* [FAST_ISR] */
void Axis_ControlTickOuter(AxisRuntime *axis);                           /* [CTRL_ISR] */
void Axis_ServicePoll(AxisRuntime *axis);                                /* [SERVICE] */

bool Axis_PostCommand(AxisRuntime *axis, const AxisCommand *cmd);          /* [SERVICE] */
void Axis_ReadTelemetry(const AxisRuntime *axis, AxisTelemetry *out);      /* [ATOMIC] */
bool Axis_ReadFreezeFrame(const AxisRuntime *axis, FaultFreezeFrame *out); /* [ATOMIC] */
void Axis_ReadDiagnostics(AxisRuntime *axis,
                          bool reset_peaks,
                          AxisDiagnostics *out); /* [SERVICE] */
PlatformStatus Axis_ScopeArm(AxisRuntime *axis,
                             uint8_t trigger_mode,
                             uint16_t decim,
                             uint16_t count,
                             int16_t trigger_ma,
                             AxisScopeStatus *out_status); /* [SERVICE] */
PlatformStatus Axis_ScopeRead(const AxisRuntime *axis,
                              uint16_t start_idx,
                              uint8_t max_count,
                              ScopeSample *out_samples,
                              uint8_t *out_count,
                              AxisScopeStatus *out_status); /* [SERVICE] */
bool Axis_IsSafeForFlash(const AxisRuntime *axis);          /* [SERVICE] */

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
PlatformStatus Axis_ReadSavedParam(const AxisRuntime *axis,
                                   uint16_t param_id,
                                   ParamType *out_type,
                                   uint32_t *out_raw_bits); /* [SERVICE] */
void Axis_ReadParamStatus(const AxisRuntime *axis,
                          uint32_t *out_rev,
                          uint32_t *out_saved_rev,
                          uint8_t *out_flags); /* [SERVICE] */
bool Axis_ReadCoordinateCrc(const AxisRuntime *axis,
                            bool saved_only,
                            uint32_t *out_crc); /* [SERVICE] */

#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
uint16_t Axis_CyclicControl(AxisRuntime *axis,
                            uint8_t operation,
                            uint32_t session,
                            const CyclicMitGains *gains,
                            CyclicStatusSnap *out_status); /* [SERVICE] */
void Axis_CyclicSync(AxisRuntime *axis, uint32_t session, uint32_t master_ms); /* [SERVICE] */
void Axis_CyclicPoint(AxisRuntime *axis, const CyclicBroadcastPoint *point);   /* [SERVICE] */
bool Axis_CyclicPopFeedback(AxisRuntime *axis, CyclicMitFeedbackFrame *out_fb); /* [SERVICE] */
#endif

#endif /* AXIS_RUNTIME_H */
