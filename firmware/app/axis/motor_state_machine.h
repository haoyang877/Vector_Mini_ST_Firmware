#ifndef MOTOR_STATE_MACHINE_H
#define MOTOR_STATE_MACHINE_H

#include "motor_state.h"
#include "motor_types.h"
#include "foc.h"
#include "pi_controller.h"
#include "encoder_feedback.h"
#include "sensorless_startup.h"
#include "motor_fault.h"
#include "motor_control.h"
#include "encoder_calibration.h"
#include "motor_sensing.h"

/* 每次只处理一个已由运行层校验的事件；无硬件、配置或任务依赖。 */
typedef enum
{
    MOTOR_STATE_EVENT_RUN,
    MOTOR_STATE_EVENT_CALIBRATE,
    MOTOR_STATE_EVENT_COMPLETE,
    MOTOR_STATE_EVENT_STOP,
    MOTOR_STATE_EVENT_FAULT,
    MOTOR_STATE_EVENT_CLEAR
} MotorStateEvent;

/**
 * @brief 按单个事件计算下一主状态。
 * @param state 调用方持有的当前状态。
 * @param event 已满足执行条件的事件，非法事件进入故障。
 * @return 迁移后的状态。
 */
MotorState MotorStateMachine_NextState(MotorState state, MotorStateEvent event);

/** @brief 请求受理结果；数值与 ProtocolCode 一致，零转换开销。 */
typedef enum
{
    MOTOR_CONTROL_ACCEPTED = 1,
    MOTOR_CONTROL_INVALID = 4,
    MOTOR_CONTROL_DENIED = 5,
    MOTOR_CONTROL_BUSY = 6,
    MOTOR_CONTROL_PERSIST_FAILED = 8,
    MOTOR_CONTROL_OUT_OF_RANGE = 11,
    MOTOR_CONTROL_FAULT = 17
} MotorControlResult;

/** @brief 标定类型；带 Hall 的联合标定完成后自动保存到 Flash。 */
typedef enum
{
    MOTOR_CALIBRATION_NONE,
    MOTOR_CALIBRATION_ENCODER_LINEARIZATION,
    MOTOR_CALIBRATION_ELECTRICAL_ZERO,
    MOTOR_CALIBRATION_MECHANICAL_ZERO,
    MOTOR_CALIBRATION_PHASE_RESISTANCE = 5,
    MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO = 4
} MotorCalibrationType;

/** @brief 状态机保存的真实标定终态；成功只在实际保存后的 COMPLETE 发布。 */
typedef enum
{
    MOTOR_CALIBRATION_RESULT_NONE,
    MOTOR_CALIBRATION_RESULT_RUNNING,
    MOTOR_CALIBRATION_RESULT_COMPLETED,
    MOTOR_CALIBRATION_RESULT_CANCELLED,
    MOTOR_CALIBRATION_RESULT_FAILED
} MotorCalibrationResult;

/** @brief 关相后的标定交接，依次由快拍、前台和监督拍推进。 */
typedef enum
{
    MOTOR_CALIBRATION_NO_HANDOFF,
    MOTOR_CALIBRATION_AWAITING_PUBLICATION,
    MOTOR_CALIBRATION_AWAITING_COMPLETION
} MotorCalibrationHandoff;

/** @brief 监督单写的电机 NTC，时间戳按毫秒回绕；无首样本时 valid 为 false。 */
typedef struct
{
    float celsius;
    uint32_t sample_ms;
    bool valid;
} MotorTemperatureTelemetry;

/** @brief 外环单写的输出反馈；计数来自实际完成的 ADC 快拍。 */
typedef struct
{
    float hall_position_rad, tracked_position_rad, speed_rad_s, zero_rad, gear_ratio;
    uint32_t sample_ms, sample_counter;
    uint16_t flags;
    int8_t direction;
} MotorOutputTelemetry;

/** @brief 输出目标换算所需的轴角与安装关系。 */
typedef struct
{
    float motor_position_rad, output_position_rad, gear_ratio;
    int8_t direction;
} MotorOutputCoordinates;

enum
{
    MOTOR_WARNING_OUTER_DELAY = 1U << 3U
};

/** @brief 同模式易失目标；位置 rad、速度 rad/s、电流 A、电压 V、电角频率 Hz。 */
typedef struct
{
    uint16_t mode;
    float position_rad, speed_rad_s, iq_a, vq_v, frequency_hz, id_a, vd_v;
} MotorTarget;

/** @brief 一组物理功率输出；板级或夹具在启动时绑定。 */
typedef struct
{
    void (*enable)(void);
    void (*disable)(void);
    bool (*phases_disabled)(void);
    void (*set_duty)(float phase_a, float phase_b, float phase_c);
    void (*select_phases)(uint8_t mask);
} MotorPowerOutput;

/** @brief 状态机借用的轴对象；其寿命覆盖本实例。 */
typedef struct
{
    const MotorConfiguration *configuration;
    MotorControlState *motor;
    FocState *foc;
    PiController *speed_pi;
    EncoderState *rotor_encoder;
    SensorlessStartupState *sensorless_startup;
    MotorOuterLoop *outer;
    EncoderCalibrationSession *calibration;
    const MotorTemperatureTelemetry *motor_temperature;
    const MotorOutputTelemetry *output;
    const MotorPowerOutput *power;
} MotorStateMachineBindings;

/** @brief 一根轴的功率许可、故障、请求和会话编号。 */
typedef struct MotorStateMachine
{
    MotorState state;
    MotorStateMachineBindings drive;
    MotorFaultRecovery recovery;
    volatile MotorCalibrationType calibration_type;
    volatile uint32_t calibration_result_epoch, calibration_saved_epoch;
    volatile MotorCalibrationResult calibration_result;
    volatile MotorFaultCode calibration_failure;
    uint32_t epoch;
    volatile uint32_t host_feedback_ms;
    volatile uint32_t supervisor_ticks, outer_ticks;
    volatile uint32_t phase_enable_epoch;
    volatile uint32_t fast_sample_ticks;
    uint32_t observed_fast_sample_ticks;
    volatile bool stop_pending;
    volatile MotorCalibrationHandoff calibration_handoff;
    volatile uint32_t motion_renewed_ms;
    volatile bool motion_lease_active;
    volatile bool parameters_updating;
    volatile bool maintenance_capture;
    bool start_pending;
    volatile bool fast_samples_fresh;
    volatile uint16_t outer_warnings;
    bool starts_locked;
} MotorStateMachine;

/** @brief 各执行上下文完成的拍数。 */
typedef struct
{
    uint32_t fast_ticks;
    uint32_t supervisor_ticks;
    uint32_t outer_ticks;
} MotorRuntimeProgress;

/**
 * @brief 初始化本轴状态为 IDLE，在采样开放前调用一次。
 * @param machine 调用方持有的实例状态。
 * @param bindings 轴的控制对象及实际功率输出。
 */
void MotorStateMachine_Init(MotorStateMachine *machine, const MotorStateMachineBindings *bindings);

/**
 * @brief 快环先检查并关闭故障输出，再消费已准备的启相请求。
 * @param machine 调用方持有的实例状态。
 */
void MotorStateMachine_BeginFastTick(MotorStateMachine *machine);

/**
 * @brief 快拍结束时处理控制或标定结果，本拍发生故障时立即关相。
 * @param machine 调用方持有的实例状态。
 * @param outcome 本周期控制或标定结果。
 * @param epoch 执行控制或标定前读取的会话号。
 */
void MotorStateMachine_FinishFastTick(MotorStateMachine *machine,
                                      MotorTaskResult outcome,
                                      uint32_t epoch);

/**
 * @brief 登记停机请求并立即撤销本轴的启动和启相许可。
 * @param machine 调用方持有的实例状态。
 */
void MotorStateMachine_RequestStop(MotorStateMachine *machine);

/**
 * @brief 请求以零目标或当前位置启动明确控制模式。
 * @param machine 调用方持有的实例状态。
 * @param mode 内部控制模式编号。
 * @return 受理结果码。
 */
MotorControlResult MotorStateMachine_RequestStart(MotorStateMachine *machine,
                                                  MotorControlMode mode);

/**
 * @brief 请求仅本次上位机会话不限制位置行程的位置控制。
 * @param machine 调用方持有的实例。
 * @return 受理结果码。
 */
MotorControlResult MotorStateMachine_RequestHostPosition(MotorStateMachine *machine);

/**
 * @brief 为已受理的上位机不限位位置会话续期。
 * @param machine 调用方持有的实例。
 */
void MotorStateMachine_KeepHostPositionAlive(MotorStateMachine *machine);

/**
 * @brief 在原模式运行时校验并写入控制目标。
 * @param machine 调用方持有的实例状态。
 * @param target 调用期间有效的目标值。
 * @return 受理结果码。
 */
MotorControlResult MotorStateMachine_SetTarget(MotorStateMachine *machine,
                                               const MotorTarget *target);

/**
 * @brief 从空闲状态请求一项明确标定，受理后进入 CALIBRATION。
 * @param machine 调用方持有的实例状态。
 * @param calibration_type 标定类型。
 * @return 受理结果码。
 */
MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *machine,
                                                        MotorCalibrationType calibration_type);

/**
 * @brief 读取当前标定类型，完成或取消后返回 NONE。
 * @param machine 调用方持有的实例状态。
 * @return 当前标定类型。
 */
MotorCalibrationType MotorStateMachine_GetCalibrationType(const MotorStateMachine *machine);

/**
 * @brief 判断本快拍是否可执行当前标定算法。
 * @param machine 调用方持有的实例状态。
 * @return 可执行返回 true。
 */
bool MotorStateMachine_IsCalibrationRunnable(const MotorStateMachine *machine);

/**
 * @brief 读取待发布或保存的角度标定会话代际。
 * @param machine 调用方持有的实例状态。
 * @param calibration_epoch 非空输出指针。
 * @return 当前候选仍有效且已关相时返回 true。
 */
bool MotorStateMachine_ReadPendingCalibrationPublication(const MotorStateMachine *machine,
                                                         uint32_t *calibration_epoch);

/**
 * @brief 关相发布编码器结果后，在同一联合标定会话内转入电零位对齐。
 * @param machine 调用方持有的实例状态。
 */
void MotorStateMachine_ContinueElectricalZero(MotorStateMachine *machine);

/**
 * @brief 提交原会话的发布结果，成功后由监督层触发 COMPLETE。
 * @param machine 调用方持有的实例状态。
 * @param calibration_epoch 待提交会话的原代际。
 * @param publication_succeeded 候选是否已成功发布。
 */
void MotorStateMachine_CompleteCalibrationPublication(MotorStateMachine *machine,
                                                      uint32_t calibration_epoch,
                                                      bool publication_succeeded);

/**
 * @brief 核对恢复资格并同步清除当前可恢复锁存故障。
 * @param machine 调用方持有的实例状态。
 * @return 受理结果码。
 */
MotorControlResult MotorStateMachine_RequestFaultClear(MotorStateMachine *machine);

/**
 * @brief 读取运行期安全状态和关键任务进展。
 * @param machine 调用方持有的实例状态。
 * @param progress 输出各任务已完成拍数。
 * @return 健康时返回 true。
 */
bool MotorStateMachine_ReadRuntimeHealth(const MotorStateMachine *machine,
                                         MotorRuntimeProgress *progress);

/**
 * @brief 读取镜像确认所需的监督进展与采样健康。
 * @param machine 调用方持有的实例状态。
 * @param progress 输出已完成监督拍计数。
 * @return 健康时返回 true。
 */
bool MotorStateMachine_ReadBootHealth(MotorStateMachine *machine, uint32_t *progress);

/**
 * @brief 完成一次 2 kHz 状态监督和故障恢复检查。
 * @param machine 调用方持有的实例状态。
 */
void MotorStateMachine_SupervisorTick(MotorStateMachine *machine);

/**
 * @brief 在外环入口检查本轴是否允许执行外环控制并返回当前会话代际。
 * @param machine 所属轴的状态机。
 * @param epoch_out 输出本拍会话代际。
 * @return 本拍允许运行外环或准备启相时返回 true。
 */
bool MotorStateMachine_BeginOuterTick(const MotorStateMachine *machine, uint32_t *epoch_out);

/**
 * @brief 处理停机、安全检查与启相发布，推进外环拍计数。
 * @param machine 所属轴的状态机。
 * @param allowed BeginOuterTick 的返回值。
 * @param epoch BeginOuterTick 捕获的会话代际。
 */
void MotorStateMachine_FinishOuterTick(MotorStateMachine *machine, bool allowed, uint32_t epoch);

/**
 * @brief 永久禁止本次上电再启动，并登记停机请求。
 * @param machine 调用方持有的实例状态。
 * @return 已锁定返回 true。
 */
bool MotorStateMachine_LockStartsAndRequestStop(MotorStateMachine *machine);

/**
 * @brief 从该轴绑定的输出端读取三相是否实际关闭。
 * @param machine 已初始化的状态机。
 * @return 所有相通道关闭时返回 true。
 */
bool MotorStateMachine_ArePhasesDisabled(const MotorStateMachine *machine);

/**
 * @brief 查询是否已停止且数字输出实际关闭。
 * @param machine 调用方持有的实例状态。
 * @return 已安全停机返回 true。
 */
bool MotorStateMachine_IsStopped(const MotorStateMachine *machine);

/**
 * @brief 直接读取输出跟踪坐标及电机位置。
 * @param machine 已初始化的状态机。
 * @param coordinates 非空坐标接收对象。
 * @return 输出跟踪与快采样均有效且新鲜时返回 true。
 */
bool MotorStateMachine_ReadOutputCoordinates(const MotorStateMachine *machine,
                                             MotorOutputCoordinates *coordinates);

/**
 * @brief 检查电机 NTC 温度采样是否新鲜且数值有限。
 * @param machine 状态机实例。
 * @param now_ms 当前系统毫秒时钟。
 * @return 温度有效且未超时返回 true。
 */
bool MotorStateMachine_MotorTemperatureIsFresh(const MotorStateMachine *machine, uint32_t now_ms);

/**
 * @brief 检查 FOC 母线电压与三相电流采样是否为有限值。
 * @param foc FOC 状态对象。
 * @return 均为有限值返回 true。
 */
bool MotorStateMachine_ControlSampleIsFinite(const FocState *foc);

#endif
