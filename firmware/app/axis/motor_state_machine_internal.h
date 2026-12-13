#ifndef MOTOR_STATE_MACHINE_INTERNAL_H
#define MOTOR_STATE_MACHINE_INTERNAL_H

#include "motor_state_machine.h"

/**
 * @brief 判断指定标定类型是否需要使能功率输出。
 * @param calibration_type 待查询的标定类型。
 * @return 需要使能功率桥返回 true，否则返回 false。
 */
static inline bool MotorStateMachine_CalibrationRequiresPower(MotorCalibrationType calibration_type)
{
    return calibration_type == MOTOR_CALIBRATION_ENCODER_LINEARIZATION ||
           calibration_type == MOTOR_CALIBRATION_ELECTRICAL_ZERO ||
           calibration_type == MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO ||
           calibration_type == MOTOR_CALIBRATION_PHASE_RESISTANCE;
}

/**
 * @brief 检查当前轴是否具备有效快环采样与在线反馈。
 * @param machine 状态机实例。
 * @return 满足采样与反馈前提返回 true，否则返回 false。
 */
bool MotorStateMachine_HasValidAxisSamples(const MotorStateMachine *machine);

/**
 * @brief 检查当前测量值是否允许使能功率输出。
 * @param machine 状态机实例。
 * @return 母线、电流偏置及温度等测量均允许启相返回 true。
 */
bool MotorStateMachine_MeasurementsAllowEnable(const MotorStateMachine *machine);

/**
 * @brief 检查指定控制模式是否满足当前轴配置与编码器标定资格。
 * @param machine 状态机实例。
 * @param mode 目标控制模式。
 * @return 允许运行该控制模式返回 true，否则返回 false。
 */
bool MotorStateMachine_ControlModeQualified(const MotorStateMachine *machine,
                                            MotorControlMode mode);

/**
 * @brief 检查电机 NTC 温度采样是否新鲜且数值有限。
 * @param machine 状态机实例。
 * @param now_ms 当前系统毫秒时钟。
 * @return 温度有效且未超时返回 true，否则返回 false。
 */
bool MotorStateMachine_MotorTemperatureIsFresh(const MotorStateMachine *machine, uint32_t now_ms);

#if MOTOR_FIVE_PROTECTIONS_ENABLED
/**
 * @brief 检查 FOC 关键控制采样是否为有限值。
 * @param foc FOC 状态对象。
 * @return 母线电压与三相电流均为有限值时返回 true。
 */
bool MotorStateMachine_ControlSampleIsFinite(const FocState *foc);
#endif

/**
 * @brief 推进当前轴的会话代际编号，用于失效旧外环或标定交接。
 * @param machine 状态机实例。
 * @return 未耗尽代际并成功递增返回 true，否则标记耗尽并返回 false。
 */
bool MotorStateMachine_AdvanceSessionEpoch(MotorStateMachine *machine);

/**
 * @brief 清零各模式控制目标并复位电流、速度、无感启动与外环控制器。
 * @param machine 状态机实例。
 */
void MotorStateMachine_ResetTargetsAndControllers(MotorStateMachine *machine);

/**
 * @brief 在存在锁存故障且相位未安全关断时立即请求关相。
 * @param machine 状态机实例。
 */
void MotorStateMachine_DisablePhasesOnFault(MotorStateMachine *machine);

/**
 * @brief 提交单个状态机事件并执行对应的功率动作与会话收尾。
 * @param machine 状态机实例。
 * @param event 本次提交的状态迁移事件。
 * @param calibration_result 结束标定会话时要发布的标定结果。
 * @return 事件已接受并完成状态提交返回 true，否则返回 false。
 */
bool MotorStateMachine_Transition(MotorStateMachine *machine,
                                  MotorStateEvent event,
                                  MotorCalibrationResult calibration_result);

/**
 * @brief 检查当前轴配置和反馈是否满足指定标定类型的准入资格。
 * @param machine 状态机实例。
 * @param kind 待检查的标定类型。
 * @return 满足全部准入前提返回 true，否则返回 false。
 */
bool MotorStateMachine_CalibrationQualified(const MotorStateMachine *machine,
                                            MotorCalibrationType kind);

/**
 * @brief 检查当前实时测量值是否允许启动或维持指定标定类型。
 * @param machine 状态机实例。
 * @param kind 待检查的标定类型。
 * @return 允许该标定执行返回 true，否则返回 false。
 */
bool MotorStateMachine_MeasurementsAllowCalibration(const MotorStateMachine *machine,
                                                    MotorCalibrationType kind);

/**
 * @brief 检查运行中的标定会话在监督拍是否仍可继续执行。
 * @param machine 状态机实例。
 * @param configuration_valid 当前参数配置是否有效。
 * @return 允许继续运行或正处于发布交接期返回 true，需终止返回 false。
 */
bool MotorStateMachine_CalibrationCanContinue(const MotorStateMachine *machine,
                                              bool configuration_valid);

/**
 * @brief 在标定会话退出临界区内发布标定失败码与最终结果。
 * @param machine 状态机实例。
 * @param event 导致标定结束的状态事件。
 * @param fault 结算时观察到的锁存故障码。
 * @param calibration_result 初始结算的标定结果。
 */
void MotorStateMachine_RecordCalibrationOutcome(MotorStateMachine *machine,
                                                MotorStateEvent event,
                                                MotorFaultCode fault,
                                                MotorCalibrationResult calibration_result);

#endif /* MOTOR_STATE_MACHINE_INTERNAL_H */
