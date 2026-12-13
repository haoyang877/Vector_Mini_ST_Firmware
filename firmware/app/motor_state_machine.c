#include "motor_state_machine_internal.h"

#include <math.h>
#include <string.h>
#include "application_config.h"
#include "axis_config.h"
#include "bsp_system.h"
#include "encoder_calibration.h"
#include "motor_control.h"
#include "motor_fault.h"
#include "motor_sensing.h"
#include "parameter_values.h"
#include "yg_protocol_common.h"

/* AT32F456 的链接脚本将这个纯函数单独放入快环 SRAM。 */
__attribute__((noinline)) MotorState MotorStateMachine_NextState(MotorState state,
                                                                 MotorStateEvent event)
{
    /* 故障事件优先于任何状态的正常出口。无法识别的状态或事件也进入故障。 */
    if ((unsigned)state > MOTOR_STATE_FAULT)
    {
        return MOTOR_STATE_FAULT;
    }
    switch (event)
    {
    case MOTOR_STATE_EVENT_RUN:
        return state == MOTOR_STATE_IDLE ? MOTOR_STATE_RUNNING : state;
    case MOTOR_STATE_EVENT_CALIBRATE:
        return state == MOTOR_STATE_IDLE ? MOTOR_STATE_CALIBRATION : state;
    case MOTOR_STATE_EVENT_STOP:
    case MOTOR_STATE_EVENT_COMPLETE:
        return state == MOTOR_STATE_RUNNING || state == MOTOR_STATE_CALIBRATION ? MOTOR_STATE_IDLE
                                                                                : state;
    case MOTOR_STATE_EVENT_CLEAR:
        return state == MOTOR_STATE_FAULT ? MOTOR_STATE_IDLE : state;
    case MOTOR_STATE_EVENT_FAULT:
    default:
        return MOTOR_STATE_FAULT;
    }
}

typedef enum
{
    PHASE_ENABLE_WAITING,
    PHASE_ENABLE_COMPLETED,
    PHASE_ENABLE_REJECTED
} PhaseEnableResult;

static PhaseEnableResult try_enable_permitted_phases(MotorStateMachine *machine);
static void disable_phases_and_end_session(MotorStateMachine *machine);
static void stop_on_unsafe_conditions(MotorStateMachine *machine, bool configuration_valid);

static bool fault_source_recovered(const MotorStateMachine *machine, MotorFaultCode fault)
{
    return fault == MOTOR_FAULT_NONE || MotorFault_SourceRecovered(machine->drive.configuration,
                                                                   &machine->recovery,
                                                                   machine->drive.foc,
                                                                   machine->drive.rotor_encoder,
                                                                   fault,
                                                                   machine->fast_samples_fresh,
                                                                   true);
}

static bool can_clear_fault(const MotorStateMachine *machine, MotorFaultCode fault, bool locked)
{
    if (machine->state != MOTOR_STATE_FAULT || !machine->drive.power->phases_disabled() ||
        !MotorStateMachine_HasValidAxisSamples(machine) || !fault_source_recovered(machine, fault))
    {
        return false;
    }
    if (!locked)
    {
        return EncoderCalibration_IsIdle(machine->drive.calibration) &&
               ParameterValue_ConfigurationValid(machine->drive.configuration);
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    uint32_t now_ms = BspSystem_TimeMs();
    return machine->drive.motor->fault_code == fault &&
           MotorStateMachine_MotorTemperatureIsFresh(machine, now_ms) &&
           MotorFault_ProtectionsRecovered(&machine->recovery, BspSystem_CycleCount(), now_ms);
#else
    return true;
#endif
}

static bool
acquire_fault_clear_lock(const MotorStateMachine *machine, MotorFaultCode fault, uint32_t *mask)
{
    if (!can_clear_fault(machine, fault, false))
    {
        return false;
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    /* 恢复驻留与故障字同一次提交，防止 ADC 或 NTC 插入新的锁存。 */
    *mask = BspSystem_EnterCritical();
    if (!can_clear_fault(machine, fault, true))
    {
        BspSystem_ExitCritical(*mask);
        return false;
    }
#else
    (void)mask;
#endif
    return true;
}

static void release_fault_clear_lock(MotorStateMachine *machine, uint32_t mask, bool cleared)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    if (cleared)
    {
        MotorFault_ClearProtections(&machine->recovery);
    }
    BspSystem_ExitCritical(mask);
#else
    (void)machine;
    (void)mask;
    (void)cleared;
#endif
}

/* 前台、ADC 和慢拍在原调用点提交事件。状态及转换所需的功率动作在此决定。 */
bool MotorStateMachine_Transition(MotorStateMachine *machine,
                                  MotorStateEvent event,
                                  MotorCalibrationResult calibration_result)
{
    switch (event)
    {
    case MOTOR_STATE_EVENT_RUN:
    {
        PhaseEnableResult enable = try_enable_permitted_phases(machine);
        if (enable == PHASE_ENABLE_WAITING)
        {
            return false;
        }
        if (enable == PHASE_ENABLE_REJECTED)
        {
            event = MOTOR_STATE_EVENT_STOP;
            calibration_result = MOTOR_CALIBRATION_RESULT_FAILED;
            break;
        }
        if (machine->state == MOTOR_STATE_IDLE)
        {
            machine->state = MotorStateMachine_NextState(machine->state, event);
            machine->start_pending = false;
        }
        return true;
    }
    case MOTOR_STATE_EVENT_CALIBRATE:
        machine->state = MotorStateMachine_NextState(machine->state, event);
        if (MotorStateMachine_CalibrationRequiresPower(machine->calibration_type))
        {
            BspSystem_MemoryBarrier();
            machine->phase_enable_epoch = machine->epoch;
        }
        return true;
    case MOTOR_STATE_EVENT_CLEAR:
    {
        MotorFaultCode fault = (MotorFaultCode)machine->drive.motor->fault_code;
        uint32_t mask = 0U;
        if (!acquire_fault_clear_lock(machine, fault, &mask))
        {
            return false;
        }
        /* 先准备空闲状态，再原子释放快环故障门禁；遇到新故障仍保持锁存。 */
        machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
        machine->state = MotorStateMachine_NextState(machine->state, MOTOR_STATE_EVENT_CLEAR);
        bool cleared =
            BspSystem_CompareExchange32(&machine->drive.motor->fault_code, fault, MOTOR_FAULT_NONE);
        if (!cleared)
        {
            machine->state = MOTOR_STATE_FAULT;
        }
        release_fault_clear_lock(machine, mask, cleared);
        return cleared;
    }
    case MOTOR_STATE_EVENT_COMPLETE:
        if (machine->state != MOTOR_STATE_CALIBRATION || machine->stop_pending ||
            machine->drive.motor->fault_code != MOTOR_FAULT_NONE)
        {
            return false;
        }
        break;
    case MOTOR_STATE_EVENT_STOP:
        break;
    case MOTOR_STATE_EVENT_FAULT:
        if (machine->state == MOTOR_STATE_FAULT)
        {
            if (!machine->drive.power->phases_disabled())
            {
                machine->drive.power->disable();
            }
            return true;
        }
        break;
    default:
        return false;
    }

    bool calibration_was_active = machine->calibration_type != MOTOR_CALIBRATION_NONE;
    disable_phases_and_end_session(machine);

    /* 快拍可能在关相和归还工作区期间锁存真实故障，结算时优先保留该故障。 */
    uint32_t mask = BspSystem_EnterCritical();
    MotorFaultCode fault = (MotorFaultCode)machine->drive.motor->fault_code;
    machine->state = MotorStateMachine_NextState(
        machine->state, fault == MOTOR_FAULT_NONE ? event : MOTOR_STATE_EVENT_FAULT);
    if (calibration_was_active)
    {
        MotorStateMachine_RecordCalibrationOutcome(machine, event, fault, calibration_result);
    }
    if (event == MOTOR_STATE_EVENT_STOP)
    {
        machine->stop_pending = false;
    }
    BspSystem_ExitCritical(mask);
    return true;
}

void MotorStateMachine_Init(MotorStateMachine *machine, const MotorStateMachineBindings *bindings)
{
    memset(machine, 0, sizeof(*machine));
    machine->drive = *bindings;
    machine->state = MOTOR_STATE_IDLE;
    machine->epoch = 2U;
    bindings->motor->control_mode = MOTOR_CONTROL_NONE;
    bindings->motor->host_position_unlimited = false;
}

#if MOTOR_FIVE_PROTECTIONS_ENABLED
bool MotorStateMachine_ControlSampleIsFinite(const FocState *foc)
{
    return isfinite(foc->bus_voltage_filtered_v) && isfinite(foc->phase_current_a.a) &&
           isfinite(foc->phase_current_a.b) && isfinite(foc->phase_current_a.c);
}
#endif

/* 启动和标定准入都读取本轴的实测输入。启相前由 ADC 再次复核。 */
bool MotorStateMachine_HasValidAxisSamples(const MotorStateMachine *machine)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    return machine->fast_samples_fresh &&
           MotorCurrentOffsets_IsValid(machine->drive.configuration) &&
           MotorStateMachine_ControlSampleIsFinite(machine->drive.foc) &&
           isfinite(machine->drive.foc->bus_current_a);
#else
    return machine->fast_samples_fresh &&
           MotorCurrentOffsets_IsValid(machine->drive.configuration) &&
           isfinite(machine->drive.foc->bus_voltage_v) &&
           isfinite(machine->drive.foc->bus_voltage_filtered_v) &&
           isfinite(machine->drive.foc->phase_current_a.a) &&
           isfinite(machine->drive.foc->phase_current_a.b) &&
           isfinite(machine->drive.foc->phase_current_a.c);
#endif
}

#if !MOTOR_FIVE_PROTECTIONS_ENABLED
static bool bus_voltage_within_operating_limits(const FocState *foc)
{
    float filtered_v = foc->bus_voltage_filtered_v;
    return filtered_v >= BUS_VOLTAGE_ENABLE_MIN_V && filtered_v <= BUS_VOLTAGE_ENABLE_MAX_V &&
           foc->bus_voltage_v < BUS_VOLTAGE_HARD_OVERVOLTAGE_V;
}
#endif

bool MotorStateMachine_MeasurementsAllowEnable(const MotorStateMachine *machine)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    return machine->fast_samples_fresh &&
           MotorCurrentOffsets_IsValid(machine->drive.configuration) &&
           MotorFault_ElectricalCanStart(machine->drive.foc) &&
           MotorStateMachine_MotorTemperatureIsFresh(machine, BspSystem_TimeMs()) &&
           machine->drive.motor_temperature->celsius <= MOTOR_PROTECTION_TEMPERATURE_TRIP_C;
#else
    return MotorStateMachine_HasValidAxisSamples(machine) &&
           bus_voltage_within_operating_limits(machine->drive.foc);
#endif
}

bool MotorStateMachine_ControlModeQualified(const MotorStateMachine *machine, MotorControlMode mode)
{
    bool sensorless =
        mode == MOTOR_CONTROL_CURRENT && machine->drive.motor->uses_sensorless_feedback;
    return MotorControlMode_IsValid(mode) &&
           machine->drive.configuration->application.axis_profile_valid &&
           machine->drive.configuration->configuration_confirmed &&
           (sensorless || Encoder_IsOnline(machine->drive.rotor_encoder)) &&
           (sensorless || MotorControlMode_IsOpenLoop(mode) ||
            (Encoder_GetCalibrationFlag(&machine->drive.configuration->device.encoder) &
             ENC_CALIB_ALL) == ENC_CALIB_ALL);
}

bool MotorStateMachine_AdvanceSessionEpoch(MotorStateMachine *machine)
{
    if (machine->epoch == UINT32_MAX)
    {
        machine->epoch_exhausted = true;
        return false;
    }
    ++machine->epoch;
    return true;
}

void MotorStateMachine_ResetTargetsAndControllers(MotorStateMachine *machine)
{
    MotorControlState *motor = machine->drive.motor;
    motor->id_target_a = 0.0f;
    motor->iq_target_a = 0.0f;
    motor->vq_target_v = 0.0f;
    motor->vd_target_v = 0.0f;
    motor->open_loop_frequency_hz = 0.0f;
    motor->open_loop_angle_rad = 0.0f;
    motor->speed_target_rad_s = 0.0f;
    motor->speed_ramped_rad_s = 0.0f;
    motor->position_reference_rad = 0.0f;
    motor->position_target_reached = false;
    motor->position_velocity_filtered_rad_s = 0.0f;
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    motor->roll_phase_overlimit_ticks = 0U;
#endif
    machine->drive.foc->current_dq_a.d = 0.0f;
    machine->drive.foc->current_dq_a.q = 0.0f;
    Foc_ResetCurrent(machine->drive.foc);
    PiController_Reset(machine->drive.speed_pi);
    SensorlessStartup_Reset(machine->drive.sensorless_startup);
    MotorOuterLoop_RequestReset(machine->drive.outer);
}

void MotorStateMachine_DisablePhasesOnFault(MotorStateMachine *machine)
{
    if (machine->drive.motor->fault_code != MOTOR_FAULT_NONE &&
        ((MOTOR_FIVE_PROTECTIONS_ENABLED && machine->state != MOTOR_STATE_FAULT) ||
         !machine->drive.power->phases_disabled()))
    {
        machine->drive.power->disable();
    }
}

void MotorStateMachine_ReadOuterInputs(MotorStateMachine *machine, MotorOuterWork *work)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    work->owner = machine;
    work->allowed = false;
    for (unsigned attempt = 0U; attempt < 2U; ++attempt)
    {
        uint32_t fast = machine->fast_sample_ticks;
        BspSystem_MemoryBarrier();
        work->epoch = machine->epoch;
        work->motor = *machine->drive.motor;
        work->speed_pi = *machine->drive.speed_pi;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        bool measurements_allow_outer =
            MotorStateMachine_ControlSampleIsFinite(machine->drive.foc) &&
            machine->fast_samples_fresh;
#else
        bool measurements_allow_outer = true;
#endif
        BspSystem_MemoryBarrier();
        if (fast == machine->fast_sample_ticks)
        {
            work->allowed = (machine->state == MOTOR_STATE_RUNNING || machine->start_pending) &&
                            work->motor.control_mode != MOTOR_CONTROL_NONE &&
                            work->motor.fault_code == MOTOR_FAULT_NONE && !machine->stop_pending &&
                            !machine->starts_locked && measurements_allow_outer;
            break;
        }
    }
    BspSystem_ExitControlCritical(mask);
}

/* 空闲且没有启动请求时，监督逻辑无需扫描整套电机参数。 */
static bool active_configuration_valid(const MotorStateMachine *machine)
{
    return (!machine->start_pending && machine->state != MOTOR_STATE_RUNNING &&
            machine->state != MOTOR_STATE_CALIBRATION) ||
           ParameterValue_ConfigurationValid(machine->drive.configuration);
}

void MotorStateMachine_CommitOuterResult(MotorStateMachine *machine, const MotorOuterWork *work)
{
    if (work->owner != machine)
    {
        return;
    }
    bool configuration_valid = machine->parameters_updating || active_configuration_valid(machine);
    uint32_t mask = BspSystem_EnterControlCritical();
    if (machine->stop_pending)
    {
        (void)MotorStateMachine_Transition(
            machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_CANCELLED);
    }
    bool current_work = work->allowed && !machine->epoch_exhausted &&
                        work->epoch == machine->epoch &&
                        work->motor.control_mode == machine->drive.motor->control_mode;
    if (current_work && work->motor.fault_code != MOTOR_FAULT_NONE)
    {
        MotorFault_Report(machine->drive.motor, (MotorFaultCode)work->motor.fault_code);
    }
    stop_on_unsafe_conditions(machine, configuration_valid);
    bool uses_outer_loop = machine->drive.motor->control_mode == MOTOR_CONTROL_SPEED ||
                           machine->drive.motor->control_mode == MOTOR_CONTROL_POSITION;
    bool outer_ready = !uses_outer_loop || MotorOuterLoop_IsReady(machine->drive.outer);
    bool can_commit = current_work && machine->drive.motor->fault_code == MOTOR_FAULT_NONE &&
                      !machine->stop_pending && !machine->starts_locked;
    if (can_commit && outer_ready)
    {
        if (uses_outer_loop)
        {
            MotorControlState *motor = machine->drive.motor;
            motor->id_target_a = work->motor.id_target_a;
            motor->iq_target_a = work->motor.iq_target_a;
            motor->uses_speed_ramp = work->motor.uses_speed_ramp;
            motor->speed_ramped_rad_s = work->motor.speed_ramped_rad_s;
            motor->position_reference_rad = work->motor.position_reference_rad;
            motor->position_target_reached = work->motor.position_target_reached;
            motor->position_velocity_filtered_rad_s = work->motor.position_velocity_filtered_rad_s;
            motor->position_trajectory_speed_rad_s = work->motor.position_trajectory_speed_rad_s;
            motor->position_trajectory_acceleration_rad_s2 =
                work->motor.position_trajectory_acceleration_rad_s2;
            *machine->drive.speed_pi = work->speed_pi;
        }
        /* ADC 可随时确认已有许可。只给仍待启动的轴登记一次。 */
        if (machine->phase_enable_epoch == 0U && machine->state == MOTOR_STATE_IDLE &&
            machine->start_pending)
        {
            BspSystem_MemoryBarrier();
            machine->phase_enable_epoch = work->epoch;
        }
    }
    else if (!can_commit && work->allowed)
    {
        MotorOuterLoop_RequestReset(machine->drive.outer);
    }
    ++machine->outer_ticks;
    BspSystem_ExitControlCritical(mask);
}

static PhaseEnableResult try_enable_permitted_phases(MotorStateMachine *machine)
{
    uint32_t epoch = machine->phase_enable_epoch;
    bool permitted = false;
    bool measurements_allowed = false;
    if (epoch == machine->epoch && !machine->epoch_exhausted && !machine->starts_locked &&
        !machine->parameters_updating)
    {
        if (machine->state == MOTOR_STATE_IDLE && machine->start_pending)
        {
            MotorControlMode mode = machine->drive.motor->control_mode;
            bool uses_outer = mode == MOTOR_CONTROL_SPEED || mode == MOTOR_CONTROL_POSITION;
            permitted = MotorStateMachine_ControlModeQualified(machine, mode) &&
                        (!uses_outer || MotorOuterLoop_IsReady(machine->drive.outer));
            measurements_allowed = MotorStateMachine_MeasurementsAllowEnable(machine);
        }
        else if (machine->state == MOTOR_STATE_CALIBRATION)
        {
            permitted = MotorStateMachine_CalibrationRequiresPower(machine->calibration_type) &&
                        machine->calibration_handoff == MOTOR_CALIBRATION_NO_HANDOFF &&
                        MotorStateMachine_CalibrationQualified(machine, machine->calibration_type);
            measurements_allowed =
                MotorStateMachine_MeasurementsAllowCalibration(machine, machine->calibration_type);
        }
    }
    /* 已受理且仍合法的 AT32 会话等待有效数据或越限驻留。 */
    if (MOTOR_FIVE_PROTECTIONS_ENABLED && permitted && !measurements_allowed)
    {
        return PHASE_ENABLE_WAITING;
    }
    machine->phase_enable_epoch = 0U;
    if (permitted && measurements_allowed)
    {
        machine->drive.power->enable();
        if (MOTOR_FIVE_PROTECTIONS_ENABLED || !machine->drive.power->phases_disabled())
        {
            return PHASE_ENABLE_COMPLETED;
        }
    }
    return PHASE_ENABLE_REJECTED;
}

void MotorStateMachine_BeginFastTick(MotorStateMachine *machine)
{
    if (!MOTOR_FIVE_PROTECTIONS_ENABLED &&
        machine->drive.motor->control_mode == MOTOR_CONTROL_NONE &&
        isfinite(machine->drive.foc->bus_voltage_v) &&
        machine->drive.foc->bus_voltage_v >= BUS_VOLTAGE_HARD_OVERVOLTAGE_V)
    {
        MotorFault_Report(machine->drive.motor, MOTOR_FAULT_OVERVOLTAGE);
    }
    if (!machine->drive.configuration->application.axis_profile_valid &&
        (!machine->drive.power->phases_disabled() ||
         machine->drive.motor->control_mode != MOTOR_CONTROL_NONE))
    {
        MotorFault_Report(machine->drive.motor, MOTOR_FAULT_INVALID_PARAMETERS);
    }
    MotorFaultCode fault = (MotorFaultCode)machine->drive.motor->fault_code;
    if (machine->stop_pending || fault != MOTOR_FAULT_NONE)
    {
        const MotorPowerOutput *power = machine->drive.power;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        machine->phase_enable_epoch = 0U;
        if (machine->stop_pending || machine->state != MOTOR_STATE_FAULT ||
            !power->phases_disabled())
        {
            power->disable();
        }
#else
        bool outputs_active = !power->phases_disabled();
        if (outputs_active && fault != MOTOR_FAULT_NONE)
        {
            power->disable();
            outputs_active = !power->phases_disabled();
        }
        machine->phase_enable_epoch = 0U;
        if (outputs_active)
        {
            power->disable();
        }
#endif
        return;
    }
    if (machine->phase_enable_epoch != 0U)
    {
        (void)MotorStateMachine_Transition(
            machine, MOTOR_STATE_EVENT_RUN, MOTOR_CALIBRATION_RESULT_NONE);
    }
}

/* STOP 先撤销启相许可。慢拍关相并结束会话，已有故障优先回到 FAULT。 */
static void revoke_enable_and_request_stop(MotorStateMachine *machine)
{
    machine->stop_pending = true;
    machine->phase_enable_epoch = 0U;
    machine->start_pending = false;
    BspSystem_MemoryBarrier();
    machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
    machine->drive.motor->host_position_unlimited = false;
    machine->host_feedback_ms = 0U;
}

void MotorStateMachine_RequestStop(MotorStateMachine *machine)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    revoke_enable_and_request_stop(machine);
    BspSystem_ExitControlCritical(mask);
}

static void disable_phases_and_end_session(MotorStateMachine *machine)
{
    machine->motion_lease_active = false;
    bool calibration_was_active = machine->calibration_type != MOTOR_CALIBRATION_NONE;
    machine->phase_enable_epoch = 0U;
    machine->start_pending = false;
    machine->calibration_type = MOTOR_CALIBRATION_NONE;
    machine->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
    BspSystem_MemoryBarrier();
    machine->drive.power->disable();
    if (calibration_was_active)
    {
        EncoderCalibration_Cancel(machine->drive.calibration);
    }
    machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
    MotorStateMachine_ResetTargetsAndControllers(machine);
    machine->drive.motor->host_position_unlimited = false;
    machine->host_feedback_ms = 0U;
    (void)MotorStateMachine_AdvanceSessionEpoch(machine);
    machine->epoch_exhausted = machine->epoch == UINT32_MAX;
}

bool MotorStateMachine_LockStartsAndRequestStop(MotorStateMachine *machine)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    bool accepted = !machine->epoch_exhausted;
    if (accepted)
    {
        machine->starts_locked = true;
        revoke_enable_and_request_stop(machine);
    }
    BspSystem_ExitControlCritical(mask);
    return accepted;
}

void MotorStateMachine_FinishFastTick(MotorStateMachine *machine,
                                      MotorTaskResult outcome,
                                      uint32_t epoch)
{
    ++machine->fast_sample_ticks;
    if (epoch != machine->epoch || machine->epoch_exhausted || machine->stop_pending)
    {
        if (MOTOR_FIVE_PROTECTIONS_ENABLED && machine->stop_pending)
        {
            machine->drive.power->disable();
        }
        else
        {
            MotorStateMachine_DisablePhasesOnFault(machine);
        }
        return;
    }
    switch (outcome.result)
    {
    case MOTOR_TASK_FAILED:
        if (outcome.error == MOTOR_FAULT_NONE)
        {
            (void)MotorStateMachine_Transition(
                machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        }
        else
        {
            MotorFault_Report(machine->drive.motor, outcome.error);
        }
        break;
    case MOTOR_TASK_STOP_REQUESTED:
        revoke_enable_and_request_stop(machine);
        if (MOTOR_FIVE_PROTECTIONS_ENABLED)
        {
            machine->drive.power->disable();
        }
        break;
    case MOTOR_TASK_COMPLETED:
        if (machine->calibration_type == MOTOR_CALIBRATION_PHASE_RESISTANCE)
        {
            (void)MotorStateMachine_Transition(
                machine, MOTOR_STATE_EVENT_COMPLETE, MOTOR_CALIBRATION_RESULT_COMPLETED);
            break;
        }
        /* 其他标定仍需发布和保存。 */
        /* fall through */
    case MOTOR_TASK_FINALIZE:
        if (machine->state == MOTOR_STATE_CALIBRATION &&
            machine->calibration_type != MOTOR_CALIBRATION_NONE &&
            (outcome.result == MOTOR_TASK_COMPLETED ||
             machine->calibration_type == MOTOR_CALIBRATION_ENCODER_LINEARIZATION))
        {
            /* AT32 执行关相后发布；实际关相由安装与 Flash 入口检查。 */
            machine->phase_enable_epoch = 0U;
            machine->drive.power->disable();
            BspSystem_MemoryBarrier();
            if (MOTOR_FIVE_PROTECTIONS_ENABLED || machine->drive.power->phases_disabled())
            {
                machine->calibration_handoff = MOTOR_CALIBRATION_AWAITING_PUBLICATION;
            }
            else
            {
                (void)MotorStateMachine_Transition(
                    machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
            }
        }
        break;
    default:
        break;
    }
    MotorStateMachine_DisablePhasesOnFault(machine);
}

/* 监督拍处理 STOP、标定完成和故障，Loader 仅读取健康进展。 */
static void stop_on_unsafe_conditions(MotorStateMachine *machine, bool configuration_valid)
{
    if (machine->drive.motor->fault_code == MOTOR_FAULT_NONE)
    {
        if (machine->state == MOTOR_STATE_RUNNING || machine->start_pending)
        {
            if (configuration_valid &&
                MotorStateMachine_ControlModeQualified(machine,
                                                       machine->drive.motor->control_mode) &&
                (MOTOR_FIVE_PROTECTIONS_ENABLED ||
                 (MotorStateMachine_MeasurementsAllowEnable(machine) &&
                  (machine->state != MOTOR_STATE_RUNNING ||
                   !machine->drive.power->phases_disabled()))))
            {
                return;
            }
        }
        else if (machine->state == MOTOR_STATE_CALIBRATION)
        {
            if (MotorStateMachine_CalibrationCanContinue(machine, configuration_valid))
            {
                return;
            }
        }
        else
        {
            if (!MOTOR_FIVE_PROTECTIONS_ENABLED && machine->state == MOTOR_STATE_IDLE &&
                !machine->drive.power->phases_disabled())
            {
                machine->drive.power->disable();
            }
            return;
        }
        (void)MotorStateMachine_Transition(
            machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_FAILED);
        return;
    }
    (void)MotorStateMachine_Transition(
        machine, MOTOR_STATE_EVENT_FAULT, MOTOR_CALIBRATION_RESULT_FAILED);
}

void MotorStateMachine_SupervisorTick(MotorStateMachine *machine)
{
    if ((machine->motion_lease_active &&
         (uint32_t)(BspSystem_TimeMs() - machine->motion_renewed_ms) >= PROTOCOL_MOTION_LEASE_MS) ||
        (machine->drive.motor->host_position_unlimited &&
         (uint32_t)(BspSystem_TimeMs() - machine->host_feedback_ms) >= PROTOCOL_MOTION_LEASE_MS))
    {
        machine->motion_lease_active = false;
        MotorFault_Report(machine->drive.motor, MOTOR_FAULT_CAN_DISCONNECTED);
        MotorStateMachine_RequestStop(machine);
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    /* 采样资格、窗口与故障提交共用快拍快照，避免恢复 ADC 插入旧的失效判断。 */
    uint32_t protection_mask = BspSystem_EnterCritical();
#endif
    uint32_t sample_ticks = machine->fast_sample_ticks;
    machine->fast_samples_fresh = sample_ticks != machine->observed_fast_sample_ticks;
    machine->observed_fast_sample_ticks = sample_ticks;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    if (!machine->fast_samples_fresh)
    {
        /* 无 IRQ 也撤销连续性，防止 DWT 整圈停采后把旧窗口误当作连续采样。 */
        MotorFault_BreakElectricalContinuity(&machine->recovery);
    }
    BspSystem_ExitCritical(protection_mask);
#endif
    if (machine->stop_pending)
    {
        (void)MotorStateMachine_Transition(
            machine, MOTOR_STATE_EVENT_STOP, MOTOR_CALIBRATION_RESULT_CANCELLED);
    }
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    MotorFault_UpdateRecovery(
        &machine->recovery, machine->drive.foc, (MotorFaultCode)machine->drive.motor->fault_code);
#endif
    bool configuration_valid = machine->parameters_updating || active_configuration_valid(machine);
    uint32_t mask = BspSystem_EnterControlCritical();
    if (machine->calibration_handoff == MOTOR_CALIBRATION_AWAITING_COMPLETION)
    {
        (void)MotorStateMachine_Transition(
            machine, MOTOR_STATE_EVENT_COMPLETE, MOTOR_CALIBRATION_RESULT_COMPLETED);
    }
    stop_on_unsafe_conditions(machine, configuration_valid);
    ++machine->supervisor_ticks;
    BspSystem_ExitControlCritical(mask);
}
