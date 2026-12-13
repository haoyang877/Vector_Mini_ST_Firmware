#include "motor_state_machine_internal.h"

#include <math.h>
#include "application_config.h"
#include "bsp_system.h"
#include "encoder_calibration.h"
#include "motor_fault.h"
#include "parameter_values.h"
#include "phase_resistance.h"

/* 标定准入判定、会话发起及后台发布交接，与五态实时主循环物理分离。 */

bool MotorStateMachine_CalibrationQualified(const MotorStateMachine *machine,
                                            MotorCalibrationType kind)
{
    if (!machine->drive.configuration->application.axis_profile_valid ||
        !Encoder_IsOnline(machine->drive.rotor_encoder))
    {
        return false;
    }
    if (!MotorStateMachine_CalibrationRequiresPower(kind))
    {
        return true;
    }
    const MotorConfiguration *config = machine->drive.configuration;
    if (kind == MOTOR_CALIBRATION_PHASE_RESISTANCE &&
        (machine->drive.power->select_phases == NULL ||
         config->application.current_limit_a < PHASE_RESISTANCE_HIGH_CURRENT_A ||
         !(config->model.motor_phase_resistance_ohm > 0.0f) ||
         !(config->model.motor_d_inductance_h > 0.0f)))
    {
        return false;
    }
    if (kind == MOTOR_CALIBRATION_ENCODER_LINEARIZATION && config->preset != NULL)
    {
        const SensorlessStartupConfig *startup = config->preset->startup;
        float budget =
            fminf(config->model.calibration_current_a, config->application.current_limit_a);
        float motor_limit_rad_s =
            MOTOR_CALIBRATION_OUTPUT_SPEED_LIMIT_RAD_S * config->preset->gear_ratio;
        if (!(fabsf(config->preset->calibration_speed_rad_s) <= motor_limit_rad_s) ||
            !(fabsf(startup->target_electrical_velocity_rad_s) <=
              motor_limit_rad_s * (float)config->model.motor_pole_pairs) ||
            budget < startup->align_current_a ||
            budget * budget < startup->startup_iq_a * startup->startup_iq_a +
                                  startup->startup_id_a * startup->startup_id_a)
        {
            return false;
        }
    }
    return config->configuration_confirmed &&
           ((kind != MOTOR_CALIBRATION_ELECTRICAL_ZERO &&
             kind != MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO) ||
            (Encoder_GetCalibrationFlag(&machine->drive.configuration->device.encoder) &
             ENC_CALIB_LINEARIZED) != 0U);
}

bool MotorStateMachine_MeasurementsAllowCalibration(const MotorStateMachine *machine,
                                                    MotorCalibrationType kind)
{
    return MotorStateMachine_CalibrationRequiresPower(kind)
               ? MotorStateMachine_MeasurementsAllowEnable(machine)
               : MotorStateMachine_HasValidAxisSamples(machine);
}

bool MotorStateMachine_CalibrationCanContinue(const MotorStateMachine *machine,
                                              bool configuration_valid)
{
    MotorCalibrationType kind = machine->calibration_type;
    bool running_valid =
        configuration_valid && MotorStateMachine_CalibrationQualified(machine, kind);
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    bool power_valid =
        MotorStateMachine_CalibrationRequiresPower(kind)
            ? machine->phase_enable_epoch != 0U || !machine->drive.power->phases_disabled()
            : machine->drive.power->phases_disabled();
    running_valid = running_valid &&
                    MotorStateMachine_MeasurementsAllowCalibration(machine, kind) && power_valid;
#endif
    /* ADC 可在监督检查期间关相并发布交接；只对同一运行阶段锁存故障。 */
    return running_valid || machine->calibration_handoff != MOTOR_CALIBRATION_NO_HANDOFF ||
           machine->calibration_type != kind;
}

void MotorStateMachine_RecordCalibrationOutcome(MotorStateMachine *machine,
                                                MotorStateEvent event,
                                                MotorFaultCode fault,
                                                MotorCalibrationResult calibration_result)
{
    if (fault != MOTOR_FAULT_NONE ||
        (!MOTOR_FIVE_PROTECTIONS_ENABLED && event == MOTOR_STATE_EVENT_COMPLETE &&
         !machine->drive.power->phases_disabled()))
    {
        calibration_result = MOTOR_CALIBRATION_RESULT_FAILED;
    }
    machine->calibration_failure = fault;
    BspSystem_MemoryBarrier();
    machine->calibration_result = calibration_result;
}

/* IDLE → CALIBRATION：完成算法、关相、发布和保存后，监督拍才结束标定。 */
MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *machine,
                                                        MotorCalibrationType calibration_type)
{
    if (machine->drive.parameter_revision != NULL &&
        *machine->drive.parameter_revision == UINT32_MAX)
    {
        return MOTOR_CONTROL_OUT_OF_RANGE;
    }
    if (calibration_type <= MOTOR_CALIBRATION_NONE ||
        (calibration_type > MOTOR_CALIBRATION_MECHANICAL_ZERO &&
         calibration_type != MOTOR_CALIBRATION_PHASE_RESISTANCE))
    {
        return MOTOR_CONTROL_INVALID;
    }
    uint32_t mask = BspSystem_EnterControlCritical();
    MotorControlResult result = MOTOR_CONTROL_DENIED;
    if (machine->drive.motor->fault_code != MOTOR_FAULT_NONE)
    {
        result = MOTOR_CONTROL_FAULT;
    }
    else if ((machine->maintenance_capture &&
              calibration_type != MOTOR_CALIBRATION_PHASE_RESISTANCE) ||
             machine->parameters_updating || machine->start_pending || machine->stop_pending ||
             machine->starts_locked || !EncoderCalibration_IsIdle(machine->drive.calibration))
    {
        result = MOTOR_CONTROL_BUSY;
    }
    else if (machine->state == MOTOR_STATE_IDLE && !machine->epoch_exhausted &&
             machine->drive.power->phases_disabled() &&
             ParameterValue_ConfigurationValid(machine->drive.configuration) &&
             MotorStateMachine_CalibrationQualified(machine, calibration_type) &&
             MotorStateMachine_MeasurementsAllowCalibration(machine, calibration_type) &&
             MotorStateMachine_AdvanceSessionEpoch(machine))
    {
        MotorStateMachine_ResetTargetsAndControllers(machine);
        machine->drive.motor->control_mode = MOTOR_CONTROL_NONE;
        machine->calibration_result_epoch = machine->epoch;
        machine->calibration_failure = MOTOR_FAULT_NONE;
        machine->calibration_result = MOTOR_CALIBRATION_RESULT_RUNNING;
        machine->calibration_type = calibration_type;
        (void)MotorStateMachine_Transition(
            machine, MOTOR_STATE_EVENT_CALIBRATE, MOTOR_CALIBRATION_RESULT_NONE);
        result = MOTOR_CONTROL_ACCEPTED;
    }
    BspSystem_ExitControlCritical(mask);
    return result;
}

MotorCalibrationType MotorStateMachine_GetCalibrationType(const MotorStateMachine *machine)
{
    return machine->state == MOTOR_STATE_CALIBRATION ? machine->calibration_type
                                                     : MOTOR_CALIBRATION_NONE;
}

bool MotorStateMachine_IsCalibrationRunnable(const MotorStateMachine *machine)
{
    if (machine->state != MOTOR_STATE_CALIBRATION ||
        machine->calibration_type == MOTOR_CALIBRATION_NONE || machine->stop_pending ||
        machine->drive.motor->fault_code != MOTOR_FAULT_NONE ||
        machine->calibration_handoff != MOTOR_CALIBRATION_NO_HANDOFF || machine->starts_locked)
    {
        return false;
    }
    return MotorStateMachine_CalibrationRequiresPower(machine->calibration_type)
               ? (MOTOR_FIVE_PROTECTIONS_ENABLED ? machine->phase_enable_epoch == 0U
                                                 : !machine->drive.power->phases_disabled())
               : machine->drive.power->phases_disabled();
}

bool MotorStateMachine_ReadPendingCalibrationPublication(const MotorStateMachine *machine,
                                                         uint32_t *calibration_epoch)
{
    if (machine->calibration_handoff != MOTOR_CALIBRATION_AWAITING_PUBLICATION ||
        machine->state != MOTOR_STATE_CALIBRATION || machine->stop_pending ||
        machine->drive.motor->fault_code != MOTOR_FAULT_NONE ||
        (!MOTOR_FIVE_PROTECTIONS_ENABLED && !machine->drive.power->phases_disabled()))
    {
        return false;
    }
    *calibration_epoch = machine->epoch;
    return true;
}

void MotorStateMachine_ContinueElectricalZero(MotorStateMachine *machine)
{
    machine->calibration_type = MOTOR_CALIBRATION_COMBINED_ELECTRICAL_ZERO;
    machine->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
    BspSystem_MemoryBarrier();
    machine->phase_enable_epoch = machine->epoch;
}

void MotorStateMachine_CompleteCalibrationPublication(MotorStateMachine *machine,
                                                      uint32_t calibration_epoch,
                                                      bool publication_succeeded)
{
    uint32_t current_calibration_epoch;
    if (!MotorStateMachine_ReadPendingCalibrationPublication(machine, &current_calibration_epoch) ||
        current_calibration_epoch != calibration_epoch)
    {
        return;
    }
    if (publication_succeeded)
    {
        machine->calibration_saved_epoch = calibration_epoch;
        BspSystem_MemoryBarrier();
        machine->calibration_handoff = MOTOR_CALIBRATION_AWAITING_COMPLETION;
    }
    else
    {
        machine->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
        MotorFault_Report(machine->drive.motor, MOTOR_FAULT_ENCODER);
        MotorStateMachine_DisablePhasesOnFault(machine);
    }
}
