#include "motor_axis.h"
#include "application_config.h"
#include "bsp_system.h"
#include "foc.h"
#include "motor_control.h"
#include "motor_state_machine.h"
#include "parameter_record.h"
#include "pi_controller.h"
#include <math.h>
#include <string.h>

/* 轴参数读写、Flash 持久化与恢复控制默认值仅由前台串行执行，优先节省 Flash。 */
#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma O2
#pragma Ospace
#endif

static bool can_update_parameters(const MotorAxis *axis)
{
    const MotorStateMachine *machine = &axis->state_machine;
    return machine->state == MOTOR_STATE_IDLE && MotorStateMachine_IsStopped(machine) &&
           !machine->starts_locked && !machine->maintenance_capture &&
           machine->drive.motor->fault_code == MOTOR_FAULT_NONE &&
           machine->calibration_type == MOTOR_CALIBRATION_NONE;
}

static void finish_parameter_update(MotorAxis *axis)
{
    Foc_ConfigureControllers(&axis->configuration, &axis->foc, &axis->speed_pi);
    Foc_ResetCurrent(&axis->foc);
    PiController_Reset(&axis->speed_pi);
    MotorOuterLoop_RequestReset(&axis->outer);
    BspSystem_MemoryBarrier();
    axis->state_machine.parameters_updating = false;
}

ParameterStatus
MotorAxis_ReadParameter(MotorAxis *axis, uint8_t id, uint8_t *value_type, uint32_t *raw_value)
{
    return ParameterValue_Read(&axis->configuration, id, value_type, raw_value);
}

ParameterStatus
MotorAxis_WriteParameter(MotorAxis *axis, uint8_t id, uint8_t value_type, uint32_t raw_value)
{
    if (!can_update_parameters(axis))
    {
        return PARAMETER_DENIED;
    }
    axis->state_machine.parameters_updating = true;
    BspSystem_MemoryBarrier();
    ParameterStatus status = ParameterValue_Apply(&axis->configuration, id, value_type, raw_value);
    finish_parameter_update(axis);
    return status;
}

ParameterStatus MotorAxis_SaveParameters(MotorAxis *axis)
{
    if (!can_update_parameters(axis))
    {
        return PARAMETER_DENIED;
    }
    if (!ParameterValue_ConfigurationValid(&axis->configuration) ||
        !MotorDeviceOffsets_InRange(&axis->configuration.device))
    {
        return PARAMETER_BAD_FIELD;
    }
    axis->state_machine.parameters_updating = true;
    BspSystem_MemoryBarrier();
    ParameterRecord_Upload(&axis->calibration.storage.record.motor, &axis->configuration);
#if BSP_ENABLED_LINEAR_HALL
    if (MotorAxisPreset_HasLinearHall(axis->configuration.preset))
    {
        ParameterRecord_StoreLinearHall(&axis->calibration.storage.record.motor,
                                        &axis->linear_hall);
    }
#endif
    ParameterRecord_StoreOutputEncoder(
        &axis->calibration.storage.record, &axis->output_encoder, &axis->linear_hall);
    uint32_t mask = BspSystem_EnterCritical();
    ParameterStatus result = PARAMETER_DENIED;
    if (MotorStateMachine_IsStopped(&axis->state_machine) &&
        axis->motor.fault_code == MOTOR_FAULT_NONE && !axis->state_machine.starts_locked)
    {
        result = axis->hardware->write_record(&axis->calibration.storage.record,
                                              sizeof(axis->calibration.storage.record)) == BSP_OK
                     ? PARAMETER_OK
                     : PARAMETER_FAILED;
    }
    BspSystem_ExitCritical(mask);
    axis->state_machine.parameters_updating = false;
    return result;
}

ParameterStatus MotorAxis_RestoreControlDefaults(MotorAxis *axis)
{
    if (!can_update_parameters(axis))
    {
        return PARAMETER_DENIED;
    }
    axis->state_machine.parameters_updating = true;
    BspSystem_MemoryBarrier();
    MotorConfiguration *configuration = &axis->configuration;
    MotorApplicationConfig *application = &configuration->application;
    MotorAxisProfile saved_profile = application->axis_profile;
    bool saved_profile_valid = application->axis_profile_valid;
    float saved_speed_ceiling_rad_s = application->speed_ceiling_rad_s;
    const MotorAxisPreset *preset = configuration->preset;
    MotorConfiguration *defaults = &axis->calibration.workspace.parameters;
    ParameterRecord_ApplyDefaults(defaults);
    *application = defaults->application;
    application->axis_profile = saved_profile;
    application->axis_profile_valid = saved_profile_valid;
    application->speed_ceiling_rad_s = saved_speed_ceiling_rad_s;
    if (preset != NULL)
    {
        const MotorElectricalPreset *electrical = preset->electrical;
        const MotorJointControlConfig *control = preset->control;
        configuration->model.id_kp = electrical->id_kp;
        configuration->model.iq_kp = electrical->id_kp;
        configuration->model.id_ki = electrical->id_ki;
        configuration->model.iq_ki = electrical->id_ki;
        application->current_limit_a =
            fminf(control->maximum_current_a, CURRENT_SENSE_PROFILE_COMMAND_LIMIT_MAX_A);
        application->speed_limit_rad_s = saved_profile.maximum_speed_rad_s;
        application->position_maximum_speed_rad_s = saved_profile.maximum_speed_rad_s;
        application->cascade_position_kp = control->position_kp;
        application->cascade_position_kd = control->position_kd;
        application->speed_kp = control->speed_kp;
        application->speed_ki = control->speed_ki;
        application->position_acceleration_rad_s2 = control->acceleration_rad_s2;
        application->speed_acceleration_rad_s2 = control->acceleration_rad_s2;
        application->speed_feedforward.acceleration_limit_rad_s2 = control->acceleration_rad_s2;
        application->position_deceleration_rad_s2 = control->deceleration_rad_s2;
        application->speed_deceleration_rad_s2 = control->deceleration_rad_s2;
    }
    else
    {
        configuration->model.id_kp = defaults->model.id_kp;
        configuration->model.id_ki = defaults->model.id_ki;
        configuration->model.iq_kp = defaults->model.iq_kp;
        configuration->model.iq_ki = defaults->model.iq_ki;
    }
    application->speed_limit_rad_s =
        fminf(application->speed_limit_rad_s, application->speed_ceiling_rad_s);
    application->position_maximum_speed_rad_s =
        fminf(application->position_maximum_speed_rad_s, application->speed_limit_rad_s);
    application->speed_feedforward.current_limit_a =
        fminf(application->speed_feedforward.current_limit_a, application->current_limit_a);
    finish_parameter_update(axis);
    return PARAMETER_OK;
}
