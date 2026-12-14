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
    const MotorStateMachine *m = &axis->state_machine;
    return m->state == MOTOR_STATE_IDLE && MotorStateMachine_IsStopped(m) && !m->starts_locked &&
           !m->maintenance_capture && m->drive.motor->fault_code == MOTOR_FAULT_NONE &&
           m->calibration_type == MOTOR_CALIBRATION_NONE;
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
    MotorConfiguration *cfg = &axis->configuration;
    MotorApplicationConfig *app = &cfg->application;
    MotorAxisProfile saved_profile = app->axis_profile;
    bool saved_valid = app->axis_profile_valid;
    float saved_ceiling = app->speed_ceiling_rad_s;
    const MotorAxisPreset *preset = cfg->preset;
    MotorConfiguration *defaults = &axis->calibration.workspace.parameters;
    ParameterRecord_ApplyDefaults(defaults);
    *app = defaults->application;
    app->axis_profile = saved_profile;
    app->axis_profile_valid = saved_valid;
    app->speed_ceiling_rad_s = saved_ceiling;
    if (preset != NULL)
    {
        const MotorElectricalPreset *m = preset->electrical;
        const MotorJointControlConfig *c = preset->control;
        cfg->model.id_kp = cfg->model.iq_kp = m->id_kp;
        cfg->model.id_ki = cfg->model.iq_ki = m->id_ki;
        app->current_limit_a =
            fminf(c->maximum_current_a, CURRENT_SENSE_PROFILE_COMMAND_LIMIT_MAX_A);
        app->speed_limit_rad_s = app->position_maximum_speed_rad_s =
            saved_profile.maximum_speed_rad_s;
        app->cascade_position_kp = c->position_kp;
        app->cascade_position_kd = c->position_kd;
        app->speed_kp = c->speed_kp;
        app->speed_ki = c->speed_ki;
        app->position_acceleration_rad_s2 = app->speed_acceleration_rad_s2 =
            app->speed_feedforward.acceleration_limit_rad_s2 = c->acceleration_rad_s2;
        app->position_deceleration_rad_s2 = app->speed_deceleration_rad_s2 = c->deceleration_rad_s2;
    }
    else
    {
        cfg->model.id_kp = defaults->model.id_kp;
        cfg->model.id_ki = defaults->model.id_ki;
        cfg->model.iq_kp = defaults->model.iq_kp;
        cfg->model.iq_ki = defaults->model.iq_ki;
    }
    app->speed_limit_rad_s = fminf(app->speed_limit_rad_s, app->speed_ceiling_rad_s);
    app->position_maximum_speed_rad_s =
        fminf(app->position_maximum_speed_rad_s, app->speed_limit_rad_s);
    app->speed_feedforward.current_limit_a =
        fminf(app->speed_feedforward.current_limit_a, app->current_limit_a);
    finish_parameter_update(axis);
    return PARAMETER_OK;
}
