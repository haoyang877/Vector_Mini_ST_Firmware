#include "motor_axis.h"
#include "application_config.h"
#include "bsp_system.h"
#include "crc32.h"
#include "foc.h"
#include "motor_control.h"
#include "motor_state_machine.h"
#include "parameter_record.h"
#include "pi_controller.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* 轴参数读写、Flash 持久化与恢复控制默认值仅由前台串行执行，AT32 优先节省 Flash。 */
#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma O2
#pragma Ospace
#endif

enum
{
    PLAN_RECOVERY_COUNT_ID = 0x72U,
    PLAN_RECOVERY_FIRST_INPUT_ID = 0x73U,
    PLAN_RECOVERY_LAST_INPUT_ID = 0x79U
};

/* 维护仅由前台串行调用。标志使监督跳过正在修改的配置，不屏蔽ADC。 */
static bool begin_parameter_update(MotorAxis *axis)
{
    MotorStateMachine *machine = &axis->state_machine;
    if (machine->state != MOTOR_STATE_IDLE || !MotorStateMachine_IsStopped(machine) ||
        machine->starts_locked || machine->epoch_exhausted || machine->maintenance_capture ||
        machine->drive.motor->fault_code != MOTOR_FAULT_NONE ||
        machine->calibration_type != MOTOR_CALIBRATION_NONE)
    {
        return false;
    }
    machine->parameters_updating = true;
    BspSystem_MemoryBarrier();
    return true;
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

ParameterStatus MotorAxis_WriteParameter(MotorAxis *axis, const ParameterWriteRequest *request)
{
    if (request->parameter_id == 0x70U || (request->parameter_id >= PLAN_RECOVERY_COUNT_ID &&
                                           request->parameter_id <= PLAN_RECOVERY_LAST_INPUT_ID))
    {
        return PARAMETER_READ_ONLY;
    }
    ParameterValue current;
    ParameterStatus status = ParameterValue_Read(
        &axis->configuration, axis->parameters.revision, request->parameter_id, &current);
    if (status != PARAMETER_OK)
    {
        return status;
    }
    if ((current.access & PARAMETER_ACCESS_WRITE_IDLE) == 0U)
    {
        return PARAMETER_READ_ONLY;
    }
    if (request->expected_revision != axis->parameters.revision)
    {
        /* 只允许紧邻一次成功提交的同值重试，不推进修订号。 */
        if (request->expected_revision != UINT32_MAX &&
            request->expected_revision + 1U == axis->parameters.revision &&
            request->value_type == current.value_type &&
            (request->raw_value == current.raw_value ||
             ParameterValue_MatchesRequest(&axis->configuration, request)))
        {
            return PARAMETER_OK;
        }
        return PARAMETER_REVISION_CONFLICT;
    }
    if (!begin_parameter_update(axis))
    {
        return PARAMETER_WRONG_STATE;
    }
    if (axis->parameters.revision == UINT32_MAX)
    {
        axis->state_machine.parameters_updating = false;
        return PARAMETER_OUT_OF_RANGE;
    }
    if (request->value_type == current.value_type && request->raw_value == current.raw_value)
    {
        axis->state_machine.parameters_updating = false;
        return PARAMETER_OK;
    }
    bool changed = !ParameterValue_MatchesRequest(&axis->configuration, request);
    status = ParameterValue_Apply(&axis->configuration, request);
    if (status == PARAMETER_OK && changed)
    {
        ++axis->parameters.revision;
    }
    finish_parameter_update(axis);
    return status;
}

static bool maintenance_storage_available(const MotorAxis *axis)
{
    return !axis->state_machine.maintenance_capture &&
           MotorStateMachine_IsStopped(&axis->state_machine) &&
           axis->state_machine.calibration_type == MOTOR_CALIBRATION_NONE;
}

static void pack_axis_record(MotorAxis *axis)
{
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
}

static ParameterValue make_readonly_u32(uint8_t id, uint32_t revision, uint32_t raw_value)
{
    return (ParameterValue){.parameter_id = id,
                            .value_type = PARAMETER_VALUE_U32,
                            .access = PARAMETER_ACCESS_READ,
                            .revision = revision,
                            .raw_value = raw_value};
}

ParameterStatus MotorAxis_SaveParameters(MotorAxis *axis, uint32_t expected_revision)
{
    if (!ParameterValue_ConfigurationValid(&axis->configuration) ||
        !MotorDeviceOffsets_InRange(&axis->configuration.device))
    {
        return PARAMETER_INVALID_ARGUMENT;
    }
    if (expected_revision != axis->parameters.revision)
    {
        return PARAMETER_REVISION_CONFLICT;
    }
    if (!begin_parameter_update(axis))
    {
        return PARAMETER_WRONG_STATE;
    }
    if (axis->parameters.saved_revision == axis->parameters.revision)
    {
        axis->state_machine.parameters_updating = false;
        return PARAMETER_OK;
    }
    pack_axis_record(axis);
    uint32_t mask = BspSystem_EnterCritical();
    /* Flash事务复核实际关相；STOP/故障抢占过准备阶段时不写。 */
    ParameterStatus result = PARAMETER_WRONG_STATE;
    if (MotorStateMachine_IsStopped(&axis->state_machine) &&
        axis->motor.fault_code == MOTOR_FAULT_NONE && !axis->state_machine.starts_locked)
    {
        result = axis->hardware->write_record(&axis->calibration.storage.record,
                                              sizeof(axis->calibration.storage.record)) == BSP_OK
                     ? PARAMETER_OK
                     : PARAMETER_PERSIST_FAILED;
        axis->parameters.save_status = result;
        if (result == PARAMETER_OK)
        {
            axis->parameters.stored_record_crc =
                axis->calibration.storage.record.motor.record_crc32;
        }
        axis->parameters.saved_revision = result == PARAMETER_OK ? axis->parameters.revision : 0U;
    }
    BspSystem_ExitCritical(mask);
    axis->state_machine.parameters_updating = false;
    return result;
}

ParameterStatus
MotorAxis_ReadParameter(MotorAxis *axis, uint8_t id, bool saved, ParameterValue *value)
{
    if (id >= PLAN_RECOVERY_COUNT_ID && id <= PLAN_RECOVERY_LAST_INPUT_ID)
    {
        if (saved)
        {
            return PARAMETER_UNSUPPORTED;
        }
        uint32_t raw = axis->recovered_plan_count;
        if (id != PLAN_RECOVERY_COUNT_ID)
        {
            memcpy(&raw,
                   &axis->last_recovered_plan_inputs[id - PLAN_RECOVERY_FIRST_INPUT_ID],
                   sizeof(raw));
        }
        *value = make_readonly_u32(id, axis->parameters.revision, raw);
        return PARAMETER_OK;
    }
    if (!saved && id == 0x70U)
    {
        if (!maintenance_storage_available(axis))
        {
            return PARAMETER_WRONG_STATE;
        }
        pack_axis_record(axis);
        *value =
            make_readonly_u32(id,
                              axis->parameters.revision,
                              ParameterRecord_CoordinateCrc(&axis->calibration.storage.record));
        return PARAMETER_OK;
    }
    if (!saved)
    {
        return ParameterValue_Read(&axis->configuration, axis->parameters.revision, id, value);
    }
    if (!maintenance_storage_available(axis))
    {
        return PARAMETER_WRONG_STATE;
    }
    if (axis->hardware->read_record(&axis->calibration.storage.record,
                                    sizeof(axis->calibration.storage.record)) != BSP_OK)
    {
        return PARAMETER_PERSIST_FAILED;
    }
    MotorConfiguration *stored = &axis->calibration.workspace.parameters;
    memset(stored, 0, sizeof(*stored));
    ParameterRecord_Download(&axis->calibration.storage.record.motor,
                             sizeof(axis->calibration.storage.record.motor),
                             stored);
    if (stored->configuration_source != MOTOR_CONFIGURATION_STORED)
    {
        return PARAMETER_PERSIST_FAILED;
    }
    if (id == 0x70U)
    {
        if (axis->calibration.storage.record.output.magic != PARAM_OUTPUT_ENCODER_V3 ||
            axis->calibration.storage.record.output.motor_crc32 !=
                axis->calibration.storage.record.motor.record_crc32 ||
            axis->calibration.storage.record.output.crc32 !=
                Crc32_Compute(&axis->calibration.storage.record.output,
                              offsetof(OutputEncoderRecord, crc32),
                              0U))
        {
            return PARAMETER_PERSIST_FAILED;
        }
        *value =
            make_readonly_u32(id,
                              axis->parameters.saved_revision,
                              ParameterRecord_CoordinateCrc(&axis->calibration.storage.record));
        return PARAMETER_OK;
    }
    return ParameterValue_Read(stored, axis->parameters.saved_revision, id, value);
}

ParameterStatus MotorAxis_RestoreControlDefaults(MotorAxis *axis, uint32_t expected_revision)
{
    if (expected_revision != axis->parameters.revision)
    {
        return PARAMETER_REVISION_CONFLICT;
    }
    if (axis->parameters.revision == UINT32_MAX)
    {
        return PARAMETER_OUT_OF_RANGE;
    }
    if (!begin_parameter_update(axis))
    {
        return PARAMETER_WRONG_STATE;
    }
    MotorConfiguration *defaults = &axis->calibration.workspace.parameters;
    memset(defaults, 0, sizeof(*defaults));
    if (axis->configuration.preset != NULL)
    {
        const MotorAxisProfile *profile = &axis->configuration.application.axis_profile;
        if (!ParameterRecord_CreateAxis(axis->configuration.device.node_id,
                                        profile->minimum_position_rad,
                                        profile->maximum_position_rad,
                                        profile->maximum_speed_rad_s,
                                        defaults))
        {
            axis->state_machine.parameters_updating = false;
            return PARAMETER_INVALID_ARGUMENT;
        }
    }
    else
    {
        ParameterRecord_ApplyDefaults(defaults);
    }
    /* 仅控制调参恢复默认。传感器标定、装配几何和模型身份原样保留。 */
    MotorApplicationConfig *app = &axis->configuration.application;
    MotorApplicationConfig *base = &defaults->application;
    base->axis_profile = app->axis_profile;
    base->axis_profile_valid = app->axis_profile_valid;
    base->speed_ceiling_rad_s = app->speed_ceiling_rad_s;
    *app = *base;
    app->speed_limit_rad_s = fminf(app->speed_limit_rad_s, app->speed_ceiling_rad_s);
    app->position_maximum_speed_rad_s =
        fminf(app->position_maximum_speed_rad_s, app->speed_limit_rad_s);
    app->speed_feedforward.current_limit_a =
        fminf(app->speed_feedforward.current_limit_a, app->current_limit_a);
    axis->configuration.model.id_kp = defaults->model.id_kp;
    axis->configuration.model.id_ki = defaults->model.id_ki;
    axis->configuration.model.iq_kp = defaults->model.iq_kp;
    axis->configuration.model.iq_ki = defaults->model.iq_ki;
    ++axis->parameters.revision;
    finish_parameter_update(axis);
    return PARAMETER_OK;
}
