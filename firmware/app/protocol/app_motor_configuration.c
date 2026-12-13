#include "app_motor_configuration.h"
#include "motor_axis_profile.h"
#include "crc32.h"
#include "bsp_system.h"
#include "scaled_integer.h"
#include <limits.h>
#include <math.h>
#include <string.h>

static uint8_t model_id(const MotorAxisPreset *preset)
{
    static const char *const s_model_names[] = {
        HT8115_MODEL_NAME, YQ5708_MODEL_NAME, YQ5740_MODEL_NAME};
    if (preset == NULL)
    {
        return 0U;
    }
    for (unsigned i = 0U; i < sizeof(s_model_names) / sizeof(s_model_names[0]); ++i)
    {
        if (strcmp(preset->model_name, s_model_names[i]) == 0)
        {
            return (uint8_t)(i + 1U);
        }
    }
    return 0U;
}

static bool encode_value(float value, uint32_t scale, int32_t *output)
{
    ScaledInteger rounded;
    if (!ScaledInteger_Round(value, scale, &rounded) || rounded.negative ||
        rounded.magnitude > INT32_MAX)
    {
        return false;
    }
    *output = (int32_t)rounded.magnitude;
    return true;
}

static bool describe(const MotorConfiguration *config,
                     uint32_t revision,
                     bool saved,
                     ProtocolMotorConfigurationReply *reply)
{
    reply->version = 1U;
    reply->model = model_id(config->preset);
    reply->node = config->device.node_id;
    uint8_t calibration = config->device.encoder.calib_flag;
    reply->flags = (config->configuration_confirmed ? 1U : 0U) |
                   ((calibration & ENC_CALIB_LINEARIZED) != 0U ? 2U : 0U) |
                   ((calibration & ENC_CALIB_ELECTRICAL_ZERO) != 0U ? 4U : 0U) | (saved ? 8U : 0U);
    reply->revision = revision;
    return encode_value(config->application.speed_limit_rad_s, 1000U, &reply->speed_mrad_s);
}

/* preset来自已校验的节点，工作区只在关相前台借用。 */
static bool build_candidate(const ProtocolMotorConfigurationRequest *request,
                            const MotorAxisPreset *preset,
                            MotorConfiguration *candidate)
{
    float travel = preset->output_travel_limit_rad * preset->gear_ratio;
    if (!ParameterRecord_CreateAxis(
            request->node, -travel, travel, request->speed_mrad_s * 0.001f, candidate))
    {
        return false;
    }
    candidate->configuration_confirmed = true;
    return true;
}

/* 摘要经过prepare校验；不从量化后的回复重建持久化浮点值。 */
static void describe_pending(const AppMotorConfiguration *service,
                             uint32_t revision,
                             bool saved,
                             ProtocolMotorConfigurationReply *reply)
{
    *reply = service->pending_reply;
    reply->revision = revision;
    reply->flags = (uint8_t)((reply->flags & ~8U) | (saved ? 8U : 0U));
}

static bool same_request(const ProtocolMotorConfigurationRequest *left,
                         const ProtocolMotorConfigurationRequest *right)
{
    return left->revision == right->revision && left->model == right->model &&
           left->node == right->node && left->speed_mrad_s == right->speed_mrad_s;
}

static bool stopped(AppMotorConfiguration *service)
{
    MotorAxis *axis = service->axis;
    MotorStatus *status = &service->status_scratch;
    return !axis->state_machine.maintenance_capture &&
           axis->state_machine.state == MOTOR_STATE_IDLE && !axis->state_machine.stop_pending &&
           !axis->state_machine.start_pending &&
           axis->state_machine.calibration_handoff == MOTOR_CALIBRATION_NO_HANDOFF &&
           axis->motor.fault_code == MOTOR_FAULT_NONE &&
           MotorStateMachine_ArePhasesDisabled(&axis->state_machine) &&
           MotorStateMachine_ReadStatus(&axis->state_machine, status) &&
           status->measurements_valid && isfinite(status->speed_rad_s) &&
           fabsf(status->speed_rad_s) < 0.523598776f;
}

static void handle_read(const AppMotorConfiguration *service,
                        const ProtocolMotorConfigurationRequest *request,
                        ProtocolMotorConfigurationReply *reply)
{
    if (request->page == 1U && !service->saved)
    {
        reply->status = PROTOCOL_UNSUPPORTED;
        return;
    }
    uint32_t revision = request->page == 1U ? service->saved_revision
                        : service->saved    ? service->previous_revision
                                            : service->axis->parameters.stored_record_crc;
    if (request->page == 1U)
    {
        describe_pending(service, revision, true, reply);
        reply->status = PROTOCOL_OK;
    }
    else
    {
        reply->status = describe(&service->axis->configuration, revision, service->saved, reply)
                            ? PROTOCOL_OK
                            : PROTOCOL_FAILED;
    }
    if (service->storage_failed)
    {
        reply->flags |= 16U;
    }
}

static void handle_activate(AppMotorConfiguration *service,
                            const ProtocolMotorConfigurationRequest *request,
                            ProtocolMotorConfigurationReply *reply)
{
    MotorAxis *axis = service->axis;
    if (service->saved && !service->storage_failed &&
        request->revision == service->saved_revision && axis->state_machine.starts_locked &&
        axis->motor.fault_code == MOTOR_FAULT_NONE &&
        MotorStateMachine_ArePhasesDisabled(&axis->state_machine))
    {
        if (!service->restart_requested)
        {
            service->restart_at_ms = BspSystem_TimeMs();
        }
        service->restart_requested = true;
        reply->status = PROTOCOL_ACCEPTED;
    }
}

static void handle_commit(AppMotorConfiguration *service,
                          const ProtocolMotorConfigurationRequest *request,
                          ProtocolMotorConfigurationReply *reply)
{
    MotorAxis *axis = service->axis;
    if (!service->prepared || request->revision != service->prepare_number ||
        service->storage_failed)
    {
        return;
    }
    if (service->saved)
    {
        describe_pending(service, service->saved_revision, true, reply);
        reply->status = PROTOCOL_OK;
        return;
    }
    if (!stopped(service) || service->saved_request.revision != axis->parameters.stored_record_crc)
    {
        return;
    }
    MotorConfiguration *candidate = &axis->calibration.workspace.parameters;
    const MotorAxisPreset *preset = MotorAxisProfile_ForNode(service->saved_request.node);
    if (!build_candidate(&service->saved_request, preset, candidate) ||
        !MotorStateMachine_LockStartsAndRequestStop(&axis->state_machine))
    {
        return;
    }
    service->previous_revision = service->saved_request.revision;
    candidate->device.can_bitrate_profile = axis->configuration.device.can_bitrate_profile;
    MotorAxisRecord *record = &axis->calibration.storage.record;
    ParameterRecord_Upload(&record->motor, candidate);
    memset(&record->output, 0, sizeof(record->output));
    uint32_t expected = Crc32_Compute(record, sizeof(*record), 0U);
    uint32_t mask = BspSystem_EnterCritical();
    bool off = axis->state_machine.state == MOTOR_STATE_IDLE &&
               axis->motor.fault_code == MOTOR_FAULT_NONE &&
               axis->hardware->power.phases_disabled();
    bool stored = off && axis->hardware->write_record(record, sizeof(*record)) == BSP_OK &&
                  axis->hardware->read_record(record, sizeof(*record)) == BSP_OK &&
                  expected == Crc32_Compute(record, sizeof(*record), 0U);
    BspSystem_ExitCritical(mask);
    if (!stored)
    {
        service->storage_failed = true;
        reply->status = PROTOCOL_FAILED;
        return;
    }
    service->saved = true;
    service->saved_revision = record->motor.record_crc32;
    axis->parameters.stored_record_crc = service->saved_revision;
    describe_pending(service, service->saved_revision, true, reply);
    reply->status = PROTOCOL_OK;
}

static void handle_prepare(AppMotorConfiguration *service,
                           const ProtocolMotorConfigurationRequest *request,
                           ProtocolMotorConfigurationReply *reply)
{
    MotorAxis *axis = service->axis;
    if (service->saved)
    {
        if (same_request(request, &service->saved_request))
        {
            describe_pending(service, service->prepare_number, true, reply);
            reply->status = PROTOCOL_OK;
        }
        else
        {
            reply->status = PROTOCOL_BUSY;
        }
        return;
    }
    if (service->storage_failed || !stopped(service))
    {
        return;
    }
    if (request->revision != axis->parameters.stored_record_crc)
    {
        reply->detail = 1U;
        return;
    }
    const MotorAxisPreset *preset = MotorAxisProfile_ForNode(request->node);
    if (request->version != 1U || request->flags != 1U || preset == NULL ||
        request->model != model_id(preset))
    {
        reply->status = PROTOCOL_INVALID_ARGUMENT;
        return;
    }
    if (service->prepared && same_request(request, &service->saved_request))
    {
        describe_pending(service, service->prepare_number, false, reply);
        reply->flags |= 32U;
        reply->status = PROTOCOL_OK;
        return;
    }
    /* 新候选可能验证失败，先撤销旧票据，不能用旧提交请求保存半更新的候选。 */
    service->prepared = false;
    MotorConfiguration *candidate = &axis->calibration.workspace.parameters;
    if (!build_candidate(request, preset, candidate) ||
        !describe(candidate, 0U, false, &service->pending_reply))
    {
        reply->status = PROTOCOL_OUT_OF_RANGE;
        return;
    }
    if (service->prepare_number == UINT32_MAX)
    {
        reply->status = PROTOCOL_BUSY;
        return;
    }
    ++service->prepare_number;
    service->prepared = true;
    service->saved_request = *request;
    describe_pending(service, service->prepare_number, false, reply);
    reply->flags |= 32U;
    reply->status = PROTOCOL_OK;
}

static void configure(void *context,
                      const ProtocolMotorConfigurationRequest *request,
                      ProtocolMotorConfigurationReply *reply)
{
    AppMotorConfiguration *service = context;
    reply->status = PROTOCOL_DENIED;
    if (request->operation == 0U)
    {
        handle_read(service, request, reply);
        return;
    }
    if (request->operation >= 2U)
    {
        uint8_t actual_uid[BSP_SYSTEM_UID_BYTES];
        if (BspSystem_ReadUid(actual_uid) != BSP_OK ||
            memcmp(actual_uid, request->uid, sizeof(actual_uid)) != 0)
        {
            return;
        }
    }
    if (request->operation == 3U)
    {
        handle_activate(service, request, reply);
    }
    else if (request->operation == 2U)
    {
        handle_commit(service, request, reply);
    }
    else
    {
        handle_prepare(service, request, reply);
    }
}

void AppMotorConfiguration_Init(AppMotorConfiguration *service,
                                MotorAxis *axis,
                                ProtocolEndpoint *endpoint)
{
    service->axis = axis;
    service->endpoint = endpoint;
    endpoint->configuration = (ProtocolMotorConfiguration){service, configure};
}

void AppMotorConfiguration_Process(AppMotorConfiguration *service, uint32_t now_ms)
{
    if (service->restart_requested && (uint32_t)(now_ms - service->restart_at_ms) >= 100U &&
        queue_count(&service->endpoint->tx_queue) == 0U && !BspCan_IsTransmitBusy() &&
        BspCan_IsTransmitComplete() && service->axis->hardware->power.phases_disabled() &&
        service->axis->state_machine.starts_locked)
    {
        service->restart_requested = false;
        BspSystem_Reset();
    }
}
