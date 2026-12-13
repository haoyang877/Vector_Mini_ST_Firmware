#include "yg_protocol_internal.h"
#include <string.h>

#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

/* 维护服务编解码：硬件自检、标定回读、电机配置与参数命令。 */

typedef struct
{
    union
    {
        ProtocolHardwareReport report;
        ProtocolHardwareMeasurement measurement;
        ProtocolHardwareResistance resistance;
    } data;
    bool read_measurement;
    bool read_resistance;
    bool configured;
} HardwareCheckReplyContext;

static ProtocolCode dispatch_hardware_check(ProtocolEndpoint *endpoint,
                                            const yg_protocol_message_t *request,
                                            HardwareCheckReplyContext *out)
{
    const uint8_t *data = request->payload;
    out->read_measurement = request->payload_length == 8U && data[1] == 2U;
    out->read_resistance = request->payload_length == 8U && data[1] == 3U;
    out->configured = request->payload_length == 44U;
    if (request->source_node != PROTOCOL_MASTER_ID)
    {
        return PROTOCOL_RESULT_FORBIDDEN;
    }
    if (request->payload_length != 0U && request->payload_length != 8U && !out->configured)
    {
        return PROTOCOL_RESULT_BAD_LENGTH;
    }
    if (out->configured)
    {
        if (data[0] != PROTOCOL_HARDWARE_CHECK_VERSION || data[1] != 1U || data[2] < 1U ||
            data[2] > 3U || data[3] != 1U)
        {
            return PROTOCOL_RESULT_BAD_FIELD;
        }
        if (endpoint->hardware_check.start_configured == NULL)
        {
            return PROTOCOL_RESULT_UNSUPPORTED;
        }
        uint16_t limits[16];
        for (unsigned i = 0U; i < 16U; ++i)
        {
            limits[i] = YgProtocol_ReadU16Le(data + 12U + 2U * i);
        }
        return endpoint->hardware_check.start_configured(endpoint->hardware_check.context,
                                                         data[2],
                                                         request->sequence,
                                                         YgProtocol_ReadU32Le(data + 4U),
                                                         YgProtocol_ReadU32Le(data + 8U),
                                                         limits,
                                                         &out->data.report);
    }
    if (out->read_resistance)
    {
        if (data[0] != PROTOCOL_HARDWARE_CHECK_VERSION || data[2] != 0U || data[3] != 0U)
        {
            return PROTOCOL_RESULT_BAD_FIELD;
        }
        if (endpoint->hardware_check.resistance == NULL)
        {
            return PROTOCOL_RESULT_UNSUPPORTED;
        }
        return endpoint->hardware_check.resistance(endpoint->hardware_check.context,
                                                   YgProtocol_ReadU32Le(data + 4U),
                                                   &out->data.resistance);
    }
    if (out->read_measurement)
    {
        if (data[0] != PROTOCOL_HARDWARE_CHECK_VERSION || data[2] > 10U || data[3] != 0U)
        {
            return PROTOCOL_RESULT_BAD_FIELD;
        }
        if (endpoint->hardware_check.measure == NULL)
        {
            return PROTOCOL_RESULT_UNSUPPORTED;
        }
        return endpoint->hardware_check.measure(endpoint->hardware_check.context,
                                                data[2],
                                                YgProtocol_ReadU32Le(data + 4U),
                                                &out->data.measurement);
    }
    bool start = request->payload_length == 8U;
    if (start && (data[0] != PROTOCOL_HARDWARE_CHECK_VERSION || data[1] != 1U || data[2] < 1U ||
                  data[2] > 3U || data[3] != 0U))
    {
        return PROTOCOL_RESULT_BAD_FIELD;
    }
    return endpoint->hardware_check.handle(endpoint->hardware_check.context,
                                           start ? data[2] : 0U,
                                           request->sequence,
                                           start ? YgProtocol_ReadU32Le(data + 4U) : 0U,
                                           &out->data.report);
}

yg_protocol_result_t ProtocolService_HandleHardwareCheck(ProtocolEndpoint *endpoint,
                                                         ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    if (endpoint->hardware_check.handle == NULL)
    {
        return YG_PROTOCOL_ROUTE_NOT_FOUND;
    }
    HardwareCheckReplyContext ctx;
    ProtocolCode code = dispatch_hardware_check(endpoint, request, &ctx);
    ProtocolWriter w;
    ProtocolWriter_BeginResult(&w, &exchange->reply, code, 0U);
    const uint8_t *data = request->payload;
    if (code == PROTOCOL_RESULT_ACCEPTED && ctx.configured)
    {
        /* 回显实际受理的完整配置；启动和配置发布在同一前台事务内完成。 */
        ProtocolWriter_PutBytes(&w, data + 8U, 36U);
        ProtocolWriter_U32(&w, ctx.data.report.run_id);
    }
    else if (code == PROTOCOL_RESULT_OK && ctx.read_resistance)
    {
        const ProtocolHardwareResistance *res = &ctx.data.resistance;
        ProtocolWriter_U8(&w, PROTOCOL_HARDWARE_CHECK_VERSION);
        ProtocolWriter_U8(&w, res->result);
        ProtocolWriter_U8(&w, res->open_phases);
        ProtocolWriter_U8(&w, res->low_phases);
        ProtocolWriter_U32(&w, res->run_id);
        ProtocolWriter_U8(&w, res->high_phases);
        ProtocolWriter_U8(&w, res->open_lines);
        ProtocolWriter_U8(&w, res->failure);
        ProtocolWriter_U8(&w, res->valid);
        ProtocolWriter_PutF32Array(&w, res->values, 7U);
    }
    else if (code == PROTOCOL_RESULT_OK && ctx.read_measurement)
    {
        const ProtocolHardwareMeasurement *meas = &ctx.data.measurement;
        ProtocolWriter_U8(&w, PROTOCOL_HARDWARE_CHECK_VERSION);
        ProtocolWriter_U8(&w, data[2]);
        ProtocolWriter_U8(&w, meas->valid);
        ProtocolWriter_U8(&w, 0U);
        ProtocolWriter_U32(&w, meas->run_id);
        ProtocolWriter_U32(&w, meas->samples);
        ProtocolWriter_PutF32Array(&w, meas->values, 4U);
    }
    else if (code == PROTOCOL_RESULT_OK || code == PROTOCOL_RESULT_ACCEPTED)
    {
        const ProtocolHardwareReport *rep = &ctx.data.report;
        ProtocolWriter_U8(&w, PROTOCOL_HARDWARE_CHECK_VERSION);
        ProtocolWriter_U8(&w, rep->stage);
        ProtocolWriter_U32(&w, rep->run_id);
        ProtocolWriter_PutBytes(&w, rep->items, sizeof(rep->items));
        ProtocolWriter_U8(&w, rep->directions);
    }
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

yg_protocol_result_t ProtocolService_HandleCalibrationReadback(ProtocolEndpoint *endpoint,
                                                               ProtocolExchange *exchange)
{
    const yg_protocol_message_t *message = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    ProtocolCalibrationReadback *service = &endpoint->calibration_readback;
    if (message->source_node != PROTOCOL_MASTER_ID)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_FORBIDDEN);
    }
    if (message->message_type == PROTOCOL_READ_HALL_RAW)
    {
        ProtocolHallRaw sample = {0};
        ProtocolCode code = PROTOCOL_RESULT_UNSUPPORTED;
        if (message->payload_length != 0U)
        {
            return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_LENGTH);
        }
        if (service->read_hall != NULL)
        {
            code = service->read_hall(service->context, &sample);
        }
        ProtocolWriter w;
        ProtocolWriter_BeginResult(&w, response, code, 0U);
        if (code == PROTOCOL_RESULT_OK)
        {
            ProtocolWriter_U16(&w, 1U);
            ProtocolWriter_U16(&w, sample.flags);
            ProtocolWriter_U32(&w, sample.sample_counter);
            ProtocolWriter_U32(&w, sample.read_time_ms);
            ProtocolWriter_U16(&w, sample.sin_counts);
            ProtocolWriter_U16(&w, sample.cos_counts);
        }
        ProtocolWriter_End(&w);
        return YG_PROTOCOL_OK;
    }
    if (message->payload_length != 12U || message->payload == NULL)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_LENGTH);
    }
    const uint8_t *data = message->payload;
    ProtocolCalibrationRequest request = {.revision = YgProtocol_ReadU32Le(data),
                                          .crc32 = YgProtocol_ReadU32Le(data + 4U),
                                          .offset = YgProtocol_ReadU16Le(data + 8U),
                                          .count = data[10]};
    if (data[11] != 1U || request.count > PROTOCOL_CALIBRATION_BLOCK_BYTES ||
        (request.count == 0U &&
         (request.revision != 0U || request.crc32 != 0U || request.offset != 0U)))
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_FIELD);
    }
    ProtocolCalibrationBlock block = {0};
    uint16_t detail = 0U;
    ProtocolCode code = PROTOCOL_RESULT_UNSUPPORTED;
    if (service->read_record != NULL)
    {
        code = service->read_record(service->context, &request, &block, &detail);
    }
    ProtocolWriter w;
    ProtocolWriter_BeginResult(&w, response, code, detail);
    if (code == PROTOCOL_RESULT_OK)
    {
        ProtocolWriter_U32(&w, block.revision);
        ProtocolWriter_U32(&w, block.crc32);
        ProtocolWriter_U16(&w, block.total);
        ProtocolWriter_U16(&w, request.offset);
        ProtocolWriter_U8(&w, request.count);
        ProtocolWriter_U8(&w, 1U);
        ProtocolWriter_PutBytes(&w, block.data, request.count);
    }
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

yg_protocol_result_t ProtocolService_HandleConfiguration(ProtocolEndpoint *endpoint,
                                                         ProtocolExchange *exchange)
{
    const yg_protocol_message_t *message = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    bool write = message->message_type == PROTOCOL_PREPARE_MOTOR_CONFIGURATION;
    bool activate = message->message_type == PROTOCOL_ACTIVATE_MOTOR_CONFIGURATION;
    bool commit = message->message_type == PROTOCOL_COMMIT_MOTOR_CONFIGURATION;
    if ((write || activate || commit) && message->source_node != PROTOCOL_MASTER_ID)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_FORBIDDEN);
    }
    if (message->payload_length != (write ? 40U : (activate || commit) ? 16U : 4U))
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_LENGTH);
    }
    const uint8_t *data = message->payload;
    ProtocolMotorConfigurationRequest request = {.operation = write      ? 1U
                                                              : commit   ? 2U
                                                              : activate ? 3U
                                                                         : 0U};
    if (write)
    {
        request.version = data[0];
        request.model = data[1];
        request.node = data[2];
        request.flags = data[3];
        request.revision = YgProtocol_ReadU32Le(data + 4U);
        request.speed_mrad_s = (int32_t)YgProtocol_ReadU32Le(data + 8U);
        /* 保留原 TYPE191 长度，已退役的尾部字段必须为零。 */
        if (!ProtocolInternal_BytesAllZero(data + 12U, 28U) || request.version != 1U ||
            request.model < 1U || request.model > 3U || request.flags != 1U)
        {
            return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_FIELD);
        }
    }
    else if (activate || commit)
    {
        memcpy(request.uid, data, 12U);
        request.revision = YgProtocol_ReadU32Le(data + 12U);
    }
    else
    {
        request.page = data[0];
        if (data[0] > 1U || !ProtocolInternal_BytesAllZero(data + 1U, 3U))
        {
            return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_FIELD);
        }
    }
    Protocol_RecordCommand(endpoint, message, NULL);
    endpoint->command.args.configuration.revision = request.revision;
    endpoint->command.args.configuration.operation = request.operation;
    endpoint->command.args.configuration.model = request.model;
    endpoint->command.args.configuration.node = request.node;
    ProtocolMotorConfigurationReply reply = {.status = PROTOCOL_UNSUPPORTED};
    if (endpoint->configuration.handler != NULL)
    {
        endpoint->configuration.handler(endpoint->configuration.context, &request, &reply);
    }
    ProtocolWriter w;
    ProtocolWriter_BeginResult(&w, response, Protocol_StatusToCode(reply.status), reply.detail);
    if (reply.status != PROTOCOL_OK)
    {
        return YG_PROTOCOL_OK;
    }
    if (write || commit)
    {
        ProtocolWriter_U32(&w, reply.revision);
        ProtocolWriter_U8(&w, reply.version);
        ProtocolWriter_U8(&w, reply.model);
        ProtocolWriter_U8(&w, reply.node);
        ProtocolWriter_U8(&w, reply.flags);
    }
    else if (!activate)
    {
        ProtocolWriter_U8(&w, reply.version);
        ProtocolWriter_U8(&w, reply.model);
        ProtocolWriter_U8(&w, reply.node);
        ProtocolWriter_U8(&w, reply.flags);
        ProtocolWriter_U32(&w, reply.revision);
        ProtocolWriter_U32(&w, (uint32_t)reply.speed_mrad_s);
        ProtocolWriter_PutZeros(&w, 28U);
    }
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

yg_protocol_result_t ProtocolService_HandleParameter(ProtocolEndpoint *endpoint,
                                                     ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *reply = &exchange->reply;
    if (request->source_node != PROTOCOL_MASTER_ID)
    {
        return ProtocolInternal_ReplyCode(reply, PROTOCOL_RESULT_FORBIDDEN);
    }
    bool write = request->message_type == PROTOCOL_WRITE_PARAMETER;
    bool read = request->message_type == PROTOCOL_READ_PARAMETER ||
                request->message_type == PROTOCOL_READ_SAVED_PARAMETER;
    if (request->payload == NULL || request->payload_length != (write ? 12U : 4U))
    {
        return ProtocolInternal_ReplyCode(reply, PROTOCOL_RESULT_BAD_LENGTH);
    }
    const uint8_t *data = request->payload;
    if ((write && ((data[1] != 1U && data[1] != 2U) || data[2] != 4U || data[3] != 0U)) ||
        (read && !ProtocolInternal_BytesAllZero(data + 1U, 3U)))
    {
        Protocol_WriteResult(reply, PROTOCOL_RESULT_BAD_FIELD, 6U);
        return YG_PROTOCOL_OK;
    }
    ProtocolParameterRequest command = {.type = request->message_type};
    if (request->message_type == PROTOCOL_SAVE_PARAMETER ||
        request->message_type == PROTOCOL_RESTORE_CONTROL_DEFAULTS)
    {
        command.expected_revision = YgProtocol_ReadU32Le(data);
    }
    else
    {
        command.id = data[0];
        if (write)
        {
            command.value_type = data[1];
            command.expected_revision = YgProtocol_ReadU32Le(data + 4U);
            command.value = YgProtocol_ReadU32Le(data + 8U);
        }
    }
    Protocol_RecordCommand(endpoint, request, NULL);
    endpoint->command.args.parameter.id = command.id;
    endpoint->command.args.parameter.value_type = command.value_type;
    endpoint->command.args.parameter.value = command.value;
    endpoint->command.args.parameter.expected_revision = command.expected_revision;
    ProtocolParameterReply result = {.status = PROTOCOL_UNSUPPORTED};
    if (endpoint->parameters.handler != NULL)
    {
        endpoint->parameters.handler(endpoint->parameters.context, &command, &result);
    }
    ProtocolWriter w;
    ProtocolWriter_BeginResult(&w, reply, Protocol_StatusToCode(result.status), result.detail);
    if (result.status == PROTOCOL_OK)
    {
        ProtocolWriter_U8(&w, result.id);
        ProtocolWriter_U8(&w, result.value_type);
        ProtocolWriter_U8(&w, result.access);
        ProtocolWriter_U8(&w, result.flags);
        ProtocolWriter_U32(&w, result.value);
        ProtocolWriter_U32(&w, result.revision);
        ProtocolWriter_U32(&w, result.saved_revision);
    }
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}
