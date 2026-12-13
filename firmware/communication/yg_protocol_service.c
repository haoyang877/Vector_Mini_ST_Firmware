#include "yg_protocol_internal.h"
#include <string.h>

/* 维护服务编解码：硬件自检、标定回读、电机配置与参数命令。 */

typedef struct
{
    ProtocolHardwareReport report;
    ProtocolHardwareMeasurement measurement;
    ProtocolHardwareResistance resistance;
    bool read_measurement;
    bool read_resistance;
    bool configured;
} HardwareCheckReplyContext;

static void write_f32_array_le(uint8_t *dst, const float *values, unsigned count)
{
    for (unsigned i = 0U; i < count; ++i)
    {
        uint32_t bits;
        memcpy(&bits, &values[i], sizeof(bits));
        YgProtocol_WriteU32Le(dst + 4U * i, bits);
    }
}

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
                                                         &out->report);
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
        return endpoint->hardware_check.resistance(
            endpoint->hardware_check.context, YgProtocol_ReadU32Le(data + 4U), &out->resistance);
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
                                                &out->measurement);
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
                                           &out->report);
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
    ProtocolResponse *reply = &exchange->reply;
    const uint8_t *data = request->payload;
    Protocol_WriteResult(reply, code, 0U);
    if (code == PROTOCOL_RESULT_ACCEPTED && ctx.configured)
    {
        /* 回显实际受理的完整配置；启动和配置发布在同一前台事务内完成。 */
        memcpy(reply->data + 4U, data + 8U, 36U);
        YgProtocol_WriteU32Le(reply->data + 40U, ctx.report.run_id);
        reply->length = 44U;
    }
    else if (code == PROTOCOL_RESULT_OK && ctx.read_resistance)
    {
        reply->data[4] = PROTOCOL_HARDWARE_CHECK_VERSION;
        reply->data[5] = ctx.resistance.result;
        reply->data[6] = ctx.resistance.open_phases;
        reply->data[7] = ctx.resistance.low_phases;
        YgProtocol_WriteU32Le(reply->data + 8U, ctx.resistance.run_id);
        reply->data[12] = ctx.resistance.high_phases;
        reply->data[13] = ctx.resistance.open_lines;
        reply->data[14] = ctx.resistance.failure;
        reply->data[15] = ctx.resistance.valid;
        write_f32_array_le(reply->data + 16U, ctx.resistance.values, 7U);
        reply->length = 44U;
    }
    else if (code == PROTOCOL_RESULT_OK && ctx.read_measurement)
    {
        reply->data[4] = PROTOCOL_HARDWARE_CHECK_VERSION;
        reply->data[5] = data[2];
        reply->data[6] = ctx.measurement.valid;
        reply->data[7] = 0U;
        YgProtocol_WriteU32Le(reply->data + 8U, ctx.measurement.run_id);
        YgProtocol_WriteU32Le(reply->data + 12U, ctx.measurement.samples);
        write_f32_array_le(reply->data + 16U, ctx.measurement.values, 4U);
        reply->length = 32U;
    }
    else if (code == PROTOCOL_RESULT_OK || code == PROTOCOL_RESULT_ACCEPTED)
    {
        reply->data[4] = PROTOCOL_HARDWARE_CHECK_VERSION;
        reply->data[5] = ctx.report.stage;
        YgProtocol_WriteU32Le(reply->data + 6U, ctx.report.run_id);
        memcpy(reply->data + 10U, ctx.report.items, sizeof(ctx.report.items));
        reply->data[20] = ctx.report.directions;
        reply->length = 21U;
    }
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
        Protocol_WriteResult(response, code, 0U);
        if (code == PROTOCOL_RESULT_OK)
        {
            YgProtocol_WriteU16Le(response->data + 4U, 1U);
            YgProtocol_WriteU16Le(response->data + 6U, sample.flags);
            YgProtocol_WriteU32Le(response->data + 8U, sample.sample_counter);
            YgProtocol_WriteU32Le(response->data + 12U, sample.read_time_ms);
            YgProtocol_WriteU16Le(response->data + 16U, sample.sin_counts);
            YgProtocol_WriteU16Le(response->data + 18U, sample.cos_counts);
            response->length = 20U;
        }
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
    Protocol_WriteResult(response, code, detail);
    if (code == PROTOCOL_RESULT_OK)
    {
        YgProtocol_WriteU32Le(response->data + 4U, block.revision);
        YgProtocol_WriteU32Le(response->data + 8U, block.crc32);
        YgProtocol_WriteU16Le(response->data + 12U, block.total);
        YgProtocol_WriteU16Le(response->data + 14U, request.offset);
        response->data[16] = request.count;
        response->data[17] = 1U;
        memcpy(response->data + 18U, block.data, request.count);
        response->length = 18U + request.count;
    }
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
    ProtocolCommandArgs args = {0};
    args.configuration.revision = request.revision;
    args.configuration.operation = request.operation;
    args.configuration.model = request.model;
    args.configuration.node = request.node;
    Protocol_RecordCommand(endpoint, message, &args);
    ProtocolMotorConfigurationReply reply = {.status = PROTOCOL_UNSUPPORTED};
    if (endpoint->configuration.handler != NULL)
    {
        endpoint->configuration.handler(endpoint->configuration.context, &request, &reply);
    }
    Protocol_WriteResult(response, Protocol_StatusToCode(reply.status), reply.detail);
    if (reply.status != PROTOCOL_OK)
    {
        return YG_PROTOCOL_OK;
    }
    if (write || commit)
    {
        response->length = 12U;
        YgProtocol_WriteU32Le(response->data + 4U, reply.revision);
        response->data[8] = reply.version;
        response->data[9] = reply.model;
        response->data[10] = reply.node;
        response->data[11] = reply.flags;
    }
    else if (!activate)
    {
        response->length = 44U;
        response->data[4] = reply.version;
        response->data[5] = reply.model;
        response->data[6] = reply.node;
        response->data[7] = reply.flags;
        YgProtocol_WriteU32Le(response->data + 8U, reply.revision);
        YgProtocol_WriteU32Le(response->data + 12U, (uint32_t)reply.speed_mrad_s);
        memset(response->data + 16U, 0, 28U);
    }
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
    ProtocolCommandArgs args = {0};
    if (request->message_type == PROTOCOL_SAVE_PARAMETER ||
        request->message_type == PROTOCOL_RESTORE_CONTROL_DEFAULTS)
    {
        args.parameter.expected_revision = YgProtocol_ReadU32Le(data);
    }
    else
    {
        args.parameter.id = data[0];
        if (write)
        {
            args.parameter.value_type = data[1];
            args.parameter.value = YgProtocol_ReadU32Le(data + 4U);
            args.parameter.expected_revision = YgProtocol_ReadU32Le(data + 8U);
        }
    }
    Protocol_RecordCommand(endpoint, request, &args);
    ProtocolParameterRequest command = {.type = request->message_type,
                                        .id = args.parameter.id,
                                        .value_type = args.parameter.value_type,
                                        .value = args.parameter.value,
                                        .expected_revision = args.parameter.expected_revision};
    ProtocolParameterReply result = {.status = PROTOCOL_UNSUPPORTED, .detail = 1U};
    if (endpoint->parameters.handler != NULL)
    {
        endpoint->parameters.handler(endpoint->parameters.context, &command, &result);
    }
    Protocol_WriteResult(reply, Protocol_StatusToCode(result.status), result.detail);
    if (result.status == PROTOCOL_OK)
    {
        reply->data[4] = result.id;
        reply->data[5] = result.value_type;
        reply->data[6] = result.access;
        reply->data[7] = result.flags;
        YgProtocol_WriteU32Le(reply->data + 8U, result.value);
        YgProtocol_WriteU32Le(reply->data + 12U, result.revision);
        YgProtocol_WriteU32Le(reply->data + 16U, result.saved_revision);
        reply->length = 20U;
    }
    return YG_PROTOCOL_OK;
}
