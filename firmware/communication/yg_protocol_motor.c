#include "yg_protocol_internal.h"
#include <limits.h>
#include <string.h>

#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

/* 电机启停、目标控制、运行状态反馈与标定作业编解码。 */

enum
{
    WIRE_FIELD_POS = 1U << 0U,
    WIRE_FIELD_SPEED = 1U << 1U,
    WIRE_FIELD_IQ = 1U << 2U,
    WIRE_FIELD_VQ = 1U << 3U,
    WIRE_FIELD_ID = 1U << 4U,
    WIRE_FIELD_VD = 1U << 5U,
};

/* 每帧从同一组无效值出发，APP 只填写本次确实读到的状态和测量。 */
static const ProtocolFeedback s_empty_feedback = {
    .reference_position_mrad = INT32_MIN,
    .actual_position_mrad = INT32_MIN,
    .reference_speed_mrad_s = INT32_MIN,
    .actual_speed_mrad_s = INT32_MIN,
    .bus_voltage_cV = INT16_MIN,
    .bus_current_mA = INT16_MIN,
    .reference_iq_mA = INT16_MIN,
    .actual_iq_mA = INT16_MIN,
    .motor_temperature_centi_c = INT16_MIN,
    .v_q_mV = INT16_MIN,
    .v_d_mV = INT16_MIN,
};

static yg_protocol_result_t decode_target_command(const yg_protocol_message_t *message,
                                                  ProtocolCommand *request)
{
    /* 各控制模式允许非零的目标字段掩码；0 表示不支持或不允许任意字段。 */
    static const uint8_t s_allowed_fields[] = {
        [1] = WIRE_FIELD_IQ,
        [2] = WIRE_FIELD_SPEED,
        [3] = WIRE_FIELD_POS,
        [4] = WIRE_FIELD_POS | WIRE_FIELD_SPEED | WIRE_FIELD_IQ,
        [5] = 0x80U, /* 允许零载荷占位模式 */
        [6] = WIRE_FIELD_VQ,
        [9] = WIRE_FIELD_VQ | WIRE_FIELD_VD,
        [10] = WIRE_FIELD_IQ | WIRE_FIELD_ID,
    };
    if ((message->payload_length != PROTOCOL_CONTROL_SIZE &&
         message->payload_length != PROTOCOL_OPEN_LOOP_SIZE) ||
        message->payload == NULL)
    {
        return YG_PROTOCOL_INVALID_LENGTH;
    }
    const uint8_t *payload = message->payload;
    uint8_t mode = payload[0];
    bool motor_axis_speed = payload[1] == PROTOCOL_MOTOR_AXIS_SELECTOR;
    bool open_loop = mode == 9U || mode == 10U;
    if (message->payload_length != (open_loop ? PROTOCOL_OPEN_LOOP_SIZE : PROTOCOL_CONTROL_SIZE))
    {
        return YG_PROTOCOL_INVALID_LENGTH;
    }
    int32_t position_mrad = (int32_t)YgProtocol_ReadU32Le(payload + 4U);
    int32_t speed_mrad_s = (int32_t)YgProtocol_ReadU32Le(payload + 8U);
    int32_t iq_mA = (int32_t)YgProtocol_ReadU32Le(payload + 12U);
    int32_t v_q_mV = (int32_t)YgProtocol_ReadU32Le(payload + 16U);
    int32_t electrical_frequency_mHz = open_loop ? (int32_t)YgProtocol_ReadU32Le(payload + 20U) : 0;
    int32_t id_mA = open_loop ? (int32_t)YgProtocol_ReadU32Le(payload + 24U) : 0;
    int32_t vd_mV = open_loop ? (int32_t)YgProtocol_ReadU32Le(payload + 28U) : 0;
    uint8_t allowed = mode < sizeof(s_allowed_fields) ? s_allowed_fields[mode] : 0U;
    uint8_t nonzero = (position_mrad != 0 ? WIRE_FIELD_POS : 0U) |
                      (speed_mrad_s != 0 ? WIRE_FIELD_SPEED : 0U) |
                      (iq_mA != 0 ? WIRE_FIELD_IQ : 0U) | (v_q_mV != 0 ? WIRE_FIELD_VQ : 0U) |
                      (id_mA != 0 ? WIRE_FIELD_ID : 0U) | (vd_mV != 0 ? WIRE_FIELD_VD : 0U);
    if (allowed == 0U || (payload[1] != 0U && !(mode == 2U && motor_axis_speed)) ||
        payload[2] != 0U || payload[3] != 0U || (nonzero & ~(allowed & 0x3FU)) != 0U)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    memset(request, 0, sizeof(*request));
    request->source_node = message->source_node;
    request->sequence = message->sequence;
    request->mode = mode;
    request->motor_axis_speed = motor_axis_speed;
    request->position_mrad = position_mrad;
    request->speed_mrad_s = speed_mrad_s;
    request->iq_mA = iq_mA;
    request->v_q_mV = v_q_mV;
    request->electrical_frequency_mHz = electrical_frequency_mHz;
    request->id_mA = id_mA;
    request->vd_mV = vd_mV;
    return YG_PROTOCOL_OK;
}

yg_protocol_result_t ProtocolMotor_HandleState(ProtocolEndpoint *endpoint,
                                               ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    ProtocolCommand command = {.source_node = request->source_node, .sequence = request->sequence};
    ProtocolReply reply = {.status = PROTOCOL_FAILED};
    ProtocolMotorHandler handler = endpoint->motor.stop;

    /* STOP 的非空请求在来源检查前拒绝，保留原来的错误优先级。 */
    if (request->message_type != PROTOCOL_ENABLE && request->payload_length != 0U)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    if (request->source_node != PROTOCOL_MASTER_ID)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_FORBIDDEN);
    }
    if (request->message_type == PROTOCOL_ENABLE)
    {
        const uint8_t *payload = request->payload;
        if (request->payload_length != PROTOCOL_ENABLE_SIZE || payload == NULL)
        {
            return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_LENGTH);
        }
        if (payload[0] > 1U || !ProtocolInternal_BytesAllZero(payload + 1U, 3U))
        {
            return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_FIELD);
        }
        /* enable=0 等同停机；enable=1 保持不支持，不能映射为启动。 */
        Protocol_RecordCommand(endpoint, request, NULL);
        endpoint->command.args.enable = payload[0];
        if (payload[0] == 1U)
        {
            return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_UNSUPPORTED);
        }
    }
    else
    {
        Protocol_RecordCommand(endpoint, request, NULL);
        if (request->message_type == PROTOCOL_CLEAR_FAULT)
        {
            handler = endpoint->motor.clear_fault;
        }
    }
    if (handler != NULL)
    {
        handler(endpoint->motor.context, &command, &reply);
    }
    else
    {
        reply.status = PROTOCOL_UNSUPPORTED;
    }
    return ProtocolInternal_ReplyStatus(response, reply.status, reply.detail);
}

yg_protocol_result_t ProtocolMotor_HandleStart(ProtocolEndpoint *endpoint,
                                               ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    if (request->source_node != PROTOCOL_MASTER_ID)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_FORBIDDEN);
    }
    const uint8_t *payload = request->payload;
    if (request->payload_length != PROTOCOL_START_SIZE || payload == NULL)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_LENGTH);
    }
    if ((payload[1] != 0U &&
         (payload[1] != PROTOCOL_START_HOST_POSITION_UNLIMITED || payload[0] != 3U ||
          (endpoint->device.capabilities.features & PROTOCOL_FEATURE_HOST_POSITION_SESSION) ==
              0U)) ||
        payload[2] != 0U || payload[3] != 0U)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_FIELD);
    }
    const uint8_t mode = payload[0];
    if (mode != 1U && mode != 2U && mode != 3U && mode != 6U && mode != 9U && mode != 10U)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_UNSUPPORTED);
    }
    const ProtocolCommand command = {.source_node = request->source_node,
                                     .sequence = request->sequence,
                                     .mode = mode,
                                     .start_flags = payload[1]};
    Protocol_RecordCommand(endpoint, request, NULL);
    endpoint->command.args.motor = command;
    ProtocolReply reply = {.status = PROTOCOL_FAILED};
    if (endpoint->motor.start != NULL)
    {
        endpoint->motor.start(endpoint->motor.context, &command, &reply);
        if (endpoint->hardware_check.started != NULL && reply.status == PROTOCOL_ACCEPTED)
        {
            endpoint->hardware_check.started(
                endpoint->hardware_check.context, mode, request->sequence);
        }
    }
    else
    {
        reply.status = PROTOCOL_UNSUPPORTED;
    }
    return ProtocolInternal_ReplyStatus(response, reply.status, reply.detail);
}

static yg_protocol_result_t encode_motor_feedback(const ProtocolFeedback *feedback,
                                                  ProtocolResponse *response)
{
    if (feedback->node_id == 0U || feedback->node_id == YG_PROTOCOL_BROADCAST_NODE_ID)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    ProtocolWriter w;
    ProtocolWriter_BeginRaw(&w, response);
    ProtocolWriter_U16(&w, feedback->result);
    ProtocolWriter_U16(&w, feedback->correlated_seq);
    ProtocolWriter_U32(&w, feedback->fault_code);
    ProtocolWriter_U32(&w, (uint32_t)feedback->reference_position_mrad);
    ProtocolWriter_U32(&w, (uint32_t)feedback->actual_position_mrad);
    ProtocolWriter_U32(&w, (uint32_t)feedback->reference_speed_mrad_s);
    ProtocolWriter_U32(&w, (uint32_t)feedback->actual_speed_mrad_s);
    /* 有效位8和告警位12、13、14已退役，所有反馈入口均清零。 */
    ProtocolWriter_U16(&w, feedback->valid_bits & (uint16_t)~0x7100U);
    ProtocolWriter_U16(&w, (uint16_t)feedback->bus_voltage_cV);
    ProtocolWriter_U16(&w, (uint16_t)feedback->bus_current_mA);
    ProtocolWriter_U16(&w, (uint16_t)feedback->reference_iq_mA);
    ProtocolWriter_U16(&w, (uint16_t)feedback->actual_iq_mA);
    /* 已退役遥测槽保留布局，不再发布测量值。 */
    ProtocolWriter_U16(&w, (uint16_t)INT16_MIN);
    ProtocolWriter_U16(&w, (uint16_t)feedback->motor_temperature_centi_c);
    ProtocolWriter_U16(&w, (uint16_t)feedback->v_q_mV);
    ProtocolWriter_U16(&w, (uint16_t)feedback->v_d_mV);
    ProtocolWriter_U8(&w, feedback->node_id);
    ProtocolWriter_U8(&w, feedback->motor_state);
    ProtocolWriter_U8(&w, feedback->control_mode);
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

static yg_protocol_result_t encode_feedback_reply(ProtocolEndpoint *endpoint,
                                                  const yg_protocol_message_t *request,
                                                  ProtocolCode code,
                                                  ProtocolResponse *response)
{
    bool query = request->message_type == PROTOCOL_GET_MOTOR_STATE;
    uint8_t selector = query && request->payload_length == 1U && code == PROTOCOL_RESULT_OK
                           ? request->payload[0]
                           : 0U;
    bool (*read_feedback)(void *, ProtocolFeedback *) =
        (selector & PROTOCOL_MOTOR_AXIS_SELECTOR) != 0U ? endpoint->motor.read_motor_axis
                                                        : endpoint->motor.read_feedback;
    uint8_t node_id = endpoint->node_id;
    if (node_id == 0U || node_id == YG_PROTOCOL_BROADCAST_NODE_ID)
    {
        node_id = request->destination_node;
    }
    ProtocolFeedback *feedback = &endpoint->scratch.feedback;
    *feedback = s_empty_feedback;
    if (read_feedback != NULL)
    {
        bool available = read_feedback(endpoint->motor.context, feedback);
        if (query && !available && code == PROTOCOL_RESULT_OK)
        {
            /* 旧主控用全空帧识别缺测并保留采样时间。只有显式选择才填入元数据。 */
            *feedback = s_empty_feedback;
            if ((selector & PROTOCOL_STATUS_METADATA_SELECTOR) != 0U)
            {
                endpoint->motor.read_status_metadata(endpoint->motor.context, feedback);
            }
        }
    }
    if (feedback->motor_state > 9U || feedback->control_mode > 10U ||
        (feedback->fault_code & ~PROTOCOL_FAULT_WIRE_MASK) != 0U)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    feedback->node_id = node_id;
    feedback->result = code;
    feedback->correlated_seq = query ? 0U : request->sequence;
    return encode_motor_feedback(feedback, response);
}

yg_protocol_result_t ProtocolMotor_HandleTarget(ProtocolEndpoint *endpoint,
                                                ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    ProtocolCommand *command = &endpoint->scratch.command;
    ProtocolCode code = PROTOCOL_RESULT_FORBIDDEN;
    if (request->source_node == PROTOCOL_MASTER_ID)
    {
        yg_protocol_result_t decoded = decode_target_command(request, command);
        if (decoded == YG_PROTOCOL_OK && command->motor_axis_speed &&
            (endpoint->device.capabilities.features & PROTOCOL_FEATURE_MOTOR_AXIS_SPEED) == 0U)
        {
            code = PROTOCOL_RESULT_BAD_FIELD;
        }
        else if (decoded == YG_PROTOCOL_OK)
        {
            ProtocolReply reply = {.status = PROTOCOL_FAILED};
            Protocol_RecordCommand(endpoint, request, NULL);
            endpoint->command.args.motor = *command;
            if (endpoint->motor.target != NULL)
            {
                endpoint->motor.target(endpoint->motor.context, command, &reply);
            }
            else
            {
                reply.status = PROTOCOL_UNSUPPORTED;
            }
            code = Protocol_StatusToCode(reply.status);
        }
        else
        {
            code = decoded == YG_PROTOCOL_INVALID_LENGTH ? PROTOCOL_RESULT_BAD_LENGTH
                                                         : PROTOCOL_RESULT_BAD_FIELD;
        }
    }
    if (encode_feedback_reply(endpoint, request, code, &endpoint->messages.feedback) !=
        YG_PROTOCOL_OK)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    endpoint->messages.feedback_destination = request->source_node;
    endpoint->messages.feedback_pending = true;
    return ProtocolInternal_ReplyCode(response, code);
}

yg_protocol_result_t ProtocolMotor_HandleStatusQuery(ProtocolEndpoint *endpoint,
                                                     ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolCode code = PROTOCOL_RESULT_BAD_LENGTH;
    if (request->payload_length == 0U)
    {
        if (request->source_node == PROTOCOL_MASTER_ID &&
            endpoint->motor.host_position_keepalive != NULL)
        {
            endpoint->motor.host_position_keepalive(endpoint->motor.context);
        }
        Protocol_RecordCommand(endpoint, request, NULL);
        code = PROTOCOL_RESULT_OK;
    }
    else if (request->payload_length == 1U)
    {
        uint8_t supported = 0U;
        uint32_t features = endpoint->device.capabilities.features;
        if ((features & PROTOCOL_FEATURE_MOTOR_AXIS_SPEED) != 0U &&
            endpoint->motor.read_motor_axis != NULL)
        {
            supported |= PROTOCOL_MOTOR_AXIS_SELECTOR;
        }
        if ((features & PROTOCOL_FEATURE_FEEDBACK_METADATA) != 0U &&
            endpoint->motor.read_status_metadata != NULL)
        {
            supported |= PROTOCOL_STATUS_METADATA_SELECTOR;
        }
        code = supported == 0U ? PROTOCOL_RESULT_BAD_LENGTH : PROTOCOL_RESULT_BAD_FIELD;
        if (request->payload != NULL && request->payload[0] != 0U &&
            (request->payload[0] & ~supported) == 0U)
        {
            Protocol_RecordCommand(endpoint, request, NULL);
            code = PROTOCOL_RESULT_OK;
        }
    }
    return encode_feedback_reply(endpoint, request, code, &exchange->reply);
}

yg_protocol_result_t ProtocolMotor_HandleOutputFeedback(ProtocolEndpoint *endpoint,
                                                        ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *reply = &exchange->reply;
    if (request->source_node != PROTOCOL_MASTER_ID)
    {
        return ProtocolInternal_ReplyCode(reply, PROTOCOL_RESULT_FORBIDDEN);
    }
    if (request->payload_length != 0U)
    {
        return ProtocolInternal_ReplyCode(reply, PROTOCOL_RESULT_BAD_LENGTH);
    }
    MotorOutputFeedback values;
    if (endpoint->motor.read_output == NULL)
    {
        return ProtocolInternal_ReplyCode(reply, PROTOCOL_RESULT_UNSUPPORTED);
    }
    if (!endpoint->motor.read_output(endpoint->motor.context, &values))
    {
        return ProtocolInternal_ReplyCode(reply, PROTOCOL_RESULT_BUSY);
    }
    ProtocolWriter w;
    ProtocolWriter_BeginResult(&w, reply, PROTOCOL_RESULT_OK, 0U);
    ProtocolWriter_U16(&w, 1U);
    ProtocolWriter_U16(&w, values.flags);
    ProtocolWriter_U32(&w, values.age_ms);
    ProtocolWriter_U32(&w, (uint32_t)values.hall_mrad);
    ProtocolWriter_U32(&w, (uint32_t)values.tracked_mrad);
    ProtocolWriter_U32(&w, (uint32_t)values.zero_mrad);
    ProtocolWriter_U32(&w, (uint32_t)values.gear_ratio_milli);
    ProtocolWriter_U32(&w, values.sample_counter);
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

yg_protocol_result_t ProtocolMotor_HandleRenewMotion(ProtocolEndpoint *endpoint,
                                                     ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *reply_buffer = &exchange->reply;
    ProtocolReply reply = {.status = PROTOCOL_UNSUPPORTED};
    if (request->source_node != PROTOCOL_MASTER_ID)
    {
        return ProtocolInternal_ReplyCode(reply_buffer, PROTOCOL_RESULT_FORBIDDEN);
    }
    if (request->payload == NULL || request->payload_length != 4U)
    {
        return ProtocolInternal_ReplyCode(reply_buffer, PROTOCOL_RESULT_BAD_LENGTH);
    }
    ProtocolCommand command = {.source_node = request->source_node,
                               .sequence = request->sequence,
                               .renewal_counter = YgProtocol_ReadU32Le(request->payload)};
    Protocol_RecordCommand(endpoint, request, NULL);
    endpoint->command.args.motor = command;
    if (endpoint->motor.renew != NULL)
    {
        endpoint->motor.renew(endpoint->motor.context, &command, &reply);
    }
    return ProtocolInternal_ReplyStatus(reply_buffer, reply.status, reply.detail);
}

yg_protocol_result_t ProtocolMotor_QueuePendingFeedback(ProtocolEndpoint *endpoint)
{
    MotorMessages *motor = &endpoint->messages;
    if (!motor->feedback_pending)
    {
        return YG_PROTOCOL_OK;
    }
    yg_protocol_message_t feedback = {
        .version = YG_PROTOCOL_VERSION,
        .source_node = endpoint->node_id,
        .destination_node = motor->feedback_destination,
        .message_type = PROTOCOL_MOTION_FEEDBACK,
        .sequence = motor->feedback_sequence,
        .payload_length = motor->feedback.length,
        .payload = motor->feedback.data,
    };
    yg_protocol_result_t result = Protocol_QueueMessage(endpoint, &feedback, 3U);
    if (result == YG_PROTOCOL_OK)
    {
        ++motor->feedback_sequence;
        motor->feedback_pending = false;
    }
    return result;
}

/* 标定与异步作业命令 */

static yg_protocol_result_t decode_job_command(const yg_protocol_message_t *message,
                                               ProtocolJobRequest *request)
{
    ProtocolJobRequest candidate = {.operation = PROTOCOL_JOB_START};
    if (message->payload_length != PROTOCOL_JOB_REQUEST_SIZE)
    {
        return YG_PROTOCOL_INVALID_LENGTH;
    }
    if (message->payload == NULL)
    {
        return YG_PROTOCOL_INVALID_ARGUMENT;
    }
    switch (message->message_type)
    {
    case PROTOCOL_START_JOB:
        candidate.kind = YgProtocol_ReadU16Le(message->payload);
        if (candidate.kind == 0U || YgProtocol_ReadU16Le(message->payload + 2U) != 0U)
        {
            return YG_PROTOCOL_INVALID_FIELD;
        }
        break;
    case PROTOCOL_GET_JOB_STATUS:
    case PROTOCOL_CANCEL_JOB:
        candidate.operation = message->message_type == PROTOCOL_GET_JOB_STATUS
                                  ? PROTOCOL_JOB_QUERY
                                  : PROTOCOL_JOB_CANCEL;
        candidate.job_id = YgProtocol_ReadU32Le(message->payload);
        if (candidate.job_id == 0U)
        {
            return YG_PROTOCOL_INVALID_FIELD;
        }
        break;
    default:
        return YG_PROTOCOL_INVALID_MESSAGE_TYPE;
    }
    candidate.source_node = message->source_node;
    candidate.sequence = message->sequence;
    *request = candidate;
    return YG_PROTOCOL_OK;
}

static yg_protocol_result_t encode_job_reply(const ProtocolJobReply *reply,
                                             ProtocolResponse *response)
{
    if (reply->phase > PROTOCOL_JOB_PHASE_FAILED || reply->effects > PROTOCOL_JOB_EFFECT_COMMITTED)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    if (reply->status == PROTOCOL_OK || reply->status == PROTOCOL_ACCEPTED)
    {
        const uint16_t kind = reply->kind;
        const bool supported = kind == PROTOCOL_JOB_KIND_ENCODER_LUT ||
                               kind == PROTOCOL_JOB_KIND_ELECTRICAL_ZERO ||
                               kind == PROTOCOL_JOB_KIND_MECHANICAL_ZERO ||
                               kind == PROTOCOL_JOB_KIND_SAVE || kind == PROTOCOL_JOB_KIND_DEFAULTS;
        if (!supported || reply->token == 0U || reply->phase == PROTOCOL_JOB_PHASE_NONE)
        {
            return YG_PROTOCOL_INVALID_FIELD;
        }
    }
    ProtocolWriter w;
    ProtocolWriter_BeginResult(&w, response, Protocol_StatusToCode(reply->status), reply->detail);
    ProtocolWriter_U32(&w, reply->token);
    ProtocolWriter_U16(&w, reply->kind);
    ProtocolWriter_U8(&w, reply->phase);
    ProtocolWriter_U8(&w, reply->effects);
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

static yg_protocol_result_t
write_job_error_reply(ProtocolResponse *response, ProtocolCode code, uint16_t detail)
{
    ProtocolWriter w;
    ProtocolWriter_BeginResult(&w, response, code, detail);
    ProtocolWriter_PutZeros(&w, PROTOCOL_JOB_REPLY_SIZE - 4U);
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

yg_protocol_result_t ProtocolMotor_HandleJob(ProtocolEndpoint *endpoint, ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    ProtocolJobRequest command;
    ProtocolJobReply reply = {.status = PROTOCOL_FAILED};
    if (request->source_node != PROTOCOL_MASTER_ID)
    {
        return write_job_error_reply(response, PROTOCOL_RESULT_FORBIDDEN, 0U);
    }
    yg_protocol_result_t decoded = decode_job_command(request, &command);
    if (decoded != YG_PROTOCOL_OK)
    {
        return write_job_error_reply(response,
                                     decoded == YG_PROTOCOL_INVALID_LENGTH
                                         ? PROTOCOL_RESULT_BAD_LENGTH
                                         : PROTOCOL_RESULT_BAD_FIELD,
                                     PROTOCOL_JOB_DETAIL_BAD_FIELD);
    }
    Protocol_RecordCommand(endpoint, request, NULL);
    endpoint->command.args.job = command;
    if (endpoint->jobs.handler != NULL)
    {
        endpoint->jobs.handler(endpoint->jobs.context, &command, &reply);
    }
    else
    {
        reply.status = PROTOCOL_UNSUPPORTED;
    }
    if (encode_job_reply(&reply, response) != YG_PROTOCOL_OK)
    {
        return write_job_error_reply(response, PROTOCOL_RESULT_FAILED, 0U);
    }
    return YG_PROTOCOL_OK;
}
