/* 核心接口替换性测试：无真实业务处理器、无 HAL、无硬件动作。 */
#include <assert.h>
#include <stdio.h>
#include "motor_fault_codes.h"
#include "yg_protocol.h"
#include <limits.h>
#include <math.h>
#include <string.h>
#include "yg_protocol.h"
#include "yg_protocol.h"
#include "yg_protocol.h"
#include "yg_protocol.h"

static unsigned contract_motor_calls;
static unsigned contract_configuration_calls;
static void configuration_handler(void *context,
                                  const ProtocolMotorConfigurationRequest *request,
                                  ProtocolMotorConfigurationReply *reply)
{
    (void)context;
    ++contract_configuration_calls;
    if (request->operation == 1U)
    {
        assert(request->version == 1U && request->model == 3U && request->node == 6U &&
               request->flags == 1U);
        assert(request->revision == 0x12345678U && request->speed_mrad_s == 1000);
    }
    *reply = (ProtocolMotorConfigurationReply){.status = PROTOCOL_OK,
                                               .version = 1U,
                                               .model = 3U,
                                               .node = 6U,
                                               .flags = 9U,
                                               .revision = 0x12345678U,
                                               .speed_mrad_s = 1000};
    if (request->operation == 1U)
    {
        reply->revision = 1U;
        reply->flags = 33U;
    }
    if (request->operation == 2U)
    {
        for (unsigned i = 0; i < 12U; ++i)
        {
            assert(request->uid[i] == 0x11U);
        }
        assert(request->revision == 1U);
    }
}

static void configuration_service_boundaries(void)
{
    assert(test_reset_protocol(3U));
    uint8_t payload[40] = {1U, 3U, 6U, 1U};
    YgProtocol_WriteU32Le(payload + 4U, 0x12345678U);
    YgProtocol_WriteU32Le(payload + 8U, 1000U);
    ProtocolExchange exchange = {.request = {.version = YG_PROTOCOL_VERSION,
                                             .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                             .source_node = 2U,
                                             .destination_node = 3U,
                                             .message_type = PROTOCOL_PREPARE_MOTOR_CONFIGURATION,
                                             .payload = payload,
                                             .payload_length = 40U}};
    contract_configuration_calls = 0U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK && exchange.reply.data[0] == 2U);
    endpoint.configuration = (ProtocolMotorConfiguration){NULL, configuration_handler};
    exchange.request.source_node = 4U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK && exchange.reply.data[0] == 7U);
    exchange.request.source_node = 2U;
    exchange.request.payload_length = 39U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK && exchange.reply.data[0] == 3U);
    exchange.request.payload_length = 40U;
    payload[3] = 0U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK && exchange.reply.data[0] == 4U);
    assert(contract_configuration_calls == 0U);
    payload[3] = 1U;
    for (unsigned i = 12U; i < 40U; ++i)
    {
        payload[i] = 1U;
        assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK &&
               exchange.reply.data[0] == 4U);
        assert(contract_configuration_calls == 0U);
        payload[i] = 0U;
    }
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK && exchange.reply.length == 12U);
    assert(YgProtocol_ReadU32Le(exchange.reply.data + 4U) == 1U && exchange.reply.data[10] == 6U);
    exchange.request.message_type = PROTOCOL_READ_MOTOR_CONFIGURATION;
    exchange.request.payload_length = 4U;
    memset(payload, 0, 4U);
    payload[0] = 1U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK && exchange.reply.length == 44U);
    assert(exchange.reply.data[5] == 3U && exchange.reply.data[6] == 6U &&
           YgProtocol_ReadU32Le(exchange.reply.data + 16U) == 0U);
    const uint8_t golden_read[] = {0x00U, 0x00U, 0x00U, 0x00U, 0x01U, 0x03U, 0x06U, 0x09U, 0x78U,
                                   0x56U, 0x34U, 0x12U, 0xe8U, 0x03U, 0x00U, 0x00U, 0U,    0U,
                                   0U,    0U,    0U,    0U,    0U,    0U,    0U,    0U,    0U,
                                   0U,    0U,    0U,    0U,    0U,    0U,    0U,    0U,    0U,
                                   0U,    0U,    0U,    0U,    0U,    0U,    0U,    0U};
    assert(memcmp(exchange.reply.data, golden_read, sizeof(golden_read)) == 0);
    payload[1] = 1U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK && exchange.reply.data[0] == 4U);
    exchange.request.message_type = PROTOCOL_COMMIT_MOTOR_CONFIGURATION;
    exchange.request.payload_length = 16U;
    memset(payload, 0x11, 12U);
    YgProtocol_WriteU32Le(payload + 12U, 1U);
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK && exchange.reply.length == 12U &&
           exchange.reply.data[11] == 9U);
    exchange.request.message_type = PROTOCOL_ACTIVATE_MOTOR_CONFIGURATION;
    exchange.request.source_node = 4U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK && exchange.reply.data[0] == 7U);
    assert(contract_configuration_calls == 3U);
}
static void motor_handler(void *context, const ProtocolCommand *request, ProtocolReply *reply)
{
    (void)context;
    ++contract_motor_calls;
    assert(request->position_mrad == -1000);
    reply->status = PROTOCOL_ACCEPTED;
}
static void
missing_motor_result(void *context, const ProtocolCommand *request, ProtocolReply *reply)
{
    (void)context;
    (void)request;
    (void)reply;
}

static void job_handler(void *context, const ProtocolJobRequest *request, ProtocolJobReply *reply)
{
    (void)context;
    assert(request->operation == PROTOCOL_JOB_QUERY && request->job_id == 42U);
    reply->status = PROTOCOL_BUSY;
}

static void renew_handler(void *context, const ProtocolCommand *request, ProtocolReply *reply)
{
    (void)context;
    assert(request->renewal_counter == 256U);
    ++contract_motor_calls;
    reply->status = PROTOCOL_OK;
}

static void service_boundaries(void)
{
    assert(test_reset_protocol(3U));
    endpoint.motor = (ProtocolMotor){.start = missing_motor_result, .target = motor_handler};
    uint8_t payload[20] = {3U};
    YgProtocol_WriteU32Le(payload + 4U, (uint32_t)-1000);
    ProtocolExchange exchange = {.request = {.version = YG_PROTOCOL_VERSION,
                                             .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                             .source_node = 2U,
                                             .destination_node = 3U,
                                             .message_type = PROTOCOL_CONTROL,
                                             .payload = payload,
                                             .payload_length = sizeof(payload)}};
    contract_motor_calls = 0U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == 1U && contract_motor_calls == 1U);
    exchange.request.payload_length = 19U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == 3U && contract_motor_calls == 1U);
    exchange.request.payload_length = sizeof(payload);
    endpoint.motor.target = NULL;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == 2U && contract_motor_calls == 1U);
    exchange.request.message_type = PROTOCOL_START;
    exchange.request.payload_length = 4U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == 8U);
    exchange.request.message_type = PROTOCOL_RENEW_MOTION;
    endpoint.motor.renew = renew_handler;
    const uint8_t renewal_golden[] = {0U, 1U, 0U, 0U};
    memcpy(payload, renewal_golden, sizeof(renewal_golden));
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.length == 4U && YgProtocol_ReadU32Le(exchange.reply.data) == 0U);
    assert(contract_motor_calls == 2U);
    exchange.request.payload_length = 3U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == PROTOCOL_RESULT_BAD_LENGTH && contract_motor_calls == 2U);
    exchange.request.payload_length = 4U;
    exchange.request.source_node = 4U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == PROTOCOL_RESULT_FORBIDDEN && contract_motor_calls == 2U);
    exchange.request.source_node = PROTOCOL_MASTER_ID;
    endpoint.jobs = (ProtocolJobs){NULL, job_handler};
    exchange.request.message_type = PROTOCOL_GET_JOB_STATUS;
    YgProtocol_WriteU32Le(payload, 42U);
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == 6U);
    endpoint.jobs.handler = NULL;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == 2U);
}

static void fault_code_contract(void)
{
    /* 共享定义可独立于板型和业务头使用；最高位不能被枚举宽度截断。 */
    assert(sizeof(MotorFaultCode) == sizeof(uint32_t));
    assert((MotorFaultCode)UINT32_MAX == UINT32_MAX);
    assert(MOTOR_FAULT_NONE == 0U);
    assert(MOTOR_FAULT_UNKNOWN == 0x80000000U && PROTOCOL_FAULT_UNKNOWN == MOTOR_FAULT_UNKNOWN);
    assert(MOTOR_FAULT_KNOWN_MASK == 0x03FF2567U);
    assert(MOTOR_FAULT_RETIRED_MASK == 0x1C00DA98U &&
           PROTOCOL_FAULT_RETIRED_MASK == MOTOR_FAULT_RETIRED_MASK);
    assert(PROTOCOL_FAULT_WIRE_MASK == (MOTOR_FAULT_KNOWN_MASK | MOTOR_FAULT_UNKNOWN));
    const struct
    {
        MotorFaultCode internal;
        uint32_t wire;
    } codes[] = {{MOTOR_FAULT_OVERCURRENT, PROTOCOL_FAULT_OVERCURRENT},
                 {MOTOR_FAULT_OVERVOLTAGE, PROTOCOL_FAULT_OVERVOLTAGE},
                 {MOTOR_FAULT_UNDERVOLTAGE, PROTOCOL_FAULT_UNDERVOLTAGE},
                 {MOTOR_FAULT_ENCODER, PROTOCOL_FAULT_ENCODER},
                 {MOTOR_FAULT_CAN_DISCONNECTED, PROTOCOL_FAULT_CAN_DISCONNECTED},
                 {MOTOR_FAULT_SENSORLESS, PROTOCOL_FAULT_SENSORLESS},
                 {MOTOR_FAULT_INVALID_PARAMETERS, PROTOCOL_FAULT_INVALID_PARAMETERS},
                 {MOTOR_FAULT_ENCODER_NOT_CALIBRATED, PROTOCOL_FAULT_ENCODER_NOT_CALIBRATED},
                 {MOTOR_FAULT_BUS_OVERCURRENT, PROTOCOL_FAULT_BUS_OVERCURRENT},
                 {MOTOR_FAULT_MOTOR_OVERTEMPERATURE, PROTOCOL_FAULT_MOTOR_OVERTEMPERATURE},
                 {MOTOR_FAULT_CURRENT_OFFSET, PROTOCOL_FAULT_CURRENT_OFFSET},
                 {MOTOR_FAULT_PHASE_RESISTANCE, PROTOCOL_FAULT_PHASE_RESISTANCE},
                 {MOTOR_FAULT_PHASE_INDUCTANCE, PROTOCOL_FAULT_PHASE_INDUCTANCE},
                 {MOTOR_FAULT_FRICTION_IDENTIFICATION, PROTOCOL_FAULT_FRICTION_IDENTIFICATION},
                 {MOTOR_FAULT_COGGING_CALIBRATION, PROTOCOL_FAULT_COGGING_CALIBRATION},
                 {MOTOR_FAULT_LINEAR_HALL_CALIBRATION, PROTOCOL_FAULT_LINEAR_HALL_CALIBRATION},
                 {MOTOR_FAULT_CALIBRATION_STORAGE, PROTOCOL_FAULT_CALIBRATION_STORAGE},
                 {MOTOR_FAULT_CALIBRATION_OVERSPEED, PROTOCOL_FAULT_CALIBRATION_OVERSPEED}};
    assert(sizeof(codes) / sizeof(codes[0]) == 18U);
    uint32_t seen = 0U;
    for (unsigned i = 0U; i < sizeof(codes) / sizeof(codes[0]); ++i)
    {
        assert(codes[i].internal == codes[i].wire);
        assert(codes[i].internal != 0U && (codes[i].internal & (codes[i].internal - 1U)) == 0U);
        assert((seen & codes[i].internal) == 0U);
        seen |= codes[i].internal;
    }
    assert(seen == MOTOR_FAULT_KNOWN_MASK);
}

static void numeric_boundaries(void)
{
    assert(test_reset_protocol(3U));
    yg_protocol_message_t request = {.message_type = PROTOCOL_CONTROL};
    ProtocolResponse response = {.length = 2U, .data = {0x34U, 0x12U}};
    s_test_motor_status.state = 10U;
    assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &response) ==
           YG_PROTOCOL_INVALID_FIELD);
    s_test_motor_status.state = 1U;
    s_test_motor_status.mode = 11U;
    assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &response) ==
           YG_PROTOCOL_INVALID_FIELD);
    s_test_motor_status.mode = 0U;
    /* 所有退役位及保留的 29、30 位均不得重新封包。 */
    const uint32_t reserved_faults[] = {0x200U,
                                        0x08000000U,
                                        0x08000201U,
                                        0x8000U,
                                        0x02008000U,
                                        0x8U,
                                        0x1000U,
                                        0x04000000U,
                                        0x10U,
                                        0x80U,
                                        0x800U,
                                        0x4000U,
                                        0x10000000U,
                                        0x20000000U,
                                        0x40000000U,
                                        0x20000200U,
                                        0xC0000001U,
                                        0x1C00DA99U};
    for (unsigned i = 0U; i < sizeof(reserved_faults) / sizeof(reserved_faults[0]); ++i)
    {
        s_test_motor_status.faults = reserved_faults[i];
        assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &response) ==
               YG_PROTOCOL_INVALID_FIELD);
        assert(response.length == 2U && YgProtocol_ReadU16Le(response.data) == 0x1234U);
    }

    /* 现行有效位保持原号，UNKNOWN 与其他合法故障组合可通过入口。 */
    const uint32_t valid_faults[] = {0x00020000U, 0x02010000U, 0x80000000U, 0x83FF2567U};
    for (unsigned i = 0U; i < sizeof(valid_faults) / sizeof(valid_faults[0]); ++i)
    {
        s_test_motor_status.faults = valid_faults[i];
        assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &response) ==
               YG_PROTOCOL_OK);
        assert(response.length == 45U &&
               YgProtocol_ReadU32Le(response.data + 4U) == valid_faults[i]);
    }
}

static void full_feedback_snapshot(void)
{
    assert(test_reset_protocol(3U));
    s_test_motor_status =
        (TestMotorStatus){.state = 1U, .mode = 2U, .faults = 4U, .sample_available = true};
    yg_protocol_message_t request = {.message_type = PROTOCOL_CONTROL, .sequence = 41U};
    ProtocolResponse response;
    assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_ACCEPTED, &response) ==
           YG_PROTOCOL_OK);
    const uint8_t *data = response.data;
    assert(response.length == PROTOCOL_FEEDBACK_SIZE);
    assert(YgProtocol_ReadU16Le(data) == 1U && YgProtocol_ReadU16Le(data + 2U) == 41U &&
           YgProtocol_ReadU32Le(data + 4U) == 4U && data[43] == 1U && data[44] == 2U &&
           YgProtocol_ReadU16Le(data + 24U) == 0U);
    for (unsigned offset = 8U; offset < 24U; offset += 4U)
    {
        assert((int32_t)YgProtocol_ReadU32Le(data + offset) == INT32_MIN);
    }
    for (unsigned offset = 26U; offset < 42U; offset += 2U)
    {
        assert((int16_t)YgProtocol_ReadU16Le(data + offset) == INT16_MIN);
    }
    s_test_motor_status.sample_available = false;
    request.sequence = 42U;
    assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_BUSY, &response) ==
           YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(data + 24U) == 0U && YgProtocol_ReadU16Le(data + 2U) == 42U &&
           YgProtocol_ReadU32Le(data + 4U) == 4U);
}

static void full_feedback_vector(void)
{
    ProtocolFeedback feedback = {
        .result = 0U,
        .correlated_seq = 0x1234U,
        .fault_code = 0x01020104U,
        .reference_position_mrad = 1000,
        .actual_position_mrad = -2000,
        .reference_speed_mrad_s = 3000,
        .actual_speed_mrad_s = -4000,
        .valid_bits = 0x0DFFU,
        .bus_voltage_cV = 2400,
        .bus_current_mA = 1500,
        .reference_iq_mA = -1200,
        .actual_iq_mA = 1100,
        .motor_temperature_centi_c = INT16_MIN,
        .v_q_mV = 5000,
        .v_d_mV = -250,
        .node_id = 3U,
        .motor_state = 6U,
        .control_mode = 3U,
    };
    ProtocolResponse encoded_response = {0};
    uint8_t *encoded = encoded_response.data;
    static const uint8_t golden[PROTOCOL_FEEDBACK_SIZE] = {
        0x00, 0x00, 0x34, 0x12, 0x04, 0x01, 0x02, 0x01, 0xE8, 0x03, 0x00, 0x00, 0x30, 0xF8, 0xFF,
        0xFF, 0xB8, 0x0B, 0x00, 0x00, 0x60, 0xF0, 0xFF, 0xFF, 0xFF, 0x0C, 0x60, 0x09, 0xDC, 0x05,
        0x50, 0xFB, 0x4C, 0x04, 0x00, 0x80, 0x00, 0x80, 0x88, 0x13, 0x06, 0xFF, 0x03, 0x06, 0x03,
    };
    assert(encode_motor_feedback(&feedback, &encoded_response) == YG_PROTOCOL_OK);
    assert(memcmp(encoded, golden, sizeof(golden)) == 0);
    /* v1.1 八状态编码黄金向量：只变更第 43 字节，其余字段布局保持。 */
    const uint8_t states_v1_1[] = {3U, 5U, 2U, 6U, 5U, 7U, 8U, 9U};
    uint8_t state_golden[PROTOCOL_FEEDBACK_SIZE];
    memcpy(state_golden, golden, sizeof(golden));
    for (unsigned index = 0U; index < sizeof(states_v1_1); ++index)
    {
        feedback.motor_state = states_v1_1[index];
        state_golden[43] = states_v1_1[index];
        assert(encode_motor_feedback(&feedback, &encoded_response) == YG_PROTOCOL_OK);
        assert(memcmp(encoded, state_golden, sizeof(state_golden)) == 0);
    }
    feedback.motor_state = golden[43];
    assert(encode_motor_feedback(&feedback, &encoded_response) == YG_PROTOCOL_OK);
    yg_protocol_message_t message = {
        YG_PROTOCOL_VERSION, 0U, 3U, 2U, 124U, 7U, PROTOCOL_FEEDBACK_SIZE, 0U, encoded};
    BspCanFrame frame;
    yg_protocol_message_t decoded;
    assert(encode_can_frame(&message, 3U, &frame) == YG_PROTOCOL_OK);
    assert(frame.identifier == 0x0CEF0203U && frame.length == 64U && frame.data[63] == 0U);
    assert(decode_can_frame(&frame, 2U, &decoded) == YG_PROTOCOL_OK);
    assert(decoded.message_type == 124U && decoded.sequence == 7U &&
           decoded.payload_length == sizeof(golden) &&
           memcmp(decoded.payload, golden, sizeof(golden)) == 0);
    feedback.valid_bits = 0xFDFFU;
    memcpy(state_golden, golden, sizeof(golden));
    state_golden[25] = 0x8CU;
    assert(encode_motor_feedback(&feedback, &encoded_response) == YG_PROTOCOL_OK);
    assert(memcmp(encoded, state_golden, sizeof(state_golden)) == 0);
    /* 所有告警组合均清除退役位，仅外环位保留。 */
    for (uint16_t warnings = 0U; warnings < 16U; ++warnings)
    {
        feedback.valid_bits = 0x0DFFU | (uint16_t)(warnings << 12U);
        assert(encode_motor_feedback(&feedback, &encoded_response) == YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(encoded + 24U) == (0x0CFFU | ((warnings & 8U) << 12U)));
        assert((int16_t)YgProtocol_ReadU16Le(encoded + 34U) == INT16_MIN);
    }
    memset(encoded, 0xA5, PROTOCOL_FEEDBACK_SIZE);
    feedback.node_id = 0U;
    assert(encode_motor_feedback(&feedback, &encoded_response) == YG_PROTOCOL_INVALID_FIELD);
    for (size_t index = 0U; index < PROTOCOL_FEEDBACK_SIZE; ++index)
    {
        assert(encoded[index] == 0xA5U);
    }
}

static void motor_command_vectors(void)
{
    static const uint8_t status_query_frame[20] = {0x5A, 0xA5, 0x01, 0x20, 0x02, 0x03, 0x6C,
                                                   0x00, 0x2A, 0x00, 0x00, 0x00, 0x00, 0x00,
                                                   0x00, 0xFA, 0xF5, 0xDA, 0x00, 0x00};
    static const uint8_t enable_frame[24] = {
        0x5A, 0xA5, 0x01, 0x20, 0x02, 0x03, 0x65, 0x00, 0x28, 0x00, 0x04, 0x00,
        0x00, 0x00, 0x00, 0xF3, 0x01, 0x00, 0x00, 0x00, 0x31, 0xBF, 0x00, 0x00,
    };
    static const uint8_t control_frame[48] = {
        0x5A, 0xA5, 0x01, 0x20, 0x02, 0x03, 0x74, 0x00, 0x29, 0x00, 0x14, 0x00,
        0x00, 0x00, 0x00, 0x2D, 0x03, 0x00, 0x00, 0x00, 0xE8, 0x03, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x6B, 0x82, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    uint8_t enable_payload[4] = {1U, 0U, 0U, 0U};
    uint8_t control_payload[20] = {3U, 0U, 0U, 0U, 0xE8U, 0x03U};
    yg_protocol_message_t message = {YG_PROTOCOL_VERSION,
                                     YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     2U,
                                     3U,
                                     PROTOCOL_ENABLE,
                                     40U,
                                     sizeof(enable_payload),
                                     0U,
                                     enable_payload};
    BspCanFrame frame;
    ProtocolCommand request = {.position_mrad = -7};
    ProtocolExchange enable = {.request = message};

    assert(encode_can_frame(&message, 2U, &frame) == YG_PROTOCOL_OK);
    assert(frame.identifier == 0x08EF0302U && frame.length == sizeof(enable_frame));
    assert(memcmp(frame.data, enable_frame, sizeof(enable_frame)) == 0);
    assert(handle_command(&endpoint, &enable) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(enable.reply.data) == PROTOCOL_RESULT_UNSUPPORTED);
    enable_payload[1] = 1U;
    assert(handle_command(&endpoint, &enable) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(enable.reply.data) == PROTOCOL_RESULT_BAD_FIELD);
    enable_payload[1] = 0U;

    message.message_type = PROTOCOL_CONTROL;
    message.sequence = 41U;
    message.payload = control_payload;
    message.payload_length = sizeof(control_payload);
    assert(encode_can_frame(&message, 2U, &frame) == YG_PROTOCOL_OK);
    assert(frame.identifier == 0x08EF0302U && frame.length == sizeof(control_frame));
    assert(memcmp(frame.data, control_frame, sizeof(control_frame)) == 0);
    assert(decode_target_command(&message, &request) == YG_PROTOCOL_OK);
    assert(request.mode == 3U && request.position_mrad == 1000 && request.sequence == 41U);
    control_payload[12] = 1U;
    assert(decode_target_command(&message, &request) == YG_PROTOCOL_INVALID_FIELD);
    assert(request.position_mrad == 1000);
    control_payload[12] = 0U;
    message.payload_length = 19U;
    assert(decode_target_command(&message, &request) == YG_PROTOCOL_INVALID_LENGTH);

    message.message_type = PROTOCOL_GET_MOTOR_STATE;
    message.sequence = 42U;
    message.payload = NULL;
    message.payload_length = 0U;
    assert(encode_can_frame(&message, 2U, &frame) == YG_PROTOCOL_OK);
    assert(frame.length == sizeof(status_query_frame) &&
           memcmp(frame.data, status_query_frame, sizeof(status_query_frame)) == 0);
}

static void maintenance_kind_extension_vectors(void)
{
    static const uint8_t mechanical_reply[PROTOCOL_JOB_REPLY_SIZE] = {
        1U, 0U, 0U, 0U, 0x78U, 0x56U, 0x34U, 0x12U, 6U, 0U, 1U, 1U};
    static const uint8_t unsupported_reply[PROTOCOL_JOB_REPLY_SIZE] = {
        2U, 0U, 1U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    uint8_t payload[PROTOCOL_JOB_REQUEST_SIZE] = {0};
    ProtocolResponse encoded_response = {0};
    uint8_t *encoded = encoded_response.data;
    const yg_protocol_message_t message = {.message_type = PROTOCOL_START_JOB,
                                           .source_node = 2U,
                                           .sequence = 17U,
                                           .payload_length = sizeof(payload),
                                           .payload = payload};
    ProtocolJobRequest request = {0};
    ProtocolJobReply reply = {.status = PROTOCOL_ACCEPTED,
                              .token = 0x12345678U,
                              .phase = PROTOCOL_JOB_PHASE_IN_PROGRESS,
                              .effects = PROTOCOL_JOB_EFFECT_UNCOMMITTED};
    for (uint16_t kind = PROTOCOL_JOB_KIND_COGGING; kind <= PROTOCOL_JOB_KIND_FRICTION; ++kind)
    {
        payload[0] = (uint8_t)kind;
        reply.kind = kind;
        assert(decode_job_command(&message, &request) == YG_PROTOCOL_OK);
        assert(request.kind == kind && request.source_node == 2U && request.sequence == 17U);
        assert(encode_job_reply(&reply, &encoded_response) == YG_PROTOCOL_INVALID_FIELD);
    }
    for (uint16_t kind = PROTOCOL_JOB_KIND_MECHANICAL_ZERO; kind <= PROTOCOL_JOB_KIND_DEFAULTS;
         ++kind)
    {
        payload[0] = (uint8_t)kind;
        reply.kind = kind;
        assert(decode_job_command(&message, &request) == YG_PROTOCOL_OK);
        assert(request.kind == kind && request.source_node == 2U && request.sequence == 17U);
        assert(encode_job_reply(&reply, &encoded_response) == YG_PROTOCOL_OK);
        assert(encoded_response.length == PROTOCOL_JOB_REPLY_SIZE && encoded[0] == 1U &&
               encoded[4] == 0x78U && encoded[8] == kind &&
               encoded[10] == PROTOCOL_JOB_PHASE_IN_PROGRESS &&
               encoded[11] == PROTOCOL_JOB_EFFECT_UNCOMMITTED);
        if (kind == PROTOCOL_JOB_KIND_MECHANICAL_ZERO)
        {
            assert(memcmp(encoded, mechanical_reply, sizeof(mechanical_reply)) == 0);
        }
    }
    payload[0] = PROTOCOL_JOB_KIND_DEFAULTS + 1U;
    assert(decode_job_command(&message, &request) == YG_PROTOCOL_OK);
    reply.kind = PROTOCOL_JOB_KIND_DEFAULTS + 1U;
    assert(encode_job_reply(&reply, &encoded_response) == YG_PROTOCOL_INVALID_FIELD);
    reply = (ProtocolJobReply){.status = PROTOCOL_UNSUPPORTED,
                               .detail = PROTOCOL_JOB_DETAIL_UNSUPPORTED_KIND};
    assert(encode_job_reply(&reply, &encoded_response) == YG_PROTOCOL_OK);
    assert(memcmp(encoded, unsupported_reply, sizeof(unsupported_reply)) == 0);
}

static unsigned parameter_calls;
static void parameter_service(void *context,
                              const ProtocolParameterRequest *request,
                              ProtocolParameterReply *reply)
{
    (void)context;
    ++parameter_calls;
    *reply = (ProtocolParameterReply){
        .status = PROTOCOL_OK, .flags = 1U, .revision = 1U, .saved_revision = 1U};
    if (request->type == PROTOCOL_READ_PARAMETER)
    {
        assert(request->id == 1U);
        reply->id = 1U;
        reply->value_type = 1U;
        reply->access = 3U;
        reply->value = 1000U;
    }
    else
    {
        assert(request->type == PROTOCOL_SAVE_PARAMETER && request->expected_revision == 1U);
    }
}

static bool output_service(void *context, MotorOutputFeedback *reply)
{
    (void)context;
    *reply = (MotorOutputFeedback){.age_ms = UINT32_MAX,
                                   .hall_mrad = INT32_MIN,
                                   .tracked_mrad = INT32_MIN,
                                   .zero_mrad = INT32_MIN,
                                   .gear_ratio_milli = INT32_MIN};
    return true;
}

static void print_service_vector(const char *name, const ProtocolResponse *reply)
{
    printf("VECTOR %s ", name);
    for (uint32_t i = 0; i < reply->length; ++i)
    {
        printf("%02x", reply->data[i]);
    }
    puts("");
}

static void parameter_and_output_contract(void)
{
    assert(test_reset_protocol(3U));
    endpoint.parameters = (ProtocolParameters){NULL, parameter_service};
    endpoint.motor.read_output = output_service;
    parameter_calls = 0U;
    uint8_t payload[4] = {1U, 0U, 0U, 0U};
    ProtocolExchange exchange = {.request = {.version = YG_PROTOCOL_VERSION,
                                             .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                             .source_node = 2U,
                                             .destination_node = 3U,
                                             .message_type = PROTOCOL_READ_PARAMETER,
                                             .payload = payload,
                                             .payload_length = 4U}};
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.length == 20U && parameter_calls == 1U);
    print_service_vector("parameter_read_revision1_saved1_value1000", &exchange.reply);
    payload[1] = 1U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == PROTOCOL_RESULT_BAD_FIELD && parameter_calls == 1U);
    payload[1] = 0U;
    exchange.request.source_node = 4U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == PROTOCOL_RESULT_FORBIDDEN && parameter_calls == 1U);
    exchange.request.source_node = 2U;
    exchange.request.message_type = PROTOCOL_SAVE_PARAMETER;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.length == 20U && parameter_calls == 2U);
    print_service_vector("save_success_revision1", &exchange.reply);
    exchange.request.message_type = PROTOCOL_OUTPUT_FEEDBACK;
    exchange.request.payload_length = 0U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.length == 32U);
    print_service_vector("output_v1_empty", &exchange.reply);
    exchange.request.payload_length = 1U;
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.data[0] == PROTOCOL_RESULT_BAD_LENGTH);
}

void yg_protocol_contract_test(void)
{
    fault_code_contract();
    parameter_and_output_contract();
    service_boundaries();
    configuration_service_boundaries();
    numeric_boundaries();
    full_feedback_snapshot();
    full_feedback_vector();
    motor_command_vectors();
    maintenance_kind_extension_vectors();
}
