/* 精简核心路由与故障码契约测试：验证 app_handler 路由、帧编码与统一 18 故障位。 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "motor_fault_codes.h"
#include "yg_protocol.h"

static unsigned s_app_calls;
static uint16_t s_last_type;

static yg_protocol_result_t
stub_app_handler(void *context, const yg_protocol_message_t *req, ProtocolResponse *reply)
{
    (void)context;
    ++s_app_calls;
    s_last_type = req->message_type;
    if (req->message_type == PROTOCOL_CONTROL)
    {
        Protocol_WriteResult(reply, PROTOCOL_RESULT_ACCEPTED, req->sequence);
        return YG_PROTOCOL_OK;
    }
    return YG_PROTOCOL_ROUTE_NOT_FOUND;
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

static void app_handler_routing(void)
{
    assert(test_reset_protocol(3U));
    uint8_t payload[PROTOCOL_CONTROL_SIZE] = {3U};
    yg_protocol_message_t req = {.version = YG_PROTOCOL_VERSION,
                                 .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                 .source_node = PROTOCOL_MASTER_ID,
                                 .destination_node = 3U,
                                 .message_type = PROTOCOL_CONTROL,
                                 .sequence = 41U,
                                 .payload_length = sizeof(payload),
                                 .payload = payload};
    BspCanFrame frame, reply_frame;
    assert(encode_can_frame(&req, 2U, &frame) == YG_PROTOCOL_OK);
    /* 未绑定 app_handler 时返回 ROUTE_NOT_FOUND 且不入队回复。 */
    assert(handle_can_request(&endpoint, &frame) == YG_PROTOCOL_ROUTE_NOT_FOUND);
    assert(queue_count(&endpoint.tx_queue) == 0U);

    endpoint.app_handler = stub_app_handler;
    s_app_calls = 0U;
    assert(handle_can_request(&endpoint, &frame) == YG_PROTOCOL_OK);
    assert(s_app_calls == 1U && s_last_type == PROTOCOL_CONTROL);
    assert(queue_pop(&endpoint.tx_queue, &reply_frame));
    yg_protocol_message_t decoded;
    assert(decode_can_frame(&reply_frame, PROTOCOL_MASTER_ID, &decoded) == YG_PROTOCOL_OK);
    assert(decoded.message_type == PROTOCOL_CONTROL && decoded.sequence == 41U &&
           decoded.payload_length == 4U &&
           YgProtocol_ReadU16Le(decoded.payload) == PROTOCOL_RESULT_ACCEPTED &&
           YgProtocol_ReadU16Le(decoded.payload + 2U) == 41U);

    /* 未知命令由 app_handler 返回 ROUTE_NOT_FOUND 并静默丢弃。 */
    req.message_type = 250U;
    req.payload_length = 0U;
    req.payload = NULL;
    assert(encode_can_frame(&req, 2U, &frame) == YG_PROTOCOL_OK);
    assert(handle_can_request(&endpoint, &frame) == YG_PROTOCOL_ROUTE_NOT_FOUND);
    assert(queue_count(&endpoint.tx_queue) == 0U);
}

void yg_protocol_contract_test(void)
{
    fault_code_contract();
    app_handler_routing();
}
