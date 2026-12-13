/* 验证真实APP状态适配器与固定协议布局；无测量源或硬件访问。 */
#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "motor_state_machine.h"
#include "motor_axis.h"
#include "../../../firmware/communication/yg_protocol.c"
#include "../../../firmware/communication/yg_protocol_motor.c"
#include "../../../firmware/communication/yg_protocol_service.c"
#include "../../../firmware/communication/yg_protocol_boot.c"
#include "app_protocol.h"

static ProtocolEndpoint endpoint;
static AppProtocol adapter;
static MotorStateMachine machine = {.epoch = 1U};
static MotorStatus s_status;
static unsigned s_status_reads;
static bool s_status_busy;
static MotorTarget s_last_target;
static unsigned s_target_calls;

bool MotorStateMachine_ReadStatus(const MotorStateMachine *instance, MotorStatus *status)
{
    assert(instance == &machine);
    ++s_status_reads;
    if (s_status_busy)
    {
        return false;
    }
    *status = s_status;
    return true;
}

void MotorStateMachine_ReadStatusMetadata(const MotorStateMachine *instance, MotorStatus *status)
{
    assert(instance == &machine);
    status->state = s_status.state;
    status->mode = s_status.mode;
    status->fault = s_status.fault;
    status->warnings = s_status.warnings;
    status->latched_faults = s_status.latched_faults;
}

bool MotorStateMachine_ReadOutputCoordinates(const MotorStateMachine *instance,
                                             MotorOutputCoordinates *coordinates)
{
    assert(instance == &machine);
    if (!s_status.measurements_valid || (s_status.output.flags & 2U) == 0U)
    {
        return false;
    }
    *coordinates =
        (MotorOutputCoordinates){.motor_position_rad = s_status.position_rad,
                                 .output_position_rad = s_status.output.tracked_position_rad,
                                 .gear_ratio = s_status.output.gear_ratio,
                                 .direction = s_status.output.direction};
    return true;
}

bool MotorStateMachine_ArePhasesDisabled(const MotorStateMachine *machine)
{
    (void)machine;
    return true;
}
void MotorStateMachine_RequestStop(MotorStateMachine *instance)
{
    assert(instance == &machine);
}
MotorControlResult MotorStateMachine_RequestStart(MotorStateMachine *instance,
                                                  MotorControlMode mode)
{
    (void)instance;
    (void)mode;
    return MOTOR_CONTROL_DENIED;
}
MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *instance,
                                                        MotorCalibrationType type)
{
    (void)instance;
    (void)type;
    return MOTOR_CONTROL_DENIED;
}
MotorControlResult MotorStateMachine_RequestHostPosition(MotorStateMachine *instance)
{
    (void)instance;
    return MOTOR_CONTROL_DENIED;
}

void MotorStateMachine_KeepHostPositionAlive(MotorStateMachine *instance)
{
    (void)instance;
}

MotorControlResult MotorStateMachine_RequestFaultClear(MotorStateMachine *instance)
{
    (void)instance;
    return MOTOR_CONTROL_DENIED;
}

static ProtocolFeedback read_feedback(void)
{
    ProtocolFeedback feedback = s_empty_feedback;
    assert(endpoint.motor.read_feedback(endpoint.motor.context, &feedback));
    return feedback;
}

/* 用原协议舍入定义核对两个位宽和有效位，不复用生产整数编码器。 */
static void check_scaled_value(float value)
{
    s_status = (MotorStatus){
        .measurements_valid = true,
        .output = {.tracked_position_rad = value, .gear_ratio = 1.0f, .direction = 1, .flags = 2U},
        .bus_voltage_v = value};
    ProtocolFeedback feedback = read_feedback();
    double position = round((double)value * 1000);
    double voltage = round((double)value * 100);
    bool position_valid = isfinite(position) && position > INT32_MIN && position <= INT32_MAX;
    bool voltage_valid = isfinite(voltage) && voltage > INT16_MIN && voltage <= INT16_MAX;
    assert(feedback.actual_position_mrad == (position_valid ? (int32_t)position : INT32_MIN));
    assert(feedback.bus_voltage_cV == (voltage_valid ? (int16_t)voltage : INT16_MIN));
    assert(((feedback.valid_bits & (1U << 1)) != 0U) == position_valid);
    assert(((feedback.valid_bits & (1U << 4)) != 0U) == voltage_valid);
}

static void check_scaling_boundaries(void)
{
    const float samples[] = {0.0f,
                             -0.0f,
                             0.0045f,
                             -0.0045f,
                             0.0625f,
                             -0.0625f,
                             327.675f,
                             -327.675f,
                             2147483.5f,
                             -2147483.5f,
                             INFINITY,
                             -INFINITY,
                             NAN};
    for (unsigned i = 0; i < sizeof(samples) / sizeof(samples[0]); ++i)
    {
        check_scaled_value(samples[i]);
        check_scaled_value(nextafterf(samples[i], INFINITY));
        check_scaled_value(nextafterf(samples[i], -INFINITY));
    }
    uint32_t bits = 20261107U;
    for (unsigned i = 0; i < 100000U; ++i)
    {
        bits = bits * 1664525U + 1013904223U;
        float value;
        memcpy(&value, &bits, sizeof(value));
        check_scaled_value(value);
    }
}

/* 电机坐标和输出原点故意不同，覆盖反向减速与跨圈，不能退回电机坐标。 */
static void check_output_coordinates(void)
{
    s_status = (MotorStatus){.measurements_valid = true,
                             .position_rad = 20.0f,
                             .position_reference_rad = 24.0f,
                             .speed_reference_rad_s = 16.0f,
                             .output = {.tracked_position_rad = 7.5f,
                                        .speed_rad_s = 1.0f,
                                        .gear_ratio = 8.0f,
                                        .direction = -1,
                                        .flags = 2U}};
    ProtocolFeedback feedback = read_feedback();
    assert(feedback.actual_position_mrad == 7500 && feedback.reference_position_mrad == 7000);
    assert(feedback.actual_speed_mrad_s == 1000 && feedback.reference_speed_mrad_s == -2000);
    assert((feedback.valid_bits & 15U) == 15U);
    ProtocolResponse response = {0};
    yg_protocol_message_t request = {.message_type = PROTOCOL_CONTROL, .sequence = 123U};
    assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &response) ==
           YG_PROTOCOL_OK);
    printf("VECTOR output_coordinates_v2 ");
    for (unsigned i = 8U; i < 24U; ++i)
    {
        printf("%02x", response.data[i]);
    }
    puts("");
    ProtocolCommand target = {.mode = 3U,
                              .sequence = (uint16_t)(adapter.last_target.sequence + 1U),
                              .position_mrad = 7000};
    ProtocolReply reply;
    s_status_busy = true;
    unsigned status_reads = s_status_reads;
    endpoint.motor.target(endpoint.motor.context, &target, &reply);
    assert(reply.status == PROTOCOL_OK && s_last_target.position_rad == 24.0f);
    assert(s_status_reads == status_reads);
    assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &response) ==
           YG_PROTOCOL_OK);
    assert(s_status_reads == status_reads + 1U);
    assert(YgProtocol_ReadU16Le(response.data) == PROTOCOL_RESULT_OK &&
           YgProtocol_ReadU16Le(response.data + 24U) == 0U);
    s_status_busy = false;
    ++target.sequence;
    target.mode = 2U;
    target.position_mrad = 0;
    target.speed_mrad_s = 1000;
    endpoint.motor.target(endpoint.motor.context, &target, &reply);
    assert(reply.status == PROTOCOL_OK && s_last_target.speed_rad_s == -8.0f);
    s_status.output.gear_ratio = 50.0f;
    ++target.sequence;
    target.speed_mrad_s = 600;
    endpoint.motor.target(endpoint.motor.context, &target, &reply);
    assert(reply.status == PROTOCOL_OK && s_last_target.speed_rad_s == -30.0f);
    s_status.output.gear_ratio = 8.0f;
    s_status.output.direction = 1;
    s_status.output.speed_rad_s = -1.0f;
    feedback = read_feedback();
    assert(feedback.reference_position_mrad == 8000 && feedback.actual_speed_mrad_s == -1000);
    s_status.output.flags = 0U;
    unsigned previous_calls = s_target_calls;
    ++target.sequence;
    endpoint.motor.target(endpoint.motor.context, &target, &reply);
    assert(reply.status == PROTOCOL_DENIED && s_target_calls == previous_calls);
    feedback = read_feedback();
    assert((feedback.valid_bits & 15U) == 0U && feedback.actual_position_mrad == INT32_MIN &&
           feedback.actual_speed_mrad_s == INT32_MIN);
    s_status.output.flags = 2U;
    s_status.output.gear_ratio = NAN;
    feedback = read_feedback();
    assert((feedback.valid_bits & 15U) == 0U);
}

static void check_motor_axis_speed(void)
{
    static const uint8_t target[PROTOCOL_CONTROL_SIZE] = {
        2U, 1U, 0U, 0U, 0U, 0U, 0U, 0U, 0x20U, 0x32U, 0x03U, 0U};
    static const uint8_t selector = 1U;
    s_status = (MotorStatus){.measurements_valid = true,
                             .position_reference_rad = NAN,
                             .position_rad = 20.0f,
                             .speed_reference_rad_s = 209.44f,
                             .speed_rad_s = 209.5f,
                             .output = {.gear_ratio = 40.0f}};
    ProtocolExchange exchange = {.request = {.destination_node = 1U,
                                             .source_node = PROTOCOL_MASTER_ID,
                                             .message_type = PROTOCOL_GET_MOTOR_STATE,
                                             .payload_length = 1U,
                                             .payload = &selector}};
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_BAD_LENGTH);
    endpoint.device.capabilities.features |= PROTOCOL_FEATURE_MOTOR_AXIS_SPEED;
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_OK);
    assert((YgProtocol_ReadU16Le(exchange.reply.data + 24U) & 15U) == 14U);
    printf("VECTOR motor_axis_speed_v1 ");
    for (unsigned i = 8U; i < 24U; ++i)
    {
        printf("%02x", exchange.reply.data[i]);
    }
    puts("");
    exchange.request.payload_length = 0U;
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert((YgProtocol_ReadU16Le(exchange.reply.data + 24U) & 15U) == 0U);

    unsigned before = s_target_calls;
    exchange.request.message_type = PROTOCOL_CONTROL;
    exchange.request.sequence = (uint16_t)(adapter.last_target.sequence + 1U);
    exchange.request.payload = target;
    exchange.request.payload_length = sizeof(target);
    endpoint.device.capabilities.features &= ~PROTOCOL_FEATURE_MOTOR_AXIS_SPEED;
    assert(ProtocolMotor_HandleTarget(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_BAD_FIELD &&
           s_target_calls == before);
    endpoint.device.capabilities.features |= PROTOCOL_FEATURE_MOTOR_AXIS_SPEED;
    assert(ProtocolMotor_HandleTarget(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_OK &&
           s_target_calls == before + 1U && s_last_target.speed_rad_s == 209.44f);
    printf("VECTOR motor_axis_target_v1 ");
    for (unsigned i = 0U; i < sizeof(target); ++i)
    {
        printf("%02x", target[i]);
    }
    puts("");
    uint8_t conflicting[sizeof(target)];
    memcpy(conflicting, target, sizeof(target));
    conflicting[1] = 0U;
    exchange.request.payload = conflicting;
    assert(ProtocolMotor_HandleTarget(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_BAD_FIELD &&
           s_target_calls == before + 1U);
}

static void print_status_vector(const char *name, unsigned index, const ProtocolResponse *reply)
{
    printf("VECTOR %s_%u ", name, index);
    for (unsigned byte = 0; byte < reply->length; ++byte)
    {
        printf("%02x", reply->data[byte]);
    }
    puts("");
}

/* 旧主控只识别全空帧。带能力声明的客户端才可按坐标选择在争用时读取故障。 */
static void check_status_contention(void)
{
    static const MotorFaultCode s_faults[] = {MOTOR_FAULT_INVALID_PARAMETERS,
                                              MOTOR_FAULT_ENCODER_NOT_CALIBRATED,
                                              MOTOR_FAULT_OVERCURRENT | MOTOR_FAULT_OVERVOLTAGE};
    uint8_t selector = 0U;
    ProtocolExchange exchange = {.request = {.source_node = PROTOCOL_MASTER_ID,
                                             .destination_node = 1U,
                                             .message_type = PROTOCOL_GET_MOTOR_STATE,
                                             .payload = &selector}};
    uint32_t features = endpoint.device.capabilities.features;
    endpoint.device.capabilities.features =
        PROTOCOL_FEATURE_FEEDBACK_METADATA | PROTOCOL_FEATURE_MOTOR_AXIS_SPEED;
    s_status = (MotorStatus){
        .state = MOTOR_STATE_RUNNING,
        .mode = MOTOR_CONTROL_POSITION,
        .measurements_valid = true,
        .fault = MOTOR_FAULT_INVALID_PARAMETERS,
        .position_rad = 20.0f,
        .output = {.tracked_position_rad = 7.5f, .gear_ratio = 8.0f, .direction = 1, .flags = 2U}};
    for (selector = 0U; selector < 4U; ++selector)
    {
        exchange.request.payload_length = selector == 0U ? 0U : 1U;
        assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_OK);
        assert(YgProtocol_ReadU32Le(exchange.reply.data + 12U) ==
               ((selector & PROTOCOL_MOTOR_AXIS_SELECTOR) ? 20000U : 7500U));
        assert(YgProtocol_ReadU32Le(exchange.reply.data + 4U) == 0x0400U);
    }
    s_status_busy = true;
    for (selector = 0U; selector < 2U; ++selector)
    {
        exchange.request.payload_length = selector == 0U ? 0U : 1U;
        assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
        print_status_vector("legacy_empty", selector, &exchange.reply);
    }
    selector = PROTOCOL_STATUS_METADATA_SELECTOR;
    exchange.request.payload_length = 1U;
    for (unsigned i = 0; i < sizeof(s_faults) / sizeof(s_faults[0]); ++i)
    {
        s_status.fault = s_faults[i];
        assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
        print_status_vector("status_metadata", i, &exchange.reply);
    }
    selector |= PROTOCOL_MOTOR_AXIS_SELECTOR;
    s_status.fault = MOTOR_FAULT_ENCODER_NOT_CALIBRATED;
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_OK &&
           YgProtocol_ReadU32Le(exchange.reply.data + 4U) == 0x2000U &&
           YgProtocol_ReadU16Le(exchange.reply.data + 24U) == 0U);
    s_status.fault = MOTOR_FAULT_OVERCURRENT | MOTOR_FAULT_OVERVOLTAGE;
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU32Le(exchange.reply.data + 4U) == 0x80000000U);
    s_status.fault = MOTOR_FAULT_UNKNOWN;
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU32Le(exchange.reply.data + 4U) == 0x80000000U);
    const uint32_t invalid_faults[] = {
        0x00008000U, 0x04000000U, 0x08000000U, 0x20000000U, 0x40000000U, 0x80000001U, UINT32_MAX};
    for (unsigned fault = 0U; fault < sizeof(invalid_faults) / sizeof(invalid_faults[0]); ++fault)
    {
        s_status.fault = invalid_faults[fault];
        for (uint16_t warnings = 0U; warnings < 16U; ++warnings)
        {
            s_status.warnings = warnings;
            assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
            assert(YgProtocol_ReadU32Le(exchange.reply.data + 4U) == 0x80000000U);
            assert(YgProtocol_ReadU16Le(exchange.reply.data + 24U) == ((warnings & 8U) << 12U));
        }
    }
    s_status.fault = MOTOR_FAULT_BUS_OVERCURRENT;
    s_status.latched_faults = MOTOR_FAULT_BUS_OVERCURRENT | MOTOR_FAULT_OVERVOLTAGE;
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU32Le(exchange.reply.data + 4U) == 0x00010002U);
    s_status.latched_faults = 0U;
    s_status.warnings = 0U;
    endpoint.device.capabilities.features = PROTOCOL_FEATURE_FEEDBACK_METADATA;
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_BAD_FIELD);
    selector = PROTOCOL_STATUS_METADATA_SELECTOR;
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_OK);
    endpoint.device.capabilities.features = PROTOCOL_FEATURE_MOTOR_AXIS_SPEED;
    for (selector = 2U; selector <= 4U; ++selector)
    {
        assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_BAD_FIELD);
    }
    endpoint.device.capabilities.features = features;
    s_status_busy = false;
}

/* 同一轮查询、写目标、再查询；发送忙时读取已排队的真实反馈，不重复采样。 */
static void check_feedback_dispatch(void)
{
    uint8_t payload[PROTOCOL_CONTROL_SIZE] = {1U};
    YgProtocol_WriteU32Le(payload + 12U, 250U);
    yg_protocol_message_t query = {.version = YG_PROTOCOL_VERSION,
                                   .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                   .source_node = PROTOCOL_MASTER_ID,
                                   .destination_node = 1U,
                                   .message_type = PROTOCOL_GET_MOTOR_STATE};
    yg_protocol_message_t target = query;
    target.message_type = PROTOCOL_CONTROL;
    target.payload = payload;
    target.payload_length = sizeof(payload);
    yg_protocol_message_t requests[] = {query, target, query, target};
    requests[3].payload_length = 0U;

    s_status = (MotorStatus){.state = MOTOR_STATE_RUNNING,
                             .mode = MOTOR_CONTROL_CURRENT,
                             .measurements_valid = true,
                             .iq_reference_a = -0.5f};
    unsigned before = s_status_reads;
    Protocol_Process(&endpoint, 1U);
    assert(s_status_reads == before);
    BspCanFrame frame;
    for (unsigned i = 0; i < 4U; ++i)
    {
        requests[i].sequence = (uint16_t)(40U + i);
        assert(encode_can_frame(&requests[i], 3U, &frame) == YG_PROTOCOL_OK);
        assert(Protocol_QueueReceivedFrame(&endpoint, &frame));
    }
    Protocol_Process(&endpoint, 2U);
    Protocol_Process(&endpoint, 3U);
    assert(s_status_reads == before + 4U);
    const uint16_t types[] = {PROTOCOL_GET_MOTOR_STATE,
                              PROTOCOL_CONTROL,
                              PROTOCOL_MOTION_FEEDBACK,
                              PROTOCOL_GET_MOTOR_STATE,
                              PROTOCOL_CONTROL,
                              PROTOCOL_MOTION_FEEDBACK};
    for (unsigned i = 0; i < 6U; ++i)
    {
        assert(queue_pop(&endpoint.tx_queue, &frame));
        yg_protocol_message_t response;
        assert(decode_can_frame(&frame, PROTOCOL_MASTER_ID, &response) == YG_PROTOCOL_OK);
        assert(response.message_type == types[i]);
        assert(YgProtocol_ReadU16Le(response.payload) ==
               (i >= 4U ? PROTOCOL_RESULT_BAD_LENGTH : PROTOCOL_RESULT_OK));
        if (response.message_type != PROTOCOL_CONTROL)
        {
            assert(response.payload_length == PROTOCOL_FEEDBACK_SIZE);
            assert((int16_t)YgProtocol_ReadU16Le(response.payload + 30U) == (i == 0U ? -500 : 250));
            assert(YgProtocol_ReadU16Le(response.payload + 2U) == (i == 2U   ? 41U
                                                                   : i == 5U ? 43U
                                                                             : 0U));
        }
    }
    assert(!queue_pop(&endpoint.tx_queue, &frame));
}

uint32_t BspSystem_TimeMs(void)
{
    return 0U;
}

int main(void)
{
    AppProtocol_Init(&adapter, &endpoint, &machine);
    assert(Protocol_Init(&endpoint, 1U));
    assert(Protocol_Start(&endpoint));
    check_feedback_dispatch();
    check_scaling_boundaries();
    check_output_coordinates();
    check_motor_axis_speed();
    check_status_contention();
    const uint8_t states[] = {5U, 3U, 4U, 6U, 8U};
    for (unsigned i = 0; i <= MOTOR_STATE_FAULT; ++i)
    {
        s_status = (MotorStatus){
            .state = (MotorState)i, .mode = MOTOR_CONTROL_SPEED, .fault = MOTOR_FAULT_NONE};
        ProtocolFeedback feedback = read_feedback();
        assert(feedback.motor_state == states[i] && feedback.control_mode == 2U);
        assert(feedback.valid_bits == 0U && feedback.bus_current_mA == INT16_MIN &&
               feedback.reference_position_mrad == INT32_MIN);
    }
    s_status = (MotorStatus){.state = MOTOR_STATE_RUNNING,
                             .mode = MOTOR_CONTROL_CURRENT,
                             .measurements_valid = true,
                             .position_reference_rad = NAN,
                             .position_rad = -1.25f,
                             .speed_reference_rad_s = NAN,
                             .output = {.tracked_position_rad = -1.25f,
                                        .speed_rad_s = 2.5f,
                                        .gear_ratio = 1.0f,
                                        .direction = 1,
                                        .flags = 2U},
                             .bus_voltage_v = 30.5f,
                             .bus_current_a = 0.125f,
                             .iq_reference_a = -0.25f,
                             .iq_a = -0.249f,
                             .vq_v = -1.5f,
                             .vd_v = 0.0625f};
    ProtocolFeedback live = read_feedback();
    assert(live.valid_bits == 0x0CFAU && live.actual_position_mrad == -1250 &&
           live.actual_speed_mrad_s == 2500 && live.bus_voltage_cV == 3050 &&
           live.bus_current_mA == 125 && live.reference_iq_mA == -250 &&
           live.actual_iq_mA == -249 && live.motor_temperature_centi_c == INT16_MIN &&
           live.v_q_mV == -1500 && live.v_d_mV == 63);
    ProtocolResponse response = {0};
    yg_protocol_message_t request = {.message_type = PROTOCOL_CONTROL, .sequence = 123U};
    assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &response) ==
           YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(response.data + 2U) == 123U);
    assert(response.length == 45U);
    assert(YgProtocol_ReadU16Le(response.data + 34U) == 0x8000U &&
           (YgProtocol_ReadU16Le(response.data + 24U) & 0x7100U) == 0U);
    printf("VECTOR live_current_feedback ");
    for (unsigned i = 0; i < response.length; ++i)
    {
        printf("%02x", response.data[i]);
    }
    puts("");
    for (uint16_t warnings = 0U; warnings < 16U; ++warnings)
    {
        s_status.warnings = warnings;
        live = read_feedback();
        assert(live.valid_bits == (0x0CFAU | ((warnings & 8U) << 12U)));
        assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &response) ==
               YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(response.data + 24U) == (0x0CFAU | ((warnings & 8U) << 12U)));
    }
    s_status.warnings = 0U;
    s_status.bus_current_a = INFINITY;
    s_status.output.tracked_position_rad = 3000000.0f;
    live = read_feedback();
    assert((live.valid_bits & ((1U << 1) | (1U << 5) | (1U << 8))) == 0U &&
           live.actual_position_mrad == INT32_MIN && live.bus_current_mA == INT16_MIN);
    s_status = (MotorStatus){.state = MOTOR_STATE_RUNNING,
                             .mode = MOTOR_CONTROL_CURRENT,
                             .fault = MOTOR_FAULT_OVERCURRENT};
    live = read_feedback();
    assert(live.motor_state == 8U && live.fault_code == 1U && live.control_mode == 1U);
    puts("PASS APP state/fault mapping and invalid measurement feedback");
    return 0;
}

MotorControlResult MotorStateMachine_SetTarget(MotorStateMachine *instance,
                                               const MotorTarget *target)
{
    s_last_target = *target;
    ++s_target_calls;
    assert(instance == &machine);
    s_status.iq_reference_a = target->iq_a;
    return MOTOR_CONTROL_ACCEPTED;
}
