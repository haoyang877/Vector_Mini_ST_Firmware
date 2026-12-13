/* 真实APP适配：控制和三类标定返回受理；保存及通用任务操作不支持。 */
#include <assert.h>
#include <stdio.h>
#include "motor_state_machine.h"
#include "app_protocol.h"
#include "../../../firmware/communication/yg_protocol.c"
#include "../../../firmware/communication/yg_protocol_motor.c"
#include "../../../firmware/communication/yg_protocol_service.c"
#include "../../../firmware/communication/yg_protocol_boot.c"
#include "motor_axis.h"

static MotorStateMachine machine = {.epoch = 1U};
static ProtocolEndpoint endpoint;
static AppProtocol adapter;
static unsigned starts, target_calls;
static bool stopped = true;
static unsigned stop_requests;
static bool stop_after_target;
static MotorTarget last_target;
static MotorControlMode reported_mode = MOTOR_CONTROL_NONE;
static unsigned calibration_requests;
static MotorControlResult start_result = MOTOR_CONTROL_ACCEPTED;
static MotorControlResult calibration_result = MOTOR_CONTROL_ACCEPTED;
static MotorCalibrationType requested_calibration_type;
static bool use_feedback_sample;
static MotorStatus feedback_sample;
static void print_vector(const char *name, const uint8_t *data, size_t length)
{
    printf("VECTOR %s ", name);
    for (size_t i = 0U; i < length; ++i)
    {
        printf("%02x", data[i]);
    }
    puts("");
}

void MotorStateMachine_RequestStop(MotorStateMachine *instance)
{
    assert(instance == &machine);
    ++stop_requests;
}
bool MotorStateMachine_ArePhasesDisabled(const MotorStateMachine *machine)
{
    (void)machine;
    return stopped;
}
bool MotorStateMachine_ReadStatus(const MotorStateMachine *instance, MotorStatus *status)
{
    (void)instance;
    if (use_feedback_sample)
    {
        *status = feedback_sample;
        return true;
    }
    *status = (MotorStatus){.state = MOTOR_STATE_IDLE,
                            .mode = reported_mode,
                            .fault = MOTOR_FAULT_NONE,
                            .measurements_valid = true,
                            .output = {.gear_ratio = 1.0f, .direction = 1, .flags = 2U}};
    return true;
}

void MotorStateMachine_ReadStatusMetadata(const MotorStateMachine *instance, MotorStatus *status)
{
    assert(instance == &machine);
    status->state = MOTOR_STATE_IDLE;
    status->mode = MOTOR_CONTROL_NONE;
    status->fault = MOTOR_FAULT_NONE;
    status->latched_faults = 0U;
    status->warnings = 0U;
}

bool MotorStateMachine_ReadOutputCoordinates(const MotorStateMachine *instance,
                                             MotorOutputCoordinates *coordinates)
{
    assert(instance == &machine);
    *coordinates = (MotorOutputCoordinates){.gear_ratio = 1.0f, .direction = 1};
    return true;
}

MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *instance,
                                                        MotorCalibrationType calibration_type)
{
    (void)instance;
    ++calibration_requests;
    requested_calibration_type = calibration_type;
    return calibration_result;
}

MotorControlResult MotorStateMachine_RequestStart(MotorStateMachine *instance,
                                                  MotorControlMode mode)
{
    (void)instance;
    assert(mode == MOTOR_CONTROL_SPEED);
    ++starts;
    return start_result;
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
    return MOTOR_CONTROL_ACCEPTED;
}

static ProtocolResponse send_calibration_command(uint16_t message_type,
                                                 uint32_t request_value,
                                                 uint8_t source_node,
                                                 uint32_t payload_length)
{
    static uint16_t job_sequence;
    uint8_t request_payload[4];
    YgProtocol_WriteU32Le(request_payload, request_value);
    ProtocolExchange exchange = {.request = {.version = YG_PROTOCOL_VERSION,
                                             .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                             .source_node = source_node,
                                             .destination_node = 1U,
                                             .message_type = message_type,
                                             .sequence = ++job_sequence,
                                             .payload_length = payload_length,
                                             .payload = request_payload}};
    assert(handle_command(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.length == PROTOCOL_JOB_REPLY_SIZE);
    return exchange.reply;
}

static void test_calibration_protocol(void)
{
    const uint16_t kinds[] = {PROTOCOL_JOB_KIND_ENCODER_LUT,
                              PROTOCOL_JOB_KIND_ELECTRICAL_ZERO,
                              PROTOCOL_JOB_KIND_MECHANICAL_ZERO};
    const MotorCalibrationType types[] = {MOTOR_CALIBRATION_ENCODER_LINEARIZATION,
                                          MOTOR_CALIBRATION_ELECTRICAL_ZERO,
                                          MOTOR_CALIBRATION_MECHANICAL_ZERO};
    const char *names[] = {
        "encoder_linearization_accepted", "electrical_zero_accepted", "mechanical_zero_accepted"};
    for (unsigned index = 0U; index < 3U; ++index)
    {
        ProtocolResponse response =
            send_calibration_command(PROTOCOL_START_JOB, kinds[index], PROTOCOL_MASTER_ID, 4U);
        const uint8_t *payload = response.data;
        assert(requested_calibration_type == types[index]);
        assert(calibration_requests == index + 1U);
        assert(YgProtocol_ReadU16Le(payload) == 1U);
        assert(YgProtocol_ReadU32Le(payload + 4U) == index + 1U);
        assert(YgProtocol_ReadU16Le(payload + 8U) == kinds[index]);
        assert(payload[10] == PROTOCOL_JOB_PHASE_IN_PROGRESS);
        assert(payload[11] == PROTOCOL_JOB_EFFECT_UNCOMMITTED);
        print_vector(names[index], payload, response.length);
    }

    const uint16_t unsupported_kinds[] = {3U, 4U, 5U, 7U, 8U, 99U};
    for (unsigned index = 0U; index < sizeof(unsupported_kinds) / sizeof(unsupported_kinds[0]);
         ++index)
    {
        ProtocolResponse response = send_calibration_command(
            PROTOCOL_START_JOB, unsupported_kinds[index], PROTOCOL_MASTER_ID, 4U);
        assert(YgProtocol_ReadU16Le(response.data) == 2U);
        assert(YgProtocol_ReadU16Le(response.data + 2U) == PROTOCOL_JOB_DETAIL_UNSUPPORTED_KIND);
    }
    assert(calibration_requests == 3U);

    const uint16_t unsupported_operations[] = {PROTOCOL_GET_JOB_STATUS, PROTOCOL_CANCEL_JOB};
    for (unsigned index = 0U; index < 2U; ++index)
    {
        ProtocolResponse response =
            send_calibration_command(unsupported_operations[index], 1U, PROTOCOL_MASTER_ID, 4U);
        assert(YgProtocol_ReadU16Le(response.data) == 5U);
        print_vector(index == 0U ? "calibration_query_stale" : "calibration_cancel_stale",
                     response.data,
                     response.length);
    }

    ProtocolResponse response = send_calibration_command(PROTOCOL_START_JOB, 1U, 4U, 4U);
    assert(YgProtocol_ReadU16Le(response.data) == 7U);
    response = send_calibration_command(PROTOCOL_START_JOB, 1U, PROTOCOL_MASTER_ID, 3U);
    assert(YgProtocol_ReadU16Le(response.data) == 3U);
    response = send_calibration_command(PROTOCOL_START_JOB, 0x10001U, PROTOCOL_MASTER_ID, 4U);
    assert(YgProtocol_ReadU16Le(response.data) == 4U);
    response = send_calibration_command(PROTOCOL_START_JOB, 0U, PROTOCOL_MASTER_ID, 4U);
    assert(YgProtocol_ReadU16Le(response.data) == 4U);
    assert(calibration_requests == 3U);

    const MotorControlResult rejected[] = {MOTOR_CONTROL_BUSY,
                                           MOTOR_CONTROL_DENIED,
                                           MOTOR_CONTROL_FAULT,
                                           MOTOR_CONTROL_INVALID,
                                           MOTOR_CONTROL_OUT_OF_RANGE};
    const uint16_t result_codes[] = {6U, 5U, 17U, 4U, 11U};
    const char *rejected_names[] = {"calibration_busy",
                                    "calibration_denied",
                                    "calibration_fault",
                                    "calibration_invalid",
                                    "calibration_out_of_range"};
    for (unsigned index = 0U; index < 5U; ++index)
    {
        calibration_result = rejected[index];
        response = send_calibration_command(PROTOCOL_START_JOB, 1U, PROTOCOL_MASTER_ID, 4U);
        assert(YgProtocol_ReadU16Le(response.data) == result_codes[index]);
        assert(YgProtocol_ReadU32Le(response.data + 4U) == 0U);
        print_vector(rejected_names[index], response.data, response.length);
    }
    calibration_result = MOTOR_CONTROL_ACCEPTED;
    response = send_calibration_command(PROTOCOL_START_JOB, 1U, PROTOCOL_MASTER_ID, 4U);
    assert(YgProtocol_ReadU32Le(response.data + 4U) == 4U);
}

static void test_target_mode_mapping(void)
{
    static const struct
    {
        uint8_t wire;
        MotorControlMode mode;
    } modes[] = {{1, MOTOR_CONTROL_CURRENT},
                 {2, MOTOR_CONTROL_SPEED},
                 {3, MOTOR_CONTROL_POSITION},
                 {6, MOTOR_CONTROL_VQ},
                 {9, MOTOR_CONTROL_OPEN_VOLTAGE},
                 {10, MOTOR_CONTROL_OPEN_CURRENT}};
    ProtocolReply reply;
    for (unsigned i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i)
    {
        ProtocolCommand request = {.mode = modes[i].wire, .sequence = (uint16_t)(i + 1)};
        reported_mode = modes[i].mode;
        endpoint.motor.target(endpoint.motor.context, &request, &reply);
        assert(reply.status == PROTOCOL_OK && last_target.mode == modes[i].mode);
        ProtocolFeedback feedback = s_empty_feedback;
        assert(endpoint.motor.read_feedback(endpoint.motor.context, &feedback));
        assert(feedback.control_mode == modes[i].wire);
    }
    /* 整安培边界不可因 0.001f 的乘法误差变成略超限的目标。 */
    static const int32_t s_current_ma[] = {-7000, -3000, 3000, 7000};
    static const float s_current_a[] = {-7.0f, -3.0f, 3.0f, 7.0f};
    for (unsigned i = 0U; i < 4U; ++i)
    {
        ProtocolCommand request = {
            .mode = 10U, .sequence = (uint16_t)(7U + 2U * i), .id_mA = s_current_ma[i]};
        endpoint.motor.target(endpoint.motor.context, &request, &reply);
        assert(reply.status == PROTOCOL_OK && last_target.id_a == s_current_a[i]);
        ++request.sequence;
        request.mode = 1U;
        request.id_mA = 0;
        request.iq_mA = s_current_ma[i];
        endpoint.motor.target(endpoint.motor.context, &request, &reply);
        assert(reply.status == PROTOCOL_OK && last_target.iq_a == s_current_a[i]);
    }
    /* 速度与参数服务采用同一毫弧度缩放；精确上限不能被舍入到范围外。 */
    static const int32_t s_speed_mrad_s[] = {30000, -30000, 29999, -29999, 30001, -30001};
    static const float s_speed_rad_s[] = {30.0f, -30.0f, 29.999f, -29.999f, 30.001f, -30.001f};
    for (unsigned i = 0U; i < 6U; ++i)
    {
        ProtocolCommand speed = {.mode = 2U,
                                 .sequence = (uint16_t)(adapter.last_target.sequence + 1U),
                                 .speed_mrad_s = s_speed_mrad_s[i]};
        endpoint.motor.target(endpoint.motor.context, &speed, &reply);
        assert(reply.status == PROTOCOL_OK && last_target.speed_rad_s == s_speed_rad_s[i]);
        assert((last_target.speed_rad_s >= -30.0f && last_target.speed_rad_s <= 30.0f) == (i < 4U));
    }
    unsigned calls_before = target_calls;
    ProtocolCommand request = {.mode = 0U, .sequence = 7U};
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_UNSUPPORTED && target_calls == calls_before);
    request.mode = 1U;
    request.sequence = (uint16_t)(adapter.last_target.sequence + 0x8000U);
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_DENIED && target_calls == calls_before);
    --request.sequence;
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_OK && target_calls == calls_before + 1U);
    /* 目标已写入，返回前被停机抢占；同序号重发不可复用已结束的会话。 */
    ++request.sequence;
    stop_after_target = true;
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_OK && target_calls == calls_before + 2U);
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_DENIED && target_calls == calls_before + 2U);
}

uint32_t BspSystem_TimeMs(void)
{
    return 0U;
}

static void print_feedback_vector(const char *name)
{
    yg_protocol_message_t request = {.message_type = PROTOCOL_GET_MOTOR_STATE,
                                     .destination_node = 1U};
    ProtocolResponse response = {0};
    assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &response) ==
           YG_PROTOCOL_OK);
    assert(response.length == 45U);
    print_vector(name, response.data, response.length);
    request.message_type = PROTOCOL_CONTROL;
    request.sequence = 321U;
    ProtocolResponse correlated = {0};
    assert(encode_feedback_reply(&endpoint, &request, PROTOCOL_RESULT_OK, &correlated) ==
           YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(correlated.data + 2U) == 321U);
    assert(!memcmp(response.data + 4U, correlated.data + 4U, 41U));
}

static void test_warning_feedback(void)
{
    use_feedback_sample = true;
    feedback_sample = (MotorStatus){.state = MOTOR_STATE_RUNNING,
                                    .mode = MOTOR_CONTROL_CURRENT,
                                    .measurements_valid = true,
                                    .position_reference_rad = NAN,
                                    .position_rad = -1.25f,
                                    .speed_reference_rad_s = NAN,
                                    .speed_rad_s = 2.5f,
                                    .bus_voltage_v = 30.5f,
                                    .bus_current_a = 0.125f,
                                    .iq_reference_a = -0.250f,
                                    .iq_a = -0.249f,
                                    .vq_v = -1.5f,
                                    .vd_v = 0.063f,
                                    .output = {.flags = 2U,
                                               .gear_ratio = 1.0f,
                                               .direction = 1,
                                               .tracked_position_rad = -1.25f,
                                               .speed_rad_s = 2.5f}};
    print_feedback_vector("normal");
    feedback_sample.warnings = 15U;
    feedback_sample.measurements_valid = false;
    print_feedback_vector("all_warnings");
    feedback_sample.warnings = 1U;
    print_feedback_vector("retired_fast_warning_missing");
    feedback_sample.measurements_valid = true;
    print_feedback_vector("retired_fast_warning_valid");
    feedback_sample.warnings = 4U;
    print_feedback_vector("retired_motor_ntc_warning");
    feedback_sample.warnings = 8U;
    print_feedback_vector("outer_delay");
    feedback_sample.warnings = 2U;
    feedback_sample.bus_voltage_v = feedback_sample.bus_current_a = NAN;
    feedback_sample.iq_reference_a = feedback_sample.iq_a = NAN;
    feedback_sample.vq_v = feedback_sample.vd_v = NAN;
    print_feedback_vector("retired_electrical_warning");
    use_feedback_sample = false;
}

static void print_fault_feedback(const char *name, uint32_t bits)
{
    adapter.last_target = (ProtocolCommand){0};
    uint8_t state = bits == 0U ? 6U : 8U;
    uint16_t result = bits == 0U ? PROTOCOL_RESULT_OK : PROTOCOL_RESULT_FAULT;
    char vector_name[80];
    uint8_t target[PROTOCOL_CONTROL_SIZE] = {1U};
    ProtocolExchange exchange = {.request = {.source_node = PROTOCOL_MASTER_ID,
                                             .destination_node = 1U,
                                             .message_type = PROTOCOL_GET_MOTOR_STATE}};
    assert(ProtocolMotor_HandleStatusQuery(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(exchange.reply.length == 45U && exchange.reply.data[43] == state);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == PROTOCOL_RESULT_OK);
    assert(YgProtocol_ReadU32Le(exchange.reply.data + 4U) == bits);
    int length = snprintf(vector_name, sizeof(vector_name), "fault_%s", name);
    assert(length > 0 && (size_t)length < sizeof(vector_name));
    print_vector(vector_name, exchange.reply.data, exchange.reply.length);

    exchange.request.message_type = PROTOCOL_CONTROL;
    exchange.request.sequence = 0x1234U;
    exchange.request.payload_length = sizeof(target);
    exchange.request.payload = target;
    assert(ProtocolMotor_HandleTarget(&endpoint, &exchange) == YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(exchange.reply.data) == result);
    assert(endpoint.messages.feedback_pending);
    assert(ProtocolMotor_QueuePendingFeedback(&endpoint) == YG_PROTOCOL_OK);
    BspCanFrame frame;
    assert(queue_pop(&endpoint.tx_queue, &frame));
    yg_protocol_message_t feedback;
    assert(decode_can_frame(&frame, PROTOCOL_MASTER_ID, &feedback) == YG_PROTOCOL_OK);
    assert(feedback.message_type == PROTOCOL_MOTION_FEEDBACK && feedback.payload_length == 45U &&
           feedback.payload[43] == state);
    assert(YgProtocol_ReadU16Le(feedback.payload) == result &&
           YgProtocol_ReadU16Le(feedback.payload + 2U) == 0x1234U &&
           YgProtocol_ReadU32Le(feedback.payload + 4U) == bits);
    length = snprintf(vector_name, sizeof(vector_name), "fault_%s_motion", name);
    assert(length > 0 && (size_t)length < sizeof(vector_name));
    print_vector(vector_name, feedback.payload, feedback.payload_length);
}

#if MOTOR_FIVE_PROTECTIONS_ENABLED
/* 保护模块的恢复入口未参与本用例，只模拟外部编码器和零偏资格。 */
bool Encoder_IsOnline(const EncoderState *encoder)
{
    return encoder->has_valid_sample;
}

bool MotorCurrentOffsets_IsValid(const MotorConfiguration *configuration)
{
    (void)configuration;
    return true;
}

static void test_calibration_fault_with_latches(void)
{
    MotorFaultRecovery recovery = {0};
    MotorControlState motor = {0};
    FocState foc = {.bus_voltage_filtered_v = 39.0f,
                    .phase_current_a = {16.0f, 0.0f, 0.0f},
                    .bus_current_a = 11.0f};
    MotorFault_Report(&motor, MOTOR_FAULT_CALIBRATION_STORAGE);
    const uint32_t adc_period = AT32_CORE_HZ / FOC_FREQ;
    for (unsigned i = 0U; i <= 20U; ++i)
    {
        MotorProtectionSample sample = {.kind = MOTOR_PROTECTION_SAMPLE_ELECTRICAL,
                                        .value.electrical = {&foc, i * adc_period}};
        assert(MotorFault_Update(&recovery, &motor, &sample) == (i == 20U));
    }
    for (unsigned i = 0U; i <= 500U; ++i)
    {
        MotorProtectionSample sample = {
            .kind = MOTOR_PROTECTION_SAMPLE_TEMPERATURE,
            .value.temperature = {.celsius = 86.0f, .time_ms = i * 10U}};
        assert(MotorFault_Update(&recovery, &motor, &sample) == (i == 500U));
    }
    assert(motor.fault_code == MOTOR_FAULT_CALIBRATION_STORAGE);
    feedback_sample.fault = motor.fault_code;
    feedback_sample.latched_faults = MotorFault_GetProtectionBits(&recovery);
    feedback_sample.warnings = MOTOR_WARNING_OUTER_DELAY;
    print_fault_feedback("calibration_storage_and_latched_protection", 0x01030003U);
}
#endif

static void test_fault_feedback(void)
{
    /* 内部首因与线路单故障同值；逐项校验，不能把码值再次当移位位号。 */
    const struct
    {
        MotorFaultCode fault;
        const char *name;
        unsigned wire_bit;
    } cases[] = {{MOTOR_FAULT_OVERCURRENT, "overcurrent", 0U},
                 {MOTOR_FAULT_OVERVOLTAGE, "overvoltage", 1U},
                 {MOTOR_FAULT_UNDERVOLTAGE, "undervoltage", 2U},
                 {MOTOR_FAULT_ENCODER, "encoder", 5U},
                 {MOTOR_FAULT_CAN_DISCONNECTED, "can_disconnected", 6U},
                 {MOTOR_FAULT_SENSORLESS, "sensorless", 8U},
                 {MOTOR_FAULT_INVALID_PARAMETERS, "invalid_parameters", 10U},
                 {MOTOR_FAULT_ENCODER_NOT_CALIBRATED, "encoder_not_calibrated", 13U},
                 {MOTOR_FAULT_BUS_OVERCURRENT, "bus_overcurrent", 16U},
                 {MOTOR_FAULT_MOTOR_OVERTEMPERATURE, "motor_overtemperature", 17U},
                 {MOTOR_FAULT_CURRENT_OFFSET, "current_offset", 18U},
                 {MOTOR_FAULT_PHASE_RESISTANCE, "phase_resistance", 19U},
                 {MOTOR_FAULT_PHASE_INDUCTANCE, "phase_inductance", 20U},
                 {MOTOR_FAULT_FRICTION_IDENTIFICATION, "friction_identification", 21U},
                 {MOTOR_FAULT_COGGING_CALIBRATION, "cogging_calibration", 22U},
                 {MOTOR_FAULT_LINEAR_HALL_CALIBRATION, "linear_hall_calibration", 23U},
                 {MOTOR_FAULT_CALIBRATION_STORAGE, "calibration_storage", 24U},
                 {MOTOR_FAULT_CALIBRATION_OVERSPEED, "calibration_overspeed", 25U}};
    use_feedback_sample = true;
    feedback_sample = (MotorStatus){.state = MOTOR_STATE_RUNNING, .mode = MOTOR_CONTROL_CURRENT};
    print_fault_feedback("none", 0U);
    uint32_t seen_faults = 0U;
    assert(sizeof(cases) / sizeof(cases[0]) == 18U);
    for (unsigned i = 0U; i < sizeof(cases) / sizeof(cases[0]); ++i)
    {
        uint32_t source = cases[i].fault;
        assert(source == (UINT32_C(1) << cases[i].wire_bit));
        assert(source != 0U && (source & (source - 1U)) == 0U);
        assert((seen_faults & source) == 0U);
        seen_faults |= source;
        feedback_sample.fault = cases[i].fault;
        print_fault_feedback(cases[i].name, UINT32_C(1) << cases[i].wire_bit);
    }
    assert(seen_faults == 0x03FF2567U && seen_faults == MOTOR_FAULT_KNOWN_MASK);
    feedback_sample.fault = MOTOR_FAULT_UNKNOWN;
    print_fault_feedback("unknown_high_bit", 0x80000000U);
    feedback_sample.fault = MOTOR_FAULT_OVERCURRENT | MOTOR_FAULT_OVERVOLTAGE;
    print_fault_feedback("invalid_known_combination", 0x80000000U);
    feedback_sample.fault = MOTOR_FAULT_OVERCURRENT | 0x8U;
    print_fault_feedback("invalid_known_retired_combination", 0x80000000U);
    feedback_sample.fault = MOTOR_FAULT_UNKNOWN | MOTOR_FAULT_OVERCURRENT;
    print_fault_feedback("invalid_unknown_combination", 0x80000000U);
    feedback_sample.fault = UINT32_MAX;
    print_fault_feedback("invalid_uint32_max", 0x80000000U);
    const unsigned unsupported_bits[] = {
        3U, 4U, 7U, 9U, 11U, 12U, 14U, 15U, 26U, 27U, 28U, 29U, 30U};
    for (unsigned i = 0U; i < sizeof(unsupported_bits) / sizeof(unsupported_bits[0]); ++i)
    {
        char name[40];
        int length = snprintf(name, sizeof(name), "unsupported_bit_%u", unsupported_bits[i]);
        assert(length > 0 && (size_t)length < sizeof(name));
        feedback_sample.fault = UINT32_C(1) << unsupported_bits[i];
        print_fault_feedback(name, 0x80000000U);
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    test_calibration_fault_with_latches();
#endif
    feedback_sample.warnings = 0U;
    feedback_sample.fault = MOTOR_FAULT_OVERCURRENT;
    feedback_sample.latched_faults = MOTOR_FAULT_OVERCURRENT | MOTOR_FAULT_OVERVOLTAGE |
                                     MOTOR_FAULT_UNDERVOLTAGE | MOTOR_FAULT_BUS_OVERCURRENT |
                                     MOTOR_FAULT_MOTOR_OVERTEMPERATURE;
    print_fault_feedback("deduplicated_latched_protection", 0x00030007U);
    feedback_sample.fault = MOTOR_FAULT_UNKNOWN;
    feedback_sample.latched_faults = MOTOR_FAULT_BUS_OVERCURRENT;
    print_fault_feedback("unknown_and_latched_protection", 0x80010000U);
    use_feedback_sample = false;
}

int main(void)
{
    AppProtocol_Init(&adapter, &endpoint, &machine);
    assert(Protocol_Init(&endpoint, 1U));
    ProtocolReply reply;
    const uint16_t parameter_types[] = {
        PROTOCOL_READ_PARAMETER, PROTOCOL_WRITE_PARAMETER, PROTOCOL_SAVE_PARAMETER};
    const char *parameter_names[] = {
        "parameter_read_unsupported", "parameter_write_unsupported", "save_unsupported"};
    for (unsigned i = 0U; i < 3U; ++i)
    {
        uint8_t bytes[12] = {1U, 1U, 4U, 0U};
        if (i != 1U)
        {
            bytes[1] = bytes[2] = 0U;
        }
        ProtocolExchange exchange = {.request = {.version = YG_PROTOCOL_VERSION,
                                                 .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                                 .source_node = PROTOCOL_MASTER_ID,
                                                 .destination_node = 1U,
                                                 .message_type = parameter_types[i],
                                                 .payload = bytes,
                                                 .payload_length = i == 1U ? 12U : 4U}};
        assert(ProtocolService_HandleParameter(&endpoint, &exchange) == YG_PROTOCOL_OK);
        print_vector(parameter_names[i], exchange.reply.data, exchange.reply.length);
    }
    ProtocolResponse job_response =
        send_calibration_command(PROTOCOL_GET_JOB_STATUS, 42U, PROTOCOL_MASTER_ID, 4U);
    print_vector("unissued_job_stale", job_response.data, job_response.length);
    test_calibration_protocol();
    ProtocolCommand request = {.mode = 2U, .source_node = 4U, .sequence = 1U};
    endpoint.motor.start(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_ACCEPTED && starts == 1U);
    endpoint.motor.start(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_ACCEPTED && starts == 2U);
    start_result = MOTOR_CONTROL_BUSY;
    endpoint.motor.start(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_BUSY);
    request.mode = 1U;
    request.iq_mA = 250;
    request.sequence = UINT16_MAX;
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_OK && target_calls == 1U && last_target.iq_a == 0.25f);
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_OK && target_calls == 1U);
    request.iq_mA = 500;
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_INVALID_ARGUMENT && target_calls == 1U);
    request.sequence = UINT16_MAX - 1U;
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_DENIED && target_calls == 1U);
    request.sequence = 0U;
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_OK && target_calls == 2U);
    ++machine.epoch;
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_DENIED && target_calls == 2U);
    stopped = false;
    endpoint.motor.stop(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_ACCEPTED && reply.detail == 1U && stop_requests == 1U);
    stopped = true;
    endpoint.motor.stop(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_OK && reply.detail == 0U && stop_requests == 2U);
    /* 未实现的线路模式仍由 APP 拒绝；无需模拟运行时撤销固定绑定。 */
    request.mode = 4U;
    endpoint.motor.target(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_UNSUPPORTED);
    ProtocolResponse encoded_reply = {0};
    Protocol_WriteResult(&encoded_reply, Protocol_StatusToCode(reply.status), reply.detail);
    print_vector("target_unsupported", encoded_reply.data, encoded_reply.length);
    endpoint.motor.clear_fault(endpoint.motor.context, &request, &reply);
    assert(reply.status == PROTOCOL_OK);
    test_target_mode_mapping();
    test_warning_feedback();
    test_fault_feedback();
    puts("PASS core protocol: three calibration kinds, wire guards, result mapping, START and "
         "unsupported operations");
    return 0;
}

MotorControlResult MotorStateMachine_SetTarget(MotorStateMachine *instance,
                                               const MotorTarget *target)
{
    (void)instance;
    ++target_calls;
    last_target = *target;
    if (use_feedback_sample && feedback_sample.fault != MOTOR_FAULT_NONE)
    {
        return MOTOR_CONTROL_FAULT;
    }
    if (stop_after_target)
    {
        ++machine.epoch;
        stop_after_target = false;
    }
    return MOTOR_CONTROL_ACCEPTED;
}
