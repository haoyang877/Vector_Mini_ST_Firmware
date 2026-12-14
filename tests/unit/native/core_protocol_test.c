/* 验证真实精简应用协议（v2 Lean）：控制/启停/清错/参数/三类标定/自检/44B反馈与18故障位。 */
#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app_protocol.h"
#include "motor_axis.h"
#include "motor_state_machine.h"
#include "../../../firmware/communication/yg_protocol.c"
#include "../../../firmware/communication/yg_protocol_boot.c"

static MotorAxis s_axis;
static ProtocolEndpoint s_endpoint;
static AppProtocol s_adapter;
static uint32_t s_now_ms;
static unsigned s_starts, s_host_starts, s_stops, s_target_calls, s_calib_calls;
static unsigned s_param_reads, s_param_writes, s_param_saves, s_param_restores, s_hw_calls;
static bool s_stopped = true;
static MotorTarget s_last_target;
static MotorControlMode s_started_mode;
static MotorCalibrationType s_calib_type;
static MotorControlResult s_start_result = MOTOR_CONTROL_ACCEPTED;
static MotorControlResult s_calib_result = MOTOR_CONTROL_ACCEPTED;
static MotorControlResult s_target_result = MOTOR_CONTROL_ACCEPTED;
static uint8_t s_hw_last_mode;

uint32_t BspSystem_TimeMs(void)
{
    return s_now_ms;
}
uint32_t BspSystem_EnterCritical(void)
{
    return 0U;
}
void BspSystem_ExitCritical(uint32_t m)
{
    (void)m;
}
bool Encoder_IsOnline(const EncoderState *e)
{
    return e->has_valid_sample;
}
bool MotorStateMachine_ControlSampleIsFinite(const FocState *f)
{
    return isfinite(f->bus_voltage_filtered_v) && isfinite(f->phase_current_a.a) &&
           isfinite(f->phase_current_a.b) && isfinite(f->phase_current_a.c);
}
bool MotorStateMachine_MotorTemperatureIsFresh(const MotorStateMachine *m, uint32_t now)
{
    const MotorTemperatureTelemetry *ntc = m->drive.motor_temperature;
    return ntc != NULL && ntc->valid && isfinite(ntc->celsius) &&
           (uint32_t)(now - ntc->sample_ms) <= 30U;
}
bool MotorStateMachine_ArePhasesDisabled(const MotorStateMachine *m)
{
    (void)m;
    return s_stopped;
}
void MotorStateMachine_RequestStop(MotorStateMachine *m)
{
    assert(m == &s_axis.state_machine);
    ++s_stops;
}
MotorControlResult MotorStateMachine_RequestStart(MotorStateMachine *m, MotorControlMode mode)
{
    assert(m == &s_axis.state_machine);
    s_started_mode = mode;
    ++s_starts;
    return s_start_result;
}
MotorControlResult MotorStateMachine_RequestHostPosition(MotorStateMachine *m)
{
    assert(m == &s_axis.state_machine);
    ++s_host_starts;
    return s_start_result;
}
void MotorStateMachine_KeepHostPositionAlive(MotorStateMachine *m)
{
    (void)m;
}
MotorControlResult MotorStateMachine_RequestFaultClear(MotorStateMachine *m)
{
    assert(m == &s_axis.state_machine);
    return MOTOR_CONTROL_ACCEPTED;
}
MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *m,
                                                        MotorCalibrationType type)
{
    assert(m == &s_axis.state_machine);
    ++s_calib_calls;
    s_calib_type = type;
    return s_calib_result;
}
MotorControlResult MotorStateMachine_SetTarget(MotorStateMachine *m, const MotorTarget *t)
{
    assert(m == &s_axis.state_machine);
    ++s_target_calls;
    s_last_target = *t;
    return s_target_result;
}
bool MotorStateMachine_ReadOutputCoordinates(const MotorStateMachine *m, MotorOutputCoordinates *c)
{
    (void)m;
    *c = (MotorOutputCoordinates){.motor_position_rad = 1.0f,
                                  .output_position_rad = 0.25f,
                                  .gear_ratio = 4.0f,
                                  .direction = -1};
    return true;
}
ParameterStatus MotorAxis_ReadParameter(MotorAxis *a, uint8_t id, uint8_t *vtype, uint32_t *val)
{
    assert(a == &s_axis);
    ++s_param_reads;
    if (id == 1U)
    {
        *vtype = PARAMETER_VALUE_I32;
        *val = 12345U;
        return PARAMETER_OK;
    }
    return PARAMETER_UNSUPPORTED;
}
ParameterStatus MotorAxis_WriteParameter(MotorAxis *a, uint8_t id, uint8_t vtype, uint32_t val)
{
    assert(a == &s_axis);
    ++s_param_writes;
    return (id == 1U && vtype == PARAMETER_VALUE_I32 && val == 5000U) ? PARAMETER_OK
                                                                      : PARAMETER_OUT_OF_RANGE;
}
ParameterStatus MotorAxis_SaveParameters(MotorAxis *a)
{
    assert(a == &s_axis);
    ++s_param_saves;
    return PARAMETER_OK;
}
ParameterStatus MotorAxis_RestoreControlDefaults(MotorAxis *a)
{
    assert(a == &s_axis);
    ++s_param_restores;
    return PARAMETER_OK;
}
bool MotorCurrentOffsets_IsValid(const MotorConfiguration *c)
{
    (void)c;
    return true;
}
static ProtocolCode stub_hw_check(void *ctx, uint8_t mode, ProtocolResponse *reply)
{
    assert(ctx == &s_axis);
    ++s_hw_calls;
    s_hw_last_mode = mode;
    Protocol_WriteResult(reply, PROTOCOL_RESULT_OK, mode);
    return PROTOCOL_RESULT_OK;
}

static ProtocolResponse send_cmd(uint16_t type,
                                 uint8_t src,
                                 uint16_t seq,
                                 const uint8_t *payload,
                                 uint32_t len,
                                 yg_protocol_result_t expected_route)
{
    yg_protocol_message_t req = {.version = YG_PROTOCOL_VERSION,
                                 .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                 .source_node = src,
                                 .destination_node = 1U,
                                 .message_type = type,
                                 .sequence = seq,
                                 .payload_length = len,
                                 .payload = payload};
    ProtocolResponse reply = {0};
    assert(s_endpoint.app_handler(s_endpoint.app_context, &req, &reply) == expected_route);
    return reply;
}

static void reset_env(void)
{
    memset(&s_axis, 0, sizeof(s_axis));
    memset(&s_endpoint, 0, sizeof(s_endpoint));
    memset(&s_adapter, 0, sizeof(s_adapter));
    s_axis.state_machine.drive.motor = &s_axis.motor;
    s_axis.state_machine.drive.foc = &s_axis.foc;
    s_axis.state_machine.drive.rotor_encoder = &s_axis.rotor_encoder;
    s_axis.state_machine.drive.output = &s_axis.output_feedback;
    s_axis.state_machine.drive.motor_temperature = &s_axis.motor_temperature;
    s_axis.state_machine.fast_samples_fresh = true;
    s_axis.state_machine.state = MOTOR_STATE_IDLE;
    s_axis.output_feedback = (MotorOutputTelemetry){
        .gear_ratio = 4.0f, .direction = -1, .sample_counter = 1U, .flags = 2U};
    assert(Protocol_Init(&s_endpoint, 1U));
    AppProtocol_Init(&s_adapter, &s_endpoint, &s_axis);
    s_now_ms = 0U;
    s_starts = s_host_starts = s_stops = s_target_calls = s_calib_calls = 0U;
    s_param_reads = s_param_writes = s_param_saves = s_param_restores = s_hw_calls = 0U;
    s_stopped = true;
    s_start_result = s_calib_result = s_target_result = MOTOR_CONTROL_ACCEPTED;
}

static void test_calibration_commands(void)
{
    reset_env();
    const uint8_t kinds[3] = {PROTOCOL_CALIB_KIND_ENCODER_LUT,
                              PROTOCOL_CALIB_KIND_ELECTRICAL_ZERO,
                              PROTOCOL_CALIB_KIND_MECHANICAL_ZERO};
    const MotorCalibrationType expected_types[3] = {MOTOR_CALIBRATION_ENCODER_LINEARIZATION,
                                                    MOTOR_CALIBRATION_ELECTRICAL_ZERO,
                                                    MOTOR_CALIBRATION_MECHANICAL_ZERO};
    for (unsigned i = 0U; i < 3U; ++i)
    {
        uint8_t payload[2] = {PROTOCOL_CALIB_OP_START, kinds[i]};
        ProtocolResponse rsp = send_cmd(PROTOCOL_CALIBRATION,
                                        PROTOCOL_MASTER_ID,
                                        (uint16_t)(i + 1U),
                                        payload,
                                        2U,
                                        YG_PROTOCOL_OK);
        assert(rsp.length == 8U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_ACCEPTED);
        assert(s_calib_calls == i + 1U && s_calib_type == expected_types[i]);
    }
    /* 查询与停止操作复用同一 8B 响应结构。 */
    uint8_t q[2] = {PROTOCOL_CALIB_OP_QUERY, 0U};
    s_axis.state_machine.calibration_type = MOTOR_CALIBRATION_ENCODER_LINEARIZATION;
    s_axis.state_machine.calibration_result = MOTOR_CALIBRATION_RESULT_COMPLETED;
    s_axis.state_machine.calibration_result_epoch = 5U;
    s_axis.state_machine.calibration_saved_epoch = 5U;
    ProtocolResponse rsp =
        send_cmd(PROTOCOL_CALIBRATION, PROTOCOL_MASTER_ID, 10U, q, 2U, YG_PROTOCOL_OK);
    assert(rsp.length == 8U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_OK &&
           rsp.data[4] == MOTOR_CALIBRATION_ENCODER_LINEARIZATION &&
           rsp.data[5] == MOTOR_CALIBRATION_RESULT_COMPLETED && rsp.data[6] == 1U &&
           rsp.data[7] == 0U);
    uint8_t stop[2] = {PROTOCOL_CALIB_OP_STOP, 0U};
    rsp = send_cmd(PROTOCOL_CALIBRATION, PROTOCOL_MASTER_ID, 11U, stop, 2U, YG_PROTOCOL_OK);
    assert(rsp.length == 8U && s_stops == 1U);
    /* 非法长度、来源、kind、op 拒绝。 */
    uint8_t bad_kind[2] = {PROTOCOL_CALIB_OP_START, 99U};
    rsp = send_cmd(PROTOCOL_CALIBRATION, PROTOCOL_MASTER_ID, 12U, bad_kind, 2U, YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_UNSUPPORTED);
    uint8_t bad_op[2] = {9U, 1U};
    rsp = send_cmd(PROTOCOL_CALIBRATION, PROTOCOL_MASTER_ID, 13U, bad_op, 2U, YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_BAD_FIELD);
    rsp = send_cmd(PROTOCOL_CALIBRATION, 4U, 14U, q, 2U, YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_FORBIDDEN);
    rsp = send_cmd(PROTOCOL_CALIBRATION, PROTOCOL_MASTER_ID, 15U, q, 1U, YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_BAD_LENGTH);
}

static void test_motion_and_parameters(void)
{
    reset_env();
    /* START 支持 2B/4B 与 6 种运行模式 + 上位机无行程限制位置模式。 */
    uint8_t start_spd[2] = {2U, 0U};
    ProtocolResponse rsp =
        send_cmd(PROTOCOL_START, PROTOCOL_MASTER_ID, 1U, start_spd, 2U, YG_PROTOCOL_OK);
    assert(rsp.length == 4U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_ACCEPTED);
    assert(s_starts == 1U && s_started_mode == MOTOR_CONTROL_SPEED &&
           s_axis.state_machine.motion_lease_active);

    uint8_t start_host[2] = {3U, PROTOCOL_START_HOST_POSITION_UNLIMITED};
    rsp = send_cmd(PROTOCOL_START, PROTOCOL_MASTER_ID, 2U, start_host, 2U, YG_PROTOCOL_OK);
    assert(s_host_starts == 1U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_ACCEPTED);

    uint8_t bad_flags[2] = {2U, PROTOCOL_START_HOST_POSITION_UNLIMITED};
    rsp = send_cmd(PROTOCOL_START, PROTOCOL_MASTER_ID, 3U, bad_flags, 2U, YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_BAD_FIELD);

    /* CONTROL 直接返回 44B 反馈；校验 6 模式、电机轴/输出轴坐标换算与租约超时。 */
    uint8_t ctrl[PROTOCOL_CONTROL_SIZE] = {0};
    ctrl[0] = 3U; /* POSITION，输出轴目标 0.5 rad -> 电机轴 1.0 + (0.5 - 0.25)*(-4) = 0.0 rad */
    YgProtocol_WriteU32Le(ctrl + 4U, 500U);
    rsp = send_cmd(PROTOCOL_CONTROL, PROTOCOL_MASTER_ID, 55U, ctrl, sizeof(ctrl), YG_PROTOCOL_OK);
    assert(rsp.length == 44U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_OK &&
           YgProtocol_ReadU16Le(rsp.data + 2U) == 55U);
    assert(fabsf(s_last_target.position_rad - 0.0f) < 1e-5f);

    /* 电机轴速度直通模式（bit0 = 1）。 */
    ctrl[0] = 2U;
    ctrl[1] = PROTOCOL_MOTOR_AXIS_SELECTOR;
    YgProtocol_WriteU32Le(ctrl + 4U, (uint32_t)-3000);
    rsp = send_cmd(PROTOCOL_CONTROL, PROTOCOL_MASTER_ID, 56U, ctrl, sizeof(ctrl), YG_PROTOCOL_OK);
    assert(rsp.length == 44U && fabsf(s_last_target.speed_rad_s - (-3.0f)) < 1e-5f);

    /* 租约超时 500ms 后拒绝新控制命令。 */
    s_now_ms = PROTOCOL_MOTION_LEASE_MS;
    rsp = send_cmd(PROTOCOL_CONTROL, PROTOCOL_MASTER_ID, 57U, ctrl, sizeof(ctrl), YG_PROTOCOL_OK);
    assert(rsp.length == 44U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_DENIED);

    /* GET_MOTOR_STATE 续期并支持 0B(输出轴)/1B(电机轴) 视角。 */
    s_axis.state_machine.motion_lease_active = false;
    rsp = send_cmd(PROTOCOL_GET_MOTOR_STATE, PROTOCOL_MASTER_ID, 58U, NULL, 0U, YG_PROTOCOL_OK);
    assert(rsp.length == 44U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_OK);

    /* STOP 在未关相时返回 ACCEPTED + detail=1，已关相返回 OK。 */
    s_stopped = false;
    rsp = send_cmd(PROTOCOL_STOP, PROTOCOL_MASTER_ID, 59U, NULL, 0U, YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_ACCEPTED &&
           YgProtocol_ReadU16Le(rsp.data + 2U) == 1U);
    s_stopped = true;
    rsp = send_cmd(PROTOCOL_STOP, PROTOCOL_MASTER_ID, 60U, NULL, 0U, YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_OK);
    rsp = send_cmd(PROTOCOL_CLEAR_FAULT, PROTOCOL_MASTER_ID, 61U, NULL, 0U, YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_OK);

    /* KV 参数读/写/保存/恢复默认。 */
    uint8_t pid[1] = {1U};
    rsp = send_cmd(PROTOCOL_READ_PARAMETER, PROTOCOL_MASTER_ID, 62U, pid, 1U, YG_PROTOCOL_OK);
    assert(rsp.length == 10U && rsp.data[4] == 1U && rsp.data[5] == PARAMETER_VALUE_I32 &&
           YgProtocol_ReadU32Le(rsp.data + 6U) == 12345U);
    uint8_t wbuf[6] = {1U, PARAMETER_VALUE_I32, 0U, 0U, 0U, 0U};
    YgProtocol_WriteU32Le(wbuf + 2U, 5000U);
    rsp = send_cmd(PROTOCOL_WRITE_PARAMETER, PROTOCOL_MASTER_ID, 63U, wbuf, 6U, YG_PROTOCOL_OK);
    assert(rsp.length == 10U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_OK &&
           s_param_writes == 1U);
    rsp = send_cmd(PROTOCOL_SAVE_PARAMETER, PROTOCOL_MASTER_ID, 64U, NULL, 0U, YG_PROTOCOL_OK);
    assert(rsp.length == 4U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_OK &&
           s_param_saves == 1U);
    rsp = send_cmd(
        PROTOCOL_RESTORE_CONTROL_DEFAULTS, PROTOCOL_MASTER_ID, 65U, NULL, 0U, YG_PROTOCOL_OK);
    assert(rsp.length == 4U && YgProtocol_ReadU16Le(rsp.data) == PROTOCOL_RESULT_OK &&
           s_param_restores == 1U);

    /* 硬件自检未绑定时返回 ROUTE_NOT_FOUND，绑定后透传 mode 字节。 */
    uint8_t hw_mode[1] = {3U};
    (void)send_cmd(
        PROTOCOL_HARDWARE_CHECK, PROTOCOL_MASTER_ID, 66U, hw_mode, 1U, YG_PROTOCOL_ROUTE_NOT_FOUND);
    s_adapter.hardware_check = (AppProtocolHardwareCheck){&s_axis, stub_hw_check};
    rsp = send_cmd(PROTOCOL_HARDWARE_CHECK, PROTOCOL_MASTER_ID, 67U, hw_mode, 1U, YG_PROTOCOL_OK);
    assert(s_hw_calls == 1U && s_hw_last_mode == 3U && YgProtocol_ReadU16Le(rsp.data + 2U) == 3U);
}

static void test_unified_fault_bits(void)
{
    reset_env();
    s_axis.state_machine.state = MOTOR_STATE_RUNNING;
    s_axis.motor.control_mode = MOTOR_CONTROL_CURRENT;
    const MotorFaultCode all18[] = {MOTOR_FAULT_OVERCURRENT,
                                    MOTOR_FAULT_OVERVOLTAGE,
                                    MOTOR_FAULT_UNDERVOLTAGE,
                                    MOTOR_FAULT_ENCODER,
                                    MOTOR_FAULT_CAN_DISCONNECTED,
                                    MOTOR_FAULT_SENSORLESS,
                                    MOTOR_FAULT_INVALID_PARAMETERS,
                                    MOTOR_FAULT_ENCODER_NOT_CALIBRATED,
                                    MOTOR_FAULT_BUS_OVERCURRENT,
                                    MOTOR_FAULT_MOTOR_OVERTEMPERATURE,
                                    MOTOR_FAULT_CURRENT_OFFSET,
                                    MOTOR_FAULT_PHASE_RESISTANCE,
                                    MOTOR_FAULT_PHASE_INDUCTANCE,
                                    MOTOR_FAULT_FRICTION_IDENTIFICATION,
                                    MOTOR_FAULT_COGGING_CALIBRATION,
                                    MOTOR_FAULT_LINEAR_HALL_CALIBRATION,
                                    MOTOR_FAULT_CALIBRATION_STORAGE,
                                    MOTOR_FAULT_CALIBRATION_OVERSPEED};
    uint32_t seen = 0U;
    for (unsigned i = 0U; i < sizeof(all18) / sizeof(all18[0]); ++i)
    {
        s_axis.motor.fault_code = all18[i];
        ProtocolResponse rsp =
            send_cmd(PROTOCOL_GET_MOTOR_STATE, PROTOCOL_MASTER_ID, 1U, NULL, 0U, YG_PROTOCOL_OK);
        assert(rsp.length == 44U && rsp.data[41] == 8U &&
               YgProtocol_ReadU32Le(rsp.data + 4U) == all18[i]);
        seen |= all18[i];
    }
    assert(seen == MOTOR_FAULT_KNOWN_MASK);
    /* 非法组合或保留位强制折算为 MOTOR_FAULT_UNKNOWN (0x80000000)。 */
    const uint32_t invalid[] = {
        MOTOR_FAULT_OVERCURRENT | MOTOR_FAULT_OVERVOLTAGE, 0x8U, UINT32_MAX};
    for (unsigned i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
    {
        s_axis.motor.fault_code = invalid[i];
        ProtocolResponse rsp =
            send_cmd(PROTOCOL_GET_MOTOR_STATE, PROTOCOL_MASTER_ID, 2U, NULL, 0U, YG_PROTOCOL_OK);
        assert(rsp.data[41] == 8U && YgProtocol_ReadU32Le(rsp.data + 4U) == MOTOR_FAULT_UNKNOWN);
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    /* AT32 五项保护锁存位与首因故障并集上报。 */
    s_axis.motor.fault_code = MOTOR_FAULT_CALIBRATION_STORAGE;
    s_axis.state_machine.recovery.dwell[MOTOR_PROTECTION_PHASE_OVERCURRENT].latched = true;
    s_axis.state_machine.recovery.dwell[MOTOR_PROTECTION_BUS_OVERCURRENT].latched = true;
    s_axis.state_machine.outer_warnings = MOTOR_WARNING_OUTER_DELAY;
    ProtocolResponse rsp =
        send_cmd(PROTOCOL_GET_MOTOR_STATE, PROTOCOL_MASTER_ID, 3U, NULL, 0U, YG_PROTOCOL_OK);
    assert(
        YgProtocol_ReadU32Le(rsp.data + 4U) ==
        (MOTOR_FAULT_CALIBRATION_STORAGE | MOTOR_FAULT_OVERCURRENT | MOTOR_FAULT_BUS_OVERCURRENT));
    assert((YgProtocol_ReadU16Le(rsp.data + 24U) & PROTOCOL_FEEDBACK_WARNING_MASK) == 0x8000U);
#endif
}

int main(void)
{
    test_calibration_commands();
    test_motion_and_parameters();
    test_unified_fault_bits();
    puts("PASS lean core protocol: 11 commands, 44B feedback, 3 calibrations and 18 fault bits");
    return 0;
}
