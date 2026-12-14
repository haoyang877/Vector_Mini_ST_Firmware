#include "app_protocol.h"
#include "bsp_system.h"
#include "control_math.h"
#include "motor_state_machine.h"
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/* 统一精简应用协议（v2 Lean）：直接编解码控制、44 B 反馈、KV 参数、标定与硬件自检命令。 */
#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

static const uint8_t s_wire_modes[] = {
    [MOTOR_CONTROL_CURRENT] = 1U,
    [MOTOR_CONTROL_SPEED] = 2U,
    [MOTOR_CONTROL_POSITION] = 3U,
    [MOTOR_CONTROL_VQ] = 6U,
    [MOTOR_CONTROL_OPEN_VOLTAGE] = 9U,
    [MOTOR_CONTROL_OPEN_CURRENT] = 10U,
};

static MotorControlMode decode_mode(uint8_t wire_mode)
{
    if (wire_mode != 0U)
    {
        for (unsigned index = 0U; index < sizeof(s_wire_modes); ++index)
        {
            if (s_wire_modes[index] == wire_mode)
            {
                return (MotorControlMode)index;
            }
        }
    }
    return MOTOR_CONTROL_NONE;
}

/* 按比例量化单浮点字段：非有限或超出目标整型范围时写入哨兵最小值，并保持 valid_bits 对应位清零。 */
static int32_t
encode_scaled(float value, float scale, int32_t max_value, uint16_t valid_bit, uint16_t *valid_bits)
{
    float scaled = value * scale;
    float limit = max_value == INT32_MAX ? 2147483648.0f : (float)max_value + 0.5f;
    if (!isfinite(scaled) || fabsf(scaled) >= limit)
    {
        return -max_value - 1;
    }
    *valid_bits |= valid_bit;
    return Math_RoundInt(scaled);
}

/* ---------- 1. 44 字节反馈快照采集与编码 ---------- */
static void write_feedback(AppProtocol *adapter,
                           ProtocolCode code,
                           uint16_t sequence,
                           bool motor_axis,
                           ProtocolResponse *reply)
{
    enum
    {
        FEEDBACK_I32_POS_REF = 0U,
        FEEDBACK_I32_POS_ACTUAL = 1U,
        FEEDBACK_I32_SPEED_REF = 2U,
        FEEDBACK_I32_SPEED_ACTUAL = 3U,
        FEEDBACK_I32_COUNT = 4U,

        FEEDBACK_I16_VBUS = 0U,
        FEEDBACK_I16_IBUS = 1U,
        FEEDBACK_I16_IQ_REF = 2U,
        FEEDBACK_I16_IQ_ACTUAL = 3U,
        FEEDBACK_I16_TEMP = 4U,
        FEEDBACK_I16_VQ = 5U,
        FEEDBACK_I16_VD = 6U,
        FEEDBACK_I16_COUNT = 7U,

        FEEDBACK_OFF_FAULT = 4U,
        FEEDBACK_OFF_I32 = 8U,
        FEEDBACK_OFF_VALID = 24U,
        FEEDBACK_OFF_I16 = 26U,
        FEEDBACK_OFF_NODE = 40U,
        FEEDBACK_OFF_STATE = 41U,
        FEEDBACK_OFF_MODE = 42U,
        FEEDBACK_OFF_OUTPUT_FLAGS = 43U,
        FEEDBACK_WIRE_SIZE = 44U
    };
    static const uint8_t s_wire_states[] = {
        [MOTOR_STATE_SELF_TEST] = 3U,
        [MOTOR_STATE_IDLE] = 5U,
        [MOTOR_STATE_RUNNING] = 6U,
        [MOTOR_STATE_CALIBRATION] = 4U,
        [MOTOR_STATE_FAULT] = 8U,
    };
    static const uint8_t s_i16_valid_bits[FEEDBACK_I16_COUNT] = {4U, 5U, 6U, 7U, 9U, 10U, 11U};
    static const uint16_t s_i16_scales[FEEDBACK_I16_COUNT] = {
        100U, 1000U, 1000U, 1000U, 100U, 1000U, 1000U};
    const MotorAxis *axis = adapter->axis;
    const MotorStateMachine *machine = &axis->state_machine;
    const MotorControlState *motor = &axis->motor;
    const FocState *foc = &axis->foc;
    const EncoderState *encoder = &axis->rotor_encoder;

    /* 在短临界区内一次性抓取易失运行态快照，避免帧内字段跨拍撕裂。 */
    uint32_t critical_mask = BspSystem_EnterCritical();
    uint32_t now_ms = BspSystem_TimeMs();
    MotorState state = machine->state;
    uint16_t mode = (uint16_t)motor->control_mode;
    uint32_t fault = motor->fault_code;
    bool samples_fresh = machine->fast_samples_fresh;
    uint16_t warnings = 0U;
    uint32_t latched_faults = 0U;
    bool control_sample_valid = true;
    float bus_current_a = foc->bus_current_filtered_a;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    warnings = machine->outer_warnings;
    latched_faults = MotorFault_GetProtectionBits(&machine->recovery);
    control_sample_valid = MotorStateMachine_ControlSampleIsFinite(foc);
    bus_current_a = isfinite(foc->bus_current_a) ? foc->bus_current_filtered_a : NAN;
#endif
    bool encoder_online = Encoder_IsOnline(encoder);
    bool control_active = state == MOTOR_STATE_RUNNING && mode != MOTOR_CONTROL_NONE;
    float position_rad = encoder_online ? encoder->mechanical_position_rad : NAN;
    float speed_rad_s = encoder_online ? encoder->mechanical_velocity_continuous_rad_s : NAN;
    float position_reference_rad =
        (control_active && mode == MOTOR_CONTROL_POSITION) ? motor->position_reference_rad : NAN;
    float speed_reference_rad_s =
        control_active && (mode == MOTOR_CONTROL_POSITION || mode == MOTOR_CONTROL_SPEED)
            ? (mode == MOTOR_CONTROL_SPEED ? motor->speed_target_rad_s : motor->speed_ramped_rad_s)
            : NAN;
    float scalars[FEEDBACK_I16_COUNT] = {
        [FEEDBACK_I16_VBUS] = foc->bus_voltage_filtered_v,
        [FEEDBACK_I16_IBUS] = bus_current_a,
        [FEEDBACK_I16_IQ_REF] = NAN,
        [FEEDBACK_I16_IQ_ACTUAL] = NAN,
        [FEEDBACK_I16_TEMP] = MotorStateMachine_MotorTemperatureIsFresh(machine, now_ms)
                                  ? axis->motor_temperature.celsius
                                  : NAN,
        [FEEDBACK_I16_VQ] = NAN,
        [FEEDBACK_I16_VD] = NAN,
    };
    if (control_active && control_sample_valid)
    {
        if (mode != MOTOR_CONTROL_OPEN_VOLTAGE && mode != MOTOR_CONTROL_VQ)
        {
            scalars[FEEDBACK_I16_IQ_REF] = motor->iq_target_a;
        }
        scalars[FEEDBACK_I16_IQ_ACTUAL] = foc->current_dq_a.q;
        scalars[FEEDBACK_I16_VQ] = foc->voltage_dq_v.q;
        scalars[FEEDBACK_I16_VD] = foc->voltage_dq_v.d;
    }
    MotorOutputTelemetry output_telemetry = axis->output_feedback;
    BspSystem_ExitCritical(critical_mask);

    /* 输出轴反馈超 10 ms 视为过期，清零 Hall/跟踪位置有效位；未知故障码收口为 UNKNOWN。 */
    if (output_telemetry.sample_counter == 0U ||
        (uint32_t)(now_ms - output_telemetry.sample_ms) > 10U)
    {
        output_telemetry.flags &= (uint16_t)~3U;
    }
    if ((fault & ~PROTOCOL_FAULT_WIRE_MASK) != 0U || (fault & (fault - 1U)) != 0U)
    {
        fault = MOTOR_FAULT_UNKNOWN;
    }
    fault |= latched_faults;
    uint16_t valid_bits = (uint16_t)((warnings << 12U) & PROTOCOL_FEEDBACK_WARNING_MASK);

    /* 默认回报输出轴坐标；带 PROTOCOL_MOTOR_AXIS_SELECTOR 时直接回报电机轴坐标。 */
    float motion[FEEDBACK_I32_COUNT] = {NAN, NAN, NAN, NAN};
    if (samples_fresh)
    {
        motion[FEEDBACK_I32_POS_REF] = position_reference_rad;
        motion[FEEDBACK_I32_POS_ACTUAL] = position_rad;
        motion[FEEDBACK_I32_SPEED_REF] = speed_reference_rad_s;
        motion[FEEDBACK_I32_SPEED_ACTUAL] = speed_rad_s;
        if (!motor_axis)
        {
            bool output_valid =
                (output_telemetry.flags & 2U) != 0U &&
                isfinite(output_telemetry.tracked_position_rad) &&
                output_telemetry.gear_ratio >= 1.0f &&
                (output_telemetry.direction == 1 || output_telemetry.direction == -1);
            float output_scale =
                output_valid ? (float)output_telemetry.direction / output_telemetry.gear_ratio
                             : NAN;
            motion[FEEDBACK_I32_POS_ACTUAL] =
                output_valid ? output_telemetry.tracked_position_rad : NAN;
            motion[FEEDBACK_I32_POS_REF] = motion[FEEDBACK_I32_POS_ACTUAL] +
                                           (position_reference_rad - position_rad) * output_scale;
            motion[FEEDBACK_I32_SPEED_REF] *= output_scale;
            motion[FEEDBACK_I32_SPEED_ACTUAL] = output_valid ? output_telemetry.speed_rad_s : NAN;
        }
    }

    uint8_t *payload = reply->data;
    YgProtocol_WriteU16Le(payload, (uint16_t)code);
    YgProtocol_WriteU16Le(payload + 2U, sequence);
    YgProtocol_WriteU32Le(payload + FEEDBACK_OFF_FAULT, fault);
    for (unsigned index = 0U; index < FEEDBACK_I32_COUNT; ++index)
    {
        YgProtocol_WriteU32Le(
            payload + FEEDBACK_OFF_I32 + index * 4U,
            (uint32_t)encode_scaled(
                motion[index], 1000.0f, INT32_MAX, (uint16_t)(1U << index), &valid_bits));
    }
    for (unsigned index = 0U; index < FEEDBACK_I16_COUNT; ++index)
    {
        YgProtocol_WriteU16Le(payload + FEEDBACK_OFF_I16 + index * 2U,
                              (uint16_t)encode_scaled(samples_fresh ? scalars[index] : NAN,
                                                      (float)s_i16_scales[index],
                                                      INT16_MAX,
                                                      (uint16_t)(1U << s_i16_valid_bits[index]),
                                                      &valid_bits));
    }
    YgProtocol_WriteU16Le(payload + FEEDBACK_OFF_VALID, valid_bits);
    payload[FEEDBACK_OFF_NODE] = adapter->endpoint->node_id;
    payload[FEEDBACK_OFF_STATE] =
        fault != 0U ? 8U : ((unsigned)state < sizeof(s_wire_states) ? s_wire_states[state] : 8U);
    payload[FEEDBACK_OFF_MODE] = mode < sizeof(s_wire_modes) ? s_wire_modes[mode] : 0U;
    payload[FEEDBACK_OFF_OUTPUT_FLAGS] = (uint8_t)output_telemetry.flags;
    reply->length = FEEDBACK_WIRE_SIZE;
}

/* ---------- 2. 实时目标给定（Type 116） ---------- */
static void
handle_control(AppProtocol *adapter, const yg_protocol_message_t *request, ProtocolResponse *reply)
{
    ProtocolCode code = PROTOCOL_RESULT_BAD_LENGTH;
    MotorStateMachine *machine = &adapter->axis->state_machine;
    bool motor_axis = false;
    if (request->payload_length == PROTOCOL_CONTROL_SIZE)
    {
        const uint8_t *payload = request->payload;
        MotorControlMode mode = decode_mode(payload[0]);
        motor_axis = (payload[1] & PROTOCOL_MOTOR_AXIS_SELECTOR) != 0U;
        if (mode == MOTOR_CONTROL_NONE)
        {
            code = PROTOCOL_RESULT_UNSUPPORTED;
        }
        else if (machine->motion_lease_active &&
                 (uint32_t)(BspSystem_TimeMs() - machine->motion_renewed_ms) >=
                     PROTOCOL_MOTION_LEASE_MS)
        {
            code = PROTOCOL_RESULT_DENIED;
        }
        else
        {
            float field0 = (float)(int32_t)YgProtocol_ReadU32Le(payload + 4U) * 0.001f;
            float field1 = (float)(int32_t)YgProtocol_ReadU32Le(payload + 8U) * 0.001f;
            float field2 = (float)(int32_t)YgProtocol_ReadU32Le(payload + 12U) * 0.001f;
            MotorTarget target = {.mode = (uint16_t)mode};
            code = PROTOCOL_RESULT_OK;
            if (mode == MOTOR_CONTROL_CURRENT)
            {
                target.iq_a = field0;
            }
            else if (mode == MOTOR_CONTROL_VQ)
            {
                target.vq_v = field0;
            }
            else if (mode == MOTOR_CONTROL_OPEN_VOLTAGE)
            {
                target.frequency_hz = field0;
                target.vq_v = field1;
                target.vd_v = field2;
            }
            else if (mode == MOTOR_CONTROL_OPEN_CURRENT)
            {
                target.frequency_hz = field0;
                target.iq_a = field1;
                target.id_a = field2;
            }
            else if (mode == MOTOR_CONTROL_SPEED && motor_axis)
            {
                target.speed_rad_s = field0;
            }
            else
            {
                MotorOutputCoordinates coordinates;
                if (!MotorStateMachine_ReadOutputCoordinates(machine, &coordinates) ||
                    !isfinite(coordinates.output_position_rad) ||
                    !(coordinates.gear_ratio >= 1.0f) ||
                    (coordinates.direction != 1 && coordinates.direction != -1))
                {
                    code = PROTOCOL_RESULT_DENIED;
                }
                else
                {
                    float axis_scale = (float)coordinates.direction * coordinates.gear_ratio;
                    if (mode == MOTOR_CONTROL_POSITION)
                    {
                        target.position_rad =
                            coordinates.motor_position_rad +
                            (field0 - coordinates.output_position_rad) * axis_scale;
                    }
                    else
                    {
                        target.speed_rad_s = field0 * axis_scale;
                    }
                }
            }
            if (code == PROTOCOL_RESULT_OK)
            {
                MotorControlResult result = MotorStateMachine_SetTarget(machine, &target);
                if (result == MOTOR_CONTROL_ACCEPTED)
                {
                    machine->motion_renewed_ms = BspSystem_TimeMs();
                }
                else
                {
                    code = (ProtocolCode)result;
                }
            }
        }
    }
    write_feedback(adapter, code, request->sequence, motor_axis, reply);
}

/* ---------- 3. 参数读写、保存与恢复默认（Type 120–123） ---------- */
static ProtocolCode handle_parameter(AppProtocol *adapter,
                                     const yg_protocol_message_t *request,
                                     ProtocolResponse *reply)
{
    uint8_t parameter_id = 0U;
    uint8_t value_type = 0U;
    uint32_t raw_value = 0U;
    ParameterStatus status;
    if (request->message_type == PROTOCOL_READ_PARAMETER)
    {
        if (request->payload_length != 1U && request->payload_length != 4U)
        {
            return PROTOCOL_RESULT_BAD_LENGTH;
        }
        parameter_id = request->payload[0];
        status = MotorAxis_ReadParameter(adapter->axis, parameter_id, &value_type, &raw_value);
    }
    else if (request->message_type == PROTOCOL_WRITE_PARAMETER)
    {
        if (request->payload_length != 6U)
        {
            return PROTOCOL_RESULT_BAD_LENGTH;
        }
        parameter_id = request->payload[0];
        value_type = request->payload[1];
        raw_value = YgProtocol_ReadU32Le(request->payload + 2U);
        status = MotorAxis_WriteParameter(adapter->axis, parameter_id, value_type, raw_value);
        if (status == PARAMETER_OK)
        {
            (void)MotorAxis_ReadParameter(adapter->axis, parameter_id, &value_type, &raw_value);
        }
    }
    else
    {
        if (request->payload_length != 0U)
        {
            return PROTOCOL_RESULT_BAD_LENGTH;
        }
        return (ProtocolCode)(request->message_type == PROTOCOL_SAVE_PARAMETER
                                  ? MotorAxis_SaveParameters(adapter->axis)
                                  : MotorAxis_RestoreControlDefaults(adapter->axis));
    }
    if (status == PARAMETER_OK)
    {
        Protocol_WriteResult(reply, PROTOCOL_RESULT_OK, 0U);
        reply->data[4] = parameter_id;
        reply->data[5] = value_type;
        YgProtocol_WriteU32Le(reply->data + 6U, raw_value);
        reply->length = 10U;
    }
    return (ProtocolCode)status;
}

/* ---------- 4. 启动（Type 117）与标定（Type 160） ---------- */
static ProtocolCode
handle_start(MotorStateMachine *machine, const yg_protocol_message_t *request, uint16_t *detail_out)
{
    if (request->payload_length != 2U && request->payload_length != 4U)
    {
        return PROTOCOL_RESULT_BAD_LENGTH;
    }
    uint8_t flags = request->payload[1];
    MotorControlMode mode = decode_mode(request->payload[0]);
    if (mode == MOTOR_CONTROL_NONE)
    {
        return PROTOCOL_RESULT_UNSUPPORTED;
    }
    if (flags != 0U &&
        (flags != PROTOCOL_START_HOST_POSITION_UNLIMITED || mode != MOTOR_CONTROL_POSITION))
    {
        return PROTOCOL_RESULT_BAD_FIELD;
    }
    MotorControlResult result = flags == PROTOCOL_START_HOST_POSITION_UNLIMITED
                                    ? MotorStateMachine_RequestHostPosition(machine)
                                    : MotorStateMachine_RequestStart(machine, mode);
    if (result == MOTOR_CONTROL_ACCEPTED)
    {
        machine->motion_renewed_ms = BspSystem_TimeMs();
        BspSystem_MemoryBarrier();
        machine->motion_lease_active = true;
    }
    *detail_out = result == MOTOR_CONTROL_DENIED ? 0x0105U : 0U;
    return (ProtocolCode)result;
}

static void handle_calibration(MotorStateMachine *machine,
                               const yg_protocol_message_t *request,
                               ProtocolResponse *reply)
{
    static const uint8_t s_calibration_kinds[] = {
        [PROTOCOL_CALIB_KIND_ENCODER_LUT] = MOTOR_CALIBRATION_ENCODER_LINEARIZATION,
        [PROTOCOL_CALIB_KIND_ELECTRICAL_ZERO] = MOTOR_CALIBRATION_ELECTRICAL_ZERO,
        [PROTOCOL_CALIB_KIND_MECHANICAL_ZERO] = MOTOR_CALIBRATION_MECHANICAL_ZERO,
    };
    if (request->payload_length != 2U)
    {
        Protocol_WriteResult(reply, PROTOCOL_RESULT_BAD_LENGTH, 0U);
        return;
    }
    ProtocolCode code = PROTOCOL_RESULT_OK;
    uint8_t operation = request->payload[0];
    uint8_t calibration_kind = request->payload[1];
    if (operation == PROTOCOL_CALIB_OP_START)
    {
        MotorCalibrationType calibration_type =
            calibration_kind < sizeof(s_calibration_kinds)
                ? (MotorCalibrationType)s_calibration_kinds[calibration_kind]
                : MOTOR_CALIBRATION_NONE;
        code = calibration_type == MOTOR_CALIBRATION_NONE
                   ? PROTOCOL_RESULT_UNSUPPORTED
                   : (ProtocolCode)MotorStateMachine_RequestCalibration(machine, calibration_type);
    }
    else if (operation == PROTOCOL_CALIB_OP_STOP)
    {
        MotorStateMachine_RequestStop(machine);
    }
    else if (operation != PROTOCOL_CALIB_OP_QUERY)
    {
        code = PROTOCOL_RESULT_BAD_FIELD;
    }
    Protocol_WriteResult(reply, code, 0U);
    reply->data[4] = (uint8_t)machine->calibration_type;
    reply->data[5] = (uint8_t)machine->calibration_result;
    reply->data[6] = (machine->calibration_saved_epoch != 0U &&
                      machine->calibration_saved_epoch == machine->calibration_result_epoch)
                         ? 1U
                         : 0U;
    reply->data[7] = (uint8_t)(machine->calibration_failure != MOTOR_FAULT_NONE ? 1U : 0U);
    reply->length = 8U;
}

/* ---------- 5. 应用命令统一分发入口 ---------- */
static yg_protocol_result_t
dispatch_app_command(void *context, const yg_protocol_message_t *request, ProtocolResponse *reply)
{
    AppProtocol *adapter = context;
    MotorStateMachine *machine = &adapter->axis->state_machine;
    ProtocolCode code = PROTOCOL_RESULT_OK;
    uint16_t detail = 0U;

    /* 状态查询允许任意源节点读取，但只有主控节点可续期运动租约与上位机位置会话。 */
    if (request->message_type == PROTOCOL_GET_MOTOR_STATE)
    {
        if (request->payload_length > 1U)
        {
            code = PROTOCOL_RESULT_BAD_LENGTH;
        }
        else
        {
            bool motor_axis = request->payload_length == 1U &&
                              (request->payload[0] & PROTOCOL_MOTOR_AXIS_SELECTOR) != 0U;
            if (request->source_node == PROTOCOL_MASTER_ID)
            {
                MotorStateMachine_KeepHostPositionAlive(machine);
                if (machine->motion_lease_active)
                {
                    machine->motion_renewed_ms = BspSystem_TimeMs();
                }
            }
            write_feedback(adapter, PROTOCOL_RESULT_OK, 0U, motor_axis, reply);
            return YG_PROTOCOL_OK;
        }
    }
    else if (request->source_node != PROTOCOL_MASTER_ID)
    {
        code = PROTOCOL_RESULT_FORBIDDEN;
    }
    else
    {
        switch (request->message_type)
        {
        case PROTOCOL_START:
            code = handle_start(machine, request, &detail);
            break;
        case PROTOCOL_CONTROL:
            handle_control(adapter, request, reply);
            return YG_PROTOCOL_OK;
        case PROTOCOL_STOP:
            if (request->payload_length != 0U)
            {
                return YG_PROTOCOL_INVALID_FIELD;
            }
            MotorStateMachine_RequestStop(machine);
            if (!MotorStateMachine_ArePhasesDisabled(machine))
            {
                code = PROTOCOL_RESULT_ACCEPTED;
                detail = 1U;
            }
            break;
        case PROTOCOL_CLEAR_FAULT:
            if (request->payload_length != 0U)
            {
                return YG_PROTOCOL_INVALID_FIELD;
            }
            {
                MotorControlResult result = MotorStateMachine_RequestFaultClear(machine);
                code = result == MOTOR_CONTROL_ACCEPTED ? PROTOCOL_RESULT_OK : (ProtocolCode)result;
            }
            break;
        case PROTOCOL_READ_PARAMETER:
        case PROTOCOL_WRITE_PARAMETER:
        case PROTOCOL_SAVE_PARAMETER:
        case PROTOCOL_RESTORE_CONTROL_DEFAULTS:
            code = handle_parameter(adapter, request, reply);
            break;
        case PROTOCOL_CALIBRATION:
            handle_calibration(machine, request, reply);
            return YG_PROTOCOL_OK;
        case PROTOCOL_HARDWARE_CHECK:
            if (adapter->hardware_check.handle == NULL)
            {
                return YG_PROTOCOL_ROUTE_NOT_FOUND;
            }
            if (request->payload_length > 1U)
            {
                code = PROTOCOL_RESULT_BAD_LENGTH;
                break;
            }
            code = adapter->hardware_check.handle(
                adapter->hardware_check.context,
                request->payload_length == 1U ? request->payload[0] : 0U,
                reply);
            break;
        default:
            return YG_PROTOCOL_ROUTE_NOT_FOUND;
        }
    }
    if (reply->length == 0U)
    {
        Protocol_WriteResult(reply, code, detail);
    }
    return YG_PROTOCOL_OK;
}

void AppProtocol_Init(AppProtocol *adapter, ProtocolEndpoint *endpoint, MotorAxis *axis)
{
    adapter->axis = axis;
    adapter->endpoint = endpoint;
    endpoint->app_handler = dispatch_app_command;
    endpoint->app_context = adapter;
    endpoint->device_status.role = PROTOCOL_DEVICE_ROLE_APP;
}
