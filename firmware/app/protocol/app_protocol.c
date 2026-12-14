#include "app_protocol.h"
#include "bsp_system.h"
#include "control_math.h"
#include "motor_state_machine.h"
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/* 统一精简应用协议（v2 Lean）：直接编解码控制、反馈、KV 参数、标定与硬件自检命令。 */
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
        for (unsigned i = 0U; i < sizeof(s_wire_modes); ++i)
        {
            if (s_wire_modes[i] == wire_mode)
            {
                return (MotorControlMode)i;
            }
        }
    }
    return MOTOR_CONTROL_NONE;
}

static int32_t
encode_scaled(float value, float scale, int32_t max_val, uint16_t bit, uint16_t *valid)
{
    float s = value * scale;
    if (!isfinite(s) || fabsf(s) >= (max_val == INT32_MAX ? 2147483648.0f : (float)max_val + 0.5f))
    {
        return -max_val - 1;
    }
    *valid |= bit;
    return Math_RoundInt(s);
}

static void write_feedback(
    AppProtocol *adapter, ProtocolCode code, uint16_t seq, bool motor_axis, ProtocolResponse *reply)
{
    static const uint8_t s_states[] = {
        [MOTOR_STATE_SELF_TEST] = 3U,
        [MOTOR_STATE_IDLE] = 5U,
        [MOTOR_STATE_RUNNING] = 6U,
        [MOTOR_STATE_CALIBRATION] = 4U,
        [MOTOR_STATE_FAULT] = 8U,
    };
    static const uint8_t s_bits[7] = {4U, 5U, 6U, 7U, 9U, 10U, 11U};
    static const uint16_t s_scales[7] = {100U, 1000U, 1000U, 1000U, 100U, 1000U, 1000U};
    const MotorAxis *axis = adapter->axis;
    const MotorStateMachine *sm = &axis->state_machine;
    const MotorControlState *m = &axis->motor;
    const FocState *foc = &axis->foc;
    const EncoderState *enc = &axis->rotor_encoder;

    uint32_t mask = BspSystem_EnterCritical();
    uint32_t now_ms = BspSystem_TimeMs();
    MotorState state = sm->state;
    uint16_t mode = (uint16_t)m->control_mode;
    uint32_t fault = m->fault_code;
    bool fresh = sm->fast_samples_fresh;
    uint16_t warnings = 0U;
    uint32_t latched = 0U;
    bool ctrl_ok = true;
    float ibus = foc->bus_current_filtered_a;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    warnings = sm->outer_warnings;
    latched = MotorFault_GetProtectionBits(&sm->recovery);
    ctrl_ok = MotorStateMachine_ControlSampleIsFinite(foc);
    ibus = isfinite(foc->bus_current_a) ? foc->bus_current_filtered_a : NAN;
#endif
    bool enc_ok = Encoder_IsOnline(enc);
    bool active = state == MOTOR_STATE_RUNNING && mode != MOTOR_CONTROL_NONE;
    float pos = enc_ok ? enc->mechanical_position_rad : NAN;
    float vel = enc_ok ? enc->mechanical_velocity_continuous_rad_s : NAN;
    float pos_ref = (active && mode == MOTOR_CONTROL_POSITION) ? m->position_reference_rad : NAN;
    float spd_ref =
        active && (mode == MOTOR_CONTROL_POSITION || mode == MOTOR_CONTROL_SPEED)
            ? (mode == MOTOR_CONTROL_SPEED ? m->speed_target_rad_s : m->speed_ramped_rad_s)
            : NAN;
    float f16[7] = {foc->bus_voltage_filtered_v,
                    ibus,
                    NAN,
                    NAN,
                    MotorStateMachine_MotorTemperatureIsFresh(sm, now_ms)
                        ? axis->motor_temperature.celsius
                        : NAN,
                    NAN,
                    NAN};
    if (active && ctrl_ok)
    {
        if (mode != MOTOR_CONTROL_OPEN_VOLTAGE && mode != MOTOR_CONTROL_VQ)
        {
            f16[2] = m->iq_target_a;
        }
        f16[3] = foc->current_dq_a.q;
        f16[5] = foc->voltage_dq_v.q;
        f16[6] = foc->voltage_dq_v.d;
    }
    MotorOutputTelemetry out = axis->output_feedback;
    BspSystem_ExitCritical(mask);

    if (out.sample_counter == 0U || (uint32_t)(now_ms - out.sample_ms) > 10U)
    {
        out.flags &= (uint16_t)~3U;
    }
    if ((fault & ~PROTOCOL_FAULT_WIRE_MASK) != 0U || (fault & (fault - 1U)) != 0U)
    {
        fault = MOTOR_FAULT_UNKNOWN;
    }
    fault |= latched;
    uint16_t valid = (uint16_t)((warnings << 12U) & PROTOCOL_FEEDBACK_WARNING_MASK);

    float f32[4] = {NAN, NAN, NAN, NAN};
    if (fresh)
    {
        f32[0] = pos_ref;
        f32[1] = pos;
        f32[2] = spd_ref;
        f32[3] = vel;
        if (!motor_axis)
        {
            bool ok = (out.flags & 2U) != 0U && isfinite(out.tracked_position_rad) &&
                      out.gear_ratio >= 1.0f && (out.direction == 1 || out.direction == -1);
            float scale = ok ? (float)out.direction / out.gear_ratio : NAN;
            f32[1] = ok ? out.tracked_position_rad : NAN;
            f32[0] = f32[1] + (pos_ref - pos) * scale;
            f32[2] *= scale;
            f32[3] = ok ? out.speed_rad_s : NAN;
        }
    }

    uint8_t *p = reply->data;
    YgProtocol_WriteU16Le(p, (uint16_t)code);
    YgProtocol_WriteU16Le(p + 2U, seq);
    YgProtocol_WriteU32Le(p + 4U, fault);
    for (unsigned i = 0U; i < 4U; ++i)
    {
        YgProtocol_WriteU32Le(
            p + 8U + i * 4U,
            (uint32_t)encode_scaled(f32[i], 1000.0f, INT32_MAX, (uint16_t)(1U << i), &valid));
    }
    for (unsigned i = 0U; i < 7U; ++i)
    {
        YgProtocol_WriteU16Le(p + 26U + i * 2U,
                              (uint16_t)encode_scaled(fresh ? f16[i] : NAN,
                                                      (float)s_scales[i],
                                                      INT16_MAX,
                                                      (uint16_t)(1U << s_bits[i]),
                                                      &valid));
    }
    YgProtocol_WriteU16Le(p + 24U, valid);
    p[40] = adapter->endpoint->node_id;
    p[41] = fault != 0U ? 8U : ((unsigned)state < sizeof(s_states) ? s_states[state] : 8U);
    p[42] = mode < sizeof(s_wire_modes) ? s_wire_modes[mode] : 0U;
    p[43] = (uint8_t)out.flags;
    reply->length = 44U;
}

static void
handle_control(AppProtocol *adapter, const yg_protocol_message_t *req, ProtocolResponse *reply)
{
    ProtocolCode code = PROTOCOL_RESULT_BAD_LENGTH;
    MotorStateMachine *sm = &adapter->axis->state_machine;
    bool motor_axis = false;
    if (req->payload_length == PROTOCOL_CONTROL_SIZE)
    {
        const uint8_t *p = req->payload;
        MotorControlMode mode = decode_mode(p[0]);
        motor_axis = (p[1] & PROTOCOL_MOTOR_AXIS_SELECTOR) != 0U;
        if (mode == MOTOR_CONTROL_NONE)
        {
            code = PROTOCOL_RESULT_UNSUPPORTED;
        }
        else if (sm->motion_lease_active &&
                 (uint32_t)(BspSystem_TimeMs() - sm->motion_renewed_ms) >= PROTOCOL_MOTION_LEASE_MS)
        {
            code = PROTOCOL_RESULT_DENIED;
        }
        else
        {
            float v0 = (float)(int32_t)YgProtocol_ReadU32Le(p + 4U) * 0.001f;
            float v1 = (float)(int32_t)YgProtocol_ReadU32Le(p + 8U) * 0.001f;
            float v2 = (float)(int32_t)YgProtocol_ReadU32Le(p + 12U) * 0.001f;
            MotorTarget t = {.mode = (uint16_t)mode};
            code = PROTOCOL_RESULT_OK;
            if (mode == MOTOR_CONTROL_CURRENT)
            {
                t.iq_a = v0;
            }
            else if (mode == MOTOR_CONTROL_VQ)
            {
                t.vq_v = v0;
            }
            else if (mode == MOTOR_CONTROL_OPEN_VOLTAGE)
            {
                t.frequency_hz = v0;
                t.vq_v = v1;
                t.vd_v = v2;
            }
            else if (mode == MOTOR_CONTROL_OPEN_CURRENT)
            {
                t.frequency_hz = v0;
                t.iq_a = v1;
                t.id_a = v2;
            }
            else if (mode == MOTOR_CONTROL_SPEED && motor_axis)
            {
                t.speed_rad_s = v0;
            }
            else
            {
                MotorOutputCoordinates c;
                if (!MotorStateMachine_ReadOutputCoordinates(sm, &c) ||
                    !isfinite(c.output_position_rad) || !(c.gear_ratio >= 1.0f) ||
                    (c.direction != 1 && c.direction != -1))
                {
                    code = PROTOCOL_RESULT_DENIED;
                }
                else
                {
                    float scale = (float)c.direction * c.gear_ratio;
                    if (mode == MOTOR_CONTROL_POSITION)
                    {
                        t.position_rad =
                            c.motor_position_rad + (v0 - c.output_position_rad) * scale;
                    }
                    else
                    {
                        t.speed_rad_s = v0 * scale;
                    }
                }
            }
            if (code == PROTOCOL_RESULT_OK)
            {
                MotorControlResult res = MotorStateMachine_SetTarget(sm, &t);
                if (res == MOTOR_CONTROL_ACCEPTED)
                {
                    sm->motion_renewed_ms = BspSystem_TimeMs();
                }
                else
                {
                    code = (ProtocolCode)res;
                }
            }
        }
    }
    write_feedback(adapter, code, req->sequence, motor_axis, reply);
}

static ProtocolCode
handle_parameter(AppProtocol *adapter, const yg_protocol_message_t *req, ProtocolResponse *reply)
{
    uint8_t id = 0U, vtype = 0U;
    uint32_t val = 0U;
    ParameterStatus status;
    if (req->message_type == PROTOCOL_READ_PARAMETER)
    {
        if (req->payload_length != 1U && req->payload_length != 4U)
        {
            return PROTOCOL_RESULT_BAD_LENGTH;
        }
        id = req->payload[0];
        status = MotorAxis_ReadParameter(adapter->axis, id, &vtype, &val);
    }
    else if (req->message_type == PROTOCOL_WRITE_PARAMETER)
    {
        if (req->payload_length != 6U)
        {
            return PROTOCOL_RESULT_BAD_LENGTH;
        }
        id = req->payload[0];
        vtype = req->payload[1];
        val = YgProtocol_ReadU32Le(req->payload + 2U);
        status = MotorAxis_WriteParameter(adapter->axis, id, vtype, val);
        if (status == PARAMETER_OK)
        {
            (void)MotorAxis_ReadParameter(adapter->axis, id, &vtype, &val);
        }
    }
    else
    {
        if (req->payload_length != 0U)
        {
            return PROTOCOL_RESULT_BAD_LENGTH;
        }
        return (ProtocolCode)(req->message_type == PROTOCOL_SAVE_PARAMETER
                                  ? MotorAxis_SaveParameters(adapter->axis)
                                  : MotorAxis_RestoreControlDefaults(adapter->axis));
    }
    if (status == PARAMETER_OK)
    {
        Protocol_WriteResult(reply, PROTOCOL_RESULT_OK, 0U);
        reply->data[4] = id;
        reply->data[5] = vtype;
        YgProtocol_WriteU32Le(reply->data + 6U, val);
        reply->length = 10U;
    }
    return (ProtocolCode)status;
}

static yg_protocol_result_t
dispatch_app_command(void *context, const yg_protocol_message_t *req, ProtocolResponse *reply)
{
    AppProtocol *adapter = context;
    MotorStateMachine *sm = &adapter->axis->state_machine;
    ProtocolCode code = PROTOCOL_RESULT_OK;
    uint16_t detail = 0U;
    if (req->message_type == PROTOCOL_GET_MOTOR_STATE)
    {
        if (req->payload_length > 1U)
        {
            code = PROTOCOL_RESULT_BAD_LENGTH;
        }
        else
        {
            bool motor_axis =
                req->payload_length == 1U && (req->payload[0] & PROTOCOL_MOTOR_AXIS_SELECTOR) != 0U;
            if (req->source_node == PROTOCOL_MASTER_ID)
            {
                MotorStateMachine_KeepHostPositionAlive(sm);
                if (sm->motion_lease_active)
                {
                    sm->motion_renewed_ms = BspSystem_TimeMs();
                }
            }
            write_feedback(adapter, PROTOCOL_RESULT_OK, 0U, motor_axis, reply);
            return YG_PROTOCOL_OK;
        }
    }
    else if (req->source_node != PROTOCOL_MASTER_ID)
    {
        code = PROTOCOL_RESULT_FORBIDDEN;
    }
    else
    {
        switch (req->message_type)
        {
        case PROTOCOL_START:
        {
            if (req->payload_length != 2U && req->payload_length != 4U)
            {
                code = PROTOCOL_RESULT_BAD_LENGTH;
                break;
            }
            uint8_t flags = req->payload[1];
            MotorControlMode mode = decode_mode(req->payload[0]);
            if (mode == MOTOR_CONTROL_NONE)
            {
                code = PROTOCOL_RESULT_UNSUPPORTED;
                break;
            }
            if (flags != 0U &&
                (flags != PROTOCOL_START_HOST_POSITION_UNLIMITED || mode != MOTOR_CONTROL_POSITION))
            {
                code = PROTOCOL_RESULT_BAD_FIELD;
                break;
            }
            MotorControlResult res = flags == PROTOCOL_START_HOST_POSITION_UNLIMITED
                                         ? MotorStateMachine_RequestHostPosition(sm)
                                         : MotorStateMachine_RequestStart(sm, mode);
            if (res == MOTOR_CONTROL_ACCEPTED)
            {
                sm->motion_renewed_ms = BspSystem_TimeMs();
                BspSystem_MemoryBarrier();
                sm->motion_lease_active = true;
            }
            code = (ProtocolCode)res;
            detail = res == MOTOR_CONTROL_DENIED ? 0x0105U : 0U;
            break;
        }
        case PROTOCOL_CONTROL:
            handle_control(adapter, req, reply);
            return YG_PROTOCOL_OK;
        case PROTOCOL_STOP:
            if (req->payload_length != 0U)
            {
                return YG_PROTOCOL_INVALID_FIELD;
            }
            MotorStateMachine_RequestStop(sm);
            if (!MotorStateMachine_ArePhasesDisabled(sm))
            {
                code = PROTOCOL_RESULT_ACCEPTED;
                detail = 1U;
            }
            break;
        case PROTOCOL_CLEAR_FAULT:
            if (req->payload_length != 0U)
            {
                return YG_PROTOCOL_INVALID_FIELD;
            }
            {
                MotorControlResult res = MotorStateMachine_RequestFaultClear(sm);
                code = res == MOTOR_CONTROL_ACCEPTED ? PROTOCOL_RESULT_OK : (ProtocolCode)res;
            }
            break;
        case PROTOCOL_READ_PARAMETER:
        case PROTOCOL_WRITE_PARAMETER:
        case PROTOCOL_SAVE_PARAMETER:
        case PROTOCOL_RESTORE_CONTROL_DEFAULTS:
            code = handle_parameter(adapter, req, reply);
            break;
        case PROTOCOL_CALIBRATION:
        {
            static const uint8_t s_kinds[] = {
                [PROTOCOL_CALIB_KIND_ENCODER_LUT] = MOTOR_CALIBRATION_ENCODER_LINEARIZATION,
                [PROTOCOL_CALIB_KIND_ELECTRICAL_ZERO] = MOTOR_CALIBRATION_ELECTRICAL_ZERO,
                [PROTOCOL_CALIB_KIND_MECHANICAL_ZERO] = MOTOR_CALIBRATION_MECHANICAL_ZERO,
            };
            if (req->payload_length != 2U)
            {
                code = PROTOCOL_RESULT_BAD_LENGTH;
                break;
            }
            uint8_t op = req->payload[0], kind = req->payload[1];
            if (op == PROTOCOL_CALIB_OP_START)
            {
                MotorCalibrationType type = kind < sizeof(s_kinds)
                                                ? (MotorCalibrationType)s_kinds[kind]
                                                : MOTOR_CALIBRATION_NONE;
                code = type == MOTOR_CALIBRATION_NONE
                           ? PROTOCOL_RESULT_UNSUPPORTED
                           : (ProtocolCode)MotorStateMachine_RequestCalibration(sm, type);
            }
            else if (op == PROTOCOL_CALIB_OP_STOP)
            {
                MotorStateMachine_RequestStop(sm);
            }
            else if (op != PROTOCOL_CALIB_OP_QUERY)
            {
                code = PROTOCOL_RESULT_BAD_FIELD;
            }
            Protocol_WriteResult(reply, code, 0U);
            reply->data[4] = (uint8_t)sm->calibration_type;
            reply->data[5] = (uint8_t)sm->calibration_result;
            reply->data[6] = (sm->calibration_saved_epoch != 0U &&
                              sm->calibration_saved_epoch == sm->calibration_result_epoch)
                                 ? 1U
                                 : 0U;
            reply->data[7] = (uint8_t)(sm->calibration_failure != MOTOR_FAULT_NONE ? 1U : 0U);
            reply->length = 8U;
            return YG_PROTOCOL_OK;
        }
        case PROTOCOL_HARDWARE_CHECK:
            if (adapter->hardware_check.handle == NULL)
            {
                return YG_PROTOCOL_ROUTE_NOT_FOUND;
            }
            if (req->payload_length > 1U)
            {
                code = PROTOCOL_RESULT_BAD_LENGTH;
                break;
            }
            code = adapter->hardware_check.handle(adapter->hardware_check.context,
                                                  req->payload_length == 1U ? req->payload[0] : 0U,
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
