/* 验证真实精简反馈编解码的定点舍入、溢出/NaN 有效位、输出轴/电机轴视角与母线电流。 */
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

static ProtocolEndpoint endpoint;
static AppProtocol adapter;
static MotorAxis axis;
static uint32_t s_now_ms;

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
    return true;
}
void MotorStateMachine_RequestStop(MotorStateMachine *m)
{
    (void)m;
}
MotorControlResult MotorStateMachine_RequestStart(MotorStateMachine *m, MotorControlMode mode)
{
    (void)m;
    (void)mode;
    return MOTOR_CONTROL_DENIED;
}
MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *m,
                                                        MotorCalibrationType type)
{
    (void)m;
    (void)type;
    return MOTOR_CONTROL_DENIED;
}
MotorControlResult MotorStateMachine_RequestHostPosition(MotorStateMachine *m)
{
    (void)m;
    return MOTOR_CONTROL_DENIED;
}
void MotorStateMachine_KeepHostPositionAlive(MotorStateMachine *m)
{
    (void)m;
}
MotorControlResult MotorStateMachine_RequestFaultClear(MotorStateMachine *m)
{
    (void)m;
    return MOTOR_CONTROL_DENIED;
}
MotorControlResult MotorStateMachine_SetTarget(MotorStateMachine *m, const MotorTarget *t)
{
    (void)m;
    (void)t;
    return MOTOR_CONTROL_ACCEPTED;
}
bool MotorStateMachine_ReadOutputCoordinates(const MotorStateMachine *m, MotorOutputCoordinates *c)
{
    (void)m;
    *c = (MotorOutputCoordinates){.motor_position_rad = axis.rotor_encoder.mechanical_position_rad,
                                  .output_position_rad = axis.output_feedback.tracked_position_rad,
                                  .gear_ratio = axis.output_feedback.gear_ratio,
                                  .direction = axis.output_feedback.direction};
    return (axis.output_feedback.flags & 2U) != 0U;
}
ParameterStatus MotorAxis_ReadParameter(MotorAxis *a, uint8_t id, uint8_t *vt, uint32_t *v)
{
    (void)a;
    (void)id;
    (void)vt;
    (void)v;
    return PARAMETER_UNSUPPORTED;
}
ParameterStatus MotorAxis_WriteParameter(MotorAxis *a, uint8_t id, uint8_t vt, uint32_t v)
{
    (void)a;
    (void)id;
    (void)vt;
    (void)v;
    return PARAMETER_UNSUPPORTED;
}
ParameterStatus MotorAxis_SaveParameters(MotorAxis *a)
{
    (void)a;
    return PARAMETER_UNSUPPORTED;
}
ParameterStatus MotorAxis_RestoreControlDefaults(MotorAxis *a)
{
    (void)a;
    return PARAMETER_UNSUPPORTED;
}
#if MOTOR_FIVE_PROTECTIONS_ENABLED
uint32_t MotorFault_GetProtectionBits(const MotorFaultRecovery *r)
{
    (void)r;
    return 0U;
}
#endif

static ProtocolResponse query_state(bool motor_axis)
{
    uint8_t sel = PROTOCOL_MOTOR_AXIS_SELECTOR;
    yg_protocol_message_t req = {.version = YG_PROTOCOL_VERSION,
                                 .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                 .source_node = PROTOCOL_MASTER_ID,
                                 .destination_node = 3U,
                                 .message_type = PROTOCOL_GET_MOTOR_STATE,
                                 .payload_length = motor_axis ? 1U : 0U,
                                 .payload = motor_axis ? &sel : NULL};
    ProtocolResponse rsp = {0};
    assert(endpoint.app_handler(endpoint.app_context, &req, &rsp) == YG_PROTOCOL_OK);
    assert(rsp.length == 44U);
    return rsp;
}

static void check_scaled_value(float value)
{
    axis.state_machine.fast_samples_fresh = true;
    axis.foc.bus_voltage_filtered_v = value;
    axis.output_feedback = (MotorOutputTelemetry){.tracked_position_rad = value,
                                                  .gear_ratio = 1.0f,
                                                  .direction = 1,
                                                  .sample_counter = 1U,
                                                  .flags = 2U};
    ProtocolResponse rsp = query_state(false);
    uint16_t valid = YgProtocol_ReadU16Le(rsp.data + 24U);
    float ps = value * 1000.0f;
    float vs = value * 100.0f;
    bool pos_ok = isfinite(ps) && fabsf(ps) < 2147483648.0f;
    bool v_ok = isfinite(vs) && fabsf(vs) < 32767.5f;
    assert(((valid & (1U << 1U)) != 0U) == pos_ok);
    assert(((valid & (1U << 4U)) != 0U) == v_ok);
    if (pos_ok)
    {
        assert((int32_t)YgProtocol_ReadU32Le(rsp.data + 12U) == (int32_t)llround((double)ps));
    }
    else
    {
        assert((int32_t)YgProtocol_ReadU32Le(rsp.data + 12U) == INT32_MIN);
    }
    if (v_ok)
    {
        assert((int16_t)YgProtocol_ReadU16Le(rsp.data + 26U) == (int16_t)llround((double)vs));
    }
    else
    {
        assert((int16_t)YgProtocol_ReadU16Le(rsp.data + 26U) == INT16_MIN);
    }
}

int main(void)
{
    memset(&axis, 0, sizeof(axis));
    axis.state_machine.drive.motor = &axis.motor;
    axis.state_machine.drive.foc = &axis.foc;
    axis.state_machine.drive.rotor_encoder = &axis.rotor_encoder;
    axis.state_machine.drive.output = &axis.output_feedback;
    axis.state_machine.drive.motor_temperature = &axis.motor_temperature;
    assert(Protocol_Init(&endpoint, 3U));
    AppProtocol_Init(&adapter, &endpoint, &axis);

    const float samples[] = {0.0f,
                             -0.0f,
                             0.001f,
                             -0.001f,
                             1.2345f,
                             -1.2345f,
                             327.67f,
                             -327.67f,
                             327.68f,
                             -327.68f,
                             1e6f,
                             -1e6f,
                             1e12f,
                             NAN,
                             INFINITY,
                             -INFINITY};
    for (unsigned i = 0U; i < sizeof(samples) / sizeof(samples[0]); ++i)
    {
        check_scaled_value(samples[i]);
    }

    /* 验证母线电流、温度与双视角（输出轴 / 电机轴）坐标一致性。 */
    axis.state_machine.state = MOTOR_STATE_RUNNING;
    axis.motor.control_mode = MOTOR_CONTROL_SPEED;
    axis.motor.speed_target_rad_s = 12.0f;
    axis.motor.iq_target_a = 1.5f;
    axis.foc.bus_voltage_filtered_v = 24.0f;
    axis.foc.bus_current_a = 0.8f;
    axis.foc.bus_current_filtered_a = 0.8f;
    axis.foc.current_dq_a.q = 1.45f;
    axis.foc.voltage_dq_v.q = 2.5f;
    axis.foc.voltage_dq_v.d = -0.1f;
    axis.rotor_encoder.has_valid_sample = true;
    axis.rotor_encoder.mechanical_position_rad = 4.0f;
    axis.rotor_encoder.mechanical_velocity_continuous_rad_s = 12.0f;
    axis.output_feedback = (MotorOutputTelemetry){.tracked_position_rad = -1.0f,
                                                  .speed_rad_s = -3.0f,
                                                  .gear_ratio = 4.0f,
                                                  .direction = -1,
                                                  .sample_counter = 1U,
                                                  .flags = 2U};
    axis.motor_temperature = (MotorTemperatureTelemetry){.celsius = 35.5f, .valid = true};

    ProtocolResponse out_rsp = query_state(false);
    assert((int32_t)YgProtocol_ReadU32Le(out_rsp.data + 12U) == -1000);
    assert((int32_t)YgProtocol_ReadU32Le(out_rsp.data + 16U) == -3000);
    assert((int32_t)YgProtocol_ReadU32Le(out_rsp.data + 20U) == -3000);
    assert((int16_t)YgProtocol_ReadU16Le(out_rsp.data + 28U) == 800);
    assert((int16_t)YgProtocol_ReadU16Le(out_rsp.data + 34U) == 3550);

    ProtocolResponse mot_rsp = query_state(true);
    assert((int32_t)YgProtocol_ReadU32Le(mot_rsp.data + 12U) == 4000);
    assert((int32_t)YgProtocol_ReadU32Le(mot_rsp.data + 16U) == 12000);
    assert((int32_t)YgProtocol_ReadU32Le(mot_rsp.data + 20U) == 12000);

#if MOTOR_FIVE_PROTECTIONS_ENABLED
    /* AT32 上母线瞬时电流为 NaN 时，反馈母线电流位必须清零。 */
    axis.foc.bus_current_a = NAN;
    ProtocolResponse nan_rsp = query_state(true);
    assert((YgProtocol_ReadU16Le(nan_rsp.data + 24U) & (1U << 5U)) == 0U);
#endif
    puts("PASS lean feedback bus current, rounding boundaries, motor/output coordinates");
    return 0;
}
