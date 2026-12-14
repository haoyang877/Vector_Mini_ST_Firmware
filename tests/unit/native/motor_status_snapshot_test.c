/* 验证精简临界区反馈快照、温度/输出鲜活检查与目标坐标读取。 */
#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app_protocol.h"
#include "bsp_system.h"
#include "control_math.h"
#include "motor_axis.h"
#include "motor_state_machine.h"

static MotorAxis s_axis;
static ProtocolEndpoint s_endpoint = {.node_id = 7U};
static AppProtocol s_adapter = {.axis = &s_axis, .endpoint = &s_endpoint};
static uint32_t s_now_ms;
static unsigned s_critical_depth;

uint32_t BspSystem_EnterCritical(void)
{
    return ++s_critical_depth;
}

void BspSystem_ExitCritical(uint32_t mask)
{
    assert(mask == s_critical_depth && s_critical_depth > 0U);
    --s_critical_depth;
}

uint32_t BspSystem_TimeMs(void)
{
    return s_now_ms;
}

/* REAL_FUNCTIONS */

int main(void)
{
    MotorStateMachine *sm = &s_axis.state_machine;
    sm->drive.motor = &s_axis.motor;
    sm->drive.foc = &s_axis.foc;
    sm->drive.rotor_encoder = &s_axis.rotor_encoder;
    sm->drive.output = &s_axis.output_feedback;
    sm->drive.motor_temperature = &s_axis.motor_temperature;
    sm->fast_samples_fresh = true;

    /* 验证五种状态映射与故障覆盖为 8。 */
    const uint8_t expected_state[] = {5U, 3U, 4U, 6U, 8U};
    for (unsigned i = 0U; i <= MOTOR_STATE_FAULT; ++i)
    {
        sm->state = (MotorState)i;
        s_axis.motor.control_mode = MOTOR_CONTROL_SPEED;
        s_axis.motor.fault_code = MOTOR_FAULT_NONE;
        ProtocolResponse reply;
        memset(&reply, 0, sizeof(reply));
        write_feedback(&s_adapter, PROTOCOL_RESULT_OK, 12U, true, &reply);
        assert(reply.length == 44U && s_critical_depth == 0U);
        assert(reply.data[40] == 7U && reply.data[41] == expected_state[i] && reply.data[42] == 2U);
    }

    /* 任何故障都应将线路状态编码为 FAULT (8) 并透传故障位。 */
    sm->state = MOTOR_STATE_RUNNING;
    s_axis.motor.fault_code = MOTOR_FAULT_CALIBRATION_OVERSPEED;
    ProtocolResponse reply;
    write_feedback(&s_adapter, PROTOCOL_RESULT_OK, 5U, true, &reply);
    assert(reply.data[41] == 8U);
    assert(YgProtocol_ReadU32Le(reply.data + 4U) == MOTOR_FAULT_CALIBRATION_OVERSPEED);

    /* 运行位置模式反馈与电机轴/输出轴坐标换算。 */
    s_axis.motor.fault_code = MOTOR_FAULT_NONE;
    s_axis.motor.control_mode = MOTOR_CONTROL_POSITION;
    s_axis.motor.position_reference_rad = 0.5f;
    s_axis.motor.speed_ramped_rad_s = 2.0f;
    s_axis.motor.iq_target_a = 1.25f;
    s_axis.foc.bus_voltage_filtered_v = 24.5f;
    s_axis.foc.bus_current_filtered_a = 0.75f;
    s_axis.foc.current_dq_a.q = 1.1f;
    s_axis.foc.voltage_dq_v.q = 3.2f;
    s_axis.foc.voltage_dq_v.d = -0.4f;
    s_axis.rotor_encoder.has_valid_sample = true;
    s_axis.rotor_encoder.mechanical_position_rad = 1.0f;
    s_axis.rotor_encoder.mechanical_velocity_continuous_rad_s = 1.5f;
    s_axis.motor_temperature =
        (MotorTemperatureTelemetry){.celsius = 28.0f, .sample_ms = UINT32_MAX - 20U, .valid = true};
    s_axis.output_feedback = (MotorOutputTelemetry){.tracked_position_rad = -1.0f,
                                                    .speed_rad_s = -0.375f,
                                                    .gear_ratio = 4.0f,
                                                    .sample_ms = UINT32_MAX,
                                                    .sample_counter = 1U,
                                                    .flags = 2U,
                                                    .direction = -1};
    s_now_ms = 9U;
    write_feedback(&s_adapter, PROTOCOL_RESULT_OK, 77U, true, &reply);
    assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_OK);
    assert(YgProtocol_ReadU16Le(reply.data + 2U) == 77U);
    assert((int32_t)YgProtocol_ReadU32Le(reply.data + 8U) == 500);
    assert((int32_t)YgProtocol_ReadU32Le(reply.data + 12U) == 1000);
    assert((int32_t)YgProtocol_ReadU32Le(reply.data + 16U) == 2000);
    assert((int32_t)YgProtocol_ReadU32Le(reply.data + 20U) == 1500);
    uint16_t valid = YgProtocol_ReadU16Le(reply.data + 24U);
    assert((valid & 0x0EFFU) == 0x0EFFU);
    assert((int16_t)YgProtocol_ReadU16Le(reply.data + 26U) == 2450);
    assert((int16_t)YgProtocol_ReadU16Le(reply.data + 34U) == 2800);
    assert((reply.data[43] & 2U) != 0U);

    /* 输出轴视角：pos_ref = -1 + (0.5 - 1.0) * (-1 / 4) = -0.875 rad。 */
    write_feedback(&s_adapter, PROTOCOL_RESULT_OK, 78U, false, &reply);
    assert((int32_t)YgProtocol_ReadU32Le(reply.data + 8U) == -875);
    assert((int32_t)YgProtocol_ReadU32Le(reply.data + 12U) == -1000);
    assert((int32_t)YgProtocol_ReadU32Le(reply.data + 16U) == -500);
    assert((int32_t)YgProtocol_ReadU32Le(reply.data + 20U) == -375);

    /* 直接输出坐标读取与时间戳超时失效。 */
    MotorOutputCoordinates coords;
    assert(MotorStateMachine_ReadOutputCoordinates(sm, &coords));
    assert(coords.motor_position_rad == 1.0f && coords.output_position_rad == -1.0f);
    assert(coords.gear_ratio == 4.0f && coords.direction == -1);
    sm->fast_samples_fresh = false;
    assert(!MotorStateMachine_ReadOutputCoordinates(sm, &coords));
    sm->fast_samples_fresh = true;

    /* 毫秒回绕后超时：输出超过 10ms、NTC 超过 30ms。 */
    ++s_now_ms;
    assert(!MotorStateMachine_ReadOutputCoordinates(sm, &coords));
    write_feedback(&s_adapter, PROTOCOL_RESULT_OK, 79U, true, &reply);
    assert((reply.data[43] & 2U) == 0U);
    assert((YgProtocol_ReadU16Le(reply.data + 24U) & (1U << 9U)) == 0U);

    /* 非鲜活快采样清零全部测量有效位。 */
    sm->fast_samples_fresh = false;
    write_feedback(&s_adapter, PROTOCOL_RESULT_OK, 80U, true, &reply);
    assert((YgProtocol_ReadU16Le(reply.data + 24U) & 0x0FFFU) == 0U);
    puts("PASS lean critical-section feedback snapshot and output-coordinate validity");
    return 0;
}
