/* 生产实例不共享电机、协议或标定状态。设备回调在 A 尚未返回时进入 B 的同一入口。 */
#include "app.h"
#include "boot_hw.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "bsp_pwm.h"
#include "bsp_system.h"
#include "motor_axis_profile.h"
#include "yg_protocol_frame_codec.h"
#include "crc32.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

void BspSystem_Reset(void)
{
    assert(false && "instance test must not reset without an explicit configuration request");
}
static AppContext apps[2];
static uint32_t now_ms;
static uint32_t now_cycles;
static uint32_t sampled_rotor_angle;
static float sampled_voltage, sampled_bus_current, sampled_phase_current;
static float sampled_temperature = NAN;
static bool load_saved, write_fails;
static unsigned depth;
static bool nested;
static bool calibrating;

typedef struct
{
    unsigned reads, duty_writes, record_writes, disable_calls;
    uint8_t selected_phases;
    bool disabled;
    float duty[3];
    MotorAxisRecord saved;
} Device;
static Device devices[2];

static void publish(unsigned id)
{
    MotorCalibration_ProcessPublication(&apps[id].axis.calibration);
}
static BspResult initial_record(void *data)
{
#if BSP_BOARD == BSP_BOARD_AT32F456
    MotorConfiguration config = {0};
    assert(ParameterRecord_CreateAxis(3, 0.0f, 0.0f, 2.0f, &config));
    config.device.phase_a_offset_counts = config.device.phase_b_offset_counts =
        config.device.phase_c_offset_counts = 2048.0f;
    ParameterRecord_Upload(&((MotorAxisRecord *)data)->motor, &config);
    return BSP_OK;
#else
    (void)data;
    return BSP_NOT_READY;
#endif
}
static BspResult read_a(void *data, size_t length)
{
    assert(data == &apps[0].axis.calibration.storage.record && length == sizeof(MotorAxisRecord));
    ++devices[0].reads;
    if (nested)
    {
        App_Init(&apps[1]);
    }
    if (load_saved)
    {
        memcpy(data, &devices[0].saved, sizeof(MotorAxisRecord));
        return BSP_OK;
    }
    return initial_record(data);
}
static BspResult read_b(void *data, size_t length)
{
    assert(data == &apps[1].axis.calibration.storage.record && length == sizeof(MotorAxisRecord));
    ++devices[1].reads;
    return initial_record(data);
}
static void electrical_zero(unsigned id)
{
    MotorCalibration *cal = &apps[id].axis.calibration;
    MotorTaskResult result = EncoderCalibration_StepElecZero(&cal->session, &cal->drive);
    assert(result.result == MOTOR_TASK_RUNNING && result.error == MOTOR_FAULT_NONE);
}
static void record_duty(unsigned id, float a, float b, float c)
{
    assert(a >= 0.0f && a <= 1.0f && b >= 0.0f && b <= 1.0f && c >= 0.0f && c <= 1.0f);
    if (!calibrating)
    {
        assert(a == 0.5f && b == a && c == a);
    }
    devices[id].duty[0] = a;
    devices[id].duty[1] = b;
    devices[id].duty[2] = c;
    ++devices[id].duty_writes;
}
static void duty_a(float a, float b, float c)
{
    record_duty(0, a, b, c);
    if (nested)
    {
        if (calibrating)
        {
            electrical_zero(1);
        }
        else
        {
            MotorAxis_ControlFast(&apps[1].axis);
        }
    }
}
static void duty_b(float a, float b, float c)
{
    record_duty(1, a, b, c);
}
static BspResult store(unsigned id, const void *data, size_t length)
{
    assert(data == &apps[id].axis.calibration.storage.record && length == sizeof(MotorAxisRecord));
    assert(depth && devices[id].disabled);
    ++devices[id].record_writes;
    if (write_fails)
    {
        return BSP_IO_ERROR;
    }
    memcpy(&devices[id].saved, data, length);
    return BSP_OK;
}
static BspResult write_a(const void *data, size_t length)
{
    if (nested)
    {
        publish(1);
    }
    return store(0, data, length);
}
static BspResult write_b(const void *data, size_t length)
{
    return store(1, data, length);
}
static void off_a(void)
{
    ++devices[0].disable_calls;
    devices[0].selected_phases = 0U;
    devices[0].disabled = true;
}
static void off_b(void)
{
    ++devices[1].disable_calls;
    devices[1].selected_phases = 0U;
    devices[1].disabled = true;
}
static bool disabled_a(void)
{
    return devices[0].disabled;
}
static bool disabled_b(void)
{
    return devices[1].disabled;
}
static void unexpected_enable(void)
{
    assert(false);
}
static const MotorAxisHardware hardware[] = {
    {{unexpected_enable, off_a, disabled_a, duty_a, NULL}, read_a, write_a},
    {{unexpected_enable, off_b, disabled_b, duty_b, NULL}, read_b, write_b}};

/* 板级默认写入必须由本测试显式绑定的硬件接收。 */
void BspPwm_SetDuty(float a, float b, float c)
{
    (void)a;
    (void)b;
    (void)c;
    assert(false);
}
void BspPwm_Enable(void)
{
    assert(false);
}
void BspPwm_Disable(void)
{
    assert(false);
}
bool BspPwm_ArePhasesDisabled(void)
{
    assert(false);
    return false;
}
BspResult BspFlash_Read(void *data, size_t length)
{
    (void)data;
    (void)length;
    assert(false);
    return BSP_IO_ERROR;
}
BspResult BspFlash_Write(const void *data, size_t length)
{
    (void)data;
    (void)length;
    assert(false);
    return BSP_IO_ERROR;
}
uint32_t BspSystem_EnterCritical(void)
{
    return depth++;
}
void BspSystem_ExitCritical(uint32_t key)
{
    assert(depth == key + 1U);
    depth = key;
}
uint32_t BspSystem_EnterControlCritical(void)
{
    return BspSystem_EnterCritical();
}
void BspSystem_ExitControlCritical(uint32_t key)
{
    BspSystem_ExitCritical(key);
}
void BspSystem_MemoryBarrier(void)
{
}
bool BspAdc_ReadMotorTemperature(float *celsius)
{
    *celsius = sampled_temperature;
    return isfinite(*celsius);
}
uint32_t BspSystem_CycleCount(void)
{
    return now_cycles;
}
uint32_t BspSystem_TimeMs(void)
{
    return now_ms;
}
BspResult BspSystem_ReadUid(uint8_t uid[BSP_SYSTEM_UID_BYTES])
{
    memset(uid, 0, BSP_SYSTEM_UID_BYTES);
    return BSP_OK;
}
BspResult BspSystem_ReadIdentity(uint8_t data[BSP_SYSTEM_IDENTITY_BYTES])
{
    (void)data;
    return BSP_NOT_READY;
}
uint32_t BootHw_ImageCrc32(void)
{
    return 0U;
}
void BspEncoder_Begin(void)
{
}
uint32_t BspEncoder_ReadAngle(BspEncoderResolution resolution)
{
    assert(resolution == BSP_ENCODER_16BIT);
    return sampled_rotor_angle;
}
float BspAdc_ReadChannel(BspAdcChannel channel)
{
    if (channel == BSP_ADC_BUS_VOLTAGE)
    {
        return sampled_voltage;
    }
    if (channel == BSP_ADC_BUS_CURRENT)
    {
        return sampled_bus_current;
    }
    if (channel >= BSP_ADC_PHASE_CURRENT_A && channel <= BSP_ADC_PHASE_CURRENT_C)
    {
        return sampled_phase_current;
    }
    return 0;
}
float BspAdc_ReadRawChannel(BspAdcChannel channel)
{
    (void)channel;
    return 2048;
}
void BspAdc_SetBusCurrentOffset(float value)
{
    (void)value;
}
void BspAdc_SetPhaseOffsets(const float offsets[3])
{
    (void)offsets;
}

static void run(bool interleave)
{
    nested = interleave;
    memset(apps, 0, sizeof(apps));
    memset(devices, 0, sizeof(devices));
    for (unsigned id = 0; id < 2; id++)
    {
        devices[id].disabled = true;
        apps[id].axis.hardware = &hardware[id];
    }
    App_Init(&apps[0]);
    if (!nested)
    {
        App_Init(&apps[1]);
    }
    for (unsigned id = 0; id < 2; id++)
    {
        AppContext *app = &apps[id];
        App_Init(app);
        assert(devices[id].reads == 1 && app->communication_ready && app->endpoint.ready);
        assert(app->axis.state_machine.drive.motor == &app->axis.motor &&
               app->protocol.axis == &app->axis);
        assert(app->endpoint.rx_queue.storage == app->endpoint.rx_storage &&
               app->endpoint.app_context == &app->protocol);
        app->axis.configuration.device.node_id = (uint8_t)(id + 4);
        app->axis.configuration.application.axis_profile_valid = true;
        app->axis.current_offsets.complete = true;
        app->axis.fast_sample_valid = true;
        app->axis.state_machine.fast_samples_fresh = true;
        app->axis.foc.bus_voltage_v = app->axis.foc.bus_voltage_filtered_v = 28.0f;
        app->axis.foc.bus_current_a = 0.0f;
        app->axis.foc.phase_current_a = (ABCVect){0};
        app->axis.motor.fault_code = MOTOR_FAULT_NONE;
        app->axis.speed_pi.integral_output = (float)(id + 1);
    }
    MotorAxis_ControlFast(&apps[0].axis);
    if (!nested)
    {
        MotorAxis_ControlFast(&apps[1].axis);
    }
    for (unsigned id = 0; id < 2; id++)
    {
        MotorAxis *axis = &apps[id].axis;
        assert(axis->state_machine.fast_sample_ticks == 1 && devices[id].duty_writes == 1);
        assert(axis->speed_pi.integral_output == (float)(id + 1));
        axis->state_machine.state = MOTOR_STATE_CALIBRATION;
        axis->state_machine.calibration_type = MOTOR_CALIBRATION_MECHANICAL_ZERO;
        axis->state_machine.calibration_handoff = MOTOR_CALIBRATION_AWAITING_PUBLICATION;
    }
    /* 真正的零位算法与 FOC 在提交 PWM 的途中进入第二根轴的同一算法。 */
    calibrating = true;
    for (unsigned id = 0; id < 2; id++)
    {
        MotorAxis *axis = &apps[id].axis;
        axis->configuration.application.current_limit_a = 4.0f;
        axis->configuration.model.calibration_current_a = 2.0f;
        axis->foc.bus_voltage_v = axis->foc.bus_voltage_filtered_v = 24.0f;
        axis->foc.phase_current_a = (ABCVect){0};
        axis->calibration.session.zero.ticks = 100U * id;
    }
    electrical_zero(0);
    if (!nested)
    {
        electrical_zero(1);
    }
    calibrating = false;
    for (unsigned id = 0; id < 2; id++)
    {
        assert(apps[id].axis.calibration.session.zero.ticks == 100U * id + 1);
        assert(devices[id].duty_writes == 2);
    }
    publish(0);
    if (!nested)
    {
        publish(1);
    }
    for (unsigned id = 0; id < 2; id++)
    {
        MotorAxis *axis = &apps[id].axis;
        assert(devices[id].record_writes == 1 &&
               axis->state_machine.calibration_handoff == MOTOR_CALIBRATION_AWAITING_COMPLETION);
        assert(devices[id].saved.motor.record_crc32 ==
               ParameterRecord_RecordCrc(&devices[id].saved.motor));
    }
    assert(memcmp(&devices[0].saved, &devices[1].saved, sizeof(MotorAxisRecord)) != 0);
    assert(depth == 0);
}

static yg_protocol_result_t call_app(AppContext *app,
                                     uint8_t source_node,
                                     uint16_t type,
                                     const uint8_t *payload,
                                     size_t length,
                                     ProtocolResponse *reply)
{
    memset(reply, 0, sizeof(*reply));
    yg_protocol_message_t req = {.version = YG_PROTOCOL_VERSION,
                                 .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                 .source_node = source_node,
                                 .destination_node = app->endpoint.node_id,
                                 .message_type = type,
                                 .sequence = 1U,
                                 .payload_length = (uint32_t)length,
                                 .payload = payload};
    return app->endpoint.app_handler(app->endpoint.app_context, &req, reply);
}

static void stop_between_snapshot_and_commit(void)
{
    MotorAxis *axis = &apps[0].axis;
    MotorAxis *other = &apps[1].axis;
    axis->state_machine.state = MOTOR_STATE_RUNNING;
    axis->state_machine.calibration_type = MOTOR_CALIBRATION_NONE;
    axis->motor.control_mode = MOTOR_CONTROL_SPEED;
    uint32_t outer_epoch = 0U;
    assert(MotorStateMachine_BeginOuterTick(&axis->state_machine, &outer_epoch));
    axis->motor.iq_target_a = 31.0f;
    axis->speed_pi.integral_output = 19.0f;
    MotorStateMachine_FinishOuterTick(&other->state_machine, true, outer_epoch);
    assert(other->motor.iq_target_a != 31.0f && other->speed_pi.integral_output == 2.0f);
    ProtocolResponse reply = {0};
    devices[0].disabled = false;
    assert(call_app(&apps[0], PROTOCOL_MASTER_ID, PROTOCOL_STOP, NULL, 0U, &reply) ==
           YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_ACCEPTED &&
           YgProtocol_ReadU16Le(reply.data + 2U) == 1U && axis->state_machine.stop_pending);
    assert(!other->state_machine.stop_pending);
    MotorStateMachine_FinishOuterTick(&axis->state_machine, true, outer_epoch);
    assert(devices[0].disabled && axis->motor.iq_target_a == 0.0f &&
           axis->speed_pi.integral_output == 0.0f);
    assert(axis->state_machine.phase_enable_epoch == 0 && axis->state_machine.epoch != outer_epoch);
    assert(call_app(&apps[0], PROTOCOL_MASTER_ID, PROTOCOL_STOP, NULL, 0U, &reply) ==
           YG_PROTOCOL_OK);
    assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_OK &&
           YgProtocol_ReadU16Le(reply.data + 2U) == 0U);
    BspCanFrame frame = {.identifier = 17};
    assert(Protocol_QueueReceivedFrame(&apps[0].endpoint, &frame));
    assert(queue_count(&apps[0].endpoint.rx_queue) == 1 &&
           queue_count(&apps[1].endpoint.rx_queue) == 0);
}
static void motion_permission_expires(void)
{
    MotorStateMachine *machine = &apps[0].axis.state_machine;
    const MotorControlMode modes[] = {MOTOR_CONTROL_CURRENT,
                                      MOTOR_CONTROL_SPEED,
                                      MOTOR_CONTROL_POSITION,
                                      MOTOR_CONTROL_VQ,
                                      MOTOR_CONTROL_OPEN_VOLTAGE,
                                      MOTOR_CONTROL_OPEN_CURRENT};
    for (unsigned i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i)
    {
        machine->state = MOTOR_STATE_RUNNING;
        machine->drive.motor->control_mode = modes[i];
        machine->drive.motor->fault_code = MOTOR_FAULT_NONE;
        machine->motion_lease_active = true;
        machine->motion_renewed_ms = now_ms = UINT32_MAX - 200U;
        machine->stop_pending = false;
        machine->fast_samples_fresh = true;
        devices[0].disabled = false;
        ProtocolResponse reply = {0};
        now_ms += 10U;
        assert(call_app(&apps[0], PROTOCOL_MASTER_ID, PROTOCOL_GET_MOTOR_STATE, NULL, 0U, &reply) ==
               YG_PROTOCOL_OK);
        assert(YgProtocol_ReadU16Le(reply.data) == PROTOCOL_RESULT_OK &&
               machine->motion_renewed_ms == now_ms);
        uint32_t last_renewed = machine->motion_renewed_ms;
        now_ms += 100U;
        /* 非主控节点查询状态不续期运动租约。 */
        assert(call_app(&apps[0], 9U, PROTOCOL_GET_MOTOR_STATE, NULL, 0U, &reply) ==
               YG_PROTOCOL_OK);
        assert(machine->motion_renewed_ms == last_renewed);
        now_ms += 400U;
        MotorStateMachine_SupervisorTick(machine);
        assert(!machine->motion_lease_active && devices[0].disabled);
        assert(machine->drive.motor->control_mode == MOTOR_CONTROL_NONE);
        assert(machine->drive.motor->fault_code == MOTOR_FAULT_CAN_DISCONNECTED);
        assert(!apps[1].axis.state_machine.motion_lease_active);
    }
}
static void parameter_and_output_services(void)
{
    MotorAxis *axis = &apps[0].axis;
    nested = false;
    devices[0].disabled = true;
    axis->state_machine.state = MOTOR_STATE_IDLE;
    axis->state_machine.stop_pending = false;
    axis->state_machine.start_pending = false;
    axis->state_machine.starts_locked = false;
    axis->state_machine.calibration_type = MOTOR_CALIBRATION_NONE;
    axis->state_machine.calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
    axis->motor.fault_code = MOTOR_FAULT_NONE;
    axis->motor.control_mode = MOTOR_CONTROL_NONE;
#if BSP_BOARD == BSP_BOARD_STM32G4
    assert(MotorAxisProfile_CreateJoint(&axis->configuration.application.axis_profile,
                                        MOTOR_JOINT_ROLL,
                                        MOTOR_JOINT_CONFIG_REVISION,
                                        -1.0f,
                                        1.0f,
                                        2.0f));
    axis->configuration.application.axis_profile_valid = true;
    axis->configuration.application.speed_ceiling_rad_s = 2.0f;
#endif
    axis->configuration.device.phase_a_offset_counts = 2048.0f;
    axis->configuration.device.phase_b_offset_counts = 2048.0f;
    axis->configuration.device.phase_c_offset_counts = 2048.0f;
#if BSP_BOARD == BSP_BOARD_AT32F456
    axis->configuration.device.node_id = 3U;
#endif
    axis->configuration.configuration_confirmed = true;
    assert(MotorAxis_WriteParameter(axis, 1U, PARAMETER_VALUE_I32, 1000U) == PARAMETER_OK);
    assert(MotorAxis_WriteParameter(axis, 1U, PARAMETER_VALUE_I32, 0U) == PARAMETER_OUT_OF_RANGE);
    assert(MotorAxis_WriteParameter(axis, 16U, PARAMETER_VALUE_I32, 500000U) == PARAMETER_OK);
    assert(axis->speed_pi.proportional_gain == 0.5f);
    unsigned writes = devices[0].record_writes;
    assert(MotorAxis_SaveParameters(axis) == PARAMETER_OK);
    assert(devices[0].record_writes == writes + 1U);
    load_saved = true;
    uint8_t vtype = 0U;
    uint32_t raw = 0U;
    assert(MotorAxis_ReadParameter(axis, 16U, &vtype, &raw) == PARAMETER_OK);
    assert(vtype == PARAMETER_VALUE_I32 && raw == 500000U);
    write_fails = true;
    assert(MotorAxis_SaveParameters(axis) == PARAMETER_FAILED);
    assert(devices[0].disabled && !axis->state_machine.parameters_updating);
    write_fails = false;
    axis->state_machine.state = MOTOR_STATE_RUNNING;
    assert(MotorAxis_SaveParameters(axis) == PARAMETER_DENIED);
    axis->state_machine.state = MOTOR_STATE_IDLE;
    axis->output_feedback = (MotorOutputTelemetry){.hall_position_rad = 1.25f,
                                                   .tracked_position_rad = -2.5f,
                                                   .speed_rad_s = -1.0f,
                                                   .zero_rad = 0.125f,
                                                   .gear_ratio = 8.0f,
                                                   .sample_ms = now_ms,
                                                   .sample_counter = 123U,
                                                   .flags = 31U,
                                                   .direction = -1};
    axis->state_machine.fast_samples_fresh = true;
    axis->rotor_encoder.has_valid_sample = true;
    /* ADC 已有更新时，CAN 仍发送与输出位置同一外环样本的速度。 */
    axis->rotor_encoder.mechanical_velocity_continuous_rad_s = 16.0f;
    ProtocolResponse reply = {0};
    assert(call_app(&apps[0], PROTOCOL_MASTER_ID, PROTOCOL_GET_MOTOR_STATE, NULL, 0U, &reply) ==
           YG_PROTOCOL_OK);
    assert(reply.length == 44U && reply.data[43] == 31U);
    assert((int32_t)YgProtocol_ReadU32Le(reply.data + 12U) == -2500 &&
           (int32_t)YgProtocol_ReadU32Le(reply.data + 20U) == -1000);
    now_ms += 11U;
    assert(call_app(&apps[0], PROTOCOL_MASTER_ID, PROTOCOL_GET_MOTOR_STATE, NULL, 0U, &reply) ==
           YG_PROTOCOL_OK);
    assert((reply.data[43] & 3U) == 0U);
    assert((YgProtocol_ReadU16Le(reply.data + 24U) & 15U) == 0U &&
           (int32_t)YgProtocol_ReadU32Le(reply.data + 20U) == INT32_MIN);
    axis->motor_temperature = (MotorTemperatureTelemetry){25.0f, now_ms, true};
    assert(call_app(&apps[0], PROTOCOL_MASTER_ID, PROTOCOL_GET_MOTOR_STATE, NULL, 0U, &reply) ==
           YG_PROTOCOL_OK);
    assert((int16_t)YgProtocol_ReadU16Le(reply.data + 34U) == 2500 &&
           (YgProtocol_ReadU16Le(reply.data + 24U) & (1U << 9)) != 0U);
    now_ms += 31U;
    assert(call_app(&apps[0], PROTOCOL_MASTER_ID, PROTOCOL_GET_MOTOR_STATE, NULL, 0U, &reply) ==
           YG_PROTOCOL_OK);
    assert((YgProtocol_ReadU16Le(reply.data + 24U) & (1U << 9)) == 0U &&
           (int16_t)YgProtocol_ReadU16Le(reply.data + 34U) == INT16_MIN);
    MotorAxisProfile before_restore_profile = axis->configuration.application.axis_profile;
    assert(MotorAxis_RestoreControlDefaults(axis) == PARAMETER_OK);
    assert(ParameterValue_ConfigurationValid(&axis->configuration));
    assert(memcmp(&before_restore_profile,
                  &axis->configuration.application.axis_profile,
                  sizeof(before_restore_profile)) == 0);
    assert(MotorAxis_WriteParameter(
               axis, 3U, PARAMETER_VALUE_U32, axis->configuration.device.node_id) ==
           PARAMETER_DENIED);
    uint32_t rate_val = (1000UL << 16U) | 3000U;
#if BSP_BOARD == BSP_BOARD_AT32F456
    axis->state_machine.state = MOTOR_STATE_RUNNING;
    assert(MotorAxis_WriteParameter(axis, 0x71U, PARAMETER_VALUE_U32, rate_val) ==
           PARAMETER_DENIED);
    axis->state_machine.state = MOTOR_STATE_IDLE;
    assert(MotorAxis_WriteParameter(axis, 0x71U, PARAMETER_VALUE_U32, rate_val) == PARAMETER_OK);
    assert(MotorAxis_ReadParameter(axis, 0x71U, &vtype, &raw) == PARAMETER_OK);
    assert(raw == rate_val);
    assert(MotorAxis_SaveParameters(axis) == PARAMETER_OK);
#else
    assert(MotorAxis_WriteParameter(axis, 0x71U, PARAMETER_VALUE_U32, rate_val) ==
           PARAMETER_UNSUPPORTED);
#endif
    puts("PASS parameter limits, real save/failure/reload, output/NTC freshness");
}

static void test_maintenance_storage_exclusion(void)
{
    MotorAxis *axis = &apps[0].axis;
    axis->state_machine.maintenance_capture = true;
    memset(&axis->calibration.storage, 0x5a, sizeof(axis->calibration.storage));
    assert(MotorAxis_WriteParameter(axis, 16U, PARAMETER_VALUE_I32, 500000U) == PARAMETER_DENIED);
    assert(MotorAxis_SaveParameters(axis) == PARAMETER_DENIED);
    assert(MotorAxis_RestoreControlDefaults(axis) == PARAMETER_DENIED);
    const uint8_t *storage = (const uint8_t *)&axis->calibration.storage;
    for (unsigned i = 0; i < sizeof(axis->calibration.storage); ++i)
    {
        assert(storage[i] == 0x5a);
    }
    axis->state_machine.maintenance_capture = false;
}

/* 真实快拍、发布、Flash记录和重载均不得改写电机原点。 */
static void output_mechanical_zero(void)
{
    nested = false;
    write_fails = false;
    MotorAxis *axis = &apps[0].axis;
    MotorStateMachine *machine = &axis->state_machine;
    machine->state = MOTOR_STATE_CALIBRATION;
    machine->calibration_type = MOTOR_CALIBRATION_MECHANICAL_ZERO;
    machine->calibration_handoff = MOTOR_CALIBRATION_NO_HANDOFF;
    machine->stop_pending = false;
    machine->start_pending = false;
    axis->motor.fault_code = MOTOR_FAULT_NONE;
    devices[0].disabled = true;
    axis->rotor_encoder.has_valid_sample = true;
    axis->rotor_encoder.linearized_q15 = 8192U;
    axis->rotor_encoder.mechanical_velocity_continuous_rad_s = 0.0f;
    axis->rotor_encoder.mechanical_velocity_rad_s = 0.0f;
    axis->rotor_encoder.zero_requested = false;
    axis->configuration.device.encoder.mechanical_zero_q15 = 1234U;
    uint16_t flags = axis->configuration.device.encoder.calib_flag;
    OutputEncoder_Init(&axis->output_encoder, 8.0f);
    axis->output_encoder.params.status = OUTPUT_ENCODER_CAL_OK;
    axis->output_encoder.params.direction = -1;
    OutputEncoder_Locate(&axis->output_encoder, 8192U, 1.0f);
    float expected_zero = axis->output_encoder.position_rad;
    assert(MotorCalibration_StepFast(&axis->calibration).result == MOTOR_TASK_COMPLETED);
    assert(axis->configuration.device.encoder.mechanical_zero_q15 == 1234U &&
           axis->configuration.device.encoder.calib_flag == flags &&
           !axis->rotor_encoder.zero_requested);
    machine->calibration_handoff = MOTOR_CALIBRATION_AWAITING_PUBLICATION;
    publish(0);
    assert(axis->motor.fault_code == MOTOR_FAULT_NONE && axis->output_encoder.position_rad == 0.0f);
    assert(axis->output_encoder.params.zero_rad == expected_zero);
    assert(devices[0].saved.motor.encoder_mechanical_zero_q15 == 1234U);
    OutputEncoder restored;
    LinearHall hall;
    OutputEncoder_Init(&restored, 8.0f);
    LinearHall_Init(&hall);
    assert(ParameterRecord_RestoreOutputEncoder(&devices[0].saved, &restored, &hall));
    OutputEncoder_Locate(&restored, 8192U, 1.0f);
    assert(restored.position_rad == 0.0f && restored.params.zero_rad == expected_zero);
    axis->output_encoder.ready = false;
    assert(MotorCalibration_StepFast(&axis->calibration).result == MOTOR_TASK_FAILED);
}

/* 经实际 CAN 编解码、参数分发和轴维护写入口进行精简参数读写回环。 */
static uint32_t exchange_ramp_parameter(ProtocolEndpoint *host,
                                        ProtocolEndpoint *drive,
                                        uint16_t type,
                                        uint8_t id,
                                        uint32_t value,
                                        ProtocolCode expected)
{
    uint8_t payload[6] = {id};
    bool write = type == PROTOCOL_WRITE_PARAMETER;
    if (write)
    {
        payload[1] = PARAMETER_VALUE_I32;
        YgProtocol_WriteU32Le(payload + 2, value);
    }
    yg_protocol_message_t request = {.version = YG_PROTOCOL_VERSION,
                                     .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     .source_node = host->node_id,
                                     .destination_node = drive->node_id,
                                     .message_type = type,
                                     .sequence = (uint16_t)(++now_ms),
                                     .payload_length = write ? 6U : 1U,
                                     .payload = payload};
    assert(Protocol_QueueMessage(host, &request, 3U) == YG_PROTOCOL_OK);
    BspCanFrame frame;
    assert(queue_pop(&host->tx_queue, &frame) && Protocol_QueueReceivedFrame(drive, &frame));
    Protocol_Process(drive, now_ms);
    assert(queue_pop(&drive->tx_queue, &frame));
    yg_protocol_message_t reply;
    size_t length =
        YG_PROTOCOL_HEADER_SIZE + YgProtocol_ReadU32Le(frame.data + 10U) + YG_PROTOCOL_TRAILER_SIZE;
    assert(length <= frame.length &&
           yg_protocol_frame_decode(frame.data, length, &reply) == YG_PROTOCOL_OK);
    assert(reply.source_node == drive->node_id && reply.destination_node == host->node_id &&
           reply.message_type == type && reply.sequence == request.sequence);
    if (YgProtocol_ReadU16Le(reply.payload) != expected)
    {
        fprintf(stderr,
                "node %u type %u parameter %u value %u: result %u, expected %u\n",
                drive->node_id,
                type,
                id,
                value,
                YgProtocol_ReadU16Le(reply.payload),
                expected);
    }
    assert(YgProtocol_ReadU16Le(reply.payload) == expected);
    if (expected != PROTOCOL_RESULT_OK)
    {
        assert(reply.payload_length == 4U);
        return 0U;
    }
    assert(reply.payload_length == 10U && reply.payload[4] == id &&
           reply.payload[5] == PARAMETER_VALUE_I32);
    return YgProtocol_ReadU32Le(reply.payload + 6U);
}

static void test_ramp_parameter_roundtrip(void)
{
    ProtocolEndpoint host = {0};
    assert(Protocol_Init(&host, 2U));
    MotorAxis *axis = &apps[0].axis;
    nested = false;
    load_saved = false;
    memset(&apps[0], 0, sizeof(apps[0]));
    axis->hardware = &hardware[0];
    devices[0].disabled = true;
    App_Init(&apps[0]);
    axis->state_machine.state = MOTOR_STATE_IDLE;
    axis->motor.fault_code = MOTOR_FAULT_NONE;
    const unsigned writes = devices[0].record_writes;
    const MotorAxisRecord saved = devices[0].saved;
    /* 左轮、右轮、Roll、Pitch、Yaw、Lift 的产品上限，以 mrad/s² 表示。 */
    const uint32_t wire_limits[] = {20000U, 20000U, 3142U, 83776U, 83776U, 83776U};
    for (unsigned node = 3U; node <= 8U; ++node)
    {
        bool lift = node == 8U;
        assert(ParameterRecord_CreateAxis(
            node, lift ? -1.0f : 0.0f, lift ? 1.0f : 0.0f, 1.0f, &axis->configuration));
        ProtocolEndpoint drive = {0};
        AppProtocol drive_proto = {0};
        assert(Protocol_Init(&drive, node) && Protocol_Start(&drive));
        AppProtocol_Init(&drive_proto, &drive, axis);
        const uint32_t limit = wire_limits[node - 3U];
        const MotorApplicationConfig *app = &axis->configuration.application;
        const uint8_t ids[] = {19U, 20U, 24U, 25U};
        const float *values[] = {&app->speed_acceleration_rad_s2,
                                 &app->speed_deceleration_rad_s2,
                                 &app->position_acceleration_rad_s2,
                                 &app->position_deceleration_rad_s2};
        for (unsigned i = 0; i < sizeof(ids); ++i)
        {
            uint8_t id = ids[i];
            const float ceiling = *values[i];
            uint32_t original = exchange_ramp_parameter(
                &host, &drive, PROTOCOL_READ_PARAMETER, id, 0, PROTOCOL_RESULT_OK);
            assert(original == limit);
            assert(
                exchange_ramp_parameter(
                    &host, &drive, PROTOCOL_WRITE_PARAMETER, id, limit - 1U, PROTOCOL_RESULT_OK) ==
                limit - 1U);
            assert(*values[i] < ceiling);
            assert(exchange_ramp_parameter(
                       &host, &drive, PROTOCOL_READ_PARAMETER, id, 0, PROTOCOL_RESULT_OK) ==
                   limit - 1U);
            assert(exchange_ramp_parameter(
                       &host, &drive, PROTOCOL_WRITE_PARAMETER, id, original, PROTOCOL_RESULT_OK) ==
                   original);
            assert(*values[i] == ceiling);
            assert(exchange_ramp_parameter(
                       &host, &drive, PROTOCOL_READ_PARAMETER, id, 0, PROTOCOL_RESULT_OK) ==
                   original);
            (void)exchange_ramp_parameter(&host,
                                          &drive,
                                          PROTOCOL_WRITE_PARAMETER,
                                          id,
                                          limit + 1U,
                                          PROTOCOL_RESULT_OUT_OF_RANGE);
            assert(exchange_ramp_parameter(
                       &host, &drive, PROTOCOL_READ_PARAMETER, id, 0, PROTOCOL_RESULT_OK) ==
                   original);
            assert(*values[i] == ceiling);
        }
    }
    assert(devices[0].record_writes == writes && !memcmp(&saved, &devices[0].saved, sizeof(saved)));
    puts("PASS Type120/121 ramp limit round trips for nodes 3-8 without Flash writes");
}

#if MOTOR_FIVE_PROTECTIONS_ENABLED
/* 使用真实轴采样、保护、控制入口，只有外设值和时钟由夹具提供。 */
static void sample_protection_axis(MotorAxis *axis)
{
    now_cycles += 9000U;
    MotorAxis_SampleFast(axis);
    MotorAxis_ControlFast(axis);
}

static MotorAxis *start_protection_fixture(const MotorAxisHardware *fixture_hardware)
{
    nested = false;
    load_saved = false;
    memset(&apps[0], 0, sizeof(apps[0]));
    memset(&devices[0], 0, sizeof(devices[0]));
    now_ms = now_cycles = 0U;
    sampled_rotor_angle = 0U;
    sampled_voltage = 28.0f;
    sampled_bus_current = sampled_phase_current = 0.0f;
    sampled_temperature = 25.0f;
    devices[0].disabled = true;
    apps[0].axis.hardware = fixture_hardware;
    App_Init(&apps[0]);
    return &apps[0].axis;
}

static void test_axis_protection_entry_points(void)
{
    MotorAxis *axis = start_protection_fixture(&hardware[0]);
    sampled_voltage = 39.0f;
    /* 上电过压先锁存，实际关相后仍完成本次校零。 */
    for (unsigned i = 0; i < CURRENT_OFFSET_SAMPLE_COUNT; ++i)
    {
        sample_protection_axis(axis);
        if (i % 10U == 0U)
        {
            now_ms = now_cycles / 180000U;
            MotorAxis_SupervisorTick(axis);
        }
    }
    assert(axis->current_offsets.complete && axis->motor.fault_code == MOTOR_FAULT_OVERVOLTAGE);
    assert(axis->state_machine.state == MOTOR_STATE_FAULT && devices[0].disable_calls > 0U);
    sampled_voltage = 28.0f;
    for (unsigned i = 0U; i < 2200U; ++i)
    {
        sample_protection_axis(axis);
    }
    now_ms = now_cycles / 180000U;
    axis->state_machine.supervisor_ticks = 0U;
    MotorAxis_SupervisorTick(axis);
    assert(MotorStateMachine_RequestFaultClear(&axis->state_machine) == MOTOR_CONTROL_ACCEPTED);

    axis->configuration.configuration_confirmed = true;
    axis->configuration.application.current_limit_a = 4.0f;
    axis->motor.control_mode = MOTOR_CONTROL_OPEN_VOLTAGE;
    axis->state_machine.state = MOTOR_STATE_RUNNING;
    devices[0].disabled = false;
    calibrating = true;
    sample_protection_axis(axis);
    MotorAxis_SupervisorTick(axis);
    unsigned writes = devices[0].duty_writes;
    unsigned disables = devices[0].disable_calls;
    for (unsigned i = 0U; i < 7U; ++i)
    {
        now_cycles += AT32_CORE_HZ / SUPERVISOR_FREQ;
        now_ms = now_cycles / (AT32_CORE_HZ / 1000U);
        MotorAxis_SupervisorTick(axis);
        assert(!axis->state_machine.fast_samples_fresh && axis->state_machine.outer_warnings == 0U);
        assert(axis->motor.fault_code == MOTOR_FAULT_NONE &&
               MotorFault_GetProtectionBits(&axis->state_machine.recovery) == 0U);
        assert(axis->state_machine.state == MOTOR_STATE_RUNNING && !devices[0].disabled);
        assert(devices[0].disable_calls == disables && devices[0].duty_writes == writes);
    }
    sample_protection_axis(axis);
    MotorAxis_SupervisorTick(axis);
    assert(axis->state_machine.fast_samples_fresh && devices[0].duty_writes == writes + 1U);

    sampled_temperature = NAN;
    for (unsigned supervisor_tick = 0U; supervisor_tick < 100U; ++supervisor_tick)
    {
        for (unsigned fast_tick = 0U; fast_tick < SUPERVISOR_DIVIDER; ++fast_tick)
        {
            sample_protection_axis(axis);
        }
        now_ms = now_cycles / (AT32_CORE_HZ / 1000U);
        MotorAxis_SupervisorTick(axis);
        assert(axis->motor.fault_code == MOTOR_FAULT_NONE && !devices[0].disabled);
    }
    assert(!MotorStateMachine_MotorTemperatureIsFresh(&axis->state_machine, now_ms));
    assert(axis->state_machine.outer_warnings == 0U &&
           MotorFault_GetProtectionBits(&axis->state_machine.recovery) == 0U);
    assert(axis->state_machine.state == MOTOR_STATE_RUNNING &&
           devices[0].disable_calls == disables);

    sampled_temperature = 25.0f;
    axis->state_machine.supervisor_ticks = 0U;
    MotorAxis_SupervisorTick(axis);
    writes = devices[0].duty_writes;

    FluxObserverState observer = axis->observer;
    PiController d_pi = axis->foc.id_pi;
    sampled_phase_current = NAN;
    sample_protection_axis(axis);
    assert(devices[0].duty_writes == writes && axis->motor.fault_code == MOTOR_FAULT_NONE);
    assert(!memcmp(&axis->observer, &observer, sizeof(observer)));
    assert(!memcmp(&axis->foc.id_pi, &d_pi, sizeof(d_pi)));
    sampled_phase_current = 0.0f;
    sampled_voltage = NAN;
    sample_protection_axis(axis);
    assert(devices[0].duty_writes == writes && axis->motor.fault_code == MOTOR_FAULT_NONE);
    assert(!memcmp(&axis->observer, &observer, sizeof(observer)));
    assert(!memcmp(&axis->foc.id_pi, &d_pi, sizeof(d_pi)));
    sampled_voltage = 28.0f;
    sampled_bus_current = NAN;
    sample_protection_axis(axis);
    assert(devices[0].duty_writes == writes + 1U && axis->motor.fault_code == MOTOR_FAULT_NONE);
    sampled_bus_current = 11.0f;
    for (unsigned i = 0; i < 20U; ++i)
    {
        sample_protection_axis(axis);
        assert(axis->motor.fault_code == MOTOR_FAULT_NONE);
    }
    disables = devices[0].disable_calls;
    sample_protection_axis(axis);
    assert(axis->motor.fault_code == MOTOR_FAULT_BUS_OVERCURRENT);
    assert(devices[0].disabled && devices[0].disable_calls > disables);

    /* 温度独立新读数跨满五秒，既有首因保持，温度来源叠加并当次关闭。 */
    sampled_temperature = 86.0f;
    for (unsigned i = 0; i <= 500U; ++i)
    {
        now_ms += 10U;
        axis->state_machine.supervisor_ticks = 0U;
        disables = devices[0].disable_calls;
        MotorAxis_SupervisorTick(axis);
        if (i < 500U)
        {
            assert(MotorFault_GetProtectionBits(&axis->state_machine.recovery) ==
                   MOTOR_FAULT_BUS_OVERCURRENT);
        }
    }
    assert(MotorFault_GetProtectionBits(&axis->state_machine.recovery) ==
           (MOTOR_FAULT_BUS_OVERCURRENT | MOTOR_FAULT_MOTOR_OVERTEMPERATURE));
    assert(devices[0].disable_calls > disables &&
           axis->motor.fault_code == MOTOR_FAULT_BUS_OVERCURRENT);
    calibrating = false;
    puts("PASS actual axis: startup fault calibration, recovery, fast-sample gaps, invalid-input "
         "hold, bus and NTC trips");
}

static void test_temperature_dropout(void)
{
    MotorAxis *axis = start_protection_fixture(&hardware[0]);
    sampled_temperature = 86.0f;
    /* 4990 ms 是最后一次有效读数，5000 ms 第一次失败，5030 ms 恢复。 */
    for (unsigned tick = 0U; tick <= 10060U; ++tick)
    {
        now_ms = tick / 2U;
        if (tick == 10000U)
        {
            sampled_temperature = NAN;
        }
        else if (tick == 10060U)
        {
            sampled_temperature = 86.0f;
        }
        for (unsigned fast_tick = 0U; fast_tick < SUPERVISOR_DIVIDER; ++fast_tick)
        {
            sample_protection_axis(axis);
        }
        MotorAxis_SupervisorTick(axis);
        assert(axis->motor.fault_code == MOTOR_FAULT_NONE);
        if (tick == 10000U || tick == 10040U || tick == 10042U || tick == 10060U)
        {
            bool temperature_missing = tick != 10060U;
            assert(axis->motor_temperature.celsius == 86.0f &&
                   axis->motor_temperature.sample_ms == (temperature_missing ? 4990U : 5030U));
            assert(axis->state_machine.outer_warnings == 0U &&
                   MotorFault_GetProtectionBits(&axis->state_machine.recovery) == 0U);
            assert(axis->state_machine.fast_samples_fresh &&
                   MotorStateMachine_MotorTemperatureIsFresh(&axis->state_machine, now_ms) !=
                       temperature_missing);
            ProtocolResponse reply = {0};
            assert(call_app(
                       &apps[0], PROTOCOL_MASTER_ID, PROTOCOL_GET_MOTOR_STATE, NULL, 0U, &reply) ==
                   YG_PROTOCOL_OK);
            assert(((YgProtocol_ReadU16Le(reply.data + 24U) & (1U << 9)) != 0U) !=
                   temperature_missing);
            assert((int16_t)YgProtocol_ReadU16Le(reply.data + 34U) ==
                   (temperature_missing ? INT16_MIN : 8600));
            const MotorProtectionDwell *dwell =
                &axis->state_machine.recovery.dwell[MOTOR_PROTECTION_MOTOR_OVERTEMPERATURE];
            assert(dwell->timing == (tick == 10060U));
            if (dwell->timing)
            {
                assert(dwell->since == now_ms);
            }
        }
    }
    puts("PASS actual supervisor: failed temperature immediately invalidates telemetry and dwell");
}

static void enable_resistance_axis(void)
{
    assert(devices[0].disabled);
    devices[0].disabled = false;
}

static void select_resistance_phases(uint8_t mask)
{
    devices[0].selected_phases = mask;
}

static const MotorAxisHardware s_fixture_power = {
    {enable_resistance_axis, off_a, disabled_a, duty_a, select_resistance_phases}, read_a, write_a};

static void test_resistance_abort_through_adc(void)
{
    MotorAxis *axis = start_protection_fixture(&s_fixture_power);
    axis->configuration.configuration_confirmed = true;
    axis->configuration.application.current_limit_a = 4.0f;
    for (unsigned i = 0U; i < CURRENT_OFFSET_SAMPLE_COUNT; ++i)
    {
        sample_protection_axis(axis);
    }
    calibrating = true;
    for (unsigned test = 0U; test < 3U; ++test)
    {
        sampled_voltage = 28.0f;
        sampled_phase_current = 0.0f;
        sample_protection_axis(axis);
        MotorAxis_SupervisorTick(axis);
        assert(MotorStateMachine_RequestCalibration(&axis->state_machine,
                                                    MOTOR_CALIBRATION_PHASE_RESISTANCE) ==
               MOTOR_CONTROL_ACCEPTED);
        sample_protection_axis(axis);
        assert(!devices[0].disabled && devices[0].selected_phases != 0U);
        const unsigned disables = devices[0].disable_calls;
        if (test == 1U)
        {
            sampled_voltage = NAN;
        }
        else
        {
            sampled_phase_current = test == 0U ? 7.01f : NAN;
        }
        sample_protection_axis(axis);
        const PhaseResistance *resistance = &axis->calibration.workspace.resistance;
        assert(resistance->done && resistance->report.failure == (test == 0U ? 1U : 4U));
        assert(devices[0].disabled && devices[0].disable_calls > disables &&
               devices[0].selected_phases == 0U);
        assert(axis->state_machine.state == MOTOR_STATE_IDLE &&
               axis->motor.fault_code == MOTOR_FAULT_NONE);
    }
    calibrating = false;
    puts("PASS actual resistance calibration: 7.01 A, invalid bus voltage and invalid phase "
         "current");
}

static void test_encoder_failure_through_adc(void)
{
    enum
    {
        IDLE,
        RUNNING,
        CALIBRATION,
        PENDING_START,
        RUNNING_WITH_FIRST_FAULT,
        SCENARIO_COUNT
    };
    calibrating = true;
    for (unsigned scenario = IDLE; scenario < SCENARIO_COUNT; ++scenario)
    {
        MotorAxis *axis = start_protection_fixture(&s_fixture_power);
        MotorStateMachine *machine = &axis->state_machine;
        axis->configuration.configuration_confirmed = true;
        axis->configuration.application.current_limit_a = 4.0f;
        axis->configuration.device.encoder.calib_flag = ENC_CALIB_ALL;
        sampled_rotor_angle = 1234U;
        for (unsigned i = 0U; i < CURRENT_OFFSET_SAMPLE_COUNT; ++i)
        {
            sample_protection_axis(axis);
        }
        MotorAxis_SupervisorTick(axis);
        assert(Encoder_IsOnline(&axis->rotor_encoder));
        if (scenario == CALIBRATION)
        {
            assert(MotorStateMachine_RequestCalibration(
                       machine, MOTOR_CALIBRATION_PHASE_RESISTANCE) == MOTOR_CONTROL_ACCEPTED);
            sample_protection_axis(axis);
            assert(machine->state == MOTOR_STATE_CALIBRATION && !devices[0].disabled);
        }
        else if (scenario != IDLE)
        {
            assert(MotorStateMachine_RequestStart(machine, MOTOR_CONTROL_CURRENT) ==
                   MOTOR_CONTROL_ACCEPTED);
            MotorAxis_OuterTick(axis);
            assert(machine->start_pending && machine->phase_enable_epoch == machine->epoch);
            if (scenario != PENDING_START)
            {
                sample_protection_axis(axis);
                assert(machine->state == MOTOR_STATE_RUNNING && !devices[0].disabled);
            }
        }

        MotorFaultCode expected_fault = MOTOR_FAULT_ENCODER;
        if (scenario == IDLE)
        {
            expected_fault = MOTOR_FAULT_NONE;
        }
        else if (scenario == RUNNING_WITH_FIRST_FAULT)
        {
            expected_fault = MOTOR_FAULT_INVALID_PARAMETERS;
            MotorFault_Report(&axis->motor, expected_fault);
        }
        const unsigned disables = devices[0].disable_calls;
        const unsigned writes = devices[0].duty_writes;
        const uint32_t sample_epoch = axis->rotor_encoder.sample_epoch;
        sampled_rotor_angle = BSP_ENCODER_ANGLE_INVALID;
        sample_protection_axis(axis);
        assert(!Encoder_IsOnline(&axis->rotor_encoder));
        assert(axis->rotor_encoder.raw_q15 == 1234U &&
               axis->rotor_encoder.sample_epoch == sample_epoch);
        assert(axis->motor.fault_code == expected_fault && devices[0].disabled);

        if (scenario == IDLE)
        {
            assert(devices[0].disable_calls == disables && machine->state == MOTOR_STATE_IDLE);
            assert(MotorStateMachine_RequestStart(machine, MOTOR_CONTROL_CURRENT) ==
                   MOTOR_CONTROL_DENIED);
            continue;
        }
        assert(devices[0].disable_calls > disables && devices[0].duty_writes == writes);
        ProtocolResponse reply = {0};
        uint8_t motor_sel[1] = {PROTOCOL_MOTOR_AXIS_SELECTOR};
        assert(call_app(
                   &apps[0], PROTOCOL_MASTER_ID, PROTOCOL_GET_MOTOR_STATE, motor_sel, 1U, &reply) ==
               YG_PROTOCOL_OK);
        assert((int32_t)YgProtocol_ReadU32Le(reply.data + 12U) == INT32_MIN &&
               (int32_t)YgProtocol_ReadU32Le(reply.data + 20U) == INT32_MIN);
        MotorAxis_SupervisorTick(axis);
        assert(machine->state == MOTOR_STATE_FAULT);
        if (expected_fault == MOTOR_FAULT_ENCODER)
        {
            assert(MotorStateMachine_RequestFaultClear(machine) == MOTOR_CONTROL_DENIED);
        }
        sampled_rotor_angle = 1250U;
        sample_protection_axis(axis);
        MotorAxis_SupervisorTick(axis);
        assert(Encoder_IsOnline(&axis->rotor_encoder));
        assert(axis->motor.fault_code == expected_fault && devices[0].disabled &&
               devices[0].duty_writes == writes && machine->state == MOTOR_STATE_FAULT);
        assert(MotorStateMachine_RequestFaultClear(machine) == MOTOR_CONTROL_ACCEPTED);
        assert(machine->state == MOTOR_STATE_IDLE && machine->phase_enable_epoch == 0U &&
               axis->motor.control_mode == MOTOR_CONTROL_NONE && devices[0].disabled);
    }
    calibrating = false;
    puts("PASS actual axis: bad encoder sample with running, calibration, pending start and idle");
}
#endif

int main(void)
{
    run(false);
    Device reference[2];
    memcpy(reference, devices, sizeof(reference));
    run(true);
    assert(memcmp(reference, devices, sizeof(devices)) == 0);
    stop_between_snapshot_and_commit();
    motion_permission_expires();
    test_maintenance_storage_exclusion();
    parameter_and_output_services();
    output_mechanical_zero();
    test_ramp_parameter_roundtrip();
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    test_axis_protection_entry_points();
    test_temperature_dropout();
    test_resistance_abort_through_adc();
    test_encoder_failure_through_adc();
#endif
    puts("PASS independent and nested startup, fast PWM, calibration records, STOP epoch/PI and "
         "CAN queues");
    return 0;
}

void BspPwm_SelectPhases(uint8_t mask)
{
    (void)mask;
}
