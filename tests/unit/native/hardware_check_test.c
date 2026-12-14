/* 验证单文件并行采集硬件自检：10 项物理窗口、相电阻衔接、中止保护与 CAN-FD 闭环。 */
#include "app_hardware_check.h"
#include "board_config.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "yg_protocol.h"
#include "yg_protocol_frame_codec.h"
#include "yg_protocol_can_id.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static MotorAxis s_axis;
static AppHardwareCheck s_hardware_check;
static MotorAxisPreset s_preset = {.has_linear_hall = true, .gear_ratio = 40.0f};
static uint32_t s_ticks, s_frame, s_stops;
static float s_adc[10];
static bool s_off = true;
static const float s_pi2 = 6.28318530718f;

uint32_t BspSystem_TimeMs(void)
{
    return s_ticks / 20U;
}
void BspSystem_MemoryBarrier(void)
{
}
uint32_t BspSystem_EnterControlCritical(void)
{
    return 0U;
}
void BspSystem_ExitControlCritical(uint32_t mask)
{
    (void)mask;
}
uint32_t BspEncoder_ReadCompletedFrame(void)
{
    return s_frame;
}
float BspAdc_ReadRawChannel(BspAdcChannel channel)
{
    return s_adc[channel];
}
static bool phases_disabled(void)
{
    return s_off;
}
bool MotorStateMachine_IsStopped(const MotorStateMachine *machine)
{
    return s_off && !machine->stop_pending && !machine->start_pending &&
           s_axis.motor.control_mode == MOTOR_CONTROL_NONE;
}
void MotorStateMachine_RequestStop(MotorStateMachine *machine)
{
    ++s_stops;
    machine->stop_pending = true;
    s_off = true;
}
MotorControlResult MotorStateMachine_RequestCalibration(MotorStateMachine *machine,
                                                        MotorCalibrationType type)
{
    assert(type == MOTOR_CALIBRATION_PHASE_RESISTANCE);
    machine->state = MOTOR_STATE_CALIBRATION;
    ++machine->epoch;
    machine->calibration_result_epoch = machine->epoch;
    machine->calibration_result = MOTOR_CALIBRATION_RESULT_RUNNING;
    s_off = false;
    return MOTOR_CONTROL_ACCEPTED;
}

static uint32_t enc_frame(int32_t angle, unsigned status)
{
    uint32_t data = (((uint32_t)angle & 0x1fffffU) << 3U) | status;
    uint8_t crc = 0;
    for (int bit = 23; bit >= 0; --bit)
    {
        unsigned top = ((crc >> 7U) ^ (data >> bit)) & 1U;
        crc = (uint8_t)((crc << 1U) ^ (top ? 7U : 0U));
    }
    return (data << 8U) | crc;
}

static ProtocolResponse query_report(void)
{
    ProtocolResponse r = {0};
    assert(AppHardwareCheck_Handle(&s_hardware_check, 0U, &r) == PROTOCOL_RESULT_OK);
    assert(r.length == 34U);
    return r;
}

static void begin(uint8_t mode, int installation)
{
    static const MotorAxisHardware hardware = {.power = {.phases_disabled = phases_disabled}};
    s_off = true;
    s_stops = 0U;
    s_axis = (MotorAxis){.hardware = &hardware};
    s_axis.configuration.preset = installation < 0 ? NULL : &s_preset;
    s_preset.has_linear_hall = installation == 1;
    s_axis.configuration.model.motor_pole_pairs = 14;
    s_axis.configuration.model.motor_phase_resistance_ohm = 0.55f;
    s_axis.configuration.application.speed_limit_rad_s = 20.0f;
    s_axis.state_machine.epoch = 7U;
    s_axis.motor.control_mode = MOTOR_CONTROL_NONE;
    s_axis.motor_temperature.valid = true;
    s_axis.motor_temperature.celsius = 25.0f;
    s_axis.foc.bus_voltage_v = 28.0f;
    s_axis.foc.bus_voltage_filtered_v = 28.0f;
    s_axis.linear_hall = (LinearHall){.sin_off_counts = 2048.0f,
                                      .cos_off_counts = 2048.0f,
                                      .sin_amp = 1800.0f,
                                      .cos_amp = 1800.0f,
                                      .calibration_success = true,
                                      .lut_status = LINEAR_HALL_LUT_OK};
    for (unsigned i = 0U; i < 10U; ++i)
    {
        s_adc[i] = 2048.0f;
    }
    s_axis.hall_samples[0].sin_counts = 2048U;
    s_axis.hall_samples[0].cos_counts = 3848U;
    s_axis.motor_temperature.sample_ms = BspSystem_TimeMs();
    s_frame = enc_frame(789, 0U);
    AppHardwareCheck_Init(&s_hardware_check, &s_axis);
    ProtocolResponse r = {0};
    assert(AppHardwareCheck_Handle(&s_hardware_check, mode, &r) == PROTOCOL_RESULT_ACCEPTED);
    assert(r.length == 34U && r.data[4] == 1U && s_axis.state_machine.maintenance_capture);
    /* 运行期间拒绝重入。 */
    assert(AppHardwareCheck_Handle(&s_hardware_check, mode, &r) == PROTOCOL_RESULT_BUSY);
}

static void tick(bool fresh)
{
    ++s_ticks;
    if (fresh)
    {
        s_axis.motor_temperature.sample_ms = BspSystem_TimeMs();
    }
    if (AppHardwareCheck_IsCapturing(&s_hardware_check))
    {
        AppHardwareCheck_CaptureFast(&s_hardware_check);
        AppHardwareCheck_Process(&s_hardware_check);
    }
}

static void static_window(void)
{
    for (unsigned i = 0U; i < FOC_FREQ / 10U; ++i)
    {
        tick(true);
    }
}

static void static_cases(void)
{
    /* 1. 并行静态 8 项：相电流 RMS(10)、偏置(300)、母线电流 RMS(50)、霍尔 RMS(10)、转子抖动(58)。 */
    for (unsigned k = 0U; k < 8U; ++k)
    {
        begin(1U, 1);
        for (unsigned i = 0U; i < FOC_FREQ / 10U; ++i)
        {
            int sign = (i % 2U) ? 1 : -1;
            s_adc[BSP_ADC_PHASE_CURRENT_A] = 2048.0f + sign * (k & 1U ? 10.0f : 9.75f);
            s_adc[BSP_ADC_PHASE_CURRENT_B] = k & 2U ? 1748.0f : 1748.25f;
            s_adc[BSP_ADC_PHASE_CURRENT_C] = k & 2U ? 2348.0f : 2347.75f;
            s_adc[BSP_ADC_BUS_CURRENT] = 2048.0f + sign * (k & 4U ? 50.0f : 49.0f);
            s_axis.hall_samples[0].sin_counts = (uint16_t)(2048 + sign * (k & 2U ? 10 : 9));
            s_axis.hall_samples[0].cos_counts = (uint16_t)(3600 + sign * (k & 4U ? 10 : 9));
            s_frame = enc_frame((i % 2U) ? -1 : (k & 1U ? 58 : 57), 0U);
            s_axis.foc.bus_voltage_filtered_v = (i % 2U) ? 27.0f : 29.0f;
            s_axis.motor_temperature.celsius = (i % 2U) ? 0.0f : 60.0f;
            tick(true);
        }
        ProtocolResponse r = query_report();
        const uint8_t *items = r.data + 6U;
        assert(r.data[4] == 4U && !AppHardwareCheck_IsCapturing(&s_hardware_check));
        assert(items[0] == (k & 1U ? 2U : 1U) && items[1] == (k & 2U ? 2U : 1U));
        assert(items[2] == (k & 2U ? 2U : 1U) && items[3] == (k & 4U ? 2U : 1U));
        assert(items[4] == 1U && items[5] == 1U && items[6] == (k & 1U ? 2U : 1U));
        assert(items[7] == (k & 6U ? 2U : 1U) && items[8] == 0U && items[9] == 0U);
    }

    /* 2. 母线电压、NTC 越界/失鲜、转子 CRC/状态位、未装配霍尔。 */
    for (unsigned k = 0U; k < 9U; ++k)
    {
        begin(2U, k == 8U ? -1 : 0);
        if (k == 0U)
            s_frame = 0U;
        if (k == 1U)
            s_frame ^= 1U;
        if (k == 2U)
            s_frame = enc_frame(77, 2U);
        if (k == 3U)
            s_axis.motor_temperature.celsius = -0.01f;
        if (k == 4U)
            s_axis.motor_temperature.celsius = 60.01f;
        if (k == 5U)
            s_axis.motor_temperature.celsius = NAN;
        for (unsigned i = 0U; i < FOC_FREQ / 10U; ++i)
        {
            s_axis.foc.bus_voltage_filtered_v = i == 123U ? (k == 7U ? 29.01f : 26.99f) : 28.0f;
            tick(k != 6U);
        }
        ProtocolResponse r = query_report();
        const uint8_t *items = r.data + 6U;
        assert(r.data[4] == 5U && items[4] == 2U && items[8] == 0U);
        assert(items[5] == (k >= 3U && k <= 6U ? 2U : 1U));
        assert(items[6] == (k <= 2U ? 2U : 1U));
        assert(items[7] == (k == 8U ? 0U : 3U) && items[9] == items[7]);
    }
}

static void drive_and_resistance_cases(void)
{
    /* 3. mode=3 完整自检：静态 -> 相电阻通过 -> ARMED -> 正反转双传感器验证通过。 */
    begin(3U, 1);
    s_frame = enc_frame(-2000, 0U);
    static_window();
    ProtocolResponse r = query_report();
    assert(r.data[4] == 6U); /* STAGE_RESISTANCE */

    /* 模拟相电阻标定完成并停机，进入 STAGE_ARMED (2)。 */
    s_axis.calibration.resistance_epoch = s_axis.state_machine.epoch;
    s_axis.calibration.workspace.resistance.done = true;
    s_axis.calibration.workspace.resistance.report =
        (PhaseResistanceReport){.nominal_ohm = 0.55f,
                                .valid = 63U,
                                .phase_ohm = {0.54f, 0.55f, 0.56f},
                                .result = 1U,
                                .failure = 0U};
    s_axis.state_machine.calibration_result = MOTOR_CALIBRATION_RESULT_COMPLETED;
    s_axis.state_machine.state = MOTOR_STATE_IDLE;
    ++s_axis.state_machine.epoch;
    s_off = true;
    tick(true);
    r = query_report();
    assert(r.data[4] == 2U && r.data[16] == 1U && r.data[17] == 0U);

    /* 上位机启动开环电流驱动正反转两段。 */
    ++s_axis.state_machine.epoch;
    s_axis.state_machine.motion_lease_active = true;
    s_axis.motor.control_mode = MOTOR_CONTROL_OPEN_CURRENT;
    s_off = false;
    int32_t angle = -2000;
    for (unsigned leg = 0U; leg < 2U; ++leg)
    {
        s_axis.motor.open_loop_frequency_hz = leg ? -3.0f : 3.0f;
        for (unsigned j = 0U; j < 4000U; ++j)
        {
            angle += leg ? -24 : 24;
            s_frame = enc_frame(angle, 0U);
            float phase = (float)angle / (2097152.0f * s_preset.gear_ratio) * s_pi2;
            s_axis.hall_samples[0].sin_counts = (uint16_t)lroundf(2048.0f - 1800.0f * sinf(phase));
            s_axis.hall_samples[0].cos_counts = (uint16_t)lroundf(2048.0f + 1800.0f * cosf(phase));
            tick(true);
        }
    }
    /* 停机后结算两段方向并输出 STAGE_DONE (4)，items[8]=PASS, items[9]=PASS。 */
    s_axis.state_machine.stop_pending = true;
    s_axis.motor.control_mode = MOTOR_CONTROL_NONE;
    tick(true);
    s_off = true;
    ++s_axis.state_machine.epoch;
    s_axis.state_machine.stop_pending = false;
    tick(true);
    r = query_report();
    assert(r.data[4] == 4U && !AppHardwareCheck_IsCapturing(&s_hardware_check));
    assert(r.data[6 + 8] == 1U && r.data[6 + 9] == 1U);
    assert((r.data[5] & 0x0FU) == 9U && (r.data[5] >> 4U) == 9U);

    /* 4. 驱动段霍尔越界立即中止并请求停机；mode=4 强制中止。 */
    begin(2U, 1);
    static_window();
    assert(query_report().data[4] == 2U);
    ++s_axis.state_machine.epoch;
    s_axis.state_machine.motion_lease_active = true;
    s_axis.motor.control_mode = MOTOR_CONTROL_OPEN_CURRENT;
    s_off = false;
    s_axis.hall_samples[0].sin_counts = 94U;
    tick(true);
    r = query_report();
    assert(r.data[4] == 5U && r.data[6 + 9] == 2U && s_stops == 1U);

    begin(1U, 1);
    ProtocolResponse aborted = {0};
    assert(AppHardwareCheck_Handle(&s_hardware_check, 4U, &aborted) == PROTOCOL_RESULT_OK);
    assert(aborted.data[4] == 5U && !AppHardwareCheck_IsCapturing(&s_hardware_check));
    assert(AppHardwareCheck_Handle(&s_hardware_check, 9U, &aborted) == PROTOCOL_RESULT_BAD_FIELD);
}

/* CAN-FD 完整链路闭环：RX IRQ -> Protocol_Process -> app_handler -> AppHardwareCheck_Handle -> TX。 */
static ProtocolEndpoint s_endpoint;
static BspCanFrame s_rx, s_tx;
static bool s_rx_pending, s_tx_sent;

bool BspCan_Receive(BspCanFrame *f)
{
    if (!s_rx_pending)
        return false;
    s_rx_pending = false;
    *f = s_rx;
    return true;
}
bool BspCan_TrySend(const BspCanFrame *f)
{
    s_tx = *f;
    s_tx_sent = true;
    return true;
}
static yg_protocol_result_t
hw_app_handler(void *ctx, const yg_protocol_message_t *req, ProtocolResponse *reply)
{
    if (req->message_type != PROTOCOL_HARDWARE_CHECK || req->payload_length > 1U)
        return YG_PROTOCOL_ROUTE_NOT_FOUND;
    uint8_t mode = req->payload_length == 1U ? req->payload[0] : 0U;
    ProtocolCode c = AppHardwareCheck_Handle(ctx, mode, reply);
    if (reply->length == 0U)
        Protocol_WriteResult(reply, c, 0U);
    return YG_PROTOCOL_OK;
}

static void can_roundtrip(void)
{
    begin(1U, 1);
    static_window();
    memset(&s_endpoint, 0, sizeof(s_endpoint));
    assert(Protocol_Init(&s_endpoint, 6U) && Protocol_Start(&s_endpoint));
    s_endpoint.app_handler = hw_app_handler;
    s_endpoint.app_context = &s_hardware_check;

    uint8_t mode = 0U;
    yg_protocol_message_t req = {.version = YG_PROTOCOL_VERSION,
                                 .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                 .source_node = PROTOCOL_MASTER_ID,
                                 .destination_node = 6U,
                                 .message_type = PROTOCOL_HARDWARE_CHECK,
                                 .sequence = 0x43U,
                                 .payload_length = 1U,
                                 .payload = &mode};
    yg_protocol_can_id_fields_t id = {3U, PROTOCOL_MASTER_ID, 6U};
    size_t written = 0U;
    memset(&s_rx, 0, sizeof(s_rx));
    assert(yg_protocol_can_id_encode(&id, &s_rx.identifier) == YG_PROTOCOL_OK);
    assert(yg_protocol_frame_encode(&req, s_rx.data, sizeof(s_rx.data), &written) ==
           YG_PROTOCOL_OK);
    s_rx.length = 20U;
    s_rx.extended = s_rx.fd = s_rx.bitrate_switch = true;
    s_rx_pending = true;
    s_tx_sent = false;
    Protocol_RxInterrupt(&s_endpoint);
    Protocol_Process(&s_endpoint, 1U);
    assert(s_tx_sent && s_tx.identifier == 0x0CEF0206U);
    yg_protocol_frame_view_t rsp = {0};
    assert(yg_protocol_frame_decode(s_tx.data, 16U + 34U + 2U, &rsp) == YG_PROTOCOL_OK);
    assert(rsp.message_type == PROTOCOL_HARDWARE_CHECK && rsp.sequence == 0x43U &&
           rsp.payload_length == 34U && rsp.payload[4] == 4U);
    for (unsigned i = 0U; i < 8U; ++i)
    {
        assert(rsp.payload[6U + i] == 1U);
    }
}

int main(void)
{
    static_cases();
    drive_and_resistance_cases();
    can_roundtrip();
    puts("PASS lean hardware check: 10 physical checks, phase resistance, abort and CAN-FD "
         "roundtrip");
    return 0;
}
