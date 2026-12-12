#include "app_hardware_check.h"
#include "board_config.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static MotorAxis s_axis;
static AppHardwareCheck s_hardware_check;
static MotorAxisPreset s_preset = {.has_linear_hall = true, .gear_ratio = 40.0f};
static ProtocolHardwareCheck s_check;
static uint32_t s_ticks, s_cycles, s_frame, s_run, s_stops;
static uint16_t s_seq;
static float s_adc[10];
static bool s_off = true;
static int s_hall_noise;
static const float s_pi2 = 6.28318530718f;

uint32_t BspSystem_CycleCount(void)
{
    return s_cycles;
}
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

/* 模拟状态机受理；算法精度由独立RL测试覆盖。 */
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

static uint32_t frame(int32_t angle, unsigned status)
{
    uint32_t data = (((uint32_t)angle & 0x1fffffU) << 3U) | status;
    uint8_t crc = 0;
    for (int bit = 23; bit >= 0; --bit)
    {
        unsigned top = ((crc >> 7U) ^ (data >> bit)) & 1U;
        crc = (uint8_t)((crc << 1U) ^ (top ? 7U : 0U));
    }
    return data << 8U | crc;
}

static ProtocolHardwareReport report(void)
{
    ProtocolHardwareReport r;
    assert(s_check.handle(s_check.context, 0U, 0U, 0U, &r) == PROTOCOL_RESULT_OK);
    return r;
}

static void begin(unsigned mode, int installation)
{
    static const MotorAxisHardware hardware = {.power = {.phases_disabled = phases_disabled}};
    s_off = true;
    s_stops = 0;
    s_hall_noise = 0;
    s_axis = (MotorAxis){.hardware = &hardware};
    s_axis.configuration.preset = installation < 0 ? NULL : &s_preset;
    s_preset.has_linear_hall = installation == 1;
    s_axis.configuration.model.motor_pole_pairs = 14;
    s_axis.configuration.application.speed_limit_rad_s = 20;
    s_axis.state_machine.epoch = 7U;
    s_axis.motor.control_mode = MOTOR_CONTROL_NONE;
    s_axis.motor_temperature.valid = true;
    s_axis.motor_temperature.celsius = 25.0f;
    s_axis.foc.bus_voltage_v = 28.0f;
    s_axis.foc.bus_voltage_filtered_v = 28.0f;
    s_axis.linear_hall = (LinearHall){.sin_off_counts = 2048,
                                      .cos_off_counts = 2048,
                                      .sin_amp = 1800,
                                      .cos_amp = 1800,
                                      .calibration_success = true,
                                      .lut_status = LINEAR_HALL_LUT_OK};
    for (unsigned i = 0; i < 10; ++i)
    {
        s_adc[i] = 2048;
    }
    s_axis.hall_samples[0].sin_counts = 2048;
    s_axis.hall_samples[0].cos_counts = 3848;
    s_axis.motor_temperature.sample_ms = BspSystem_TimeMs();
    s_frame = frame(789, 0U);
    ProtocolHardwareReport r;
    ++s_seq;
    uint32_t previous = report().run_id;
    assert(s_check.handle(s_check.context, mode, s_seq, previous, &r) == PROTOCOL_RESULT_ACCEPTED);
    assert(s_axis.state_machine.maintenance_capture);
    s_run = r.run_id;
    assert(s_run == previous + 1U && r.stage == 1U);
    assert(s_check.handle(s_check.context, mode, s_seq, previous, &r) == PROTOCOL_RESULT_ACCEPTED);
    assert(s_check.handle(s_check.context, mode, s_seq + 1U, previous, &r) ==
           PROTOCOL_RESULT_DENIED);
    assert(s_check.handle(s_check.context, mode, s_seq + 1U, s_run, &r) == PROTOCOL_RESULT_BUSY);
}

static void tick(bool fresh)
{
    ++s_ticks;
    s_cycles += AT32_CORE_HZ / FOC_FREQ;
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

static void window(void)
{
    for (unsigned i = 0; i < 16000U; ++i)
    {
        tick(true);
    }
}

static void static_cases(void)
{
    for (unsigned k = 0; k < 8U; ++k)
    {
        begin(1U, 1);
        for (unsigned i = 0; i < 16000; ++i)
        {
            int sign = i % 2 ? 1 : -1;
            s_adc[BSP_ADC_PHASE_CURRENT_A] = 2048.0f + sign * (k & 1U ? 10.0f : 9.75f);
            s_adc[BSP_ADC_PHASE_CURRENT_B] = k & 2U ? 1748.0f : 1748.25f;
            s_adc[BSP_ADC_PHASE_CURRENT_C] = k & 2U ? 2348.0f : 2347.75f;
            s_adc[BSP_ADC_BUS_CURRENT] = 2048 + sign * (k & 4U ? 50 : 49);
            s_axis.hall_samples[0].sin_counts = (uint16_t)(2048 + sign * (k & 2U ? 10 : 9));
            s_axis.hall_samples[0].cos_counts = (uint16_t)(3600 + sign * (k & 4U ? 10 : 9));
            s_frame = frame(i % 2 ? -1 : (k & 1U ? 58 : 57), 0);
            s_axis.foc.bus_voltage_filtered_v = i % 2 ? 27.0f : 29.0f;
            s_axis.motor_temperature.celsius = i % 2 ? 0.0f : 60.0f;
            tick(true);
        }
        ProtocolHardwareReport r = report();
        assert(r.stage == 4 && !AppHardwareCheck_IsCapturing(&s_hardware_check));
        assert(r.items[0] == (k & 1U ? 2 : 1) && r.items[1] == (k & 2U ? 2 : 1));
        assert(r.items[2] == (k & 2U ? 2 : 1) && r.items[3] == (k & 4U ? 2 : 1));
        assert(r.items[4] == 1 && r.items[5] == 1 && r.items[6] == (k & 1U ? 2 : 1));
        assert(r.items[7] == (k & 6U ? 2 : 1) && r.items[8] == 0 && r.items[9] == 0);
    }
    /* 母线独立限值：原 10 cnt 界点和实测 25 cnt 通过，50 cnt 界点及以上失败。 */
    static const int s_bus_rms[] = {9, 10, 25, 49, 50, 51};
    for (unsigned k = 0; k < sizeof(s_bus_rms) / sizeof(s_bus_rms[0]); ++k)
    {
        begin(1U, 1);
        for (unsigned i = 0; i < 16000U; ++i)
        {
            s_adc[BSP_ADC_BUS_CURRENT] = (float)(2048 + (i % 2U ? 1 : -1) * s_bus_rms[k]);
            tick(true);
        }
        ProtocolHardwareReport r = report();
        assert(r.stage == 4U && r.items[3] == (s_bus_rms[k] < 50 ? 1U : 2U));
        assert(r.items[0] == 1U && r.items[1] == 1U && r.items[2] == 1U && r.items[7] == 1U);
    }
    /* 放宽 RMS 不改变母线偏置的严格 300 cnt 边界。 */
    static const int s_bus_means[] = {1748, 1749, 2347, 2348};
    for (unsigned k = 0; k < sizeof(s_bus_means) / sizeof(s_bus_means[0]); ++k)
    {
        begin(1U, 1);
        for (unsigned i = 0; i < 16000U; ++i)
        {
            s_adc[BSP_ADC_BUS_CURRENT] = (float)(s_bus_means[k] + (i % 2U ? 49 : -49));
            tick(true);
        }
        ProtocolHardwareReport r = report();
        assert(r.stage == 4U && r.items[3] == (k == 1U || k == 2U ? 1U : 2U));
    }
    for (unsigned k = 0; k < 9; ++k)
    {
        begin(2U, k == 8 ? -1 : 0);
        if (k == 0)
        {
            s_frame = 0;
        }
        if (k == 1)
        {
            s_frame ^= 1U;
        }
        if (k == 2)
        {
            s_frame = frame(77, 2);
        }
        if (k == 3)
        {
            s_axis.motor_temperature.celsius = -0.01f;
        }
        if (k == 4)
        {
            s_axis.motor_temperature.celsius = 60.01f;
        }
        if (k == 5)
        {
            s_axis.motor_temperature.celsius = NAN;
        }
        for (unsigned i = 0; i < 16000; ++i)
        {
            s_axis.foc.bus_voltage_filtered_v =
                i % 2000U == 123U ? (k == 7 ? 29.01f : 26.99f) : 28.0f;
            tick(k != 6);
        }
        ProtocolHardwareReport r = report();
        assert(r.stage == 5 && r.items[4] == 2 && r.items[8] == 0);
        assert(r.items[5] == (k >= 3 && k <= 6 ? 2 : 1));
        assert(r.items[6] == (k <= 2 ? 2 : 1));
        assert(r.items[7] == (k == 8 ? 0 : 3) && r.items[9] == r.items[7]);
    }
}

static void start_motion(int16_t seq_delta)
{
    ++s_axis.state_machine.epoch;
    s_axis.state_machine.motion_lease_active = true;
    s_axis.motor.control_mode = MOTOR_CONTROL_OPEN_CURRENT;
    s_check.started(s_check.context, 10U, (uint16_t)(s_seq + seq_delta));
    s_off = false;
}

static void motion_sample(int32_t rotor, int32_t actual, int override)
{
    s_frame = frame(rotor, 0U);
    float phase = (float)actual / (2097152.0f * s_preset.gear_ratio) * s_pi2;
    s_axis.hall_samples[0].sin_counts = (uint16_t)lroundf(2048 - 1800 * sinf(phase));
    s_axis.hall_samples[0].cos_counts = (uint16_t)lroundf(2048 + 1800 * cosf(phase));
    s_axis.hall_samples[0].sin_counts =
        (uint16_t)(s_axis.hall_samples[0].sin_counts +
                   (s_ticks / 20U % 2U ? s_hall_noise : -s_hall_noise));
    if (override >= 0)
    {
        s_axis.hall_samples[0].sin_counts = (uint16_t) override;
    }
    tick(true);
}

static void motion_cases(void)
{
    for (unsigned k = 0; k < 25; ++k)
    {
        begin(2U, k == 4 ? 0 : 1);
        s_axis.output_encoder.params.status = OUTPUT_ENCODER_CAL_OK;
        s_axis.output_encoder.params.direction = k == 1 || k == 11 ? -1 : 1;
        s_axis.configuration.device.encoder.reverse = k == 1;
        /* 原码边界在零频预备段独立测试，不混入趋势位移。 */
        s_frame = frame(-2000, 0);
        window();
        assert(report().stage == 2);
        s_hall_noise = k == 16 ? 8 : 0;
        start_motion(k == 5 ? 1 : 0);
        int32_t angle = -2000;
        int32_t rotor = angle;
        if (k >= 7 && k <= 10)
        {
            /* 四个原码边界单独注入第一拍，以免与角跳变混淆。 */
            static const int s_edges[] = {94, 4001, 95, 4000};
            motion_sample(rotor, angle, s_edges[k - 7]);
            if (k < 9)
            {
                assert(report().stage == 5 && report().items[9] == 2 && s_stops == 1);
            }
            else
            {
                assert(report().stage == 3 && report().items[9] != 2);
                s_axis.foc.bus_voltage_filtered_v = 30.0f;
                tick(true);
            }
            continue;
        }
        for (unsigned leg = 0; leg < 2 && AppHardwareCheck_IsCapturing(&s_hardware_check); ++leg)
        {
            s_axis.motor.open_loop_frequency_hz = leg ? -3 : 3;
            for (unsigned j = 0; j < 18000 && AppHardwareCheck_IsCapturing(&s_hardware_check); ++j)
            {
                if (k != 12 || j < 12000U || j > 17550U)
                {
                    int step = k == 15 && (j / 1000U) % 2U ? 60 : 24;
                    if (k == 17 && j >= 10000U)
                    {
                        step = j / 2000U % 2U ? -24 : 24;
                    }
                    angle += leg && k != 18 ? -step : step;
                }
                if (k != 2)
                {
                    rotor = angle;
                    if (k == 16)
                    {
                        rotor += j % 2U ? 40 : -40;
                    }
                }
                if ((k == 3 && j == 12000U) || (k == 14 && j == 20U))
                {
                    rotor += 10000;
                }
                motion_sample(rotor, angle, -1);
                if ((k == 19 || k == 24) && j == 12000U)
                {
                    s_frame ^= 1U;
                    if (k == 24)
                    {
                        /* 同拍轴层已锁存保护，产测仍记录对应转子检查失败。 */
                        s_axis.motor.fault_code = MOTOR_FAULT_ENCODER;
                    }
                    tick(true);
                }
            }
            s_axis.motor.open_loop_frequency_hz = 0;
            for (unsigned j = 0; j < 6000 && AppHardwareCheck_IsCapturing(&s_hardware_check); ++j)
            {
                if (k == 13 && j == 15)
                {
                    rotor += 10000;
                }
                motion_sample(rotor, angle, -1);
            }
        }
        if (k == 5 || k == 19 || k == 24)
        {
            ProtocolHardwareReport aborted = report();
            assert(aborted.stage == 5 && s_stops == (k == 5 ? 0U : 1U));
            if (k != 5)
            {
                assert(aborted.items[8] == 2);
            }
            continue;
        }
        if (k == 6)
        {
            s_axis.foc.bus_voltage_filtered_v = 29.001f;
            tick(true);
            assert(report().stage == 5 && report().items[4] == 2 && s_stops == 1);
            continue;
        }
        if (k >= 20U)
        {
            /* 独立注入双向票数：40%边界拒绝，41%及原先不足2/3的64%通过。 */
            static const unsigned s_agreed[] = {39U, 40U, 41U, 64U};
            HardwareCheckState *state = &s_axis.calibration.storage.hardware_check.state;
            for (unsigned leg = 0U; leg < 2U; ++leg)
            {
                HardwareCheckAngleTrack *hall = &state->legs[leg][1];
                hall->forward_windows = leg == 0U ? s_agreed[k - 20U] : 100U - s_agreed[k - 20U];
                hall->backward_windows = 100U - hall->forward_windows;
            }
        }
        /* 110 先撤销模式，监督稍后才实际关相并更换 epoch。 */
        s_axis.state_machine.stop_pending = true;
        s_axis.motor.control_mode = MOTOR_CONTROL_NONE;
        tick(true);
        s_off = true;
        ++s_axis.state_machine.epoch;
        s_axis.state_machine.stop_pending = false;
        tick(true);
        ProtocolHardwareReport r = report();
        if (k == 2 || k == 15)
        {
            /* 编码器静止或速度持续不稳，不能绕过稳定等待取得动态通过。 */
            assert(r.stage == 5 && r.items[8] == 0U && r.items[9] == 0U);
            continue;
        }
        assert(r.stage == 4 && s_stops == 0U);
        if (k >= 20U)
        {
            assert(r.items[8] == 1U);
            assert(r.items[9] == (k <= 21U ? 2U : 1U));
            continue;
        }
        if (k == 12 || k == 17)
        {
            assert(r.items[8] == 2U && r.items[9] != 0U);
            continue;
        }
        assert(r.items[8] == (k == 1 || k == 18 ? 2 : 1) &&
               r.items[9] == (k == 4 ? 3 : (k == 18 ? 2 : 1)));
        assert((r.directions & 15) == (k == 1 ? 6 : (k == 18 ? 5 : 9)));
        assert((r.directions >> 4) == (k == 4 ? 0 : (k == 18 ? 5 : 9)));
    }
}

static void configured_cases(void)
{
    begin(1U, 1);
    window();
    uint16_t limits[CHECK_LIMIT_COUNT] = CHECK_LIMIT_DEFAULTS;
    limits[CHECK_PHASE_RMS_COUNTS] = 20U;
    limits[CHECK_BUS_MIN_MV] = 26000U;
    limits[CHECK_BUS_MAX_MV] = 30000U;
    ProtocolHardwareReport reply;
    uint32_t previous = s_run;
    uint16_t sequence = ++s_seq;
    assert(s_check.start_configured(s_check.context, 1U, sequence, previous, 42U, limits, &reply) ==
           PROTOCOL_RESULT_ACCEPTED);
    s_run = reply.run_id;
    assert(s_check.start_configured(s_check.context, 1U, sequence, previous, 42U, limits, &reply) ==
           PROTOCOL_RESULT_ACCEPTED);
    ++limits[0];
    assert(s_check.start_configured(s_check.context, 1U, sequence, previous, 42U, limits, &reply) ==
           PROTOCOL_RESULT_DENIED);
    --limits[0];
    for (unsigned i = 0U; i < 16000U; ++i)
    {
        s_adc[BSP_ADC_PHASE_CURRENT_A] = i % 2U ? 2063.0f : 2033.0f;
        s_axis.foc.bus_voltage_filtered_v = 29.5f;
        tick(true);
    }
    assert(report().items[0] == 1U && report().items[4] == 1U);
    limits[CHECK_BUS_MIN_MV] = 31000U;
    assert(s_check.start_configured(s_check.context, 1U, ++s_seq, s_run, 43U, limits, &reply) ==
           PROTOCOL_RESULT_BAD_FIELD);
    limits[CHECK_BUS_MIN_MV] = 26000U;
    limits[CHECK_RESISTANCE_MAX_PERMILLE] = 2000U;
    assert(s_check.start_configured(s_check.context, 3U, ++s_seq, s_run, 44U, limits, &reply) ==
           PROTOCOL_RESULT_ACCEPTED);
    s_run = reply.run_id;
    window();
    assert(report().stage == 6U);
    s_axis.calibration.resistance_epoch = s_axis.state_machine.epoch;
    s_axis.calibration.workspace.resistance.report =
        (PhaseResistanceReport){.nominal_ohm = 1.0f,
                                .valid = 63U,
                                .phase_ohm = {1.8f, 1.8f, 1.8f},
                                .result = 0U,
                                .failure = 10U,
                                .high_phases = 7U};
    s_axis.state_machine.calibration_result = MOTOR_CALIBRATION_RESULT_COMPLETED;
    s_axis.state_machine.state = MOTOR_STATE_IDLE;
    ++s_axis.state_machine.epoch;
    s_off = true;
    tick(true);
    assert(report().stage == 2U);
    s_axis.foc.bus_voltage_filtered_v = 31.0f;
    tick(true);
    assert(report().stage == 5U);
}

/* 这两帧由实际主控编码器生成，按字节穿过生产 RX IRQ、前台及 TX 再交回主控。 */
extern const uint8_t host_start[32], host_read[20], host_measure[32], host_resistance[32];
extern const uint8_t host_limits[64];
static ProtocolEndpoint s_endpoint;
static BspCanFrame s_rx, s_tx;
static bool s_rx_pending, s_tx_sent;

bool BspCan_Receive(BspCanFrame *frame)
{
    if (!s_rx_pending)
    {
        return false;
    }
    s_rx_pending = false;
    *frame = s_rx;
    return true;
}

bool BspCan_TrySend(const BspCanFrame *frame)
{
    s_tx = *frame;
    s_tx_sent = true;
    return true;
}

static void service_frame(const uint8_t *wire, unsigned length, bool corrupt)
{
    s_rx = (BspCanFrame){.identifier = 0x0cef0602U,
                         .length = (uint8_t)length,
                         .extended = true,
                         .fd = true,
                         .bitrate_switch = true};
    memcpy(s_rx.data, wire, length);
    if (corrupt)
    {
        s_rx.data[16] ^= 1U;
    }
    s_rx_pending = true;
    s_tx_sent = false;
    Protocol_RxInterrupt(&s_endpoint);
    Protocol_Process(&s_endpoint, BspSystem_TimeMs());
}

/* 固定业务快照供新协议黄金向量验证，检测数据所有权另由resistance_cases覆盖。 */
static ProtocolCode
resistance_vector(void *context, uint32_t expected, ProtocolHardwareResistance *value)
{
    (void)context;
    assert(expected == 2U);
    *value = (ProtocolHardwareResistance){
        .run_id = 2U,
        .result = 3U,
        .low_phases = 4U,
        .valid = 63U,
        .values = {1.905f, 1.905f, 1.905f, 0.2f, 3.81f, 2.105f, 2.105f}};
    return PROTOCOL_RESULT_OK;
}

static void can_loopback(void)
{
    begin(1U, 1);
    window();
    assert(report().run_id == 1U && report().stage == 4U);
    s_endpoint.hardware_check = s_check;
    assert(Protocol_Init(&s_endpoint, 6U) && Protocol_Start(&s_endpoint));
    service_frame(host_start, 32U, true);
    assert(!s_tx_sent && report().run_id == 1U);
    service_frame(host_start, 32U, false);
    assert(s_tx_sent && report().run_id == 2U && report().stage == 1U && s_off);
    for (unsigned i = 0; i < 16000U; ++i)
    {
        if (i == 500U)
        {
            service_frame(host_start, 32U, false);
        }
        s_adc[BSP_ADC_PHASE_CURRENT_A] = i % 2U ? 2058.0f : 2038.0f;
        tick(true);
    }
    service_frame(host_read, 20U, false);
    assert(s_tx_sent && s_tx.identifier == 0x0cef0206U && s_tx.length == 48U && s_off &&
           s_stops == 0U);
    printf("CAN_HW_REPORT ");
    for (unsigned i = 0U; i < s_tx.length; ++i)
    {
        printf("%02x", s_tx.data[i]);
    }
    puts("");
    service_frame(host_measure, 32U, false);
    assert(s_tx_sent && s_tx.length == 64U && s_stops == 0U);
    printf("CAN_HW_MEASUREMENT ");
    for (unsigned i = 0U; i < s_tx.length; ++i)
    {
        printf("%02x", s_tx.data[i]);
    }
    puts("");
    s_endpoint.hardware_check.resistance = resistance_vector;
    service_frame(host_resistance, 32U, false);
    assert(s_tx_sent && s_tx.length == 64U);
    printf("CAN_RESISTANCE ");
    for (unsigned i = 0U; i < s_tx.length; ++i)
    {
        printf("%02x", s_tx.data[i]);
    }
    puts("");
    s_endpoint.hardware_check.resistance = s_check.resistance;
    service_frame(host_limits, 64U, false);
    assert(s_tx_sent && s_tx.length == 64U && 3U == report().run_id);
    printf("CAN_LIMITS ");
    for (unsigned i = 0U; i < s_tx.length; ++i)
    {
        printf("%02x", s_tx.data[i]);
    }
    puts("");
    for (unsigned i = 0U; i < 16000U; ++i)
    {
        tick(true);
    }
}

/* 合成有偏置/噪声的完整静态窗口，验证公开数值与判定采用同一批样本。 */
static void measurement_cases(void)
{
    ProtocolHardwareMeasurement m;
    begin(1U, 1);
    assert(s_check.measure(s_check.context, 0, s_run, &m) == PROTOCOL_RESULT_BUSY);
    for (unsigned i = 0; i < 16000U; ++i)
    {
        s_adc[BSP_ADC_PHASE_CURRENT_A] = 2050.0f + (i % 2 ? 4.0f : -4.0f);
        s_axis.hall_samples[0].sin_counts = (uint16_t)(2048 + (i % 2 ? 2 : -2));
        s_axis.foc.bus_voltage_v = i == 100U ? 30.0f : 28.0f;
        s_axis.foc.bus_voltage_filtered_v = i % 2 ? 27.5f : 28.5f;
        tick(true);
    }
    assert(s_check.measure(s_check.context, 0, s_run, &m) == PROTOCOL_RESULT_OK);
    assert(m.run_id == s_run && m.samples == 2000 && m.valid == 3);
    assert(m.values[0] == 2050 && m.values[1] == 4);
    assert(s_check.measure(s_check.context, 4, s_run, &m) == PROTOCOL_RESULT_OK);
    assert(report().items[4] == 1U && m.samples == 2000U);
    assert(m.valid == 15 && m.values[0] == 27.5f && m.values[1] == 28.5f && m.values[2] == 0 &&
           m.values[3] == 0);
    assert(s_check.measure(s_check.context, 5, s_run, &m) == PROTOCOL_RESULT_OK);
    assert(m.valid == 7 && m.values[0] == 25 && m.values[1] == 25 && m.values[2] == 25);
    assert(s_check.measure(s_check.context, 7, s_run, &m) == PROTOCOL_RESULT_OK);
    assert(m.valid == 15 && m.values[0] == 2048 && m.values[1] == 2);
    assert(s_check.measure(s_check.context, 8, s_run, &m) == PROTOCOL_RESULT_OK && m.valid == 0);
    assert(s_check.measure(s_check.context, 4, s_run - 1U, &m) == PROTOCOL_RESULT_DENIED);
    assert(s_check.measure(s_check.context, 11, s_run, &m) == PROTOCOL_RESULT_BAD_FIELD);
    /* 后续标定/参数可以覆盖共享维护区，但旧数值必须保持同轮一致。 */
    memset(&s_axis.calibration.storage, 0xA5, sizeof(s_axis.calibration.storage));
    assert(s_check.measure(s_check.context, 0, s_run, &m) == PROTOCOL_RESULT_OK);
    assert(m.samples == 2000 && m.values[0] == 2050 && m.values[1] == 4);
    assert(s_check.measure(s_check.context, 4, s_run, &m) == PROTOCOL_RESULT_OK);
    assert(m.values[0] == 27.5f && m.values[1] == 28.5f);
    begin(1U, 1);
    for (unsigned i = 0; i < 100U; ++i)
    {
        s_adc[BSP_ADC_PHASE_CURRENT_A] = 2050.0f + (i % 2 ? 4.0f : -4.0f);
        tick(true);
    }
    ++s_axis.parameters.revision;
    tick(true);
    assert(report().stage == 5);
    assert(s_check.measure(s_check.context, 0, s_run, &m) == PROTOCOL_RESULT_OK);
    assert(m.samples == 100 && m.values[0] == 2050 && m.values[1] == 4);
    begin(1U, 0);
    for (unsigned i = 0U; i < 8000U; ++i)
    {
        tick(true);
    }
    s_axis.foc.bus_voltage_filtered_v = NAN;
    tick(true);
    s_axis.foc.bus_voltage_filtered_v = 28.0f;
    for (unsigned i = 1U; i < 6000U; ++i)
    {
        tick(true);
    }
    assert(report().items[4] == 2U);
    assert(s_check.measure(s_check.context, 4, s_run, &m) == PROTOCOL_RESULT_OK);
    assert(m.samples == 2000U && m.values[2] == 1.0f && m.values[3] == 1.0f);
    assert(s_check.measure(s_check.context, 7, s_run, &m) == PROTOCOL_RESULT_OK && m.valid == 0);
    assert(s_check.measure(s_check.context, 10, s_run, &m) == PROTOCOL_RESULT_OK && m.valid == 0);
}

/* 新流程必须在测量正常后才允许动态；失败快照只在本轮终态可读。 */
static void resistance_cases(void)
{
    for (unsigned result = 1U; result <= 3U; ++result)
    {
        begin(3U, 1);
        window();
        assert(report().stage == 6U && !s_off);
        ProtocolHardwareResistance values;
        assert(s_check.resistance(s_check.context, s_run, &values) == PROTOCOL_RESULT_DENIED);
        s_axis.calibration.resistance_epoch = s_axis.state_machine.epoch;
        s_axis.calibration.workspace.resistance.report =
            (PhaseResistanceReport){.result = (uint8_t)result,
                                    .nominal_ohm = 1.905f,
                                    .valid = 63U,
                                    .phase_ohm = {1.905f, 1.905f, 1.905f},
                                    .line_ohm = {3.81f, 3.81f, 3.81f},
                                    .open_phases = result == 2U ? 2U : 0U,
                                    .low_phases = result == 3U ? 4U : 0U};
        s_axis.state_machine.calibration_result = MOTOR_CALIBRATION_RESULT_COMPLETED;
        s_axis.state_machine.state = MOTOR_STATE_IDLE;
        ++s_axis.state_machine.epoch;
        s_off = true;
        tick(true);
        assert(report().stage == (result == 1U ? 2U : 5U));
        if (result == 1U)
        {
            s_axis.foc.bus_voltage_filtered_v = 30.0f;
            tick(true);
        }
        assert(s_check.resistance(s_check.context, s_run, &values) == PROTOCOL_RESULT_OK);
        assert(values.result == result && values.values[1] == 1.905f);
        assert(s_check.resistance(s_check.context, s_run - 1U, &values) == PROTOCOL_RESULT_DENIED);
    }
    begin(3U, 1);
    window();
    s_axis.foc.bus_voltage_filtered_v = 26.0f;
    tick(true);
    assert(report().stage == 5U && s_stops > 0U);
    s_axis.state_machine.stop_pending = false;

    /* 同拍母线样本无效时，仅保留当前轮已经结算的测阻错误。 */
    for (unsigned current_run = 0U; current_run < 2U; ++current_run)
    {
        begin(3U, 1);
        window();
        assert(report().stage == 6U);
        s_axis.calibration.resistance_epoch = s_axis.state_machine.epoch - (1U - current_run);
        s_axis.calibration.workspace.resistance.done = true;
        s_axis.calibration.workspace.resistance.report.failure = 4U;
        s_axis.state_machine.calibration_result = MOTOR_CALIBRATION_RESULT_COMPLETED;
        s_axis.state_machine.state = MOTOR_STATE_IDLE;
        ++s_axis.state_machine.epoch;
        s_off = true;
        s_axis.foc.bus_voltage_filtered_v = NAN;
        tick(true);
        ProtocolHardwareResistance values;
        assert(report().stage == 5U && s_stops == 0U);
        assert(s_check.resistance(s_check.context, s_run, &values) == PROTOCOL_RESULT_OK);
        assert(values.failure == (current_run != 0U ? 4U : 7U));
    }

    begin(3U, 1);
    window();
    assert(report().stage == 6U);
    s_ticks += 25U * FOC_FREQ;
    s_axis.motor_temperature.sample_ms = BspSystem_TimeMs();
    AppHardwareCheck_Process(&s_hardware_check);
    assert(report().stage == 6U && s_stops == 0U);
    s_ticks += FOC_FREQ / 1000U;
    s_axis.motor_temperature.sample_ms = BspSystem_TimeMs();
    AppHardwareCheck_Process(&s_hardware_check);
    assert(report().stage == 5U && s_stops == 1U);
}

/* 同轮逐项冻结；后项异常不能抹去前项结果，也不能提前进入动力阶段。 */
static void sequential_static_cases(void)
{
    begin(3U, 1);
    s_adc[BSP_ADC_PHASE_CURRENT_A] = 2400.0f;
    s_axis.motor_temperature.celsius = -52.0f;
    s_frame = frame(77, 2U);
    ProtocolHardwareMeasurement value;
    for (unsigned item = 0U; item < 8U; ++item)
    {
        assert(s_check.measure(s_check.context, (uint8_t)item, s_run, &value) ==
               PROTOCOL_RESULT_BUSY);
        for (unsigned sample = 0U; sample < 2000U; ++sample)
        {
            tick(true);
        }
        ProtocolHardwareReport current = report();
        assert(current.items[item] == (item == 0U || item == 5U || item == 6U ? 2U : 1U));
        assert(s_check.measure(s_check.context, (uint8_t)item, s_run, &value) ==
               PROTOCOL_RESULT_OK);
        assert(value.samples > 0U && s_off);
        if (item < 7U)
        {
            assert(current.stage == 1U && current.items[item + 1U] == 0U);
        }
        assert(s_check.measure(s_check.context, 0U, s_run, &value) == PROTOCOL_RESULT_OK);
        assert(value.samples == 2000U && value.values[0] == 2400.0f);
    }
    assert(report().stage == 5U && !AppHardwareCheck_IsCapturing(&s_hardware_check) &&
           s_stops == 0U);
}

int main(void)
{
    s_check = AppHardwareCheck_Bind(&s_hardware_check, &s_axis);
    assert(report().stage == 0 && report().run_id == 0);
    s_cycles = UINT32_MAX - 45000;
    can_loopback();
    measurement_cases();
    static_cases();
    for (unsigned age = 30; age <= 31; ++age)
    {
        begin(1U, 1);
        for (unsigned i = 0; i < 11999; ++i)
        {
            tick(true);
        }
        s_axis.motor_temperature.sample_ms = (s_ticks + 1U) / 20U - age;
        tick(false);
        assert(report().items[5] == (age == 30 ? 1 : 2));
        window();
    }
    resistance_cases();
    sequential_static_cases();
    motion_cases();
    configured_cases();
    static const unsigned s_cos_edges[] = {94U, 95U, 4000U, 4001U};
    for (unsigned i = 0; i < 4U; ++i)
    {
        begin(2U, 1);
        window();
        start_motion(0);
        s_axis.hall_samples[0].cos_counts = (uint16_t)s_cos_edges[i];
        tick(true);
        assert((report().items[9] == 2) == (i == 0 || i == 3));
        s_axis.foc.bus_voltage_filtered_v = 30.0f;
        tick(true);
    }
    begin(1U, 1);
    tick(true);
    s_cycles += AT32_CORE_HZ / FOC_FREQ;
    tick(true);
    assert(report().stage == 1 && report().items[0] == 0);
    window();
    assert(report().stage == 4 && report().items[0] == 2 && report().items[1] == 1);
    begin(1U, 1);
    for (unsigned i = 0; i < 150; ++i)
    {
        AppHardwareCheck_CaptureFast(&s_hardware_check);
    }
    AppHardwareCheck_Process(&s_hardware_check);
    assert(report().stage == 1 && report().items[0] == 2);
    window();
    assert(report().stage == 4 && report().items[1] == 1);
    begin(1U, 1);
    s_ticks += 12000;
    AppHardwareCheck_Process(&s_hardware_check);
    assert(report().stage == 1 && report().items[0] == 2);
    window();
    assert(report().stage == 4);
    assert(!s_axis.state_machine.maintenance_capture &&
           !AppHardwareCheck_IsCapturing(&s_hardware_check));
    ProtocolHardwareReport saved = report();
    ProtocolHardwareReport rejected;
    s_axis.state_machine.calibration_type = MOTOR_CALIBRATION_ENCODER_LINEARIZATION;
    assert(s_check.handle(s_check.context, 1U, ++s_seq, saved.run_id, &rejected) ==
           PROTOCOL_RESULT_BUSY);
    assert(!AppHardwareCheck_IsCapturing(&s_hardware_check));
    s_axis.state_machine.calibration_type = MOTOR_CALIBRATION_NONE;
    s_axis.state_machine.epoch_exhausted = true;
    assert(s_check.handle(s_check.context, 1U, ++s_seq, saved.run_id, &rejected) ==
           PROTOCOL_RESULT_BUSY);
    assert(!s_axis.state_machine.maintenance_capture &&
           !AppHardwareCheck_IsCapturing(&s_hardware_check));
    s_axis.state_machine.epoch_exhausted = false;
    memset(&s_axis.calibration.storage, 0x5a, sizeof(s_axis.calibration.storage));
    ProtocolHardwareReport retained = report();
    assert(retained.run_id == saved.run_id && retained.stage == saved.stage);
    assert(!memcmp(retained.items, saved.items, sizeof(saved.items)));
    begin(1U, 1);
    window();
    assert(!s_axis.state_machine.maintenance_capture &&
           !AppHardwareCheck_IsCapturing(&s_hardware_check));
    puts("PASS AT32 hardware check: static edges, full DMA frames, two driven legs, ownership, "
         "loss and STOP");
    return 0;
}
