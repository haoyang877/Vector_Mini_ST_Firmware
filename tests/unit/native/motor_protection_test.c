/* 用真实保护及测量函数验证内核周期、锁存和恢复边界。 */
#include "application_config.h"
#include "bsp_adc.h"
#include "bsp_pwm.h"
#include "foc_internal.h"
#include "motor_fault.h"
#include "motor_sensing.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CYCLES_PER_US (AT32_CORE_HZ / 1000000U)
#define FOC_CYCLES (AT32_CORE_HZ / FOC_FREQ)

static MotorFaultRecovery s_recovery;
static MotorControlState s_motor;
static FocState s_foc;
static uint32_t s_cycles, s_time_ms;
static float s_voltage_v, s_phase_counts, s_bus_counts;
static unsigned s_phase_writes, s_bus_writes;

float BspAdc_ReadChannel(BspAdcChannel channel)
{
    assert(channel == BSP_ADC_BUS_VOLTAGE);
    return s_voltage_v;
}

float BspAdc_ReadRawChannel(BspAdcChannel channel)
{
    assert(channel <= BSP_ADC_BUS_CURRENT && channel != BSP_ADC_BUS_VOLTAGE);
    return channel == BSP_ADC_BUS_CURRENT ? s_bus_counts : s_phase_counts;
}

void BspAdc_SetPhaseOffsets(const float offsets[3])
{
    assert(offsets[0] == s_phase_counts && offsets[1] == s_phase_counts &&
           offsets[2] == s_phase_counts);
    ++s_phase_writes;
}

void BspAdc_SetBusCurrentOffset(float offset_counts)
{
    assert(offset_counts == s_bus_counts);
    ++s_bus_writes;
}

bool BspPwm_ArePhasesDisabled(void)
{
    return true;
}

bool Encoder_IsOnline(const EncoderState *encoder)
{
    return encoder->has_valid_sample;
}

static void reset_protection(void)
{
    s_recovery = (MotorFaultRecovery){0};
    s_motor = (MotorControlState){.control_mode = MOTOR_CONTROL_NONE};
    s_foc = (FocState){.bus_voltage_filtered_v = 28.0f};
    s_cycles = UINT32_MAX - 500U * CYCLES_PER_US;
    s_time_ms = UINT32_MAX - 100U;
}

static bool step_electrical(uint32_t gap_cycles)
{
    s_cycles += gap_cycles;
    const MotorProtectionSample sample = {.kind = MOTOR_PROTECTION_SAMPLE_ELECTRICAL,
                                          .value.electrical = {&s_foc, s_cycles}};
    return MotorFault_Update(&s_recovery, &s_motor, &sample);
}

static bool step_temperature(uint32_t gap_ms, float temperature_c)
{
    s_time_ms += gap_ms;
    const MotorProtectionSample sample = {.kind = MOTOR_PROTECTION_SAMPLE_TEMPERATURE,
                                          .value.temperature = {temperature_c, s_time_ms}};
    return MotorFault_Update(&s_recovery, &s_motor, &sample);
}

static void electrical_without_trip(unsigned count)
{
    for (unsigned index = 0U; index < count; ++index)
    {
        assert(!step_electrical(FOC_CYCLES));
    }
}

static void temperature_without_trip(unsigned count, float temperature_c)
{
    for (unsigned index = 0U; index < count; ++index)
    {
        assert(!step_temperature(10U, temperature_c));
    }
}

static void test_voltage_filter_and_start(void)
{
    reset_protection();
    s_foc.bus_voltage_filtered_v = NAN;
    s_foc.bus_voltage_filter_alpha = MOTOR_PROTECTION_BUS_VOLTAGE_FILTER_ALPHA;
    s_voltage_v = 28.0f;
    MotorVoltage_Update(&s_foc);
    assert(s_foc.bus_voltage_filtered_v == 28.0f);
    s_voltage_v = 48.0f;
    MotorVoltage_Update(&s_foc);
    assert(s_foc.bus_voltage_v == 48.0f && s_foc.bus_voltage_filtered_v == 29.0f);
    electrical_without_trip(21U);
    assert(MotorFault_ElectricalCanStart(&s_foc));
    s_voltage_v = INFINITY;
    MotorVoltage_Update(&s_foc);
    assert(!isfinite(s_foc.bus_voltage_filtered_v));
    assert(!MotorFault_ElectricalCanStart(&s_foc));
    s_voltage_v = 37.0f;
    MotorVoltage_Update(&s_foc);
    assert(s_foc.bus_voltage_filtered_v == 37.0f);

    s_foc.phase_current_a = (ABCVect){15.0f, -15.0f, 15.0f};
    s_foc.bus_current_a = 10.0f;
    s_foc.bus_current_filtered_a = 30.0f;
    const float voltages_v[] = {38.0f, 22.0f, 37.0f, 23.0f};
    for (unsigned index = 0U; index < sizeof(voltages_v) / sizeof(voltages_v[0]); ++index)
    {
        s_foc.bus_voltage_filtered_v = voltages_v[index];
        assert(MotorFault_ElectricalCanStart(&s_foc));
        electrical_without_trip(21U);
    }
    s_foc.bus_current_a = -41.0f;
    electrical_without_trip(21U);
    s_foc.bus_current_a = NAN;
    assert(!MotorFault_ElectricalCanStart(&s_foc));
    temperature_without_trip(501U, 85.0f);
    assert(s_motor.fault_code == MOTOR_FAULT_NONE);
    assert(MotorFault_GetProtectionBits(&s_recovery) == 0U);
}

static void test_electrical_trip_and_recovery(void)
{
    reset_protection();
    s_motor.fault_code = MOTOR_FAULT_CAN_DISCONNECTED;
    s_foc.bus_voltage_filtered_v = 38.01f;
    s_foc.bus_current_a = 10.01f;
    assert(!MotorFault_ElectricalCanStart(&s_foc));
    for (unsigned index = 0U; index < 21U; ++index)
    {
        s_foc.phase_current_a = (ABCVect){0};
        switch (index % 3U)
        {
        case 0U:
            s_foc.phase_current_a.a = -15.01f;
            break;
        case 1U:
            s_foc.phase_current_a.b = 15.01f;
            break;
        default:
            s_foc.phase_current_a.c = -15.01f;
            break;
        }
        assert(step_electrical(FOC_CYCLES) == (index == 20U));
        if (index < 20U)
        {
            assert(s_motor.fault_code == MOTOR_FAULT_CAN_DISCONNECTED);
            assert(MotorFault_GetProtectionBits(&s_recovery) == 0U);
        }
    }
    assert(s_motor.fault_code == MOTOR_FAULT_OVERVOLTAGE);
    uint32_t expected =
        MOTOR_FAULT_OVERVOLTAGE | MOTOR_FAULT_OVERCURRENT | MOTOR_FAULT_BUS_OVERCURRENT;
    assert(MotorFault_GetProtectionBits(&s_recovery) == expected);

    s_foc.bus_voltage_filtered_v = 21.99f;
    electrical_without_trip(20U);
    assert(step_electrical(FOC_CYCLES));
    expected |= MOTOR_FAULT_UNDERVOLTAGE;
    assert(s_motor.fault_code == MOTOR_FAULT_OVERVOLTAGE);
    assert(MotorFault_GetProtectionBits(&s_recovery) == expected);

    s_foc.bus_voltage_filtered_v = 24.0f;
    s_foc.phase_current_a = (ABCVect){-13.5f, 13.5f, 13.5f};
    s_foc.bus_current_a = 9.0f;
    electrical_without_trip(2000U);
    assert(!s_recovery.dwell[MOTOR_PROTECTION_OVERVOLTAGE].recovered &&
           !s_recovery.dwell[MOTOR_PROTECTION_UNDERVOLTAGE].recovered);
    electrical_without_trip(1U);
    assert(s_recovery.dwell[MOTOR_PROTECTION_OVERVOLTAGE].recovered &&
           s_recovery.dwell[MOTOR_PROTECTION_UNDERVOLTAGE].recovered);
    s_foc.bus_voltage_filtered_v = 36.0f;
    electrical_without_trip(17999U);
    assert(!MotorFault_ProtectionsRecovered(&s_recovery, s_cycles, s_time_ms));
    electrical_without_trip(1U);
    assert(MotorFault_ProtectionsRecovered(&s_recovery, s_cycles, s_time_ms));
    assert(MotorFault_ProtectionsRecovered(&s_recovery, s_cycles + 75U * CYCLES_PER_US, s_time_ms));
    assert(!MotorFault_ProtectionsRecovered(
        &s_recovery, s_cycles + 75U * CYCLES_PER_US + 1U, s_time_ms));

    s_foc.phase_current_a.b = INFINITY;
    electrical_without_trip(1U);
    assert(!s_recovery.dwell[MOTOR_PROTECTION_PHASE_OVERCURRENT].recovered &&
           s_recovery.dwell[MOTOR_PROTECTION_BUS_OVERCURRENT].recovered);
    MotorFault_BreakElectricalContinuity(&s_recovery);
    assert(!s_recovery.dwell[MOTOR_PROTECTION_BUS_OVERCURRENT].recovered);
    assert(MotorFault_GetProtectionBits(&s_recovery) == expected);
}

static void test_discontinuous_electrical_samples(void)
{
    const uint32_t gaps_cycles[] = {0U, 75U * CYCLES_PER_US, 75U * CYCLES_PER_US + 1U};
    for (unsigned index = 0U; index < sizeof(gaps_cycles) / sizeof(gaps_cycles[0]); ++index)
    {
        reset_protection();
        s_foc.phase_current_a.a = 16.0f;
        electrical_without_trip(20U);
        assert(step_electrical(gaps_cycles[index]) == (index == 1U));
        if (index != 1U)
        {
            electrical_without_trip(19U);
            assert(step_electrical(FOC_CYCLES));
        }
    }

    reset_protection();
    s_foc.phase_current_a.a = 16.0f;
    s_foc.bus_current_a = 10.01f;
    electrical_without_trip(20U);
    s_foc.phase_current_a.c = NAN;
    assert(step_electrical(FOC_CYCLES));
    assert(MotorFault_GetProtectionBits(&s_recovery) == MOTOR_FAULT_BUS_OVERCURRENT);
    s_foc.phase_current_a.c = 0.0f;
    electrical_without_trip(20U);
    assert(step_electrical(FOC_CYCLES));
    assert(s_motor.fault_code == MOTOR_FAULT_BUS_OVERCURRENT);
}

static void test_temperature_and_clear(void)
{
    reset_protection();
    temperature_without_trip(600U, NAN);
    assert(s_motor.fault_code == MOTOR_FAULT_NONE);
    assert(MotorFault_GetProtectionBits(&s_recovery) == 0U);

    const uint32_t gaps_ms[] = {0U, 15U, 16U};
    for (unsigned index = 0U; index < sizeof(gaps_ms) / sizeof(gaps_ms[0]); ++index)
    {
        reset_protection();
        temperature_without_trip(500U, 85.1f);
        assert(step_temperature(gaps_ms[index], 85.1f) == (index == 1U));
        if (index != 1U)
        {
            temperature_without_trip(499U, 85.1f);
            assert(step_temperature(10U, 85.1f));
        }
        assert(s_motor.fault_code == MOTOR_FAULT_MOTOR_OVERTEMPERATURE);
        assert(MotorFault_GetProtectionBits(&s_recovery) == MOTOR_FAULT_MOTOR_OVERTEMPERATURE);
        temperature_without_trip(500U, 80.0f);
        assert(!MotorFault_ProtectionsRecovered(&s_recovery, s_cycles, s_time_ms));
        temperature_without_trip(1U, 80.0f);
        assert(MotorFault_ProtectionsRecovered(&s_recovery, s_cycles, s_time_ms + 15U));
        assert(!MotorFault_ProtectionsRecovered(&s_recovery, s_cycles, s_time_ms + 16U));
        assert(!step_temperature(10U, -INFINITY));
        assert(!s_recovery.dwell[MOTOR_PROTECTION_MOTOR_OVERTEMPERATURE].recovered);
    }

    temperature_without_trip(501U, 80.0f);
    s_foc.bus_voltage_filtered_v = 39.0f;
    electrical_without_trip(20U);
    assert(MotorFault_ProtectionsRecovered(&s_recovery, s_cycles, s_time_ms));
    s_motor.fault_code = MOTOR_FAULT_NONE;
    MotorFault_ClearProtections(&s_recovery);
    assert(MotorFault_GetProtectionBits(&s_recovery) == 0U);
    assert(step_electrical(FOC_CYCLES));
    assert(s_motor.fault_code == MOTOR_FAULT_OVERVOLTAGE);
}

static void test_interleaved_sample_sources(void)
{
    reset_protection();
    s_foc.bus_voltage_filtered_v = 39.0f;
    electrical_without_trip(20U);
    /* 温度无效不会打断已到 950 µs 的电压窗口。 */
    assert(!step_temperature(10U, NAN));
    assert(step_electrical(FOC_CYCLES));
    assert(MotorFault_GetProtectionBits(&s_recovery) == MOTOR_FAULT_OVERVOLTAGE);

    s_foc.bus_voltage_filtered_v = 28.0f;
    assert(!step_temperature(10U, 85.1f));
    for (unsigned index = 0U; index < 499U; ++index)
    {
        electrical_without_trip(FOC_FREQ / 100U);
        assert(!step_temperature(10U, 85.1f));
    }
    /* 先到的电气快拍跨过 5 s，直到新 NTC 样本才允许锁存过温。 */
    electrical_without_trip(FOC_FREQ / 100U);
    assert(s_recovery.last_temperature_ms == s_time_ms);
    assert(MotorFault_GetProtectionBits(&s_recovery) == MOTOR_FAULT_OVERVOLTAGE);
    assert(step_temperature(10U, 85.1f));
    const uint32_t both_faults = MOTOR_FAULT_OVERVOLTAGE | MOTOR_FAULT_MOTOR_OVERTEMPERATURE;
    assert(MotorFault_GetProtectionBits(&s_recovery) == both_faults);
    assert(s_motor.fault_code == MOTOR_FAULT_OVERVOLTAGE);

    s_foc.bus_voltage_filtered_v = NAN;
    assert(!step_temperature(10U, 80.0f));
    for (unsigned index = 0U; index < 500U; ++index)
    {
        electrical_without_trip(FOC_FREQ / 100U);
        assert(!step_temperature(10U, 80.0f));
    }
    assert(s_recovery.dwell[MOTOR_PROTECTION_MOTOR_OVERTEMPERATURE].recovered);
    assert(!s_recovery.dwell[MOTOR_PROTECTION_OVERVOLTAGE].recovered);
    assert(!MotorFault_ProtectionsRecovered(&s_recovery, s_cycles, s_time_ms));
    assert(MotorFault_GetProtectionBits(&s_recovery) == both_faults);
}

static void test_invalid_sample_kind(void)
{
    reset_protection();
    s_foc.bus_voltage_filtered_v = 39.0f;
    electrical_without_trip(20U);
    assert(!step_temperature(10U, 86.0f));
    MotorFault_Report(&s_motor, MOTOR_FAULT_ENCODER);
    unsigned char recovery_before[sizeof(s_recovery)];
    unsigned char motor_before[sizeof(s_motor)];
    memcpy(recovery_before, &s_recovery, sizeof(recovery_before));
    memcpy(motor_before, &s_motor, sizeof(motor_before));
    const MotorProtectionSample sample = {.kind = (MotorProtectionSampleKind)UINT8_MAX,
                                          .value.electrical = {&s_foc, s_cycles + FOC_CYCLES}};
    assert(!MotorFault_Update(&s_recovery, &s_motor, &sample));
    assert(memcmp(recovery_before, &s_recovery, sizeof(recovery_before)) == 0);
    assert(memcmp(motor_before, &s_motor, sizeof(motor_before)) == 0);
    assert(step_electrical(FOC_CYCLES));
    assert(s_motor.fault_code == MOTOR_FAULT_ENCODER);
}

static void test_startup_offset_and_foc_limits(void)
{
    const float phase_counts[] = {1948.0f, 2148.0f, 1947.75f, 2148.25f};
    const float bus_counts[] = {2148.0f, 1948.0f, 2048.0f, 2048.0f, 1947.0f, 2149.0f};
    for (unsigned index = 0U; index < sizeof(bus_counts) / sizeof(bus_counts[0]); ++index)
    {
        reset_protection();
        MotorConfiguration configuration = {0};
        CurrentOffsetCalibration calibration;
        s_phase_counts = index < 4U ? phase_counts[index] : 2048.0f;
        s_bus_counts = bus_counts[index];
        s_phase_writes = s_bus_writes = 0U;
        MotorCurrentOffsets_Init(&calibration, &configuration, &s_foc, true);
        bool passes = index < 2U;
        for (unsigned sample = 0U; sample < CURRENT_OFFSET_SAMPLE_COUNT; ++sample)
        {
            bool completed = MotorCurrentOffsets_Calibrate(&calibration, &configuration, &s_motor);
            assert(completed == (passes && sample + 1U == CURRENT_OFFSET_SAMPLE_COUNT));
        }
        assert(calibration.complete == passes && calibration.failed != passes);
        assert(MotorCurrentOffsets_IsValid(&configuration) == passes);
        assert(s_phase_writes == (passes ? 1U : 0U) && s_bus_writes == s_phase_writes);
        assert(s_motor.fault_code == (passes ? MOTOR_FAULT_NONE : MOTOR_FAULT_CURRENT_OFFSET));
    }

    reset_protection();
    MotorConfiguration configuration = {0};
    CurrentOffsetCalibration calibration;
    MotorCurrentOffsets_Init(&calibration, &configuration, &s_foc, false);
    s_phase_counts = 2148.0f;
    for (unsigned sample = 0U; sample < CURRENT_OFFSET_SAMPLE_COUNT - 1U; ++sample)
    {
        assert(!MotorCurrentOffsets_Calibrate(&calibration, &configuration, &s_motor));
    }
    s_phase_counts = 2148.25f;
    assert(!MotorCurrentOffsets_Calibrate(&calibration, &configuration, &s_motor));
    assert(calibration.failed && calibration.phase_offset_counts[0] == 2148.0f);

    reset_protection();
    configuration.application.current_limit_a = 2.0f;
    configuration.model.calibration_current_a = 10.0f;
    s_foc.phase_current_a = (ABCVect){12.0f, -12.0f, 0.0f};
    assert(Foc_Prepare(&configuration, &s_foc, &s_motor, FOC_CONTROL_VOLTAGE, 0, 0, 0, 2));
    assert(Foc_Prepare(&configuration, &s_foc, &s_motor, FOC_CONTROL_ID_VQ, 0, 0, 0, 2));
    assert(s_motor.fault_code == MOTOR_FAULT_NONE);
    configuration.application.current_limit_a = 10.01f;
    assert(!Foc_Prepare(&configuration, &s_foc, &s_motor, FOC_CONTROL_VOLTAGE, 0, 0, 0, 2));
    assert(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);
    s_motor.fault_code = MOTOR_FAULT_NONE;
    configuration.application.current_limit_a = 10.0f;
    configuration.model.calibration_current_a = 0.0f;
    const MotorAxisPreset preset = {0};
    configuration.preset = &preset;
    s_motor.control_mode = MOTOR_CONTROL_OPEN_VOLTAGE;
    assert(Foc_Prepare(&configuration, &s_foc, &s_motor, FOC_CONTROL_VOLTAGE, 0, 0, 0, 2));
    s_motor.control_mode = MOTOR_CONTROL_NONE;
    assert(!Foc_Prepare(&configuration, &s_foc, &s_motor, FOC_CONTROL_VOLTAGE, 0, 0, 0, 2));
    assert(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);
    s_motor.fault_code = MOTOR_FAULT_NONE;
    configuration.model.calibration_current_a = 10.0f;
    s_foc.phase_current_a = (ABCVect){FLT_MAX, FLT_MAX, -FLT_MAX};
    assert(!Foc_Prepare(&configuration, &s_foc, &s_motor, FOC_CONTROL_VOLTAGE, 0, 0, 0, 2));
    assert(s_motor.fault_code == MOTOR_FAULT_INVALID_PARAMETERS);
}

int main(void)
{
    assert(FOC_CYCLES == 9000U);
    test_voltage_filter_and_start();
    test_electrical_trip_and_recovery();
    test_discontinuous_electrical_samples();
    test_temperature_and_clear();
    test_interleaved_sample_sources();
    test_invalid_sample_kind();
    test_startup_offset_and_foc_limits();
    puts("PASS AT32 electrical and temperature protection, offset and FOC boundaries");
    return 0;
}
