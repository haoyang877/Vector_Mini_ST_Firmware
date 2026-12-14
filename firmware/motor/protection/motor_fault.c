#include "application_config.h"
#include "motor_fault.h"
#include "bsp_system.h"
#include <stddef.h>
#include <math.h>
#include "motor_sensing.h"
#include "control_math.h"

/* 保留既有 2 kHz 监督过流恢复计数 2000 拍（1 s）。 */
#define RUN_STATE_OC_RECOVER_TICKS 2000U

/* 报告只锁存故障；清除和模式变化由 APP 生命周期所有者处理。 */
void MotorFault_Report(MotorControlState *motor, MotorFaultCode error)
{
    if (motor != NULL && error != MOTOR_FAULT_NONE)
    {
        /* 快故障抢占低频报告时，后者不能覆盖已锁存的真实故障。 */
        if (!BspSystem_CompareExchange32(&motor->fault_code, MOTOR_FAULT_NONE, error))
        {
            (void)BspSystem_CompareExchange32(
                &motor->fault_code, MOTOR_FAULT_CAN_DISCONNECTED, error);
        }
    }
}

#if MOTOR_FIVE_PROTECTIONS_ENABLED
static const MotorFaultCode s_protection_faults[MOTOR_PROTECTION_COUNT] = {
    MOTOR_FAULT_OVERVOLTAGE,
    MOTOR_FAULT_UNDERVOLTAGE,
    MOTOR_FAULT_OVERCURRENT,
    MOTOR_FAULT_BUS_OVERCURRENT,
    MOTOR_FAULT_MOTOR_OVERTEMPERATURE};

typedef struct
{
    float trip_minimum, trip_maximum;
    float recovery_minimum, recovery_maximum;
} ElectricalProtectionLimits;

static const ElectricalProtectionLimits s_electrical_limits[] = {
    [MOTOR_PROTECTION_OVERVOLTAGE] = {-INFINITY,
                                      MOTOR_PROTECTION_BUS_VOLTAGE_TRIP_MAX_V,
                                      MOTOR_PROTECTION_BUS_VOLTAGE_RECOVERY_MIN_V,
                                      MOTOR_PROTECTION_BUS_VOLTAGE_RECOVERY_MAX_V},
    [MOTOR_PROTECTION_UNDERVOLTAGE] = {MOTOR_PROTECTION_BUS_VOLTAGE_TRIP_MIN_V,
                                       INFINITY,
                                       MOTOR_PROTECTION_BUS_VOLTAGE_RECOVERY_MIN_V,
                                       MOTOR_PROTECTION_BUS_VOLTAGE_RECOVERY_MAX_V},
    [MOTOR_PROTECTION_PHASE_OVERCURRENT] = {-INFINITY,
                                            MOTOR_PROTECTION_PHASE_CURRENT_TRIP_A,
                                            -INFINITY,
                                            MOTOR_PROTECTION_PHASE_CURRENT_RECOVERY_A},
    [MOTOR_PROTECTION_BUS_OVERCURRENT] = {-INFINITY,
                                          MOTOR_PROTECTION_BUS_CURRENT_TRIP_A,
                                          -INFINITY,
                                          MOTOR_PROTECTION_BUS_CURRENT_RECOVERY_A},
};

/* 清除连续计时和恢复资格，保留已锁存故障。 */
static void reset_protection_timing(MotorProtectionDwell *dwell)
{
    dwell->timing = false;
    dwell->recovered = false;
}

/*
 * 按条件持续时间确认故障或恢复；仅新锁存故障时返回 true。
 * 样本不连续时，合格的本拍作为新计时起点。
 * now 和 duration 使用相同时间单位，由调用方选择周期数或毫秒。
 */
static bool update_protection_timing(
    MotorProtectionDwell *dwell, bool condition, bool continuous, uint32_t now, uint32_t duration)
{
    if (!condition || !continuous)
    {
        reset_protection_timing(dwell);
    }
    if (!condition)
    {
        return false;
    }
    if (!dwell->timing)
    {
        dwell->since = now;
        dwell->timing = true;
        return false;
    }
    if (now - dwell->since < duration)
    {
        return false;
    }
    if (dwell->latched)
    {
        dwell->recovered = true;
        return false;
    }
    dwell->latched = true;
    dwell->timing = false;
    return true;
}

static float maximum_phase_current_a(const FocState *foc)
{
    const ABCVect *phase = &foc->phase_current_a;
    if (!(isfinite(phase->a) && isfinite(phase->b) && isfinite(phase->c)))
    {
        return NAN;
    }
    float a = fabsf(phase->a);
    float b = fabsf(phase->b);
    float c = fabsf(phase->c);
    float maximum = a > b ? a : b;
    return maximum > c ? maximum : c;
}

bool MotorFault_Update(MotorFaultRecovery *recovery,
                       MotorControlState *motor,
                       const MotorProtectionSample *sample)
{
    switch (sample->kind)
    {
    case MOTOR_PROTECTION_SAMPLE_ELECTRICAL:
    {
        const FocState *foc = sample->value.electrical.foc;
        uint32_t now_cycles = sample->value.electrical.cycles;
        uint32_t gap_cycles = now_cycles - recovery->last_electrical_cycles;
        bool continuous = recovery->has_electrical_sample && gap_cycles != 0U &&
                          gap_cycles <= MOTOR_PROTECTION_ELECTRICAL_MAX_GAP_CYCLES;
        recovery->last_electrical_cycles = now_cycles;
        recovery->has_electrical_sample = true;

        const float readings[] = {[MOTOR_PROTECTION_OVERVOLTAGE] = foc->bus_voltage_filtered_v,
                                  [MOTOR_PROTECTION_UNDERVOLTAGE] = foc->bus_voltage_filtered_v,
                                  [MOTOR_PROTECTION_PHASE_OVERCURRENT] =
                                      maximum_phase_current_a(foc),
                                  [MOTOR_PROTECTION_BUS_OVERCURRENT] = foc->bus_current_a};
        bool newly_latched = false;
        /* 首因顺序固定，仍推进同拍所有电气窗口。 */
        for (unsigned source = 0U; source < MOTOR_PROTECTION_MOTOR_OVERTEMPERATURE; ++source)
        {
            MotorProtectionDwell *dwell = &recovery->dwell[source];
            const ElectricalProtectionLimits *limits = &s_electrical_limits[source];
            float reading = readings[source];
            bool condition;
            uint32_t duration = MOTOR_PROTECTION_ELECTRICAL_TRIP_CYCLES;
            if (dwell->latched)
            {
                condition =
                    reading >= limits->recovery_minimum && reading <= limits->recovery_maximum;
                duration = source <= MOTOR_PROTECTION_UNDERVOLTAGE
                               ? MOTOR_PROTECTION_VOLTAGE_RECOVERY_CYCLES
                               : MOTOR_PROTECTION_CURRENT_RECOVERY_CYCLES;
            }
            else
            {
                condition = reading < limits->trip_minimum || reading > limits->trip_maximum;
            }
            if (update_protection_timing(
                    dwell, isfinite(reading) && condition, continuous, now_cycles, duration))
            {
                MotorFault_Report(motor, s_protection_faults[source]);
                newly_latched = true;
            }
        }
        return newly_latched;
    }
    case MOTOR_PROTECTION_SAMPLE_TEMPERATURE:
    {
        float temperature_c = sample->value.temperature.celsius;
        uint32_t now_ms = sample->value.temperature.time_ms;
        uint32_t gap_ms = now_ms - recovery->last_temperature_ms;
        bool continuous = recovery->has_temperature_sample && gap_ms != 0U &&
                          gap_ms <= MOTOR_PROTECTION_TEMPERATURE_MAX_GAP_MS;
        recovery->last_temperature_ms = now_ms;
        recovery->has_temperature_sample = true;

        bool valid = isfinite(temperature_c);
        MotorProtectionDwell *dwell = &recovery->dwell[MOTOR_PROTECTION_MOTOR_OVERTEMPERATURE];
        bool condition = dwell->latched ? temperature_c <= MOTOR_PROTECTION_TEMPERATURE_RECOVERY_C
                                        : temperature_c > MOTOR_PROTECTION_TEMPERATURE_TRIP_C;
        if (!update_protection_timing(dwell,
                                      valid && condition,
                                      continuous,
                                      now_ms,
                                      MOTOR_PROTECTION_TEMPERATURE_DWELL_MS))
        {
            return false;
        }
        MotorFault_Report(motor, MOTOR_FAULT_MOTOR_OVERTEMPERATURE);
        return true;
    }
    default:
        return false;
    }
}

void MotorFault_BreakElectricalContinuity(MotorFaultRecovery *recovery)
{
    recovery->has_electrical_sample = false;
    for (unsigned source = 0U; source < MOTOR_PROTECTION_MOTOR_OVERTEMPERATURE; ++source)
    {
        reset_protection_timing(&recovery->dwell[source]);
    }
}

uint32_t MotorFault_GetProtectionBits(const MotorFaultRecovery *recovery)
{
    uint32_t bits = 0U;
    for (unsigned source = 0U; source < MOTOR_PROTECTION_COUNT; ++source)
    {
        if (recovery->dwell[source].latched)
        {
            bits |= s_protection_faults[source];
        }
    }
    return bits;
}

bool MotorFault_ProtectionsRecovered(const MotorFaultRecovery *recovery,
                                     uint32_t now_cycles,
                                     uint32_t now_ms)
{
    bool electrical_fresh =
        recovery->has_electrical_sample &&
        now_cycles - recovery->last_electrical_cycles <= MOTOR_PROTECTION_ELECTRICAL_MAX_GAP_CYCLES;
    bool temperature_fresh =
        recovery->has_temperature_sample &&
        now_ms - recovery->last_temperature_ms <= MOTOR_PROTECTION_TEMPERATURE_MAX_GAP_MS;
    for (unsigned source = 0U; source < MOTOR_PROTECTION_COUNT; ++source)
    {
        const MotorProtectionDwell *dwell = &recovery->dwell[source];
        bool fresh = electrical_fresh;
        if (source == MOTOR_PROTECTION_MOTOR_OVERTEMPERATURE)
        {
            fresh = temperature_fresh;
        }
        if (dwell->latched && !(dwell->recovered && fresh))
        {
            return false;
        }
    }
    return true;
}

void MotorFault_ClearProtections(MotorFaultRecovery *recovery)
{
    for (unsigned source = 0U; source < MOTOR_PROTECTION_COUNT; ++source)
    {
        MotorProtectionDwell *dwell = &recovery->dwell[source];
        if (dwell->latched)
        {
            dwell->latched = false;
            reset_protection_timing(dwell);
        }
    }
}

bool MotorFault_ElectricalCanStart(const FocState *foc)
{
    float voltage_v = foc->bus_voltage_filtered_v;
    return voltage_v >= MOTOR_PROTECTION_BUS_VOLTAGE_TRIP_MIN_V &&
           voltage_v <= MOTOR_PROTECTION_BUS_VOLTAGE_TRIP_MAX_V &&
           maximum_phase_current_a(foc) <= MOTOR_PROTECTION_PHASE_CURRENT_TRIP_A &&
           isfinite(foc->bus_current_a) &&
           foc->bus_current_a <= MOTOR_PROTECTION_BUS_CURRENT_TRIP_A;
}
#else
void MotorFault_UpdateRecovery(MotorFaultRecovery *recovery,
                               const FocState *foc,
                               MotorFaultCode error)
{
    if (error != MOTOR_FAULT_OVERCURRENT)
    {
        recovery->overcurrent_ticks = 0U;
        return;
    }
    if (Math_Abs(foc->phase_current_a.a) < MOTOR_SENSING_OVERCURRENT_TRIP_A * 0.9f &&
        Math_Abs(foc->phase_current_a.b) < MOTOR_SENSING_OVERCURRENT_TRIP_A * 0.9f &&
        Math_Abs(foc->phase_current_a.c) < MOTOR_SENSING_OVERCURRENT_TRIP_A * 0.9f)
    {
        if (recovery->overcurrent_ticks < RUN_STATE_OC_RECOVER_TICKS)
        {
            ++recovery->overcurrent_ticks;
        }
        return;
    }
    recovery->overcurrent_ticks = 0U;
}
#endif

bool MotorFault_SourceRecovered(const MotorConfiguration *configuration,
                                const MotorFaultRecovery *recovery,
                                const FocState *foc,
                                const EncoderState *rotor_encoder,
                                MotorFaultCode error,
                                bool samples_fresh,
                                bool maintenance_released)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    (void)foc;
    for (unsigned source = 0U; source < MOTOR_PROTECTION_COUNT; ++source)
    {
        if (s_protection_faults[source] == error)
        {
            return recovery->dwell[source].recovered;
        }
    }
#endif
    switch (error)
    {
    case MOTOR_FAULT_ENCODER:
        return samples_fresh && Encoder_IsOnline(rotor_encoder);
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    case MOTOR_FAULT_OVERVOLTAGE:
    case MOTOR_FAULT_UNDERVOLTAGE:
        return (isfinite(foc->bus_voltage_filtered_v) &&
                foc->bus_voltage_filtered_v >= BUS_VOLTAGE_ENABLE_MIN_V &&
                foc->bus_voltage_filtered_v <= BUS_VOLTAGE_ENABLE_MAX_V);
    case MOTOR_FAULT_OVERCURRENT:
        return recovery->overcurrent_ticks >= RUN_STATE_OC_RECOVER_TICKS;
#endif
    case MOTOR_FAULT_CURRENT_OFFSET:
        return MotorCurrentOffsets_IsValid(configuration);
    case MOTOR_FAULT_INVALID_PARAMETERS:
        return configuration->application.axis_profile_valid &&
               configuration->model.motor_pole_pairs > 0 &&
               isfinite(configuration->application.current_limit_a) &&
               configuration->application.current_limit_a > 0.0f;
    case MOTOR_FAULT_CAN_DISCONNECTED:
        return samples_fresh;
    default:
        return (error & (MOTOR_FAULT_PHASE_RESISTANCE | MOTOR_FAULT_PHASE_INDUCTANCE |
                         MOTOR_FAULT_ENCODER_NOT_CALIBRATED | MOTOR_FAULT_SENSORLESS |
                         MOTOR_FAULT_FRICTION_IDENTIFICATION | MOTOR_FAULT_COGGING_CALIBRATION |
                         MOTOR_FAULT_LINEAR_HALL_CALIBRATION | MOTOR_FAULT_CALIBRATION_OVERSPEED |
                         MOTOR_FAULT_CALIBRATION_STORAGE)) != 0U &&
               (error & (error - 1U)) == 0U && configuration->application.axis_profile_valid &&
               maintenance_released;
    }
}
