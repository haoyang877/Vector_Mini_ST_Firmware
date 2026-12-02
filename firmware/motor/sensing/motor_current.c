#include "motor_sensing.h"

#include <math.h>

#include "application_config.h"
#include "motor_fault.h"
#include "bsp_adc.h"
#include "bsp_pwm.h"
#include "control_math.h"

/* 正常电流测量与独立的INIT零偏校正。 */

#if MOTOR_FIVE_PROTECTIONS_ENABLED
static bool startup_offset_sum_in_range(uint32_t sum_raw, uint32_t accumulations)
{
    /* 在整数域比较均值边界，避免浮点舍入接纳刚越界的累加结果。 */
    uint32_t sample_count = CURRENT_OFFSET_SAMPLE_COUNT * accumulations;
    return sum_raw >= sample_count * AT32_STARTUP_CURRENT_OFFSET_MIN_COUNTS &&
           sum_raw <= sample_count * AT32_STARTUP_CURRENT_OFFSET_MAX_COUNTS;
}
#endif

/* 不把2048或上次存储零点当作本次上电校正资格。 */
void MotorCurrentOffsets_Init(CurrentOffsetCalibration *calibration,
                              MotorConfiguration *configuration,
                              FocState *foc,
                              bool bus_current_enabled)
{
    *calibration = (CurrentOffsetCalibration){.bus_current_enabled = bus_current_enabled,
                                              .phases_disabled = BspPwm_ArePhasesDisabled,
                                              .phase_offset_counts = {NAN, NAN, NAN},
                                              .bus_offset_counts = NAN};
    configuration->device.phase_a_offset_counts = NAN;
    configuration->device.phase_b_offset_counts = NAN;
    configuration->device.phase_c_offset_counts = NAN;
    foc->phase_current_a = (ABCVect){NAN, NAN, NAN};
    foc->bus_current_a = NAN;
    foc->bus_current_filtered_a = NAN;
}

/* 保留采样证据和首个故障；失败后不自动恢复上电校正资格。 */
static void fail_current_offset_calibration(CurrentOffsetCalibration *calibration,
                                            MotorControlState *motor_state)
{
    calibration->failed = true;
    MotorFault_Report(motor_state, MOTOR_FAULT_CURRENT_OFFSET);
}

bool MotorCurrentOffsets_Calibrate(CurrentOffsetCalibration *calibration,
                                   MotorConfiguration *configuration,
                                   MotorControlState *motor_state)
{
    if (calibration->complete || calibration->failed ||
        calibration->sample_count >= CURRENT_OFFSET_SAMPLE_COUNT)
    {
        return false;
    }
    if (!calibration->phases_disabled() || motor_state->control_mode != MOTOR_CONTROL_NONE)
    {
        fail_current_offset_calibration(calibration, motor_state);
        return false;
    }
    for (unsigned phase = 0U; phase < 3U; ++phase)
    {
        float counts = BspAdc_ReadRawChannel((BspAdcChannel)(BSP_ADC_PHASE_CURRENT_A + phase));
        if (!(counts >= 0.0f && counts <= CURRENT_SENSE_PROFILE_ADC_MAX_COUNTS))
        {
            fail_current_offset_calibration(calibration, motor_state);
            return false;
        }
        /* 恢复硬件累加整数域，避免逐拍浮点求和。失败后的部分累计不会发布。 */
        calibration->phase_sum_raw[phase] += (uint32_t)(counts * MOTOR_SENSING_ADC_SAMPLE_COUNT);
    }
    if (calibration->bus_current_enabled)
    {
        float counts = BspAdc_ReadRawChannel(BSP_ADC_BUS_CURRENT);
        if (!(counts >= 0.0f && counts <= CURRENT_SENSE_PROFILE_ADC_MAX_COUNTS))
        {
            fail_current_offset_calibration(calibration, motor_state);
            return false;
        }
        /* 母线为12位单次采样，不能套用三相的硬件累加倍率。 */
        calibration->bus_sum_raw += (uint32_t)counts;
    }
    ++calibration->sample_count;
    if (calibration->sample_count != CURRENT_OFFSET_SAMPLE_COUNT)
    {
        return false;
    }
    const float scale = BSP_ADC_SUM_TO_COUNTS / (float)CURRENT_OFFSET_SAMPLE_COUNT;
    const float offsets[3] = {(float)calibration->phase_sum_raw[0] * scale,
                              (float)calibration->phase_sum_raw[1] * scale,
                              (float)calibration->phase_sum_raw[2] * scale};
    float bus_offset_counts = NAN;
    if (calibration->bus_current_enabled)
    {
        bus_offset_counts = (float)calibration->bus_sum_raw / (float)CURRENT_OFFSET_SAMPLE_COUNT;
    }
    for (unsigned phase = 0U; phase < 3U; ++phase)
    {
        calibration->phase_offset_counts[phase] = offsets[phase];
    }
    calibration->bus_offset_counts = bus_offset_counts;
    for (unsigned phase = 0U; phase < 3U; ++phase)
    {
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        bool valid = startup_offset_sum_in_range(calibration->phase_sum_raw[phase],
                                                 MOTOR_SENSING_ADC_SAMPLE_COUNT);
#else
        bool valid = MotorCurrentOffset_InRange(offsets[phase]);
#endif
        if (!valid)
        {
            fail_current_offset_calibration(calibration, motor_state);
            return false;
        }
    }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    bool bus_offset_valid = startup_offset_sum_in_range(calibration->bus_sum_raw, 1U);
#else
    bool bus_offset_valid = MotorCurrentOffset_InRange(bus_offset_counts);
#endif
    if (calibration->bus_current_enabled && !bus_offset_valid)
    {
        fail_current_offset_calibration(calibration, motor_state);
        return false;
    }
    if (!calibration->phases_disabled() || motor_state->control_mode != MOTOR_CONTROL_NONE)
    {
        fail_current_offset_calibration(calibration, motor_state);
        return false;
    }
    BspAdc_SetPhaseOffsets(offsets);
    if (calibration->bus_current_enabled)
    {
        BspAdc_SetBusCurrentOffset(bus_offset_counts);
    }
    configuration->device.phase_a_offset_counts = offsets[0];
    configuration->device.phase_b_offset_counts = offsets[1];
    configuration->device.phase_c_offset_counts = offsets[2];
    calibration->complete = true;
    return true;
}

/* 依次读取三相和母线电流；零偏换算由BSP负责，母线失效后首个有效值重建滤波基准。 */
void MotorCurrent_Update(FocState *foc)
{
    foc->phase_current_a.a = BspAdc_ReadChannel(BSP_ADC_PHASE_CURRENT_A);
    foc->phase_current_a.b = BspAdc_ReadChannel(BSP_ADC_PHASE_CURRENT_B);
    foc->phase_current_a.c = BspAdc_ReadChannel(BSP_ADC_PHASE_CURRENT_C);

    float bus_current_a = BspAdc_ReadChannel(BSP_ADC_BUS_CURRENT);
    foc->bus_current_a = bus_current_a;
    if (!isfinite(bus_current_a) || !isfinite(foc->bus_current_filtered_a))
    {
        foc->bus_current_filtered_a = bus_current_a;
        return;
    }
    UTILS_LP_FAST(foc->bus_current_filtered_a, foc->bus_current_a, foc->bus_current_filter_alpha);
}

bool MotorCurrentOffsets_IsValid(const MotorConfiguration *configuration)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    /* 运行资格用当次上电范围，旧记录及产测静态范围由各自入口检查。 */
    const MotorDeviceConfig *device = &configuration->device;
    const float minimum_counts = AT32_STARTUP_CURRENT_OFFSET_MIN_COUNTS;
    const float maximum_counts = AT32_STARTUP_CURRENT_OFFSET_MAX_COUNTS;
    return device->phase_a_offset_counts >= minimum_counts &&
           device->phase_a_offset_counts <= maximum_counts &&
           device->phase_b_offset_counts >= minimum_counts &&
           device->phase_b_offset_counts <= maximum_counts &&
           device->phase_c_offset_counts >= minimum_counts &&
           device->phase_c_offset_counts <= maximum_counts;
#else
    return MotorDeviceOffsets_InRange(&configuration->device);
#endif
}
