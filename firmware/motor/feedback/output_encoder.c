#include "output_encoder.h"
#include "control_math.h"
#include <math.h>
#include <string.h>

static float wrap_angle_2pi(float angle_rad)
{
    return Math_Wrap2Pi(angle_rad);
}

static float angle_delta_rad(float angle_rad)
{
    return wrap_angle_2pi(angle_rad + _PI) - _PI;
}

void OutputEncoder_Init(OutputEncoder *encoder, float gear_ratio)
{
    *encoder =
        (OutputEncoder){.params = {.gear_ratio = gear_ratio,
                                   .direction = 1,
                                   .status = gear_ratio == 1.0f ? OUTPUT_ENCODER_CAL_OK : 0U},
                        .speed_rad_s = NAN};
}

void OutputEncoder_Locate(OutputEncoder *encoder, uint16_t motor_q15, float hall_rad)
{
    const OutputEncoderParams *params = &encoder->params;
    float motor_rad = (float)motor_q15 * (_2PI / 65536.0f);
    float motor_turns = 0.0f;
    if (params->gear_ratio != 1.0f)
    {
        motor_turns =
            (float)Math_RoundInt(((float)params->direction * params->gear_ratio * hall_rad +
                                  params->phase_rad - motor_rad) /
                                 _2PI);
    }
    encoder->position_rad = wrap_angle_2pi(
        (float)params->direction * (motor_rad + motor_turns * _2PI - params->phase_rad) /
            params->gear_ratio -
        params->zero_rad);
    encoder->initial_position_rad = encoder->position_rad;
    encoder->motor_delta_q15 = 0;
    encoder->previous_motor_q15 = motor_q15;
    encoder->ready = true;
}

void OutputEncoder_Update(OutputEncoder *encoder, uint16_t motor_q15)
{
    encoder->motor_delta_q15 += (int16_t)(motor_q15 - encoder->previous_motor_q15);
    encoder->previous_motor_q15 = motor_q15;
    encoder->position_rad = encoder->initial_position_rad +
                            (float)encoder->motor_delta_q15 * (float)encoder->params.direction *
                                (_2PI / 65536.0f) / encoder->params.gear_ratio;
}

float OutputEncoder_GetPos(const OutputEncoder *encoder)
{
    return encoder->position_rad;
}

bool OutputEncoder_IsReady(const OutputEncoder *encoder)
{
    return encoder->ready;
}

void OutputEncoder_SetZero(OutputEncoder *encoder)
{
    encoder->params.zero_rad = wrap_angle_2pi(encoder->params.zero_rad + encoder->position_rad);
    encoder->params.status |= OUTPUT_ENCODER_ZERO_SET;
    encoder->position_rad = 0.0f;
    encoder->initial_position_rad = 0.0f;
    encoder->motor_delta_q15 = 0;
}

void OutputEncoder_CalibBegin(OutputEncoderCalib *calibration, float gear_ratio)
{
    /* 不清零整个样本数组，count 决定可读范围。 */
    calibration->count = 0U;
    calibration->motor_sum_counts = 0;
    calibration->sin_sum_counts = 0U;
    calibration->cos_sum_counts = 0U;
    calibration->sample_count = 0U;
    calibration->step_counts =
        (int32_t)(gear_ratio * 65536.0f * 1.01f / (float)(OUTPUT_ENCODER_CAL_SAMPLES - 1U));
}

void OutputEncoder_CalibSample(OutputEncoderCalib *calibration,
                               uint16_t motor_q15,
                               uint16_t sin_counts,
                               uint16_t cos_counts)
{
    if (calibration->count == OUTPUT_ENCODER_CAL_SAMPLES)
    {
        return;
    }
    if (calibration->count == 0U)
    {
        calibration->motor_counts = motor_q15;
        calibration->first_counts = motor_q15;
    }
    else
    {
        calibration->motor_counts += (int16_t)(motor_q15 - calibration->previous_q15);
    }
    calibration->previous_q15 = motor_q15;
    calibration->motor_sum_counts += calibration->motor_counts;
    calibration->sin_sum_counts += sin_counts;
    calibration->cos_sum_counts += cos_counts;
    ++calibration->sample_count;
    int32_t distance_counts = calibration->motor_counts - calibration->first_counts;
    if ((distance_counts < 0 ? -distance_counts : distance_counts) >=
        (int32_t)calibration->count * calibration->step_counts)
    {
        uint32_t sample_count = calibration->sample_count;
        int32_t motor_sum = calibration->motor_sum_counts;
        int32_t half_count = (int32_t)(sample_count >> 1U);
        OutputEncoder_CalibSetSample(
            calibration,
            calibration->count++,
            (OutputEncoderCalibSample){
                (motor_sum + (motor_sum >= 0 ? half_count : -half_count)) / (int32_t)sample_count,
                (uint16_t)((calibration->sin_sum_counts + (sample_count >> 1U)) / sample_count),
                (uint16_t)((calibration->cos_sum_counts + (sample_count >> 1U)) / sample_count)});
        calibration->motor_sum_counts = 0;
        calibration->sin_sum_counts = 0U;
        calibration->cos_sum_counts = 0U;
        calibration->sample_count = 0U;
    }
}

/* AT32 关相后的标定拟合、LUT 构建与诊断优先节省 Flash；前面的采样与位置更新保持原优化。 */
#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma push
#pragma O2
#pragma Ospace
#endif

static float sample_phase_rad(const OutputEncoderCalibSample *sample,
                              LinearHall *hall,
                              const EncoderCalibration *motor_calibration,
                              float gear_ratio,
                              int32_t direction)
{
    LinearHall_Update(hall, sample->sin_counts, sample->cos_counts);
    float motor_rad = (float)Encoder_Linearize(motor_calibration, (uint16_t)sample->motor_counts) *
                      (_2PI / 65536.0f);
    return motor_rad - (float)direction * gear_ratio * hall->val.angle_rad;
}

static int32_t corrected_counts(int32_t motor_counts, const EncoderCalibration *motor_calibration)
{
    uint16_t raw_q15 = (uint16_t)motor_counts;
    return motor_counts + (int16_t)(Encoder_Linearize(motor_calibration, raw_q15) - raw_q15);
}

/* 9 抽头二项平滑滤波配对角度，避免 Hall 平台段引入局部角度倒退。 */
static int32_t read_filtered_pair(const OutputEncoderCalib *calibration,
                                  unsigned sample_index,
                                  LinearHall *hall,
                                  const EncoderCalibration *motor_calibration)
{
    static const uint8_t s_binomial_weights[9] = {1U, 8U, 28U, 56U, 70U, 56U, 28U, 8U, 1U};
    int32_t motor_sum = 0;
    uint32_t sin_sum = 0U;
    uint32_t cos_sum = 0U;
    int32_t base_counts = OutputEncoder_CalibGetSample(calibration, sample_index).motor_counts;
    for (unsigned tap = 0U; tap < 9U; ++tap)
    {
        const OutputEncoderCalibSample sample =
            OutputEncoder_CalibGetSample(calibration, sample_index + tap - 4U);
        motor_sum += (sample.motor_counts - base_counts) * (int32_t)s_binomial_weights[tap];
        sin_sum += sample.sin_counts * s_binomial_weights[tap];
        cos_sum += sample.cos_counts * s_binomial_weights[tap];
    }
    LinearHall_Update(hall, (float)sin_sum * (1.0f / 256.0f), (float)cos_sum * (1.0f / 256.0f));
    return corrected_counts(base_counts + ((motor_sum + (motor_sum >= 0 ? 128 : -128)) / 256),
                            motor_calibration);
}

static uint32_t build_hall_lut(const OutputEncoderCalib *calibration,
                               LinearHall *hall,
                               const EncoderCalibration *motor_calibration,
                               float gear_ratio,
                               int32_t direction,
                               float hall_travel_rad)
{
    for (unsigned index = 0U; index < LINEAR_HALL_LUT_SIZE; ++index)
    {
        hall->lut_q15[index] = INT16_MIN;
    }
    unsigned filled_count = 0U;
    int32_t correction_sum = 0;
    int32_t first_motor_counts = 0;
    float first_angle_rad = 0.0f;
    float prev_angle_rad = 0.0f;
    float unwrapped_rad = 0.0f;
    float prev_error_rad = 0.0f;
    const float inv_step_rad = (float)LINEAR_HALL_LUT_SIZE / _2PI;
    for (unsigned index = 0U; index < OUTPUT_ENCODER_CAL_SAMPLES - 8U; ++index)
    {
        int32_t motor_counts = read_filtered_pair(calibration, index + 4U, hall, motor_calibration);
        float angle_rad = hall->val.angle_raw_rad;
        if (index == 0U)
        {
            first_motor_counts = motor_counts;
            first_angle_rad = angle_rad;
            prev_angle_rad = angle_rad;
            unwrapped_rad = angle_rad;
            continue;
        }
        float step_span_rad = angle_delta_rad(angle_rad - prev_angle_rad);
        if (step_span_rad * hall_travel_rad <= 0.0f)
        {
            return LINEAR_HALL_LUT_MAPPING;
        }
        float segment_end_rad = unwrapped_rad + step_span_rad;
        float reference_rad = (float)direction * (float)(motor_counts - first_motor_counts) *
                              (_2PI / 65536.0f) / gear_ratio;
        float error_rad = reference_rad - (segment_end_rad - first_angle_rad);
        if (index >= 2U)
        {
            int first_node =
                (int)Math_CeilInt(fminf(unwrapped_rad, segment_end_rad) * inv_step_rad);
            int last_node =
                (int)Math_FloorInt(fmaxf(unwrapped_rad, segment_end_rad) * inv_step_rad);
            for (int node = first_node; node <= last_node; ++node)
            {
                unsigned lut_index = (unsigned)node & (LINEAR_HALL_LUT_SIZE - 1U);
                if (hall->lut_q15[lut_index] == INT16_MIN)
                {
                    float fraction = ((float)node / inv_step_rad - unwrapped_rad) / step_span_rad;
                    int32_t correction_q15 =
                        Math_RoundInt((prev_error_rad + fraction * (error_rad - prev_error_rad)) *
                                      (65536.0f / _2PI));
                    if (correction_q15 <= INT16_MIN || correction_q15 > INT16_MAX)
                    {
                        return LINEAR_HALL_LUT_MAPPING;
                    }
                    hall->lut_q15[lut_index] = (int16_t)correction_q15;
                    correction_sum += correction_q15;
                    ++filled_count;
                }
            }
        }
        prev_angle_rad = angle_rad;
        prev_error_rad = error_rad;
        unwrapped_rad = segment_end_rad;
    }
    if (filled_count != LINEAR_HALL_LUT_SIZE)
    {
        return LINEAR_HALL_LUT_COVERAGE;
    }
    int32_t mean_q15 = Math_RoundInt((float)correction_sum * (1.0f / (float)LINEAR_HALL_LUT_SIZE));
    for (unsigned index = 0U; index < LINEAR_HALL_LUT_SIZE; ++index)
    {
        int32_t centered_q15 = (int32_t)hall->lut_q15[index] - mean_q15;
        if (centered_q15 < INT16_MIN || centered_q15 > INT16_MAX)
        {
            return LINEAR_HALL_LUT_MAPPING;
        }
        hall->lut_q15[index] = (int16_t)centered_q15;
    }
    return LinearHall_LutIsMonotonic(hall->lut_q15) ? LINEAR_HALL_LUT_OK : LINEAR_HALL_LUT_MAPPING;
}

static bool
fail_calibration(OutputEncoder *encoder, LinearHall *hall, uint8_t lut_status, uint8_t status)
{
    memset(hall->lut_q15, 0, sizeof(hall->lut_q15));
    hall->lut_status = lut_status;
    encoder->params.status = status;
    return false;
}

bool OutputEncoder_CalibEnd(OutputEncoder *encoder,
                            const OutputEncoderCalib *calibration,
                            LinearHall *hall,
                            const EncoderCalibration *motor_calibration)
{
    encoder->ready = false;
    float gear_ratio = encoder->params.gear_ratio;
    if (gear_ratio < 1.0f || gear_ratio > 1000000.0f || gear_ratio != (float)(int32_t)gear_ratio)
    {
        return fail_calibration(encoder, hall, 0U, OUTPUT_ENCODER_CAL_RELATION);
    }
    if (calibration->count != OUTPUT_ENCODER_CAL_SAMPLES || !hall->calibration_success)
    {
        return fail_calibration(encoder,
                                hall,
                                hall->calibration_success ? LINEAR_HALL_LUT_COVERAGE : 0U,
                                !hall->calibration_success ? OUTPUT_ENCODER_CAL_HALL
                                                           : OUTPUT_ENCODER_CAL_NO_SAMPLES);
    }
    memset(hall->lut_q15, 0, sizeof(hall->lut_q15));
    hall->lut_status = 0U;
    LinearHallSample saved_sample = hall->val;
    float hall_travel_rad = 0.0f;
    float previous_angle_rad = 0.0f;
    for (uint16_t index = 0U; index < OUTPUT_ENCODER_CAL_SAMPLES; index += 16U)
    {
        OutputEncoderCalibSample sample = OutputEncoder_CalibGetSample(calibration, index);
        LinearHall_Update(hall, sample.sin_counts, sample.cos_counts);
        if (index != 0U)
        {
            hall_travel_rad += angle_delta_rad(hall->val.angle_rad - previous_angle_rad);
        }
        previous_angle_rad = hall->val.angle_rad;
    }
    OutputEncoderCalibSample last_sample =
        OutputEncoder_CalibGetSample(calibration, OUTPUT_ENCODER_CAL_SAMPLES - 1U);
    LinearHall_Update(hall, last_sample.sin_counts, last_sample.cos_counts);
    hall_travel_rad += angle_delta_rad(hall->val.angle_rad - previous_angle_rad);
    hall->val = saved_sample;
    float motor_travel_rad =
        (float)(corrected_counts(
                    OutputEncoder_CalibGetSample(calibration, OUTPUT_ENCODER_CAL_SAMPLES - 1U)
                        .motor_counts,
                    motor_calibration) -
                corrected_counts(OutputEncoder_CalibGetSample(calibration, 0).motor_counts,
                                 motor_calibration)) *
        (_2PI / 65536.0f);
    int32_t direction = hall_travel_rad * motor_travel_rad >= 0.0f ? 1 : -1;
    if (fabsf(hall_travel_rad) < 6.0f ||
        fabsf(hall_travel_rad - (float)direction * motor_travel_rad / gear_ratio) > 0.15f)
    {
        return fail_calibration(
            encoder, hall, LINEAR_HALL_LUT_MAPPING, OUTPUT_ENCODER_CAL_RELATION);
    }
    hall->lut_status = build_hall_lut(
        calibration, hall, motor_calibration, gear_ratio, direction, hall_travel_rad);
    if (hall->lut_status != LINEAR_HALL_LUT_OK)
    {
        return fail_calibration(encoder, hall, hall->lut_status, OUTPUT_ENCODER_CAL_RELATION);
    }
    saved_sample = hall->val;
    float sine_sum = 0.0f;
    float cosine_sum = 0.0f;
    for (uint16_t index = 0U; index < OUTPUT_ENCODER_CAL_SAMPLES; ++index)
    {
        OutputEncoderCalibSample sample = OutputEncoder_CalibGetSample(calibration, index);
        float sin_val;
        float cos_val;
        Math_SinCos(sample_phase_rad(&sample, hall, motor_calibration, gear_ratio, direction),
                    &sin_val,
                    &cos_val);
        sine_sum += sin_val;
        cosine_sum += cos_val;
    }
    float phase_rad = Math_Atan2(sine_sum, cosine_sum);
    float peak_error_rad = 0.0f;
    for (uint16_t index = 0U; index < OUTPUT_ENCODER_CAL_SAMPLES; ++index)
    {
        OutputEncoderCalibSample sample = OutputEncoder_CalibGetSample(calibration, index);
        peak_error_rad =
            fmaxf(peak_error_rad,
                  fabsf(angle_delta_rad(
                      sample_phase_rad(&sample, hall, motor_calibration, gear_ratio, direction) -
                      phase_rad)));
    }
    hall->val = saved_sample;
    if (!isfinite(peak_error_rad) || peak_error_rad >= _PI * 0.5f)
    {
        return fail_calibration(
            encoder, hall, LINEAR_HALL_LUT_MAPPING, OUTPUT_ENCODER_CAL_RELATION);
    }
    encoder->params =
        (OutputEncoderParams){gear_ratio, phase_rad, 0.0f, direction, OUTPUT_ENCODER_CAL_OK};
    return true;
}

#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma pop
#endif
