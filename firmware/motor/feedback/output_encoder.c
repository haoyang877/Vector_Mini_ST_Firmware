#include "output_encoder.h"
#include "control_math.h"
#include <math.h>
#include <string.h>

static float wrap(float angle)
{
    return Math_Wrap2Pi(angle);
}

static float delta(float angle)
{
    return wrap(angle + _PI) - _PI;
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
    const OutputEncoderParams *p = &encoder->params;
    float motor_rad = (float)motor_q15 * (_2PI / 65536.0f);
    float turns = 0.0f;
    if (p->gear_ratio != 1.0f)
    {
        turns = (float)Math_RoundInt(
            ((float)p->direction * p->gear_ratio * hall_rad + p->phase_rad - motor_rad) / _2PI);
    }
    encoder->position_rad =
        wrap((float)p->direction * (motor_rad + turns * _2PI - p->phase_rad) / p->gear_ratio -
             p->zero_rad);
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
    encoder->params.zero_rad = wrap(encoder->params.zero_rad + encoder->position_rad);
    encoder->params.status |= OUTPUT_ENCODER_ZERO_SET;
    encoder->position_rad = encoder->initial_position_rad = 0.0f;
    encoder->motor_delta_q15 = 0;
}

void OutputEncoder_CalibBegin(OutputEncoderCalib *cal, float gear_ratio)
{
    /* 不清零整个样本数组，count 决定可读范围。 */
    cal->count = 0U;
    cal->motor_sum_counts = 0;
    cal->sin_sum_counts = cal->cos_sum_counts = cal->sample_count = 0U;
    cal->step_counts =
        (int32_t)(gear_ratio * 65536.0f * 1.01f / (float)(OUTPUT_ENCODER_CAL_SAMPLES - 1U));
}

void OutputEncoder_CalibSample(OutputEncoderCalib *cal,
                               uint16_t motor_q15,
                               uint16_t sin_counts,
                               uint16_t cos_counts)
{
    if (cal->count == OUTPUT_ENCODER_CAL_SAMPLES)
    {
        return;
    }
    if (cal->count == 0U)
    {
        cal->motor_counts = cal->first_counts = motor_q15;
    }
    else
    {
        cal->motor_counts += (int16_t)(motor_q15 - cal->previous_q15);
    }
    cal->previous_q15 = motor_q15;
    cal->motor_sum_counts += cal->motor_counts;
    cal->sin_sum_counts += sin_counts;
    cal->cos_sum_counts += cos_counts;
    ++cal->sample_count;
    int32_t dist = cal->motor_counts - cal->first_counts;
    if ((dist < 0 ? -dist : dist) >= (int32_t)cal->count * cal->step_counts)
    {
        uint32_t n = cal->sample_count;
        int32_t ms = cal->motor_sum_counts;
        int32_t half = (int32_t)(n >> 1U);
        OutputEncoder_CalibSetSample(
            cal,
            cal->count++,
            (OutputEncoderCalibSample){(ms + (ms >= 0 ? half : -half)) / (int32_t)n,
                                       (uint16_t)((cal->sin_sum_counts + (n >> 1U)) / n),
                                       (uint16_t)((cal->cos_sum_counts + (n >> 1U)) / n)});
        cal->motor_sum_counts = 0;
        cal->sin_sum_counts = cal->cos_sum_counts = cal->sample_count = 0U;
    }
}

/* AT32 关相后的标定拟合、LUT 构建与诊断优先节省 Flash；前面的采样与位置更新保持原优化。 */
#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma push
#pragma O2
#pragma Ospace
#endif

static float sample_phase(const OutputEncoderCalibSample *sample,
                          LinearHall *hall,
                          const EncoderCalibration *motor,
                          float ratio,
                          int32_t direction)
{
    LinearHall_Update(hall, sample->sin_counts, sample->cos_counts);
    float motor_rad =
        (float)Encoder_Linearize(motor, (uint16_t)sample->motor_counts) * (_2PI / 65536.0f);
    return motor_rad - (float)direction * ratio * hall->val.angle_rad;
}

static int32_t corrected_counts(int32_t motor_counts, const EncoderCalibration *motor)
{
    uint16_t raw = (uint16_t)motor_counts;
    return motor_counts + (int16_t)(Encoder_Linearize(motor, raw) - raw);
}

/* 9 抽头二项平滑滤波配对角度，避免 Hall 平台段引入局部角度倒退。 */
static int32_t read_filtered_pair(const OutputEncoderCalib *cal,
                                  unsigned i,
                                  LinearHall *hall,
                                  const EncoderCalibration *motor)
{
    static const uint8_t weights[9] = {1U, 8U, 28U, 56U, 70U, 56U, 28U, 8U, 1U};
    int32_t motor_sum = 0;
    uint32_t sin_sum = 0U, cos_sum = 0U;
    int32_t base = OutputEncoder_CalibGetSample(cal, i).motor_counts;
    for (unsigned k = 0U; k < 9U; ++k)
    {
        const OutputEncoderCalibSample sample = OutputEncoder_CalibGetSample(cal, i + k - 4U);
        motor_sum += (sample.motor_counts - base) * (int32_t)weights[k];
        sin_sum += sample.sin_counts * weights[k];
        cos_sum += sample.cos_counts * weights[k];
    }
    LinearHall_Update(hall, (float)sin_sum * (1.0f / 256.0f), (float)cos_sum * (1.0f / 256.0f));
    return corrected_counts(base + ((motor_sum + (motor_sum >= 0 ? 128 : -128)) / 256), motor);
}

static uint32_t build_hall_lut(const OutputEncoderCalib *cal,
                               LinearHall *hall,
                               const EncoderCalibration *motor,
                               float ratio,
                               int32_t direction,
                               float travel)
{
    for (unsigned i = 0U; i < LINEAR_HALL_LUT_SIZE; ++i)
    {
        hall->lut_q15[i] = INT16_MIN;
    }
    unsigned count = 0U;
    int32_t sum = 0, first_motor = 0;
    float first_angle = 0.0f, prev_angle = 0.0f, unwrapped = 0.0f, prev_err = 0.0f;
    const float inv_step = (float)LINEAR_HALL_LUT_SIZE / _2PI;
    for (unsigned i = 0U; i < OUTPUT_ENCODER_CAL_SAMPLES - 8U; ++i)
    {
        int32_t motor_counts = read_filtered_pair(cal, i + 4U, hall, motor);
        float angle = hall->val.angle_raw_rad;
        if (i == 0U)
        {
            first_motor = motor_counts;
            first_angle = prev_angle = unwrapped = angle;
            continue;
        }
        float span = delta(angle - prev_angle);
        if (span * travel <= 0.0f)
        {
            return LINEAR_HALL_LUT_MAPPING;
        }
        float end = unwrapped + span;
        float ref =
            (float)direction * (float)(motor_counts - first_motor) * (_2PI / 65536.0f) / ratio;
        float err = ref - (end - first_angle);
        if (i >= 2U)
        {
            int n0 = (int)Math_CeilInt(fminf(unwrapped, end) * inv_step);
            int n1 = (int)Math_FloorInt(fmaxf(unwrapped, end) * inv_step);
            for (int node = n0; node <= n1; ++node)
            {
                unsigned idx = (unsigned)node & (LINEAR_HALL_LUT_SIZE - 1U);
                if (hall->lut_q15[idx] == INT16_MIN)
                {
                    float frac = ((float)node / inv_step - unwrapped) / span;
                    int32_t corr =
                        Math_RoundInt((prev_err + frac * (err - prev_err)) * (65536.0f / _2PI));
                    if (corr <= INT16_MIN || corr > INT16_MAX)
                    {
                        return LINEAR_HALL_LUT_MAPPING;
                    }
                    hall->lut_q15[idx] = (int16_t)corr;
                    sum += corr;
                    ++count;
                }
            }
        }
        prev_angle = angle;
        prev_err = err;
        unwrapped = end;
    }
    if (count != LINEAR_HALL_LUT_SIZE)
    {
        return LINEAR_HALL_LUT_COVERAGE;
    }
    int32_t mean = Math_RoundInt((float)sum * (1.0f / (float)LINEAR_HALL_LUT_SIZE));
    for (unsigned i = 0U; i < LINEAR_HALL_LUT_SIZE; ++i)
    {
        int32_t corr = (int32_t)hall->lut_q15[i] - mean;
        if (corr < INT16_MIN || corr > INT16_MAX)
        {
            return LINEAR_HALL_LUT_MAPPING;
        }
        hall->lut_q15[i] = (int16_t)corr;
    }
    return LinearHall_LutIsMonotonic(hall->lut_q15) ? LINEAR_HALL_LUT_OK : LINEAR_HALL_LUT_MAPPING;
}

static bool fail_calib(OutputEncoder *encoder, LinearHall *hall, uint8_t lut_status, uint8_t status)
{
    memset(hall->lut_q15, 0, sizeof(hall->lut_q15));
    hall->lut_status = lut_status;
    encoder->params.status = status;
    return false;
}

bool OutputEncoder_CalibEnd(OutputEncoder *encoder,
                            const OutputEncoderCalib *cal,
                            LinearHall *hall,
                            const EncoderCalibration *motor)
{
    encoder->ready = false;
    float ratio = encoder->params.gear_ratio;
    if (ratio < 1.0f || ratio > 1000000.0f || ratio != (float)(int32_t)ratio)
    {
        return fail_calib(encoder, hall, 0U, OUTPUT_ENCODER_CAL_RELATION);
    }
    if (cal->count != OUTPUT_ENCODER_CAL_SAMPLES || !hall->calibration_success)
    {
        return fail_calib(encoder,
                          hall,
                          hall->calibration_success ? LINEAR_HALL_LUT_COVERAGE : 0U,
                          !hall->calibration_success ? OUTPUT_ENCODER_CAL_HALL
                                                     : OUTPUT_ENCODER_CAL_NO_SAMPLES);
    }
    memset(hall->lut_q15, 0, sizeof(hall->lut_q15));
    hall->lut_status = 0U;
    LinearHallSample saved_value = hall->val;
    float travel = 0.0f, previous = 0.0f;
    for (uint16_t i = 0U; i < OUTPUT_ENCODER_CAL_SAMPLES; i += 16U)
    {
        OutputEncoderCalibSample s = OutputEncoder_CalibGetSample(cal, i);
        LinearHall_Update(hall, s.sin_counts, s.cos_counts);
        if (i != 0U)
        {
            travel += delta(hall->val.angle_rad - previous);
        }
        previous = hall->val.angle_rad;
    }
    OutputEncoderCalibSample s_last =
        OutputEncoder_CalibGetSample(cal, OUTPUT_ENCODER_CAL_SAMPLES - 1U);
    LinearHall_Update(hall, s_last.sin_counts, s_last.cos_counts);
    travel += delta(hall->val.angle_rad - previous);
    hall->val = saved_value;
    float motor_travel =
        (float)(corrected_counts(
                    OutputEncoder_CalibGetSample(cal, OUTPUT_ENCODER_CAL_SAMPLES - 1U).motor_counts,
                    motor) -
                corrected_counts(OutputEncoder_CalibGetSample(cal, 0).motor_counts, motor)) *
        (_2PI / 65536.0f);
    int32_t direction = travel * motor_travel >= 0.0f ? 1 : -1;
    if (fabsf(travel) < 6.0f || fabsf(travel - (float)direction * motor_travel / ratio) > 0.15f)
    {
        return fail_calib(encoder, hall, LINEAR_HALL_LUT_MAPPING, OUTPUT_ENCODER_CAL_RELATION);
    }
    hall->lut_status = build_hall_lut(cal, hall, motor, ratio, direction, travel);
    if (hall->lut_status != LINEAR_HALL_LUT_OK)
    {
        return fail_calib(encoder, hall, hall->lut_status, OUTPUT_ENCODER_CAL_RELATION);
    }
    saved_value = hall->val;
    float sine = 0.0f, cosine = 0.0f;
    for (uint16_t i = 0U; i < OUTPUT_ENCODER_CAL_SAMPLES; ++i)
    {
        OutputEncoderCalibSample value = OutputEncoder_CalibGetSample(cal, i);
        float s, c;
        Math_SinCos(sample_phase(&value, hall, motor, ratio, direction), &s, &c);
        sine += s;
        cosine += c;
    }
    float phase = Math_Atan2(sine, cosine);
    float peak_error = 0.0f;
    for (uint16_t i = 0U; i < OUTPUT_ENCODER_CAL_SAMPLES; ++i)
    {
        OutputEncoderCalibSample value = OutputEncoder_CalibGetSample(cal, i);
        peak_error = fmaxf(
            peak_error, fabsf(delta(sample_phase(&value, hall, motor, ratio, direction) - phase)));
    }
    hall->val = saved_value;
    if (!isfinite(peak_error) || peak_error >= _PI * 0.5f)
    {
        return fail_calib(encoder, hall, LINEAR_HALL_LUT_MAPPING, OUTPUT_ENCODER_CAL_RELATION);
    }
    encoder->params = (OutputEncoderParams){ratio, phase, 0.0f, direction, OUTPUT_ENCODER_CAL_OK};
    return true;
}

#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma pop
#endif
