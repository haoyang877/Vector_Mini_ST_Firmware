#ifndef MATH_FAST_H
#define MATH_FAST_H

#include "platform_types.h"

#include <math.h>

static inline float MathFast_ClampFast(float value, float lower, float upper)
{
    if (value < lower)
    {
        value = lower;
    }
    if (value > upper)
    {
        value = upper;
    }
    return value;
}

static inline float MathFast_ClampSymFast(float value, float abs_limit)
{
    if (fabsf(value) > abs_limit)
    {
        value = (value < 0.0f) ? -abs_limit : abs_limit;
    }
    return value;
}

float MathFast_Clamp(float value, float lower, float upper);
float MathFast_Wrap2Pi(float angle_rad);
float MathFast_WrapPi(float angle_rad);
void MathFast_SinCosQ15(uint16_t angle_q15, float *out_sin, float *out_cos);
float MathFast_Atan2(float y, float x);
uint32_t MathFast_Crc32Update(uint32_t crc_state, const void *data, size_t length);
uint32_t MathFast_Crc32(const void *data, size_t length);
int16_t MathFast_SatI16(float value);
uint16_t MathFast_SatU16(float value);

#endif /* MATH_FAST_H */
