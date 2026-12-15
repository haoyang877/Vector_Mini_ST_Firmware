#include "math_fast.h"

#include <math.h>

float MathFast_Clamp(float value, float lower, float upper)
{
    if (value < lower)
    {
        return lower;
    }
    if (value > upper)
    {
        return upper;
    }
    return value;
}

float MathFast_Wrap2Pi(float angle_rad)
{
    float wrapped = fmodf(angle_rad, PLAT_TWO_PI);
    return wrapped < 0.0f ? wrapped + PLAT_TWO_PI : wrapped;
}

float MathFast_WrapPi(float angle_rad)
{
    float wrapped = MathFast_Wrap2Pi(angle_rad + PLAT_PI) - PLAT_PI;
    return wrapped;
}

void MathFast_SinCosQ15(uint16_t angle_q15, float *out_sin, float *out_cos)
{
    float angle_rad = (float)angle_q15 * PLAT_Q15_TO_RAD;
    *out_sin = sinf(angle_rad);
    *out_cos = cosf(angle_rad);
}

uint32_t MathFast_Crc32(const void *data, size_t length)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < length; ++i)
    {
        crc ^= (uint32_t)bytes[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            uint32_t mask = -(crc & 1U);
            crc = (crc >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}
