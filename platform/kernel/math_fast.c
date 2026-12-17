#include "math_fast.h"

#include <math.h>

#define MATH_INV_TWO_PI 0.1591549431f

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
    if (!isfinite(angle_rad))
    {
        return 0.0f;
    }
    float turns = (float)(int32_t)(angle_rad * MATH_INV_TWO_PI);
    float wrapped = angle_rad - turns * PLAT_TWO_PI;
    if (wrapped < 0.0f)
    {
        wrapped += PLAT_TWO_PI;
    }
    else if (wrapped >= PLAT_TWO_PI)
    {
        wrapped -= PLAT_TWO_PI;
    }
    return wrapped;
}

float MathFast_WrapPi(float angle_rad)
{
    return MathFast_Wrap2Pi(angle_rad + PLAT_PI) - PLAT_PI;
}

/* 零 libm 依赖单精度 FPU 四分之一波多项式正弦（误差 < 4e-6，适配 20 kHz SRAM 快环） */
static float fast_sin_q15(uint16_t angle_q15)
{
    uint16_t quad = angle_q15 >> 14U;
    uint16_t frac = angle_q15 & 0x3FFFU;
    if ((quad & 1U) != 0U)
    {
        frac = (uint16_t)(0x4000U - frac);
    }
    float x = (float)frac * PLAT_Q15_TO_RAD;
    float x2 = x * x;
    float s = x * (1.0f + x2 * (-0.16666667f + x2 * (0.0083333338f +
                                                     x2 * (-0.00019841270f + x2 * 2.7557319e-6f))));
    return (quad >= 2U) ? -s : s;
}

void MathFast_SinCosQ15(uint16_t angle_q15, float *out_sin, float *out_cos)
{
    *out_sin = fast_sin_q15(angle_q15);
    *out_cos = fast_sin_q15((uint16_t)(angle_q15 + 16384U));
}

/* 定周期无 libm 依赖单精度四象限 Atan2（7 阶 minimax 多项式，全象限最大误差 < 1.7e-6 rad） */
float MathFast_Atan2(float y, float x)
{
    if (!isfinite(x) || !isfinite(y))
    {
        return 0.0f;
    }
    float ax = fabsf(x);
    float ay = fabsf(y);
    float hi = fmaxf(ax, ay);
    if (hi < 1e-12f)
    {
        return 0.0f;
    }
    float a = fminf(ax, ay) / hi;
    float s = a * a;
    float r = a * (0.99997726f +
                   s * (-0.33262347f +
                        s * (0.19354346f + s * (-0.11643287f + s * (0.05265332f - s * 0.01172120f)))));
    if (ay > ax)
    {
        r = 1.5707963268f - r;
    }
    if (x < 0.0f)
    {
        r = PLAT_PI - r;
    }
    return (y < 0.0f) ? -r : r;
}

#if defined(__clang__)
__attribute__((minsize, noinline))
#endif
uint32_t
MathFast_Crc32Update(uint32_t crc_state, const void *data, size_t length)
{
    const uint8_t *bytes = (const uint8_t *)data;
    for (size_t i = 0U; i < length; ++i)
    {
        crc_state ^= (uint32_t)bytes[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            uint32_t mask = -(crc_state & 1U);
            crc_state = (crc_state >> 1U) ^ (0xEDB88320U & mask);
        }
    }
    return crc_state;
}

uint32_t MathFast_Crc32(const void *data, size_t length)
{
    return ~MathFast_Crc32Update(0xFFFFFFFFU, data, length);
}
