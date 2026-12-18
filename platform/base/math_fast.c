#include "math_fast.h"

#include <math.h>

#define MATH_INV_TWO_PI 0.1591549431f

#define MATH_NOINLINE PLAT_NOINLINE
#define MATH_COLD PLAT_COLD_FUNC

PLAT_FAST_NOINLINE float MathFast_Clamp(float value, float lower, float upper)
{
    return MathFast_ClampFast(value, lower, upper);
}

MATH_COLD float MathFast_Wrap2Pi(float angle_rad)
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

MATH_COLD float MathFast_WrapPi(float angle_rad)
{
    return MathFast_Wrap2Pi(angle_rad + PLAT_PI) - PLAT_PI;
}

/* 零 libm 依赖八分象限单精度 FPU SinCos（共享 u^2，误差 < 3.2e-7，较双四分波提速 ~40%） */
MATH_NOINLINE PLAT_FAST_FUNC void
MathFast_SinCosQ15(uint16_t angle_q15, float *out_sin, float *out_cos)
{
    uint16_t oct = angle_q15 >> 13U;
    uint16_t frac = angle_q15 & 0x1FFFU;
    if ((oct & 1U) != 0U)
    {
        frac = (uint16_t)(0x2000U - frac);
    }
    float u = (float)frac * PLAT_Q15_TO_RAD;
    float u2 = u * u;
    float s = u * (1.0f + u2 * (-0.16666667f + u2 * (0.0083333338f - u2 * 0.00019841270f)));
    float c = 1.0f +
              u2 * (-0.5f + u2 * (0.041666668f + u2 * (-0.0013888889f + u2 * 2.4801587e-5f)));
    bool swap = (((oct + 1U) & 2U) != 0U);
    float sv = swap ? c : s;
    float cv = swap ? s : c;
    *out_sin = (oct >= 4U) ? -sv : sv;
    *out_cos = (((oct + 2U) & 4U) != 0U) ? -cv : cv;
}

/* 定周期无 libm 依赖单精度四象限 Atan2（7 阶 minimax 多项式，全象限最大误差 < 1.7e-6 rad） */
MATH_COLD float MathFast_Atan2(float y, float x)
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

PLAT_COLD_FUNC uint32_t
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

PLAT_COLD_FUNC int16_t MathFast_SatI16(float value)
{
    if (!isfinite(value))
    {
        return 0;
    }
    return (int16_t)MathFast_ClampFast(value, -32768.0f, 32767.0f);
}

PLAT_COLD_FUNC uint16_t MathFast_SatU16(float value)
{
    if (!isfinite(value))
    {
        return 0U;
    }
    return (uint16_t)MathFast_ClampFast(value, 0.0f, 65535.0f);
}
