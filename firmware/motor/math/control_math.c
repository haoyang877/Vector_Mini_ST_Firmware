#include "control_math.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

/* 四分之一周期 64 等分；表值为 sin(i * pi / 128)，端点为 0 和 1。 */
static const float s_sin_quarter_tab[65] = {
    0.0f,          0.02454122852f, 0.04906767433f, 0.0735645636f, 0.09801714033f, 0.1224106752f,
    0.1467304745f, 0.1709618888f,  0.195090322f,   0.2191012402f, 0.2429801799f,  0.2667127575f,
    0.2902846773f, 0.3136817404f,  0.3368898534f,  0.3598950365f, 0.3826834324f,  0.405241314f,
    0.4275550934f, 0.4496113297f,  0.4713967368f,  0.4928981922f, 0.5141027442f,  0.5349976199f,
    0.555570233f,  0.5758081914f,  0.5956993045f,  0.6152315906f, 0.6343932842f,  0.653172843f,
    0.6715589548f, 0.6895405447f,  0.7071067812f,  0.724247083f,  0.7409511254f,  0.7572088465f,
    0.7730104534f, 0.7883464276f,  0.8032075315f,  0.8175848132f, 0.8314696123f,  0.8448535652f,
    0.85772861f,   0.8700869911f,  0.8819212643f,  0.8932243012f, 0.9039892931f,  0.9142097557f,
    0.9238795325f, 0.9329927988f,  0.9415440652f,  0.9495281806f, 0.9569403357f,  0.9637760658f,
    0.9700312532f, 0.97570213f,    0.9807852804f,  0.9852776424f, 0.98917651f,    0.9924795346f,
    0.9951847267f, 0.9972904567f,  0.9987954562f,  0.9996988187f, 1.0f,
};

static float reduce_positive_2pi(float angle)
{
    if (angle < 2.0f * _2PI)
    {
        return angle - _2PI;
    }
    float period = _2PI;
    while (period <= angle * 0.5f)
    {
        period *= 2.0f;
    }
    while (angle >= _2PI)
    {
        if (angle >= period)
        {
            angle -= period;
        }
        period *= 0.5f;
    }
    return angle;
}

float Math_Constrain(float amt, float low, float high)
{
    return ((amt < low) ? (low) : ((amt > high) ? high : amt));
}

float Math_NormalizeAngle(float angle)
{
    float a;
    int a_int;

    a_int = (int)(angle * ONE_BY_2PI);
    a = angle - a_int * _2PI;

    return a >= 0 ? a : (a + _2PI);
}

float Math_Wrap2Pi(float angle)
{
    if (!isfinite(angle))
    {
        return NAN;
    }
    float mag = fabsf(angle);
    if (mag >= _2PI)
    {
        mag = reduce_positive_2pi(mag);
    }
    if (angle < 0.0f && mag > 0.0f)
    {
        return _2PI - mag;
    }
    return mag;
}

int32_t Math_RoundInt(float x)
{
    int32_t i = (int32_t)x;
    float f = x - (float)i;
    return f >= 0.5f ? i + 1 : (f <= -0.5f ? i - 1 : i);
}

int32_t Math_FloorInt(float x)
{
    int32_t i = (int32_t)x;
    return (float)i > x ? i - 1 : i;
}

int32_t Math_CeilInt(float x)
{
    int32_t i = (int32_t)x;
    return (float)i < x ? i + 1 : i;
}

float Math_Cbrt(float x)
{
    if (x <= 0.0f || !isfinite(x))
    {
        return 0.0f;
    }
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    bits = bits / 3U + 0x2a517d3cU;
    float y;
    memcpy(&y, &bits, sizeof(y));
    y = (2.0f * y + x / (y * y)) * (1.0f / 3.0f);
    y = (2.0f * y + x / (y * y)) * (1.0f / 3.0f);
    return (2.0f * y + x / (y * y)) * (1.0f / 3.0f);
}

float Math_Abs(float x)
{
    return x >= 0 ? x : -x;
}

float Math_Min(float x, float y)
{
    return (((x) < (y)) ? (x) : (y));
}

/* 用象限对称读取单位圆节点，再旋转不足一个表间隔的小角；保持亚分度步长。 */
void Math_SinCos(float theta_rad, float *sin_out, float *cos_out)
{
    if (!isfinite(theta_rad))
    {
        *sin_out = NAN;
        *cos_out = NAN;
        return;
    }
    if (theta_rad == 0.0f)
    {
        *sin_out = theta_rad;
        *cos_out = 1.0f;
        return;
    }
    float angle_rad = fabsf(theta_rad);
    if (angle_rad >= _2PI)
    {
        angle_rad = reduce_positive_2pi(angle_rad);
    }
    float position = angle_rad * (256.0f / _2PI);
    unsigned index = (unsigned)position;
    unsigned offset = index & 63U;
    float rising = s_sin_quarter_tab[offset];
    float falling = s_sin_quarter_tab[64U - offset];
    float sin0;
    float cos0;
    switch ((index >> 6U) & 3U)
    {
    case 0U:
        sin0 = rising;
        cos0 = falling;
        break;
    case 1U:
        sin0 = falling;
        cos0 = -rising;
        break;
    case 2U:
        sin0 = -rising;
        cos0 = -falling;
        break;
    default:
        sin0 = -falling;
        cos0 = rising;
        break;
    }
    /* delta属于[0,pi/128)，三阶sin/四阶cos截断误差分别小于7.4e-11/3.0e-13。 */
    float delta = (position - (float)index) * (_2PI / 256.0f);
    float squared = delta * delta;
    float sin_delta = delta * (1.0f - squared * (1.0f / 6.0f));
    float cos_delta = 1.0f - squared * (0.5f - squared * (1.0f / 24.0f));
    float sine = sin0 * cos_delta + cos0 * sin_delta;
    *cos_out = cos0 * cos_delta - sin0 * sin_delta;
    *sin_out = theta_rad < 0.0f ? -sine : sine;
}

float Math_Atan2(float y, float x)
{
    /* 八分圆折叠后四项极小极大逼近，最大绝对误差 < 3e-7 rad。 */
    if (!isfinite(x) || !isfinite(y))
    {
        return NAN;
    }
    if (x == 0.0f && y == 0.0f)
    {
        return _PI * 0.5f;
    }
    float ax = fabsf(x);
    float ay = fabsf(y);
    bool swap = ay > ax;
    float z = swap ? (ax / ay) : (ay / ax);
    bool fold = z > 0.414213562f;
    if (fold)
    {
        z = (z - 1.0f) / (z + 1.0f);
    }
    float z2 = z * z;
    float a = z * (0.99999815f + z2 * (-0.33317304f + z2 * (0.19623710f - 0.10941608f * z2)));
    if (fold)
    {
        a += 0.7853981634f;
    }
    if (swap)
    {
        a = 1.5707963268f - a;
    }
    if (x < 0.0f)
    {
        a = _PI - a;
    }
    return copysignf(a, y);
}

float Math_Sqrt(float val)
{
    if (val < 1.19209290e-7f)
    {
        return 0.0f;
    }

    /* 保留原小输入截断阈值，其余使用单精度平方根。 */
    return sqrtf(val);
}

float Math_Sign(float x)
{
    if (x < 0)
    {
        return -1;
    }
    else
    {
        return 1;
    }
}
