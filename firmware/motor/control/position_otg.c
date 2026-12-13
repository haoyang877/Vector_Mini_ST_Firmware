/* O(1) 实时加加速度受限位置轨迹规划器：基于精确制动终点预测，无超调、即时变目标。 */
#include "position_otg.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* 从 (p, v, a) 按最大加速度/加加速度完全刹停到 (v=0, a=0) 的精确终点位置。 */
static float stop_position(float p, float v, float a, const PositionOtgLimits *lim)
{
    float j = lim->jerk_rad_s3;
    float am = lim->acceleration_rad_s2;
    float t0 = fabsf(a) / j;
    float v0 = v + 0.5f * a * t0;
    float dp0 = v * t0 + (1.0f / 3.0f) * a * t0 * t0;
    float s = fabsf(v0);
    float tb = s * j <= am * am ? 2.0f * sqrtf(s / j) : s / am + am / j;
    return p + dp0 + 0.5f * v0 * tb;
}

static float
stop_after_step(float p, float v, float a, float an, float dt, const PositionOtgLimits *lim)
{
    float vn = v + 0.5f * (a + an) * dt;
    float pn = p + v * dt + ((1.0f / 3.0f) * a + (1.0f / 6.0f) * an) * dt * dt;
    return stop_position(pn, vn, an, lim);
}

static void step_once(PositionOtg *otg, float dt)
{
    const PositionOtgLimits *lim = &otg->limits;
    /* 以相对目标偏移 offset = p - target 推进，靠近终点时无单精度大基数 ULP 停滞。 */
    float p = otg->offset_rad;
    float v = otg->reference.speed_rad_s;
    float a = otg->reference.acceleration_rad_s2;
    float vm = lim->speed_rad_s;
    float am = lim->acceleration_rad_s2;
    float j = lim->jerk_rad_s3;

    /* 一步可达静止死区：同时满足位置、速度与 jerk 连续性边界时精确落点。 */
    float snap_a = j * dt;
    if (fabsf(a) <= snap_a && fabsf(v + a * dt) <= 0.5f * snap_a * dt + 1.5e-7f &&
        fabsf(-p - v * dt) <= 0.5f * am * dt * dt + 2.0e-7f &&
        fabsf(p) <= fmaxf(4.0f * snap_a * dt * dt, 1.0e-6f))
    {
        otg->offset_rad = 0.0f;
        otg->offset_comp = 0.0f;
        otg->reference = (PositionOtgReference){otg->target_rad, 0.0f, 0.0f};
        otg->finished = true;
        return;
    }

    /* 精确二次解析边界：确保本拍结束并按最大 jerk 归零加速度时速度严格不越过 [-v_max, v_max]。 */
    float a_hi = fminf(am, a + snap_a);
    float a_lo = fmaxf(-am, a - snap_a);
    float half_jdt = snap_a;
    float dv_hi = vm - (v + 0.5f * a * dt);
    if (dv_hi >= 0.0f)
    {
        a_hi = fminf(a_hi, sqrtf(half_jdt * half_jdt + 2.0f * j * dv_hi) - half_jdt);
    }
    else
    {
        a_hi = fminf(a_hi, -sqrtf(fmaxf(0.0f, -2.0f * j * dv_hi)));
    }
    float dv_lo = -vm - (v + 0.5f * a * dt);
    if (dv_lo <= 0.0f)
    {
        a_lo = fmaxf(a_lo, half_jdt - sqrtf(half_jdt * half_jdt - 2.0f * j * dv_lo));
    }
    else
    {
        a_lo = fmaxf(a_lo, sqrtf(fmaxf(0.0f, 2.0f * j * dv_lo)));
    }
    if (a_lo > a_hi)
    {
        a_lo = a_hi = clampf(0.5f * (a_lo + a_hi), fmaxf(-am, a - snap_a), fminf(am, a + snap_a));
    }

    /* 制动终点随 an 单调递增：在 [a_lo, a_hi] 内选取最接近零偏移的加速度。 */
    float an;
    if (0.0f <= stop_after_step(p, v, a, a_lo, dt, lim))
    {
        an = a_lo;
    }
    else if (0.0f >= stop_after_step(p, v, a, a_hi, dt, lim))
    {
        an = a_hi;
    }
    else
    {
        float lo = a_lo, hi = a_hi;
        for (unsigned k = 0U; k < 12U; ++k)
        {
            float mid = 0.5f * (lo + hi);
            if (stop_after_step(p, v, a, mid, dt, lim) < 0.0f)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }
        an = 0.5f * (lo + hi);
    }

    float vn = clampf(v + 0.5f * (a + an) * dt, -vm, vm);
    float dp = v * dt + ((1.0f / 3.0f) * a + (1.0f / 6.0f) * an) * dt * dt;
    float y = dp - otg->offset_comp;
    float pn = p + y;
    otg->offset_comp = (pn - p) - y;
    otg->offset_rad = pn;
    otg->reference = (PositionOtgReference){otg->target_rad + pn, vn, an};
}

bool PositionOtg_Reset(PositionOtg *otg, PositionOtgReference initial)
{
    if (otg == NULL || !isfinite(initial.position_rad) || !isfinite(initial.speed_rad_s) ||
        !isfinite(initial.acceleration_rad_s2))
    {
        return false;
    }
    memset(otg, 0, sizeof(*otg));
    otg->reference = initial;
    otg->initialized = true;
    return true;
}

bool PositionOtg_SetTarget(PositionOtg *otg, float target_rad, PositionOtgLimits limits)
{
    if (otg == NULL || !otg->initialized || !isfinite(target_rad) ||
        !isfinite(limits.speed_rad_s) || !(limits.speed_rad_s > 0.0f) ||
        !isfinite(limits.acceleration_rad_s2) || !(limits.acceleration_rad_s2 > 0.0f) ||
        !isfinite(limits.jerk_rad_s3) || !(limits.jerk_rad_s3 > 0.0f))
    {
        return false;
    }
    float v = otg->reference.speed_rad_s;
    float a = otg->reference.acceleration_rad_s2;
    float v_zero_a = v + 0.5f * a * fabsf(a) / limits.jerk_rad_s3;
    if (fabsf(v) > limits.speed_rad_s * 1.001f || fabsf(a) > limits.acceleration_rad_s2 * 1.001f ||
        !isfinite(v_zero_a) || fabsf(v_zero_a) > limits.speed_rad_s * 1.001f)
    {
        return false;
    }
    if (!otg->has_plan || otg->target_rad != target_rad)
    {
        otg->offset_rad = otg->reference.position_rad - target_rad;
        otg->offset_comp = 0.0f;
        otg->target_rad = target_rad;
    }
    otg->limits = limits;
    otg->has_plan = true;
    otg->finished = otg->offset_rad == 0.0f && v == 0.0f && a == 0.0f;
    return true;
}

bool PositionOtg_BuildTarget(PositionOtg *otg, float target_rad, PositionOtgLimits limits)
{
    return PositionOtg_SetTarget(otg, target_rad, limits);
}

bool PositionOtg_Sample(PositionOtg *otg, float dt_s)
{
    if (otg == NULL || !otg->initialized || !otg->has_plan || !isfinite(dt_s) || dt_s < 0.0f)
    {
        return false;
    }
    if (otg->finished || dt_s == 0.0f)
    {
        return true;
    }
    /* 大步长调用自动按 <= 1 ms 子步推进，保证离散轨迹精度与稳定性。 */
    unsigned steps = dt_s > 0.001f ? (unsigned)(dt_s / 0.001f) + 1U : 1U;
    float sub_dt = dt_s / (float)steps;
    for (unsigned i = 0U; i < steps && !otg->finished; ++i)
    {
        step_once(otg, sub_dt);
    }
    return isfinite(otg->reference.position_rad) && isfinite(otg->reference.speed_rad_s) &&
           isfinite(otg->reference.acceleration_rad_s2);
}
