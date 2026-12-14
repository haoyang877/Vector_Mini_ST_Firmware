/* O(1) 实时加加速度受限位置轨迹规划器：精确制动终点预测，无超调、即时变目标。 */
#include "position_otg.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* 计算本拍采用下一拍加速度 an 后，按最大加加速度 j 与最大加速度 am 刹停至零速的最终位移偏移。 */
static float
stop_after_step(float p, float v, float a, float an, float dt, const PositionOtgLimits *lim)
{
    float j = lim->jerk_rad_s3;
    float am = lim->acceleration_rad_s2;
    float vn = v + 0.5f * (a + an) * dt;
    float pn = p + v * dt + ((1.0f / 3.0f) * a + (1.0f / 6.0f) * an) * dt * dt;
    float t0 = fabsf(an) / j;
    float v0 = vn + 0.5f * an * t0;
    float dp0 = vn * t0 + (1.0f / 3.0f) * an * t0 * t0;
    float s = fabsf(v0);
    float tb = s * j <= am * am ? 2.0f * sqrtf(s / j) : s / am + am / j;
    return pn + dp0 + 0.5f * v0 * tb;
}

/* 给定距速度上限的余量 margin，求满足下拍及后续加加速度受限减速时不超速的最大允许加速度。 */
static float accel_limit_for_speed(float margin, float snap_a, float j, float dt)
{
    if (margin <= 0.0f)
    {
        return 2.0f * margin / dt;
    }
    /* 离散步长末拍归零比连续时间多积分至多 snap_a*dt/8，多步阶段预留 0.25*snap_a*dt 避免硬钳位跳变。 */
    float m = fmaxf(0.0f, margin - 0.25f * snap_a * dt);
    return sqrtf(0.25f * snap_a * snap_a + 2.0f * j * m) - 0.5f * snap_a;
}

static void step_once(PositionOtg *otg, float dt)
{
    const PositionOtgLimits *lim = &otg->limits;
    float p = otg->offset_rad;
    float v = otg->reference.speed_rad_s;
    float a = otg->reference.acceleration_rad_s2;
    float vm = lim->speed_rad_s, am = lim->acceleration_rad_s2, j = lim->jerk_rad_s3;
    float snap_a = j * dt;

    /* 1. 到位吸附：当位置、速度、加速度均已落入单拍加加速度可控窗口内，直接锁零避免数值残余振荡。 */
    if (fabsf(a) <= snap_a && fabsf(v + a * dt) <= 0.5f * snap_a * dt + 1.5e-7f &&
        fabsf(p) <= fmaxf(4.0f * snap_a * dt * dt, 1.0e-6f))
    {
        otg->offset_rad = 0.0f;
        otg->offset_comp = 0.0f;
        otg->reference = (PositionOtgReference){otg->target_rad, 0.0f, 0.0f};
        otg->finished = true;
        return;
    }

    /* 2. 计算本拍加速度可行区间 [a_lo, a_hi]（同时受加加速度、加速度幅值与速度包络约束）。 */
    float a_min = fmaxf(-am, a - snap_a);
    float a_max = fminf(am, a + snap_a);
    float a_hi = clampf(accel_limit_for_speed(vm - v - 0.5f * a * dt, snap_a, j, dt), a_min, a_max);
    float a_lo = clampf(-accel_limit_for_speed(vm + v + 0.5f * a * dt, snap_a, j, dt), a_min, a_hi);

    /* 3. 优先取饱和端点（零二分漂移且 O(1) 极快），仅在制动终点过零区间用 10 次二分求精确切换点。 */
    float an = a_hi;
    if (stop_after_step(p, v, a, a_hi, dt, lim) >= 0.0f)
    {
        if (stop_after_step(p, v, a, a_lo, dt, lim) > 0.0f)
        {
            an = a_lo;
        }
        else
        {
            float lo = a_lo, hi = a_hi;
            for (unsigned k = 0U; k < 10U; ++k)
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
    }
    /* 4. 巡航吸附与 Kahan 补偿积分：消除高速巡航末拍加速度毛刺及 4 kHz 长时间单精度位置漂移。 */
    float vn = clampf(v + 0.5f * (a + an) * dt, -vm, vm);
    if (fabsf(a) <= snap_a)
    {
        if (an >= a_hi - 0.01f * snap_a && fabsf(vm - (v + a * dt)) <= 0.5f * snap_a * dt)
        {
            an = 0.0f;
            vn = vm;
        }
        else if (an <= a_lo + 0.01f * snap_a && fabsf(-vm - (v + a * dt)) <= 0.5f * snap_a * dt)
        {
            an = 0.0f;
            vn = -vm;
        }
    }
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
        !isfinite(limits.speed_rad_s) || !isfinite(limits.acceleration_rad_s2) ||
        !isfinite(limits.jerk_rad_s3) || !(limits.speed_rad_s > 0.0f) ||
        !(limits.acceleration_rad_s2 > 0.0f) || !(limits.jerk_rad_s3 > 0.0f) ||
        fabsf(otg->reference.speed_rad_s) > limits.speed_rad_s * 1.001f ||
        fabsf(otg->reference.acceleration_rad_s2) > limits.acceleration_rad_s2 * 1.001f ||
        fabsf(otg->reference.speed_rad_s + 0.5f * otg->reference.acceleration_rad_s2 *
                                               fabsf(otg->reference.acceleration_rad_s2) /
                                               limits.jerk_rad_s3) > limits.speed_rad_s * 1.001f)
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
    otg->finished = otg->offset_rad == 0.0f && otg->reference.speed_rad_s == 0.0f &&
                    otg->reference.acceleration_rad_s2 == 0.0f;
    return true;
}

bool PositionOtg_BuildTarget(PositionOtg *otg, float target_rad, PositionOtgLimits limits)
{
    return PositionOtg_SetTarget(otg, target_rad, limits);
}

bool PositionOtg_Sample(PositionOtg *otg, float dt_s)
{
    if (otg == NULL || !otg->initialized || !otg->has_plan || !(dt_s >= 0.0f) || !isfinite(dt_s))
    {
        return false;
    }
    if (otg->finished || dt_s == 0.0f)
    {
        return true;
    }
    unsigned steps = dt_s > 0.001f ? (unsigned)(dt_s / 0.001f) + 1U : 1U;
    float sub_dt = dt_s / (float)steps;
    for (unsigned i = 0U; i < steps && !otg->finished; ++i)
    {
        step_once(otg, sub_dt);
    }
    return isfinite(otg->reference.position_rad);
}
