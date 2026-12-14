/* O(1) 实时加加速度受限位置轨迹规划器：精确制动终点预测，无超调、即时变目标。 */
#include "position_otg.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float clamp_range(float value, float lower, float upper)
{
    return value < lower ? lower : (value > upper ? upper : value);
}

/* 计算本拍采用下一拍加速度 next_accel_rad_s2 后，按最大加加速度与最大加速度刹停至零速的最终位移偏移。 */
static float stop_after_step(float position_rad,
                             float speed_rad_s,
                             float accel_rad_s2,
                             float next_accel_rad_s2,
                             float dt_s,
                             const PositionOtgLimits *limits)
{
    float jerk_limit_rad_s3 = limits->jerk_rad_s3;
    float accel_limit_rad_s2 = limits->acceleration_rad_s2;
    float next_speed_rad_s = speed_rad_s + 0.5f * (accel_rad_s2 + next_accel_rad_s2) * dt_s;
    float next_position_rad =
        position_rad + speed_rad_s * dt_s +
        ((1.0f / 3.0f) * accel_rad_s2 + (1.0f / 6.0f) * next_accel_rad_s2) * dt_s * dt_s;
    float ramp_to_zero_s = fabsf(next_accel_rad_s2) / jerk_limit_rad_s3;
    float speed_at_zero_accel_rad_s = next_speed_rad_s + 0.5f * next_accel_rad_s2 * ramp_to_zero_s;
    float delta_to_zero_accel_rad =
        next_speed_rad_s * ramp_to_zero_s +
        (1.0f / 3.0f) * next_accel_rad_s2 * ramp_to_zero_s * ramp_to_zero_s;
    float abs_speed_rad_s = fabsf(speed_at_zero_accel_rad_s);
    float brake_duration_s =
        abs_speed_rad_s * jerk_limit_rad_s3 <= accel_limit_rad_s2 * accel_limit_rad_s2
            ? 2.0f * sqrtf(abs_speed_rad_s / jerk_limit_rad_s3)
            : abs_speed_rad_s / accel_limit_rad_s2 + accel_limit_rad_s2 / jerk_limit_rad_s3;
    return next_position_rad + delta_to_zero_accel_rad +
           0.5f * speed_at_zero_accel_rad_s * brake_duration_s;
}

/* 给定距速度上限的余量 speed_margin_rad_s，求满足加加速度受限减速时不超速的最大允许加速度。 */
static float accel_limit_for_speed(float speed_margin_rad_s,
                                   float accel_step_rad_s2,
                                   float jerk_limit_rad_s3,
                                   float dt_s)
{
    if (speed_margin_rad_s <= 0.0f)
    {
        return 2.0f * speed_margin_rad_s / dt_s;
    }
    /* 离散步长末拍归零比连续时间多积分至多 accel_step*dt/8，多步阶段预留 0.25*accel_step*dt 避免硬钳位跳变。 */
    float buffered_margin_rad_s =
        fmaxf(0.0f, speed_margin_rad_s - 0.25f * accel_step_rad_s2 * dt_s);
    return sqrtf(0.25f * accel_step_rad_s2 * accel_step_rad_s2 +
                 2.0f * jerk_limit_rad_s3 * buffered_margin_rad_s) -
           0.5f * accel_step_rad_s2;
}

static void step_once(PositionOtg *otg, float dt_s)
{
    const PositionOtgLimits *limits = &otg->limits;
    float position_rad = otg->offset_rad;
    float speed_rad_s = otg->reference.speed_rad_s;
    float accel_rad_s2 = otg->reference.acceleration_rad_s2;
    float max_speed_rad_s = limits->speed_rad_s;
    float max_accel_rad_s2 = limits->acceleration_rad_s2;
    float max_jerk_rad_s3 = limits->jerk_rad_s3;
    float accel_step_rad_s2 = max_jerk_rad_s3 * dt_s;

    /* 1. 到位吸附：当位置、速度、加速度均已落入单拍加加速度可控窗口内，直接锁零避免数值残余振荡。 */
    if (fabsf(accel_rad_s2) <= accel_step_rad_s2 &&
        fabsf(speed_rad_s + accel_rad_s2 * dt_s) <= 0.5f * accel_step_rad_s2 * dt_s + 1.5e-7f &&
        fabsf(position_rad) <= fmaxf(4.0f * accel_step_rad_s2 * dt_s * dt_s, 1.0e-6f))
    {
        otg->offset_rad = 0.0f;
        otg->offset_comp = 0.0f;
        otg->reference = (PositionOtgReference){otg->target_rad, 0.0f, 0.0f};
        otg->finished = true;
        return;
    }

    /* 2. 计算本拍加速度可行区间 [lower_accel, upper_accel]（同时受加加速度、加速度幅值与速度包络约束）。 */
    float min_step_accel_rad_s2 = fmaxf(-max_accel_rad_s2, accel_rad_s2 - accel_step_rad_s2);
    float max_step_accel_rad_s2 = fminf(max_accel_rad_s2, accel_rad_s2 + accel_step_rad_s2);
    float upper_accel_rad_s2 = clamp_range(
        accel_limit_for_speed(max_speed_rad_s - speed_rad_s - 0.5f * accel_rad_s2 * dt_s,
                              accel_step_rad_s2,
                              max_jerk_rad_s3,
                              dt_s),
        min_step_accel_rad_s2,
        max_step_accel_rad_s2);
    float lower_accel_rad_s2 = clamp_range(
        -accel_limit_for_speed(max_speed_rad_s + speed_rad_s + 0.5f * accel_rad_s2 * dt_s,
                               accel_step_rad_s2,
                               max_jerk_rad_s3,
                               dt_s),
        min_step_accel_rad_s2,
        upper_accel_rad_s2);

    /* 3. 优先取饱和端点（零二分漂移且 O(1) 极快），仅在制动终点过零区间用 10 次二分求精确切换点。 */
    float next_accel_rad_s2 = upper_accel_rad_s2;
    if (stop_after_step(
            position_rad, speed_rad_s, accel_rad_s2, upper_accel_rad_s2, dt_s, limits) >= 0.0f)
    {
        if (stop_after_step(
                position_rad, speed_rad_s, accel_rad_s2, lower_accel_rad_s2, dt_s, limits) > 0.0f)
        {
            next_accel_rad_s2 = lower_accel_rad_s2;
        }
        else
        {
            float search_low_rad_s2 = lower_accel_rad_s2;
            float search_high_rad_s2 = upper_accel_rad_s2;
            for (unsigned iteration = 0U; iteration < 10U; ++iteration)
            {
                float search_mid_rad_s2 = 0.5f * (search_low_rad_s2 + search_high_rad_s2);
                if (stop_after_step(
                        position_rad, speed_rad_s, accel_rad_s2, search_mid_rad_s2, dt_s, limits) <
                    0.0f)
                {
                    search_low_rad_s2 = search_mid_rad_s2;
                }
                else
                {
                    search_high_rad_s2 = search_mid_rad_s2;
                }
            }
            next_accel_rad_s2 = 0.5f * (search_low_rad_s2 + search_high_rad_s2);
        }
    }

    /* 4. 巡航吸附与 Kahan 补偿积分：消除高速巡航末拍加速度毛刺及 4 kHz 长时间单精度位置漂移。 */
    float next_speed_rad_s =
        clamp_range(speed_rad_s + 0.5f * (accel_rad_s2 + next_accel_rad_s2) * dt_s,
                    -max_speed_rad_s,
                    max_speed_rad_s);
    if (fabsf(accel_rad_s2) <= accel_step_rad_s2)
    {
        if (next_accel_rad_s2 >= upper_accel_rad_s2 - 0.01f * accel_step_rad_s2 &&
            fabsf(max_speed_rad_s - (speed_rad_s + accel_rad_s2 * dt_s)) <=
                0.5f * accel_step_rad_s2 * dt_s)
        {
            next_accel_rad_s2 = 0.0f;
            next_speed_rad_s = max_speed_rad_s;
        }
        else if (next_accel_rad_s2 <= lower_accel_rad_s2 + 0.01f * accel_step_rad_s2 &&
                 fabsf(-max_speed_rad_s - (speed_rad_s + accel_rad_s2 * dt_s)) <=
                     0.5f * accel_step_rad_s2 * dt_s)
        {
            next_accel_rad_s2 = 0.0f;
            next_speed_rad_s = -max_speed_rad_s;
        }
    }
    float delta_position_rad =
        speed_rad_s * dt_s +
        ((1.0f / 3.0f) * accel_rad_s2 + (1.0f / 6.0f) * next_accel_rad_s2) * dt_s * dt_s;
    float compensated_delta_rad = delta_position_rad - otg->offset_comp;
    float next_position_rad = position_rad + compensated_delta_rad;
    otg->offset_comp = (next_position_rad - position_rad) - compensated_delta_rad;
    otg->offset_rad = next_position_rad;
    otg->reference = (PositionOtgReference){
        otg->target_rad + next_position_rad, next_speed_rad_s, next_accel_rad_s2};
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
    unsigned substeps = dt_s > 0.001f ? (unsigned)(dt_s / 0.001f) + 1U : 1U;
    float substep_dt_s = dt_s / (float)substeps;
    for (unsigned step_index = 0U; step_index < substeps && !otg->finished; ++step_index)
    {
        step_once(otg, substep_dt_s);
    }
    return isfinite(otg->reference.position_rad);
}
