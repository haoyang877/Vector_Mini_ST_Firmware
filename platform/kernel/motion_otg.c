#include "motion_internal.h"
#include "math_fast.h"

#include <math.h>

/*
 * 纯数学三阶 Jerk-Limited S 曲线在线轨迹规划器（OTG）：
 * - 零 MotorConfig / LoadModel / AxisCommand 依赖，可独立用于位置环点到点规划与周期流缺流平滑制动；
 * - 每拍通过 10 步二分精确求解满足速度/加速度/加加速度硬约束的次拍加速度，保证零过冲到位。
 */

static float otg_stop_pos_after_step(
    float pos, float vel, float acc, float next_acc, float dt_s, float max_accel, float max_jerk)
{
    float v1 = vel + 0.5f * (acc + next_acc) * dt_s;
    float p1 = pos + vel * dt_s + ((1.0f / 3.0f) * acc + (1.0f / 6.0f) * next_acc) * dt_s * dt_s;
    float t0 = fabsf(next_acc) / max_jerk;
    float v0 = v1 + 0.5f * next_acc * t0;
    float dp0 = v1 * t0 + (1.0f / 3.0f) * next_acc * t0 * t0;
    float s = fabsf(v0);
    float tb = s * max_jerk <= max_accel * max_accel ? 2.0f * sqrtf(s / max_jerk)
                                                     : s / max_accel + max_accel / max_jerk;
    return p1 + dp0 + 0.5f * v0 * tb;
}

void MotionOtg_Step(MotionKernelState *motion,
                    float target_pos,
                    float max_speed,
                    float max_accel,
                    float max_jerk,
                    float dt_s)
{
    float pos = motion->otg_pos;
    float vel = motion->otg_vel;
    float acc = motion->otg_acc;
    float da = max_jerk * dt_s;

    if (fabsf(target_pos - pos) <= fmaxf(4.0f * da * dt_s * dt_s, 1e-5f) &&
        fabsf(vel) <= da * dt_s + 1e-4f && fabsf(acc) <= da)
    {
        motion->otg_pos = target_pos;
        motion->otg_vel = 0.0f;
        motion->otg_acc = 0.0f;
        motion->otg_target = target_pos;
        return;
    }

    float a_min = fmaxf(-max_accel, acc - da);
    float a_max = fminf(max_accel, acc + da);
    float margin_hi = max_speed - vel - 0.5f * acc * dt_s;
    float margin_lo = max_speed + vel + 0.5f * acc * dt_s;
    float lim_hi = margin_hi <= 0.0f ? (2.0f * margin_hi / dt_s)
                                     : (sqrtf(2.0f * max_jerk * margin_hi) - 0.5f * da);
    float lim_lo = margin_lo <= 0.0f ? (2.0f * margin_lo / dt_s)
                                     : (sqrtf(2.0f * max_jerk * margin_lo) - 0.5f * da);
    float a_hi = MathFast_Clamp(lim_hi, a_min, a_max);
    float a_lo = MathFast_Clamp(-lim_lo, a_min, a_hi);

    float next_acc = a_hi;
    if (otg_stop_pos_after_step(pos, vel, acc, a_hi, dt_s, max_accel, max_jerk) >= target_pos)
    {
        if (otg_stop_pos_after_step(pos, vel, acc, a_lo, dt_s, max_accel, max_jerk) > target_pos)
        {
            next_acc = a_lo;
        }
        else
        {
            float lo = a_lo;
            float hi = a_hi;
            for (unsigned iter = 0U; iter < 10U; ++iter)
            {
                float mid = 0.5f * (lo + hi);
                if (otg_stop_pos_after_step(pos, vel, acc, mid, dt_s, max_accel, max_jerk) <
                    target_pos)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            next_acc = 0.5f * (lo + hi);
        }
    }

    float next_vel = MathFast_Clamp(vel + 0.5f * (acc + next_acc) * dt_s, -max_speed, max_speed);
    motion->otg_pos =
        pos + vel * dt_s + ((1.0f / 3.0f) * acc + (1.0f / 6.0f) * next_acc) * dt_s * dt_s;
    motion->otg_vel = next_vel;
    motion->otg_acc = next_acc;
    motion->otg_target = target_pos;
}

#if CFG_ENABLE_CYCLIC_STREAM
void MotionCtrl_BeginOtgBrake(MotionKernelState *motion,
                              float pos_rad,
                              float vel_rad_s,
                              float acc_rad_s2,
                              float max_accel,
                              float max_jerk)
{
    float stop_pos =
        otg_stop_pos_after_step(pos_rad, vel_rad_s, acc_rad_s2, acc_rad_s2, 0.0f, max_accel, max_jerk);
    motion->otg_pos = pos_rad;
    motion->otg_vel = vel_rad_s;
    motion->otg_acc = acc_rad_s2;
    motion->otg_target = isfinite(stop_pos) ? stop_pos : pos_rad;
    motion->otg_initialized = true;
}

bool MotionCtrl_StepOtgBrake(MotionKernelState *motion,
                             float max_speed,
                             float max_accel,
                             float max_jerk,
                             float dt_s)
{
    MotionOtg_Step(motion, motion->otg_target, max_speed, max_accel, max_jerk, dt_s);
    float da = max_jerk * dt_s;
    return fabsf(motion->otg_pos - motion->otg_target) <= fmaxf(4.0f * da * dt_s * dt_s, 1e-4f) &&
           fabsf(motion->otg_vel) <= da * dt_s + 1e-3f && fabsf(motion->otg_acc) <= da + 1e-2f;
}
#endif
