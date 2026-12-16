#ifndef WHEEL_DOB_H
#define WHEEL_DOB_H

#include "motor_types.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* 负载估计与三路前馈共用电流域系数。黏性项为 B/Kt，惯量项为各轮整机等效 J/Kt。 */
#define WHEEL_DOB_VISCOUS_A_PER_RAD_S 0.000679f

static inline float WheelDob_InertiaGain(uint8_t node)
{
    return node == 3U ? 0.0548417353f : 0.0511377513f;
}

/* 快环独占，输入为同拍有方向的编码器计数及实测 q 轴电流。只发布等效安培值。 */
typedef struct
{
    float previous_iq_a, previous_step, filtered_a[3];
    uint16_t angle, warmup;
} WheelDobFast;

/* 外环独占。环形窗留在轴对象内，不复制到中断栈，不改变参数布局。 */
typedef struct
{
    float speed[21], load_a[21];
    float baseline_a, delta_a;
    uint32_t epoch;
    uint8_t head, count, divider;
    uint8_t percent; /* 本次上电有效，仅停机参数事务修改。 */
} WheelDobOuter;

/* 有效样本连续 10 ms 才提供估计。转子惯量、黏性阻力均在电流域扣除。 */
/* AC5 将采样函数并入已有的 SRAM 快环段，避免每拍跳转到 Flash。 */
#if defined(__CC_ARM)
static __forceinline float
#else
static inline float
#endif
WheelDob_Sample(WheelDobFast *s, uint16_t angle, float iq_a)
{
    int32_t step = (int32_t)angle - s->angle;
    if (step > 32767)
    {
        step -= 65536;
    }
    if (step < -32768)
    {
        step += 65536;
    }
    if (!s->warmup)
    {
        s->previous_iq_a = iq_a;
        s->filtered_a[0] = s->filtered_a[1] = s->filtered_a[2] = s->previous_step = 0.0f;
        step = 0;
    }
    const float dt = 0.00005f, rad = 0.00009587379924f;
    float speed = (step + s->previous_step) * (0.5f * rad / dt);
    float load = 0.5f * (iq_a + s->previous_iq_a) - WHEEL_DOB_VISCOUS_A_PER_RAD_S * speed -
                 0.00068f * (step - s->previous_step) * (rad / (dt * dt));
    for (unsigned i = 0; i < 3U; ++i)
    {
        s->filtered_a[i] += 0.06089863258f * (load - s->filtered_a[i]);
        load = s->filtered_a[i];
    }
    s->angle = angle;
    s->previous_iq_a = iq_a;
    s->previous_step = (float)step;
    if (s->warmup < 200U)
    {
        ++s->warmup;
    }
    return s->warmup == 200U ? load : NAN;
}

/* 每 2 ms 更新。19 点加权电流窗居中于 18 ms，对齐 40 ms 斜率窗。
 * 左右轮的整机等效惯量中去掉快环已经扣除的转子项。 */
static inline void WheelDob_Window(WheelDobOuter *s, float speed, float raw_a, uint8_t node)
{
    s->speed[s->head] = speed;
    s->load_a[s->head] = raw_a;
    if (++s->head == 21U)
    {
        s->head = 0U;
    }
    /* 前 20 次仅填窗，第 21 次初始化基线；之后 count 饱和。 */
    if (s->count < 20U)
    {
        ++s->count;
        return;
    }
    static const uint8_t weights[21] = {0,   0,  19, 36, 51, 64, 75, 84, 91, 96, 99,
                                        100, 99, 96, 91, 84, 75, 64, 51, 36, 19};
    unsigned ix = s->head;
    float slope = 0.0f, weighted = 0.0f;
    for (int w = -10; w <= 10; ++w)
    {
        slope += (float)w * s->speed[ix];
        weighted += (float)weights[w + 10] * s->load_a[ix];
        if (++ix == 21U)
        {
            ix = 0U;
        }
    }
    float gain = WheelDob_InertiaGain(node);
    float load = weighted * (1.0f / 1330.0f) - slope * ((gain - 0.00068f) / 1.54f);
    if (s->count == 20U)
    {
        s->baseline_a = load;
        s->count = 21U;
    }
    float change = load - s->baseline_a;
    s->baseline_a += 0.00995016625f * change;
    s->delta_a = fminf(1.0f, fmaxf(-1.0f, (0.01f * (float)s->percent) * change));
}

/* 慢窗只估计负载变化，规划惯量和摩擦在每个速度拍独立计算。 */
static inline float WheelDob_Update(
    WheelDobOuter *s, uint32_t epoch, uint8_t node, float raw_a, float speed, float target)
{
    if (epoch != s->epoch)
    {
        s->epoch = epoch;
        s->delta_a = 0.0f;
        s->head = s->count = s->divider = 0U;
    }
    if (!isfinite(raw_a) || !isfinite(speed) || fabsf(speed) < 2.0f || !(speed * target > 0.0f) ||
        (s->count && s->speed[0] * speed < 0.0f))
    {
        s->delta_a = 0.0f;
        s->head = s->count = s->divider = 0U;
        return 0.0f;
    }
    if (++s->divider == 8U)
    {
        s->divider = 0U;
        WheelDob_Window(s, speed, raw_a, node);
    }
    return s->delta_a;
}

#if WHEEL_DOB_PERCENT
/* 速度会话独占，外环复位时一并清零。 */
typedef struct
{
    float speed_rad_s;
    float mean_rad_s;
    float abs_rad_s;
    uint8_t streak;
    uint8_t fade;
    bool initialized;
} WheelDobGuard;

/* 4 kHz 速度环。去掉单向趋势后连续 4 ms 超限，本次会话退出增量与附加停车项。
 * 仅将已限幅 DOB 电流渐退至零，不改用户设置与快拍观测器状态。 */
static inline void WheelDob_UpdateGuard(WheelDobGuard *state, float speed, bool braking)
{
    if (state->fade == 0U)
    {
        if (!state->initialized)
        {
            state->speed_rad_s = speed;
            state->initialized = true;
        }
        state->speed_rad_s += (speed - state->speed_rad_s) / 64.0f;
        float high = speed - state->speed_rad_s;
        state->abs_rad_s += 0.00623051f * (fabsf(high) - state->abs_rad_s);
        state->mean_rad_s += 0.00623051f * (high - state->mean_rad_s);
        float ripple = state->abs_rad_s - fabsf(state->mean_rad_s);
        if (ripple <= (braking ? 1.30f : 0.85f))
        {
            state->streak = 0U;
            return;
        }
        if (++state->streak < 16U)
        {
            return;
        }
    }
    if (state->fade < 80U)
    {
        ++state->fade;
    }
}

/* 每个速度拍统一计算轮端补偿电流。整形和 WP50 互斥，防振仅渐退负载增量。
 * 无效输入返回 NAN，调用者不得将其送入 PI。 */
static inline float WheelDob_Compensate(WheelDobGuard *guard,
                                        const MotorControlState *motor,
                                        uint8_t node,
                                        float speed_rad_s,
                                        bool shaped,
                                        float shaped_a,
                                        float limit_a)
{
    float target = motor->speed_target_rad_s;
    float inertia_a = shaped ? shaped_a : 0.0f;
    if (!shaped && target != 0.0f)
    {
        inertia_a = WheelDob_InertiaGain(node) * motor->plan_accel_rad_s2;
    }
    float viscous_a = WHEEL_DOB_VISCOUS_A_PER_RAD_S * speed_rad_s;
    float delta_a = motor->wheel_delta_a;
    if (!isfinite(inertia_a) || !isfinite(viscous_a) || !isfinite(delta_a))
    {
        return NAN;
    }
    bool braking = target * inertia_a < 0.0f && fabsf(inertia_a) > 0.15f;
    WheelDob_UpdateGuard(guard, speed_rad_s, braking);
    if (guard->fade != 0U)
    {
        delta_a *= (80U - guard->fade) * 0.0125f;
    }
    float total_a = inertia_a + viscous_a + delta_a;
    float half_a = 0.5f * limit_a;
    return fabsf(total_a) > half_a ? total_a * (half_a / fabsf(total_a)) : total_a;
}
#endif
#endif
