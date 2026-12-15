#include "motor_control.h"
#include "yg_protocol_cyclic.h"
#include <float.h>
#include <math.h>
#include <string.h>

#include "application_config.h"
#include "motor_fault.h"
#include "flux_observer.h"
#include "speed_control.h"
#include "axis_config.h"
#include "control_math.h"
#include "position_control.h"
#include "position_otg.h"

/* 控制执行核心独占外环状态；调用方传入配置和运行对象，不反查APP生命周期。
 * 调用顺序、数学与故障发布保持原核心合同，不接管功率使能或参数事务。 */

/* 轴记录生效时沿用更严格的机械速度上限。 */
static float position_mode_maximum_speed(const MotorConfiguration *configuration)
{
    float maximum_speed = configuration->application.position_maximum_speed_rad_s;
    if (configuration->application.axis_profile.magic != 0U &&
        maximum_speed > configuration->application.axis_profile.maximum_speed_rad_s)
    {
        maximum_speed = configuration->application.axis_profile.maximum_speed_rad_s;
    }
    return maximum_speed;
}

/* 预留 4 ms 前台建表时间。旧轨迹照常推进；相同绝对时刻的 p/v/a 作为新段表起点。 */
#define POSITION_PLAN_LEAD_TICKS (CASCADE_POSITION_LOOP_FREQ / 250U)
#define ROLL_PLAN_LEAD_TICKS (3U * POSITION_PLAN_LEAD_TICKS)

#define ROLL_HOLD_CONFIRM_TICKS (CASCADE_POSITION_LOOP_FREQ / 20U) /* 50 ms */
#define MIT_BRAKE_REVERSAL_S 0.040f
#define MIT_DAMPING_FILTER_HZ 15.0f
#define MIT_INTEGRAL_RELEASE_S 0.060f
#define MIT_INTEGRAL_ERROR_CAP_RAD 0.034906585f /* 输出轴 2° */
#define MIT_SETTLED_CREEP_MIN_RAD_S 0.010f      /* 输出轴 0.57°/s 以下停稳全权积分 */
#define MIT_SETTLED_CREEP_MAX_RAD_S 0.070f      /* 输出轴 4.0°/s 以上停稳积分冻结 */
#define MIT_SETTLED_LEAD_S 0.035f               /* 停稳缓滑 35 ms 提前冻结防过冲 */
#define MIT_SETTLED_WINDOW_RAD 0.000872665f     /* 输出轴 0.05° 预测冻结窗 */
#define MIT_ROLL_DEADBAND_RAD 0.00215f /* 直驱轴静稳死区 0.123°：覆盖 2 mrad 量化并触发退流降温 */
#define MIT_ROLL_FULL_RAD 0.00279f     /* 直驱轴 0.16° 起恢复完整误差权重 */
#define MIT_SETTLED_DEADBAND_RAD 0.00227f /* 减速轴停稳死区 0.13°：已达标后冻结防静摩擦反跳 */
#define MIT_ROLL_UNLOAD_A_S 1.5f          /* 直驱轴静稳后积分退流上限，A/s */
#define MIT_MOTION_SPEED_FULL_RAD_S 0.55f /* 减速轴 31.5°/s 以下全权低速扰动积分 */
#define MIT_MOTION_SPEED_ZERO_RAD_S 1.05f /* 减速轴 60.2°/s 以上完全卸载运动积分 */
#define MIT_MOTION_INTEGRAL_CURRENT_RATIO                                                          \
    0.06f /* 40:1 轴运动期扰动积分上限：6% 限流（0.42 A，防脱粘过冲） */
#define MIT_MOTION_CLOSING_FREEZE_RAD_S 0.06f /* 运动脱粘追近超参考 3.4°/s 时冻结同向积分防过冲 */
#define MIT_ROLL_MOTION_FULL_RAD_S 0.35f      /* 直驱轴 20.0°/s 以下全权减速尾段扰动积分 */
#define MIT_ROLL_MOTION_ZERO_RAD_S 0.70f      /* 直驱轴 40.1°/s 以上完全卸载，防高速饱和 */
#define MIT_ROLL_MOTION_CURRENT_RATIO 0.24f   /* 直驱轴减速尾段积分上限：24% 限流（1.68 A） */

#if BSP_BOARD == BSP_BOARD_AT32F456
#if defined(__CC_ARM)
#pragma push
#pragma O3
#pragma Ospace
#endif

/**
 * @brief 更新 0x2D 驱动本地 MIT 积分（停稳软冻结防分段 + 减速轴低速有界扰动积分）。
 * @param[in,out] stream 当前轴周期 MIT 状态，更新 stream->integral_a。
 * @param[in] base_a 本拍 PD 加前馈基础电流，A。
 * @param[in] error_rad 电机坐标下的跟踪误差（参考减实测），rad。
 * @param[in] velocity 原始电机机械转速，rad/s。
 * @param[in] filtered_rad_s 15 Hz 一阶低通电机机械转速，rad/s。
 * @param[in] previous_a 上一拍实际下发的 Iq 指令，A。
 * @param[in] slew_a 本拍允许的电流变化量，A。
 * @param[in] current_limit_a 驱动电流上限，A。
 * @return 本拍应叠加到基础电流上的积分电流，A。
 */
static float mit_terminal_current(PositionStream *stream,
                                  float base_a,
                                  float error_rad,
                                  float velocity,
                                  float filtered_rad_s,
                                  float previous_a,
                                  float slew_a,
                                  float current_limit_a)
{
    const float scale_abs = fabsf(stream->scale) > 0.0f ? fabsf(stream->scale) : 1.0f;
    const float inv_scale = 1.0f / scale_abs;
    const float limit_a =
        stream->integral_limit_a < current_limit_a ? stream->integral_limit_a : current_limit_a;
    const float max_release_a = limit_a * (CASCADE_POSITION_LOOP_TS_S / MIT_INTEGRAL_RELEASE_S);
    const float release_a = slew_a < max_release_a ? slew_a : max_release_a;
    float integral_a = Math_Constrain(stream->integral_a, -limit_a, limit_a);
    float weight = 0.0f;
    float clamp_a = limit_a;

    const bool geared = scale_abs >= 2.0f;

    if (!stream->settled)
    {
        /* 运动低速与 ZVD 尾段启用有界扰动积分并无缝衔接停稳；高速巡航卸载归零防饱和。 */
        const float ref_out = fabsf(stream->reference.speed_rad_s) * inv_scale;
        const float v_full = geared ? MIT_MOTION_SPEED_FULL_RAD_S : MIT_ROLL_MOTION_FULL_RAD_S;
        const float v_zero = geared ? MIT_MOTION_SPEED_ZERO_RAD_S : MIT_ROLL_MOTION_ZERO_RAD_S;
        float motion_lim =
            (geared ? MIT_MOTION_INTEGRAL_CURRENT_RATIO : MIT_ROLL_MOTION_CURRENT_RATIO) *
            current_limit_a;
        if (motion_lim > limit_a)
        {
            motion_lim = limit_a;
        }
        if (ref_out < v_zero)
        {
            weight = ref_out <= v_full ? 1.0f : (v_zero - ref_out) / (v_zero - v_full);
        }
        if (weight <= 0.0f)
        {
            integral_a -= Math_Constrain(integral_a, -release_a, release_a);
        }
        else if (fabsf(integral_a) > motion_lim)
        {
            const float excess = integral_a - Math_Constrain(integral_a, -motion_lim, motion_lim);
            integral_a -= Math_Constrain(excess, -release_a, release_a);
            weight = 0.0f;
        }
        else
        {
            clamp_a = motion_lim;
            /* 脱粘加速追近参考且速度超参考 3.4°/s 时冻结同向运动积分，防冲过目标引发过冲回拉。 */
            if (error_rad != 0.0f && integral_a * error_rad >= 0.0f)
            {
                const float dir = error_rad > 0.0f ? 1.0f : -1.0f;
                const float rel_close =
                    dir * (filtered_rad_s - stream->reference.speed_rad_s) * inv_scale;
                if (rel_close > MIT_MOTION_CLOSING_FREEZE_RAD_S)
                {
                    weight = 0.0f;
                }
            }
        }
    }
    else
    {
        /* 减速轴 0.13° 死区冻结防静摩擦反跳；直驱轴 0.123°~0.16° 平滑退坡，窗内静稳缓退降温。 */
        const float err_out = fabsf(error_rad) * inv_scale;
        const float deadband = geared ? MIT_SETTLED_DEADBAND_RAD : MIT_ROLL_DEADBAND_RAD;
        if (err_out > deadband)
        {
            const float sign_err = error_rad >= 0.0f ? 1.0f : -1.0f;
            const float c_lpf = sign_err * filtered_rad_s * inv_scale;
            const float c_raw = 0.5f * sign_err * velocity * inv_scale;
            float closing = c_lpf > c_raw ? c_lpf : c_raw;
            if (closing < 0.0f)
            {
                closing = 0.0f;
            }
            if (closing <= MIT_SETTLED_CREEP_MIN_RAD_S)
            {
                weight = 1.0f;
            }
            else if (closing < MIT_SETTLED_CREEP_MAX_RAD_S &&
                     (err_out - MIT_SETTLED_LEAD_S * closing) > MIT_SETTLED_WINDOW_RAD)
            {
                weight = (MIT_SETTLED_CREEP_MAX_RAD_S - closing) *
                         (1.0f / (MIT_SETTLED_CREEP_MAX_RAD_S - MIT_SETTLED_CREEP_MIN_RAD_S));
            }
            if (!geared && err_out < MIT_ROLL_FULL_RAD)
            {
                weight *= (err_out - MIT_ROLL_DEADBAND_RAD) *
                          (1.0f / (MIT_ROLL_FULL_RAD - MIT_ROLL_DEADBAND_RAD));
            }
        }
        else if (!geared && fabsf(filtered_rad_s) <= MIT_SETTLED_CREEP_MIN_RAD_S * scale_abs &&
                 integral_a * previous_a > 0.0f)
        {
            /* 仅在积分与实际出力同向时缓退降温，窗沿保留 35% 退流速率使 2 mrad 落点也能降温。 */
            const float unload_a =
                MIT_ROLL_UNLOAD_A_S * CASCADE_POSITION_LOOP_TS_S *
                (0.35f + 0.65f * (1.0f - err_out * (1.0f / MIT_ROLL_DEADBAND_RAD)));
            const float step_a = unload_a < slew_a ? unload_a : slew_a;
            integral_a -= Math_Constrain(integral_a, -step_a, step_a);
        }
    }

    if (weight > 0.0f)
    {
        /* 运动期（全轴）与停稳期（减速轴）误差反向时 4 倍速泄放旧积分，迅速抑止过冲并消除回拉停顿。 */
        if ((!stream->settled || geared) && integral_a * error_rad < 0.0f)
        {
            weight *= 4.0f;
        }
        const float error_cap_rad = MIT_INTEGRAL_ERROR_CAP_RAD * scale_abs;
        const float step_a = weight * stream->ki_a_rad_s * CASCADE_POSITION_LOOP_TS_S *
                             Math_Constrain(error_rad, -error_cap_rad, error_cap_rad);
        if (step_a != 0.0f)
        {
            const float dir = step_a > 0.0f ? 1.0f : -1.0f;
            const float bound_a =
                Math_Constrain(previous_a + dir * slew_a, -current_limit_a, current_limit_a);
            /* 按增加积分的方向取本拍可执行边界；趋向脱离饱和时始终允许积分。 */
            const float remaining_a = dir * (bound_a - (base_a + integral_a));
            if (remaining_a > 0.0f)
            {
                integral_a += dir * Math_Constrain(dir * step_a, 0.0f, remaining_a);
                integral_a = Math_Constrain(integral_a, -clamp_a, clamp_a);
            }
        }
    }
    stream->integral_a = integral_a;
    return integral_a;
}
#if defined(__CC_ARM)
#pragma pop
#endif
#endif

bool MotorOuterLoop_TakePositionPlan(MotorOuterLoop *outer, MotorPositionPlan *work)
{
    if (outer->plan.state != PLAN_QUEUED)
    {
        return false;
    }
    *work = outer->plan.work;
    outer->plan.state = PLAN_BUILDING;
    return true;
}

bool MotorOuterLoop_BuildPositionPlan(MotorPositionPlan *work)
{
    /* 复用现成段表时不沿用上一次建表的诊断。 */
    work->trajectory.recovered_rounded_stop = false;
    float lead_s = work->lead_ticks * CASCADE_POSITION_LOOP_TS_S;
    if (work->trajectory.has_plan && !PositionOtg_Sample(&work->trajectory, lead_s))
    {
        return false;
    }
    return PositionOtg_SetTarget(&work->trajectory, work->target_rad, work->limits);
}

bool MotorOuterLoop_PublishPositionPlan(MotorOuterLoop *outer,
                                        const MotorPositionPlan *work,
                                        bool valid)
{
    if (outer->plan.state == PLAN_BUILDING && work->serial == outer->plan.work.serial)
    {
        if (valid)
        {
            outer->plan.work.trajectory = work->trajectory;
        }
        outer->plan.state = valid ? PLAN_READY : PLAN_INVALID;
        return valid;
    }
    return false;
}

static bool position_plan_sample(MotorOuterLoop *outer,
                                 PositionOtg *otg,
                                 PositionOtgLimits limits,
                                 float target_rad,
                                 uint32_t lead_ticks)
{
    if (outer->plan.state != PLAN_IDLE && outer->plan.tick == outer->plan.apply_tick)
    {
        if (outer->plan.state != PLAN_READY)
        {
            outer->plan.missed_deadline = outer->plan.state != PLAN_INVALID;
            return false;
        }
        *otg = outer->plan.work.trajectory;
        outer->plan.state = PLAN_IDLE;
        outer->plan.missed_deadline = false;
    }
    if (outer->plan.state == PLAN_IDLE &&
        (!otg->has_plan || target_rad != otg->target_rad ||
         limits.speed_rad_s != otg->limits.speed_rad_s ||
         limits.acceleration_rad_s2 != otg->limits.acceleration_rad_s2 ||
         limits.jerk_rad_s3 != otg->limits.jerk_rad_s3))
    {
        outer->plan.apply_tick = outer->plan.tick + lead_ticks;
        MotorPositionPlan *work = &outer->plan.work;
        work->lead_ticks = lead_ticks;
        work->trajectory = *otg;
        if (!otg->has_plan)
        {
            /* 从反馈起步到首个交接点，保持初始速度与零加速度。 */
            work->trajectory.reference.position_rad =
                outer->plan.initial_position_rad +
                otg->reference.speed_rad_s * (outer->plan.apply_tick * CASCADE_POSITION_LOOP_TS_S);
        }
        work->limits = limits;
        work->target_rad = target_rad;
        work->serial = ++outer->plan_serial;
        outer->plan.state = PLAN_QUEUED;
    }
    ++outer->plan.tick;
    if (!otg->has_plan)
    {
        otg->reference.position_rad =
            outer->plan.initial_position_rad +
            otg->reference.speed_rad_s * (outer->plan.tick * CASCADE_POSITION_LOOP_TS_S);
        return isfinite(otg->reference.position_rad) &&
               fabsf(otg->reference.speed_rad_s) <= limits.speed_rad_s;
    }
    float last_acceleration = otg->reference.acceleration_rad_s2;
    if (!PositionOtg_Sample(otg, CASCADE_POSITION_LOOP_TS_S))
    {
        return false;
    }
    /* 新限值在交接前也生效；已接受的同限值段表在建表时已校验。 */
    if (limits.speed_rad_s < otg->limits.speed_rad_s ||
        limits.acceleration_rad_s2 < otg->limits.acceleration_rad_s2 ||
        limits.jerk_rad_s3 < otg->limits.jerk_rad_s3)
    {
        return fabsf(otg->reference.speed_rad_s) <= limits.speed_rad_s &&
               fabsf(otg->reference.acceleration_rad_s2) <= limits.acceleration_rad_s2 &&
               fabsf(otg->reference.acceleration_rad_s2 - last_acceleration) <=
                   limits.jerk_rad_s3 * CASCADE_POSITION_LOOP_TS_S;
    }
    return true;
}

#if BSP_BOARD == BSP_BOARD_AT32F456
/** @brief 延迟参考在离散整形序列中的查找位置和系数。 */
typedef struct
{
    uint16_t delay_samples; /**< 距当前参考的 1 ms 延迟样本数。 */
    float weight;           /**< 归一化系数，序列中包括当前样本的权重，合计为一。 */
} PositionStopShaperTap;

/** @brief Yaw 4.3 Hz 单模态 ZVD；零延迟样本的权重由当前参考的差值形式隐含。 */
static const PositionStopShaperTap s_yaw_stop_taps[] = {{YAW_STOP_SHAPER_HALF_SAMPLES, 0.5f},
                                                        {2U * YAW_STOP_SHAPER_HALF_SAMPLES, 0.25f}};

/** @brief Pitch 2.75 Hz 和 7.5 Hz 的 ZVD 卷积；抽头按延迟递增。 */
static const PositionStopShaperTap s_pitch_stop_taps[] = {
    {PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 0.125f},
    {2U * PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 0.0625f},
    {PITCH_STOP_SHAPER_LOW_HALF_SAMPLES, 0.125f},
    {PITCH_STOP_SHAPER_LOW_HALF_SAMPLES + PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 0.25f},
    {PITCH_STOP_SHAPER_LOW_HALF_SAMPLES + 2U * PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 0.125f},
    {2U * PITCH_STOP_SHAPER_LOW_HALF_SAMPLES, 0.0625f},
    {2U * PITCH_STOP_SHAPER_LOW_HALF_SAMPLES + PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 0.125f},
    {POSITION_STOP_SHAPER_MAX_DELAY_SAMPLES, 0.0625f}};

/**
 * @brief 从外环独占的延迟线读取指定年龄的样本。
 * @param[in] shaper 当前轴的环形历史。
 * @param[in] capacity 当前轴使用的环形容量，须大于零。
 * @param[in] age 相对于下一写入位置的历史年龄，范围为 1 至 capacity。
 * @param[in] rest 历史尚未填满时使用的静止参考。
 * @return 只在本次外环调用内有效的借用指针。
 */
static const PositionOtgReference *stop_shaper_sample(const PositionStopShaper *shaper,
                                                      unsigned capacity,
                                                      unsigned age,
                                                      const PositionOtgReference *rest)
{
    const unsigned index = shaper->write_index;
    return shaper->count >= age ? &shaper->history[(index >= age ? index : index + capacity) - age]
                                : rest;
}

/**
 * @brief 以静止参考为起点，连续整形本拍位置、速度和加速度。
 * @param[in,out] shaper 外环独占延迟历史，重规划期间保留。
 * @param[in] joint 当前轴的预设关节，须为 Pitch 或 Yaw。
 * @param[in] moving OTG 已生成轨迹且仍在推进。
 * @param[in,out] reference 本拍原始参考，返回控制器应跟踪的参考。
 * @note 首次从非零速度接管时直接使用 OTG，待静止后建立整形历史。
 *       正常停靠持续输出到所有延迟抽头到达终点，显式停机由原状态机立即接管。
 */
static void shape_position_stop(PositionStopShaper *shaper,
                                MotorJointType joint,
                                bool moving,
                                PositionOtgReference *reference)
{
    if (!shaper->armed)
    {
        if (moving || reference->speed_rad_s != 0.0f)
        {
            return;
        }
        shaper->armed = true;
    }

    const bool pitch = joint == MOTOR_JOINT_PITCH;
    const PositionStopShaperTap *taps = pitch ? s_pitch_stop_taps : s_yaw_stop_taps;
    const unsigned tap_count = pitch ? sizeof(s_pitch_stop_taps) / sizeof(s_pitch_stop_taps[0])
                                     : sizeof(s_yaw_stop_taps) / sizeof(s_yaw_stop_taps[0]);
    const unsigned delay_samples = taps[tap_count - 1U].delay_samples;
    const unsigned capacity = delay_samples + 1U;
    if (moving)
    {
        shaper->tail_ticks = delay_samples * POSITION_STOP_SHAPER_SAMPLE_TICKS + 1U;
    }
    else if (shaper->tail_ticks == 0U || --shaper->tail_ticks == 0U)
    {
        shaper->rest_position_rad = reference->position_rad;
        shaper->write_index = 0U;
        shaper->count = 0U;
        shaper->sample_phase = 0U;
        return;
    }

    const PositionOtgReference raw = *reference;
    const PositionOtgReference rest = {shaper->rest_position_rad, 0.0f, 0.0f};
    const unsigned phase = shaper->sample_phase;
    const float fraction = (float)phase / (float)POSITION_STOP_SHAPER_SAMPLE_TICKS;
    for (unsigned i = 0U; i < tap_count; ++i)
    {
        const unsigned delay = taps[i].delay_samples;
        const PositionOtgReference *next = stop_shaper_sample(shaper, capacity, delay, &rest);
        const PositionOtgReference *prev =
            phase == 0U ? next : stop_shaper_sample(shaper, capacity, delay + 1U, &rest);

        /* SRAM 只保留毫秒历史；相邻样本间插值使参考及限值仍以外环节拍连续推进。 */
        reference->position_rad +=
            taps[i].weight * (prev->position_rad - raw.position_rad +
                              fraction * (next->position_rad - prev->position_rad));
        reference->speed_rad_s +=
            taps[i].weight * (prev->speed_rad_s - raw.speed_rad_s +
                              fraction * (next->speed_rad_s - prev->speed_rad_s));
        reference->acceleration_rad_s2 +=
            taps[i].weight * (prev->acceleration_rad_s2 - raw.acceleration_rad_s2 +
                              fraction * (next->acceleration_rad_s2 - prev->acceleration_rad_s2));
    }

    if (phase == 0U)
    {
        const unsigned index = shaper->write_index;
        shaper->history[index] = raw;
        shaper->write_index = index + 1U == capacity ? 0U : index + 1U;
        if (shaper->count < capacity)
        {
            ++shaper->count;
        }
    }
    shaper->sample_phase = phase + 1U == POSITION_STOP_SHAPER_SAMPLE_TICKS ? 0U : phase + 1U;
}
#endif

/**
 * @brief 生成位置模式的本拍轨迹参考并执行位置级联。
 * @param[in,out] outer 外环独占的规划状态、整形历史及级联控制状态。
 * @param[in] configuration 当前活动配置，整个调用期间保持一致。
 * @param[in] motor 当前目标、保护标志和上一拍轨迹状态。
 * @param[in] velocity_filter_hz 测速低通频率，零表示使用调用方的滤波测速。
 * @param[in] position_rad 当前机械角度，rad。
 * @param[in] speed_rad_s 当前机械角速度，rad/s。
 * @param[in] position_q15 当前线性化编码器码。
 * @param[out] reference 实际提交给级联的位置轨迹参考。
 * @param[out] output 本拍级联输出，包括电流请求和到位状态。
 * @return 规划、实时限值和控制均有效时返回 true；失败时调用方关闭电流请求。
 */
static bool position_mode_update_control(MotorOuterLoop *outer,
                                         const MotorConfiguration *configuration,
                                         const MotorControlState *motor,
                                         float velocity_filter_hz,
                                         float position_rad,
                                         float speed_rad_s,
                                         uint16_t position_q15,
                                         PositionOtgReference *reference,
                                         PositionCascadeControlOutput *output)
{
    PositionOtg *otg = &outer->position_otg;
    const MotorAxisPreset *preset = configuration->preset;
    PositionCascadeConfig config = {0};
    config.roll_motion_enabled = preset != NULL && preset->joint == MOTOR_JOINT_ROLL;
    /* 位置 PI 与 OTG 同拍推进，周期由位置外环节拍给出。 */
    config.update_period_s = CASCADE_POSITION_LOOP_TS_S;
    config.call_divider = 1U;
    float acceleration = configuration->application.position_acceleration_rad_s2;
    float deceleration = configuration->application.position_deceleration_rad_s2;
    float limit = fminf(acceleration, deceleration);
    PositionOtgLimits limits = {
        position_mode_maximum_speed(configuration), limit, limit / POSITION_OTG_ACCEL_RISE_TIME_S};
    if (!isfinite(acceleration) || !isfinite(deceleration) || !(limit > 0.0f) ||
        !isfinite(limits.jerk_rad_s3))
    {
        outer->plan.missed_deadline = false;
        return false;
    }
    bool cyclic = false, finished = false;
#if BSP_BOARD == BSP_BOARD_AT32F456
    PositionStream *stream = &outer->stream;
    cyclic =
        (stream->mode == PROTOCOL_CYCLIC_ARM_ACTIVE || stream->mode == PROTOCOL_CYCLIC_ARM_MIT) &&
        stream->applied != 0U;
    if (cyclic)
    {
        if (stream->braking && !stream->brake_started)
        {
            if (!PositionOtg_Brake(otg, stream->reference, limits))
            {
                return false;
            }
            stream->brake_started = true;
        }
        if (stream->brake_started)
        {
            if (!PositionOtg_Sample(otg, CASCADE_POSITION_LOOP_TS_S))
            {
                return false;
            }
            stream->reference = otg->reference;
            stream->settled = otg->finished;
        }
        *reference = stream->reference;
        finished = stream->settled;
        if (fabsf(reference->speed_rad_s) > limits.speed_rad_s ||
            fabsf(reference->acceleration_rad_s2) > limit ||
            !MotorAxisProfile_TargetWithinBounds(&configuration->application.axis_profile,
                                                 reference->position_rad))
        {
            return false;
        }
    }
#endif
    if (!cyclic)
    {
        if (!otg->initialized)
        {
            if (!PositionOtg_Reset(otg, (PositionOtgReference){position_rad, speed_rad_s, 0.0f}))
            {
                outer->plan.missed_deadline = false;
                return false;
            }
            outer->plan.initial_position_rad = position_rad;
        }
        if (!position_plan_sample(outer,
                                  otg,
                                  limits,
                                  motor->position_target_rad,
                                  config.roll_motion_enabled ? ROLL_PLAN_LEAD_TICKS
                                                             : POSITION_PLAN_LEAD_TICKS) ||
            /* 本拍已检查轴身份、实测位置和最终目标；生成的有限参考还须满足行程边界。 */
            (!motor->host_position_unlimited &&
             configuration->application.axis_profile.magic != 0U &&
             !MotorAxisProfile_TargetWithinBounds(&configuration->application.axis_profile,
                                                  otg->reference.position_rad)))
        {
            return false;
        }
        *reference = otg->reference;
#if BSP_BOARD == BSP_BOARD_AT32F456
        if (preset != NULL &&
            (preset->joint == MOTOR_JOINT_PITCH || preset->joint == MOTOR_JOINT_YAW))
        {
            const bool was_shaping = outer->stop_shaper.tail_ticks != 0U;
            shape_position_stop(
                &outer->stop_shaper, preset->joint, otg->has_plan && !otg->finished, reference);
            const float jerk_step = limits.jerk_rad_s3 * CASCADE_POSITION_LOOP_TS_S;
            /* RAM 限值下调时，历史样本也必须通过当前限值，不能延迟收紧保护。 */
            if (fabsf(reference->speed_rad_s) > limits.speed_rad_s * (1.0f + 4.0f * FLT_EPSILON) ||
                fabsf(reference->acceleration_rad_s2) > limit * (1.0f + 4.0f * FLT_EPSILON) ||
                ((was_shaping || outer->stop_shaper.tail_ticks != 0U) &&
                 fabsf(reference->acceleration_rad_s2 -
                       motor->position_trajectory_acceleration_rad_s2) >
                     jerk_step + 8.0f * FLT_EPSILON * limit) ||
                (!motor->host_position_unlimited &&
                 configuration->application.axis_profile.magic != 0U &&
                 !MotorAxisProfile_TargetWithinBounds(&configuration->application.axis_profile,
                                                      reference->position_rad)))
            {
                return false;
            }
        }
#endif
        finished = otg->finished && otg->target_rad == motor->position_target_rad;
    }
    config.target_position = reference->position_rad;
    config.reference_speed_rad_s = reference->speed_rad_s;
    config.position_error_window = configuration->application.position_error_window_rad;
    config.velocity_filter_hz = velocity_filter_hz;
    config.maximum_speed = limits.speed_rad_s;
    config.speed_limit_rad_s = limits.speed_rad_s;
    config.position_kp = configuration->application.cascade_position_kp;
    config.position_kd = configuration->application.cascade_position_kd;
    config.speed_kp = configuration->application.speed_kp;
    config.speed_ki = configuration->application.speed_ki;
    config.current_limit_a = configuration->application.current_limit_a;
    if (config.roll_motion_enabled)
    {
        config.reference_acceleration_rad_s2 = reference->acceleration_rad_s2;
        config.measured_position_q15 = position_q15;
        config.velocity_filter_hz = ROLL_POSITION_VELOCITY_FILTER_HZ;
        config.speed_limit_rad_s = configuration->application.speed_limit_rad_s;
        float torque_per_amp =
            1.5f * configuration->model.motor_pole_pairs * configuration->model.motor_flux_wb;
        if (torque_per_amp > 0.0f && isfinite(torque_per_amp))
        {
            config.damper_current_a = preset->damper_torque_nm / torque_per_amp;
        }
        if (finished)
        {
            config.hold_confirm_ticks = ROLL_HOLD_CONFIRM_TICKS;
        }
    }
    return PositionCascade_UpdateControl(
        &outer->cascade, &config, position_rad, speed_rad_s, output);
}

/* OUTER_RUNTIME_BEGIN
 * 慢拍外环：位置级联与速度 PI 在外环执行上下文运行，是位置/速度
 * 外环输出的唯一写者；20 kHz 快环只读取 motor_state.iq_target_a。复位与模式变化由
 * 请求标志在本函数内消费，跨上下文只交换标志与单字状态。 */

void MotorOuterLoop_RequestReset(MotorOuterLoop *outer)
{
    outer->reset_requested = true;
    outer->ready = false;
}

bool MotorOuterLoop_AllowsPosition(const MotorAxisProfile *profile,
                                   bool valid,
                                   float actual,
                                   float target)
{
    return MotorAxisProfile_AllowsPosition(profile, valid, actual, target);
}

/* 有限反馈、轴边界和原核心增益/电流/速度限值每个慢拍都复核。 */
static bool motor_outer_loop_inputs_valid(const MotorConfiguration *configuration,
                                          const MotorControlState *motor,
                                          float position_rad,
                                          float speed_rad_s)
{
    if (!isfinite(speed_rad_s) || !isfinite(configuration->application.current_limit_a) ||
        configuration->application.current_limit_a <= 0.0f ||
        !isfinite(configuration->application.speed_kp) ||
        configuration->application.speed_kp < 0.0f ||
        !isfinite(configuration->application.speed_ki) ||
        configuration->application.speed_ki < 0.0f)
    {
        return false;
    }
    if (motor->control_mode == MOTOR_CONTROL_SPEED)
    {
        return isfinite(motor->speed_target_rad_s) &&
               isfinite(configuration->application.speed_acceleration_rad_s2) &&
               isfinite(configuration->application.speed_deceleration_rad_s2);
    }
    float maximum_speed_rad_s = position_mode_maximum_speed(configuration);
    bool position_allowed =
        motor->host_position_unlimited
            ? configuration->application.axis_profile_valid && isfinite(position_rad) &&
                  isfinite(motor->position_target_rad)
            : MotorOuterLoop_AllowsPosition(&configuration->application.axis_profile,
                                            configuration->application.axis_profile_valid,
                                            position_rad,
                                            motor->position_target_rad);
    return position_allowed && isfinite(configuration->application.position_error_window_rad) &&
           configuration->application.position_error_window_rad > 0.0f &&
           configuration->application.position_error_window_rad <=
               POSITION_CASCADE_POSITION_ERROR_WINDOW_MAX_RAD &&
           isfinite(maximum_speed_rad_s) && maximum_speed_rad_s > 0.0f &&
           isfinite(configuration->application.speed_limit_rad_s) &&
           configuration->application.speed_limit_rad_s >= maximum_speed_rad_s &&
           isfinite(configuration->application.cascade_position_kp) &&
           configuration->application.cascade_position_kp >= 0.0f &&
           configuration->application.cascade_position_kp <= CASCADE_POSITION_KP_MAX_PER_S &&
           isfinite(configuration->application.cascade_position_kd) &&
           configuration->application.cascade_position_kd >= 0.0f &&
           configuration->application.cascade_position_kd <= CASCADE_POSITION_KD_MAX;
}

bool MotorOuterLoop_IsReady(const MotorOuterLoop *outer)
{
    return outer->ready;
}

/**
 * @brief  外环 慢拍：位置级联与速度 PI 直接执行并发布电流参考。
 * @param configuration 只读活动配置；由调用方保持同拍一致。
 * @param  m 电机控制状态指针。
 * @param  pi 速度环控制器指针（速度模式使用）。
 * @param  encoder 编码器状态指针。
 * @note 仅由外环 tick 调用；本函数是外环输出的唯一写者，快环只读取
 *       motor_state.iq_target_a；模式变化、故障与复位请求在当前慢拍内消费。
 */
void MotorOuterLoop_SlowTick(MotorOuterLoop *outer,
                             const MotorConfiguration *configuration,
                             MotorControlState *m,
                             PiController *pi,
                             EncoderState *encoder)
{
    PositionCascadeControlOutput output;
    PositionOtgReference reference;
    bool active =
        m->control_mode == MOTOR_CONTROL_POSITION || m->control_mode == MOTOR_CONTROL_SPEED;
    float position = Encoder_GetMechPos(encoder);
    /* Roll 位置环使用连续速度及低速计数差，其他产品轴沿用独立测速 PLL。 */
    bool position_speed_pll =
        m->control_mode == MOTOR_CONTROL_POSITION && encoder->speed_pll_hz > 0.0f &&
        (configuration->preset != NULL ? configuration->preset->joint != MOTOR_JOINT_ROLL
                                       : configuration->application.axis_profile.magic == 0U);
    float speed = (m->control_mode == MOTOR_CONTROL_SPEED || position_speed_pll)
                      ? Encoder_GetMechVel(encoder)
                      : Encoder_GetMechVelContinuous(encoder);

    if (m->control_mode != outer->mode)
    {
        MotorOuterLoop_RequestReset(outer);
        outer->mode = m->control_mode;
        if (active)
        {
            m->id_target_a = 0.0f;
            m->iq_target_a = 0.0f;
        }
    }
    if (outer->reset_requested)
    {
        memset(&outer->position_otg, 0, sizeof(outer->position_otg));
        outer->plan.state = PLAN_IDLE;
        outer->plan.tick = 0U;
        outer->plan.missed_deadline = false;
#if BSP_BOARD == BSP_BOARD_AT32F456
        outer->stop_shaper.armed = false;
        outer->stop_shaper.tail_ticks = 0U;
        outer->stop_shaper.count = 0U;
#endif
        PositionCascade_Reset(&outer->cascade);
        SpeedFeedforward_Reset(&outer->speed_feedforward);
        outer->reset_requested = false;
    }
    if (!active || m->fault_code != MOTOR_FAULT_NONE)
    {
        SpeedFeedforward_Reset(&outer->speed_feedforward);
        outer->ready = false;
        return;
    }
    if (!motor_outer_loop_inputs_valid(configuration, m, position, speed))
    {
        MotorFault_Report(m, MOTOR_FAULT_INVALID_PARAMETERS);
        m->id_target_a = 0.0f;
        m->iq_target_a = 0.0f;
        outer->ready = false;
        PositionCascade_Reset(&outer->cascade);
        SpeedFeedforward_Reset(&outer->speed_feedforward);
        return;
    }

#if BSP_BOARD == BSP_BOARD_AT32F456
    PositionStream *stream = &outer->stream;
    if (stream->mode == PROTOCOL_CYCLIC_ARM_MIT && stream->applied != 0U && !stream->braking)
    {
        float output_rad = stream->measured_output_rad;
        float reference_rad = stream->reference.position_rad;
        float output_equivalent_rad =
            stream->motor_origin_rad +
            (output_rad - stream->captured_output_urad * 1.0e-6f) * stream->scale;
        float velocity = Encoder_GetMechVelContinuous(encoder);
        if (!isfinite(output_rad) || !isfinite(velocity) ||
            !MotorAxisProfile_TargetWithinBounds(&configuration->application.axis_profile,
                                                 reference_rad))
        {
            MotorFault_Report(m, MOTOR_FAULT_INVALID_PARAMETERS);
            m->id_target_a = 0.0f;
            m->iq_target_a = 0.0f;
            outer->ready = false;
            return;
        }
        /* 连续测速的高频分量进入 D 项会放大电流换向。沿用位置外环已有速度状态，
         * 只滤波 MIT 的阻尼反馈，制动及到位判断继续使用原始速度。 */
        const float filter_ratio = _2PI * MIT_DAMPING_FILTER_HZ * CASCADE_POSITION_LOOP_TS_S;
        float filtered_rad_s = m->position_velocity_filtered_rad_s;
        UTILS_LP_FAST(filtered_rad_s, velocity, filter_ratio / (1.0f + filter_ratio));
        const float stationary_speed_rad_s = 0.01f * fabsf(stream->scale);
        const float error_rad = reference_rad - output_equivalent_rad;
        const float base_a = stream->kp_a_rad * error_rad +
                             stream->kd_a_rad_s * (stream->reference.speed_rad_s - filtered_rad_s) +
                             stream->iq_per_nm * stream->feedforward_nm;
        float requested_a = base_a + (stream->terminal_integral ? stream->integral_a : 0.0f);
        float current_limit_a = configuration->application.current_limit_a;
        float slew_a = stream->slew_a_per_tick;
        /* 制动方向的电流变化可以更快，避免旧驱动力矩在换向时继续加速。 */
        if (fabsf(velocity) > stationary_speed_rad_s &&
            (requested_a - m->iq_target_a) * velocity < 0.0f)
        {
            slew_a =
                fmaxf(slew_a,
                      current_limit_a * (2.0f * CASCADE_POSITION_LOOP_TS_S / MIT_BRAKE_REVERSAL_S));
        }
        if (stream->terminal_integral)
        {
            requested_a = base_a + mit_terminal_current(stream,
                                                        base_a,
                                                        error_rad,
                                                        velocity,
                                                        filtered_rad_s,
                                                        m->iq_target_a,
                                                        slew_a,
                                                        current_limit_a);
        }
        float low = m->iq_target_a - slew_a;
        float high = m->iq_target_a + slew_a;
        m->id_target_a = 0.0f;
        m->iq_target_a =
            Math_Constrain(fminf(fmaxf(requested_a, low), high), -current_limit_a, current_limit_a);
        /* 持续跟踪实际输出，使断流刹停可以接回已配置的速度积分器。 */
        PiController_TrackOutput(&outer->cascade.speed_controller, m->iq_target_a);
        m->position_reference_rad = reference_rad;
        m->speed_ramped_rad_s = stream->reference.speed_rad_s;
        m->position_velocity_filtered_rad_s = filtered_rad_s;
        m->position_trajectory_speed_rad_s = stream->reference.speed_rad_s;
        m->position_trajectory_acceleration_rad_s2 = 0.0f;
        m->position_target_reached = stream->settled &&
                                     fabsf(error_rad) <= 0.0017453293f * fabsf(stream->scale) &&
                                     fabsf(velocity) <= stationary_speed_rad_s;
        outer->ready = true;
        return;
    }
#endif
    if (m->control_mode == MOTOR_CONTROL_POSITION)
    {
        bool valid = position_mode_update_control(
            outer,
            configuration,
            m,
            position_speed_pll ? 0.0f : POSITION_SERVO_VELOCITY_FILTER_HZ,
            position,
            speed,
            encoder->linearized_q15,
            &reference,
            &output);
        valid = valid && isfinite(output.iq_reference);
        if (!valid)
        {
            if (outer->plan.missed_deadline)
            {
                /* 保持当前参考、积分器及虚拟轨迹拍号，等同一份计划完成。 */
                return;
            }
            MotorFault_Report(m, MOTOR_FAULT_INVALID_PARAMETERS);
            m->id_target_a = 0.0f;
            m->iq_target_a = 0.0f;
            outer->ready = false;
            return;
        }
        m->id_target_a = 0.0f;
        /* 实时电流限制下调立即生效。 */
        m->iq_target_a =
            fminf(fmaxf(output.iq_reference, -configuration->application.current_limit_a),
                  configuration->application.current_limit_a);
        m->position_reference_rad = output.position_reference;
        m->speed_ramped_rad_s = output.speed_reference;
        m->position_velocity_filtered_rad_s = output.speed_feedback_rad_s;
        m->position_target_reached = outer->position_otg.finished &&
                                     outer->position_otg.target_rad == m->position_target_rad &&
                                     output.target_reached;
#if BSP_BOARD == BSP_BOARD_AT32F456
        if (outer->stream.mode >= PROTOCOL_CYCLIC_ARM_ACTIVE && outer->stream.applied != 0U)
        {
            m->position_target_reached = outer->stream.settled && output.target_reached;
        }
        else
        {
            m->position_target_reached =
                m->position_target_reached && outer->stop_shaper.tail_ticks == 0U;
        }
#endif
        m->position_trajectory_speed_rad_s = reference.speed_rad_s;
        m->position_trajectory_acceleration_rad_s2 = reference.acceleration_rad_s2;
        outer->ready = true;
    }
    else
    {
        outer->ready = SpeedControl_UpdateOuter(configuration,
                                                m,
                                                pi,
                                                &outer->speed_feedforward,
                                                speed,
                                                configuration->application.current_limit_a);
        if (!outer->ready)
        {
            MotorFault_Report(m, MOTOR_FAULT_INVALID_PARAMETERS);
            m->id_target_a = 0.0f;
            m->iq_target_a = 0.0f;
            SpeedFeedforward_Reset(&outer->speed_feedforward);
        }
    }
}
/* OUTER_RUNTIME_END */

/* 模式只选择角度来源、控制律与参考，共用Foc_Step负责所有调制和PWM。 */
MotorTaskResult MotorControl_Step(const MotorConfiguration *configuration,
                                  FocState *foc,
                                  MotorControlState *motor,
                                  EncoderState *encoder,
                                  FluxObserverState *observer)
{
    float phase, velocity;
    float d_reference = motor->id_target_a;
    float q_reference = motor->iq_target_a;
    FocControlLaw law = FOC_CONTROL_CURRENT;
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    const MotorAxisPreset *preset = configuration->preset;
    if (motor->control_mode == MOTOR_CONTROL_POSITION && preset != NULL &&
        preset->joint == MOTOR_JOINT_ROLL &&
        (fabsf(foc->phase_current_a.a) > ROLL_POSITION_PHASE_CURRENT_LIMIT_A ||
         fabsf(foc->phase_current_a.b) > ROLL_POSITION_PHASE_CURRENT_LIMIT_A ||
         fabsf(foc->phase_current_a.c) > ROLL_POSITION_PHASE_CURRENT_LIMIT_A))
    {
        if (motor->roll_phase_overlimit_ticks < ROLL_POSITION_PHASE_OVERLIMIT_TICKS)
        {
            ++motor->roll_phase_overlimit_ticks;
        }
        if (motor->roll_phase_overlimit_ticks == ROLL_POSITION_PHASE_OVERLIMIT_TICKS)
        {
            MotorFault_Report(motor, MOTOR_FAULT_OVERCURRENT);
            return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
        }
    }
    else
    {
        motor->roll_phase_overlimit_ticks = 0U;
    }
#endif
    switch (motor->control_mode)
    {
    case MOTOR_CONTROL_CURRENT:
        if (motor->uses_sensorless_feedback)
        {
            phase = FluxObserver_GetElecPhase(observer);
            velocity = FluxObserver_GetElecVel(observer);
        }
        else
        {
            phase = Encoder_GetElecPhase(encoder);
            velocity = Encoder_GetElecVel(encoder);
        }
        break;
    case MOTOR_CONTROL_SPEED:
    case MOTOR_CONTROL_POSITION:
        phase = Encoder_GetElecPhase(encoder);
        velocity = Encoder_GetElecVel(encoder);
        break;
    case MOTOR_CONTROL_VQ:
        if (!Encoder_IsOnline(encoder))
        {
            MotorFault_Report(motor, MOTOR_FAULT_ENCODER);
            return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
        }
        if ((Encoder_GetCalibrationFlag(&configuration->device.encoder) & ENC_CALIB_ALL) !=
            ENC_CALIB_ALL)
        {
            MotorFault_Report(motor, MOTOR_FAULT_ENCODER_NOT_CALIBRATED);
            return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
        }
        motor->id_target_a = motor->iq_target_a = 0.0f;
        phase = Encoder_GetElecPhase(encoder);
        velocity = Encoder_GetElecVel(encoder);
        d_reference = 0.0f;
        q_reference = motor->vq_target_v;
        law = FOC_CONTROL_ID_VQ;
        break;
    case MOTOR_CONTROL_OPEN_VOLTAGE:
    case MOTOR_CONTROL_OPEN_CURRENT:
        if (!isfinite(motor->open_loop_frequency_hz) ||
            fabsf(motor->open_loop_frequency_hz) >
                MotorConfiguration_OpenLoopLimitHz(configuration,
                                                   MOTOR_OPEN_LOOP_MAX_ELECTRICAL_HZ) ||
            !isfinite(motor->open_loop_angle_rad) || motor->open_loop_angle_rad < 0.0f ||
            motor->open_loop_angle_rad >= _2PI)
        {
            MotorFault_Report(motor, MOTOR_FAULT_INVALID_PARAMETERS);
            return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
        }
        phase = motor->open_loop_angle_rad;
        velocity = _2PI * motor->open_loop_frequency_hz;
        if (motor->control_mode == MOTOR_CONTROL_OPEN_VOLTAGE)
        {
            law = FOC_CONTROL_VOLTAGE;
            d_reference = motor->vd_target_v;
            q_reference = motor->vq_target_v;
        }
        break;
    default:
        return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
    }
    Foc_Step(configuration, foc, motor, law, phase, velocity, d_reference, q_reference);
    if (MotorControlMode_IsOpenLoop(motor->control_mode) && motor->fault_code == MOTOR_FAULT_NONE)
    {
        /* 200Hz上限保证每拍小于一圈；保持正/负频率连续，不做无界归一化。 */
        float next = phase + velocity * FOC_TS_S;
        if (next >= _2PI)
        {
            next -= _2PI;
        }
        if (next < 0.0f)
        {
            next += _2PI;
        }
        motor->open_loop_angle_rad = next;
    }
    return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
}
