/* 轮驱 V4 独立于通用速度环。控制状态随轴实例分配，不持有全局历史。 */
#include "wheel_speed_control.h"

#if WHEEL_DOB_PERCENT
#include "application_config.h"
#include "speed_control.h"
#include <math.h>
#include <string.h>

void WheelSpeed_Reset(WheelSpeedState *state)
{
    memset(state, 0, sizeof(*state));
}

float WheelSpeed_SelectFeedback(const MotorConfiguration *configuration,
                                const MotorControlState *motor,
                                WheelSpeedState *state,
                                float fast_rad_s,
                                float main_rad_s)
{
    /* 原停车窗口内完全沿用 600 Hz。连续静止 500 ms 后，用 20 ms 混入主 PLL。
     * 退出条件不延时，避免重新起步或外力拖动时继续使用低带宽反馈。 */
    enum
    {
        SETTLE = 2000,
        BLEND = 80
    };
    float threshold = state->hold_ticks > SETTLE ? 0.10f : 0.05f;
    if (motor->speed_target_rad_s != 0.0f || motor->speed_ramped_rad_s != 0.0f ||
        !WheelSpeed_IsActive(configuration, motor) ||
        configuration->application.speed_feedforward.enabled || !(fabsf(main_rad_s) < threshold) ||
        !(fabsf(fast_rad_s) < 0.5f))
    {
        state->hold_ticks = 0U;
        return fast_rad_s;
    }
    if (state->hold_ticks < SETTLE + BLEND)
    {
        ++state->hold_ticks;
    }
    if (state->hold_ticks <= SETTLE)
    {
        return fast_rad_s;
    }
    /* 小死区抑制静止角度量化残差进入积分，保留低速溜动的校正能力。 */
    float low = fabsf(main_rad_s) < 0.005f ? 0.0f : main_rad_s;
    if (state->hold_ticks == SETTLE + BLEND)
    {
        return low;
    }
    float weight = (float)(state->hold_ticks - SETTLE) / (float)BLEND;
    return fast_rad_s + weight * (low - fast_rad_s);
}

/* 返回归一化的附加比例项。只在反转得到上拍滤波误差确认后，
 * 才释放仍朝制动方向的积分。阻尼参与同一拍的条件积分和限幅。 */
static float stop_bias(WheelSpeedState *state,
                       PiController *pi,
                       const MotorControlState *motor,
                       float speed,
                       float accel_a,
                       float rated_a)
{
    float target = motor->speed_target_rad_s;
    if (state->guard.fade != 0U)
    {
        return 0.0f;
    }
    if (target != 0.0f || motor->speed_ramped_rad_s != 0.0f || fabsf(accel_a) > 0.001f)
    {
        if (state->stop_ticks != 0U)
        {
            state->stop_direction = 0.0f;
        }
        if (fabsf(target) > 2.0f)
        {
            state->stop_direction = target > 0.0f ? 1.0f : -1.0f;
        }
        state->stop_ticks = 0U;
        state->stop_crossed = false;
        return 0.0f;
    }
    float direction = state->stop_direction;
    if (direction == 0.0f || state->stop_ticks >= 2000U)
    {
        return 0.0f;
    }
    ++state->stop_ticks;
    float back = -speed * direction - 0.08f;
    float error = state->filtered_error_rad_s;
    if (back > 0.0f && direction * error > 0.0f)
    {
        state->stop_crossed = true;
    }
    if (!state->stop_crossed)
    {
        return 0.0f;
    }
    float remaining = -direction * pi->integral_output;
    if (remaining > 0.0f && back > 0.0f)
    {
        float step = SPEED_LOOP_TS_S * fminf(20.0f, 60.0f * back) / rated_a;
        pi->integral_output += direction * fminf(remaining, step);
    }
    float excess = error - fminf(0.08f, fmaxf(-0.08f, error));
    float ramp = fminf(1.0f, (2000U - state->stop_ticks) * 0.005f);
    return ramp * fminf(0.60f, fmaxf(-0.60f, 2.0f * excess)) / rated_a;
}

/* 轮驱附加比例和阻尼先进入饱和判定，积分仍只使用原始速度误差。
 * 不能把偏置加到目标或在 PI 输出后相加，否则限流和反转时积分轨迹会改变。 */
static float run_wheel_pi(PiController *pi, float reference, float feedback, float bias)
{
    pi->reference = reference;
    pi->feedback = feedback;
    pi->error = reference - feedback;
    pi->proportional_output = pi->proportional_gain * pi->error + bias;
    float integral = pi->integral_output + pi->integral_gain * pi->error * pi->sample_period_s;
    float next = pi->proportional_output + integral;
    if ((next >= pi->output_min && next <= pi->output_max) ||
        (next > pi->output_max && pi->error < 0.0f) || (next < pi->output_min && pi->error > 0.0f))
    {
        pi->integral_output = integral;
    }
    float output = pi->proportional_output + pi->integral_output;
    pi->output = output < pi->output_min   ? pi->output_min
                 : output > pi->output_max ? pi->output_max
                                           : output;
    return pi->output;
}

bool WheelSpeed_Update(const MotorConfiguration *configuration,
                       MotorControlState *motor_state,
                       PiController *controller,
                       WheelSpeedState *state,
                       float mechanical_velocity_rad_s,
                       float current_limit_a)
{
    const SpeedFeedforwardConfig *config = &configuration->application.speed_feedforward;
    float configured_limit_a = configuration->application.current_limit_a;
    /* 非轮驱及零限流、非法电流参数走原始入口。零限流同时结束 V4 停车会话。 */
    if (!WheelSpeed_IsActive(configuration, motor_state) || !isfinite(current_limit_a) ||
        current_limit_a <= 0.0f || !isfinite(configured_limit_a) || configured_limit_a <= 0.0f)
    {
        if (current_limit_a == 0.0f || !config->enabled)
        {
            WheelSpeed_Reset(state);
        }
        return SpeedControl_UpdateOuter(configuration,
                                        motor_state,
                                        controller,
                                        &state->shaping,
                                        mechanical_velocity_rad_s,
                                        current_limit_a);
    }
    current_limit_a = fminf(current_limit_a, configured_limit_a);
    /* 原整形通道在 SpeedFeedforward_Update 内校验配置并在成功后提交。 */
    if (!config->enabled)
    {
        /* 防振与停车状态跨拍保留，速度会话结束时由外环统一复位。 */
        SpeedControl_UpdateRamp(configuration, motor_state);
    }
    else
    {
        bool initialized = state->shaping.initialized;
        if (!SpeedFeedforward_Update(&state->shaping,
                                     config,
                                     motor_state->speed_target_rad_s,
                                     mechanical_velocity_rad_s,
                                     SPEED_LOOP_TS_S,
                                     current_limit_a))
        {
            return false;
        }
        if (!initialized)
        {
            PiController_Reset(controller);
        }
        motor_state->uses_speed_ramp = true;
        motor_state->speed_ramped_rad_s = state->shaping.speed_rad_s;
    }
    float shaped_a = config->enabled ? state->shaping.current_a : 0.0f;
    float kp = configuration->application.speed_kp;
    float ki = configuration->application.speed_ki;
    /* 目标归零后 WP50 惯量项必为零，只有原整形通道可能尚在制动。 */
    float feed_a = WheelDob_Compensate(&state->guard,
                                       motor_state,
                                       configuration->device.node_id,
                                       mechanical_velocity_rad_s,
                                       config->enabled,
                                       shaped_a,
                                       current_limit_a);
    if (!isfinite(feed_a))
    {
        return false;
    }
    float bias = stop_bias(
        state, controller, motor_state, mechanical_velocity_rad_s, shaped_a, configured_limit_a);
    float error = motor_state->speed_ramped_rad_s - mechanical_velocity_rad_s;
    state->filtered_error_rad_s += 0.015503563f * (error - state->filtered_error_rad_s);
    bias += kp * state->filtered_error_rad_s;
    ki *= 9.0f / 3.5f;
    PiController_Configure(controller,
                           kp,
                           ki,
                           SPEED_LOOP_TS_S,
                           (-current_limit_a - feed_a) / configured_limit_a,
                           (current_limit_a - feed_a) / configured_limit_a);
    float normalized =
        run_wheel_pi(controller, motor_state->speed_ramped_rad_s, mechanical_velocity_rad_s, bias);
    if (!isfinite(normalized))
    {
        return false;
    }
    float total_a =
        fminf(fmaxf(normalized * configured_limit_a + feed_a, -current_limit_a), current_limit_a);
    PiController_TrackOutput(controller, (total_a - feed_a) / configured_limit_a);
    motor_state->id_target_a = 0.0f;
    motor_state->iq_target_a = total_a;
    return isfinite(total_a);
}
#endif
