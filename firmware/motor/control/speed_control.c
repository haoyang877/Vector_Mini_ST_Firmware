#include "speed_control.h"

#include "application_config.h"

#include <math.h>

/* 运行速度外环拥有可选整形/前馈；顺序标定入口保留原斜坡与 PI。 */

/* 速度参考斜坡：把 speed_ramped_rad_s 按加减速限制推进到 speed_target_rad_s。
 * 速度模式与无感启动共用；两者对时基、单位与所有权的要求一致。 */
void SpeedControl_UpdateRamp(const MotorConfiguration *configuration,
                             MotorControlState *motor_state)
{
    motor_state->uses_speed_ramp = configuration->application.speed_acceleration_rad_s2 > 0.0f &&
                                   configuration->application.speed_deceleration_rad_s2 > 0.0f;

    if (motor_state->uses_speed_ramp)
    {
        if (motor_state->speed_target_rad_s > motor_state->speed_ramped_rad_s)
        {
            motor_state->speed_ramped_rad_s +=
                configuration->application.speed_acceleration_rad_s2 * SPEED_LOOP_TS_S;
            if (motor_state->speed_ramped_rad_s > motor_state->speed_target_rad_s)
            {
                motor_state->speed_ramped_rad_s = motor_state->speed_target_rad_s;
            }
        }
        else if (motor_state->speed_target_rad_s < motor_state->speed_ramped_rad_s)
        {
            motor_state->speed_ramped_rad_s -=
                configuration->application.speed_deceleration_rad_s2 * SPEED_LOOP_TS_S;
            if (motor_state->speed_ramped_rad_s < motor_state->speed_target_rad_s)
            {
                motor_state->speed_ramped_rad_s = motor_state->speed_target_rad_s;
            }
        }
    }
    else
    {
        motor_state->speed_ramped_rad_s = motor_state->speed_target_rad_s;
    }
}

/**
 * @brief  速度模式控制更新：斜坡推进速度参考并生成速度环输出。
 * @param configuration 活动配置只读视图；本次调用期间须保持稳定。
 * @param  motor_state 电机控制状态指针，读写 speed_ramped_rad_s、id_target_a 与 iq_target_a。
 * @param  controller 速度 PI 控制器指针。
 * @param  mechanical_velocity_rad_s 机械角速度反馈，单位 rad/s。
 * @note 供顺序标定任务使用；保持原斜坡与归一化 PI，不启用惯量前馈。
 */
void SpeedControl_Update(const MotorConfiguration *configuration,
                         MotorControlState *motor_state,
                         PiController *controller,
                         float mechanical_velocity_rad_s)
{
    SpeedControl_UpdateRamp(configuration, motor_state);

    PiController_Configure(controller,
                           configuration->application.speed_kp,
                           configuration->application.speed_ki,
                           SPEED_LOOP_TS_S,
                           -1.0f,
                           1.0f);
    motor_state->id_target_a = 0.0f;
    motor_state->iq_target_a =
        PiController_Run(controller, motor_state->speed_ramped_rad_s, mechanical_velocity_rad_s) *
        configuration->application.current_limit_a;
}

#if WHEEL_DOB_PERCENT
static bool is_sensed_wheel(const MotorConfiguration *configuration, const MotorControlState *motor)
{
    const MotorAxisPreset *preset = configuration->preset;
    uint8_t node = configuration->device.node_id;
    return motor->control_mode == MOTOR_CONTROL_SPEED && !motor->uses_sensorless_feedback &&
           preset != NULL && preset->node_id == node &&
           ((node == 3U && preset->joint == MOTOR_JOINT_WHEEL_LEFT) ||
            (node == 4U && preset->joint == MOTOR_JOINT_WHEEL_RIGHT));
}

float SpeedControl_SelectFeedback(const MotorConfiguration *configuration,
                                  const MotorControlState *motor,
                                  SpeedFeedforwardState *state,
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
        !is_sensed_wheel(configuration, motor) ||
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
 * 才释放仍朝制动方向的积分。双向阻尼复用原 PI 的限幅和抗饱和。 */
static float stop_bias(SpeedFeedforwardState *state,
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
#endif

bool SpeedControl_UpdateOuter(const MotorConfiguration *configuration,
                              MotorControlState *motor_state,
                              PiController *controller,
                              SpeedFeedforwardState *state,
                              float mechanical_velocity_rad_s,
                              float current_limit_a)
{
    float configured_limit_a = configuration->application.current_limit_a;
    const SpeedFeedforwardConfig *config = &configuration->application.speed_feedforward;
    if (!isfinite(configured_limit_a) || configured_limit_a <= 0.0f || !isfinite(current_limit_a) ||
        current_limit_a < 0.0f || (config->enabled && !SpeedFeedforward_IsValid(config)))
    {
        return false;
    }
    current_limit_a = fminf(current_limit_a, configured_limit_a);
    if (current_limit_a == 0.0f)
    {
        /* 热保护归零时不推进规划；由热 owner 锁存其故障，不改报参数故障。 */
        SpeedFeedforward_Reset(state);
        PiController_Reset(controller);
        motor_state->id_target_a = 0.0f;
        motor_state->iq_target_a = 0.0f;
        return true;
    }
#if WHEEL_DOB_PERCENT
    bool wheel_speed = is_sensed_wheel(configuration, motor_state);
#else
    const bool wheel_speed = false;
#endif
    if (!config->enabled && !wheel_speed)
    {
        SpeedFeedforward_Reset(state);
        if (current_limit_a == configured_limit_a)
        {
            SpeedControl_Update(configuration, motor_state, controller, mechanical_velocity_rad_s);
        }
        else
        {
            float ratio = current_limit_a / configured_limit_a;
            SpeedControl_UpdateRamp(configuration, motor_state);
            PiController_Configure(controller,
                                   configuration->application.speed_kp,
                                   configuration->application.speed_ki,
                                   SPEED_LOOP_TS_S,
                                   -ratio,
                                   ratio);
            motor_state->id_target_a = 0.0f;
            motor_state->iq_target_a = PiController_Run(controller,
                                                        motor_state->speed_ramped_rad_s,
                                                        mechanical_velocity_rad_s) *
                                       configured_limit_a;
        }
        return isfinite(motor_state->iq_target_a);
    }

    if (!config->enabled)
    {
        /* 防振与停车状态跨拍保留，速度会话结束时由外环统一复位。 */
        SpeedControl_UpdateRamp(configuration, motor_state);
    }
    else
    {
        bool initialized = state->initialized;
        if (!SpeedFeedforward_Update(state,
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
        motor_state->speed_ramped_rad_s = state->speed_rad_s;
    }
    float shaped_a = config->enabled ? state->current_a : 0.0f;
    float feed_a = shaped_a;
    float kp = configuration->application.speed_kp;
    float ki = configuration->application.speed_ki;
#if WHEEL_DOB_PERCENT
    float bias = 0.0f;
    if (wheel_speed)
    {
        /* 目标归零后 WP50 惯量项必为零，只有原整形通道可能尚在制动。 */
        feed_a = WheelDob_Compensate(&state->guard,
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
        bias = stop_bias(state,
                         controller,
                         motor_state,
                         mechanical_velocity_rad_s,
                         shaped_a,
                         configured_limit_a);
        float error = motor_state->speed_ramped_rad_s - mechanical_velocity_rad_s;
        state->filtered_error_rad_s += 0.015503563f * (error - state->filtered_error_rad_s);
        bias += kp * state->filtered_error_rad_s;
        ki *= 9.0f / 3.5f;
    }
    else
    {
        float half = 0.5f * current_limit_a;
        feed_a = fminf(half, fmaxf(-half, feed_a));
    }
#endif
    PiController_Configure(controller,
                           kp,
                           ki,
                           SPEED_LOOP_TS_S,
                           (-current_limit_a - feed_a) / configured_limit_a,
                           (current_limit_a - feed_a) / configured_limit_a);
    float normalized;
#if WHEEL_DOB_PERCENT
    if (wheel_speed)
    {
        normalized = PiController_RunWithProportionalBias(
            controller, motor_state->speed_ramped_rad_s, mechanical_velocity_rad_s, bias);
    }
    else
#endif
    {
        normalized = PiController_Run(
            controller, motor_state->speed_ramped_rad_s, mechanical_velocity_rad_s);
    }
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
