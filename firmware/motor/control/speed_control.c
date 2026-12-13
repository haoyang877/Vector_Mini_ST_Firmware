#include "speed_control.h"

#include "application_config.h"

#include <math.h>

/* 运行速度外环拥有可选整形/前馈；顺序标定入口保留原斜坡与 PI。 */
#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma O2
#pragma Ospace
#endif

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

/* 动态限流只收窄归一化 PI 的上下限，输出始终按配置电流换算为 A。 */
static inline void update_ramped_speed_pi(const MotorConfiguration *configuration,
                                          MotorControlState *motor_state,
                                          PiController *controller,
                                          float mechanical_velocity_rad_s,
                                          float normalized_limit)
{
    SpeedControl_UpdateRamp(configuration, motor_state);

    PiController_Configure(controller,
                           configuration->application.speed_kp,
                           configuration->application.speed_ki,
                           SPEED_LOOP_TS_S,
                           -normalized_limit,
                           normalized_limit);
    motor_state->id_target_a = 0.0f;
    motor_state->iq_target_a =
        PiController_Run(controller, motor_state->speed_ramped_rad_s, mechanical_velocity_rad_s) *
        configuration->application.current_limit_a;
}

void SpeedControl_Update(const MotorConfiguration *configuration,
                         MotorControlState *motor_state,
                         PiController *controller,
                         float mechanical_velocity_rad_s)
{
    update_ramped_speed_pi(configuration, motor_state, controller, mechanical_velocity_rad_s, 1.0f);
}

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
    if (!config->enabled)
    {
        SpeedFeedforward_Reset(state);
        update_ramped_speed_pi(configuration,
                               motor_state,
                               controller,
                               mechanical_velocity_rad_s,
                               current_limit_a / configured_limit_a);
        return isfinite(motor_state->iq_target_a);
    }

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
    /* 前馈占用同一电流预算；积分准入同步收窄，保留原归一化增益口径。 */
    PiController_Configure(controller,
                           configuration->application.speed_kp,
                           configuration->application.speed_ki,
                           SPEED_LOOP_TS_S,
                           (-current_limit_a - state->current_a) / configured_limit_a,
                           (current_limit_a - state->current_a) / configured_limit_a);
    float normalized =
        PiController_Run(controller, motor_state->speed_ramped_rad_s, mechanical_velocity_rad_s);
    if (!isfinite(normalized))
    {
        return false;
    }
    float total_a =
        fminf(fmaxf(normalized * configured_limit_a + state->current_a, -current_limit_a),
              current_limit_a);
    PiController_TrackOutput(controller, (total_a - state->current_a) / configured_limit_a);
    motor_state->id_target_a = 0.0f;
    motor_state->iq_target_a = total_a;
    return isfinite(total_a);
}
