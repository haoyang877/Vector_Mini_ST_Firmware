#ifndef WHEEL_SPEED_CONTROL_H
#define WHEEL_SPEED_CONTROL_H

#include "motor_types.h"
#if WHEEL_DOB_PERCENT
#include "motor_config.h"
#include "coordinate_types.h"
#include "pi_controller.h"
#include "speed_feedforward.h"
#include "wheel_dob.h"

/** @brief 单轴速度会话。仅 4 kHz 外环访问，模式切换、故障和零限流时整体清除。 */
typedef struct
{
    SpeedFeedforwardState shaping;
    WheelDobGuard guard;
    float stop_direction;
    float filtered_error_rad_s;
    uint16_t stop_ticks;
    uint16_t hold_ticks;
    bool stop_crossed;
} WheelSpeedState;

/** @brief 只允许身份和预设均匹配的有感轮速会话，FOC 与速度环共用。 */
static inline bool WheelSpeed_IsActive(const MotorConfiguration *configuration,
                                       const MotorControlState *motor)
{
    const MotorAxisPreset *preset = configuration->preset;
    uint8_t node = configuration->device.node_id;
    return motor->control_mode == MOTOR_CONTROL_SPEED && !motor->uses_sensorless_feedback &&
           preset != NULL && preset->node_id == node &&
           ((node == 3U && preset->joint == MOTOR_JOINT_WHEEL_LEFT) ||
            (node == 4U && preset->joint == MOTOR_JOINT_WHEEL_RIGHT));
}

/** @brief 按实测电流计算 dq 解耦与反电势，返回限幅前的电压增量。 */
static inline DqVector WheelSpeed_Decoupling(const MotorConfiguration *config,
                                             const MotorControlState *motor,
                                             DqVector current_a,
                                             float phase_vel,
                                             float limit_a)
{
    DqVector voltage = {0};
    if (limit_a > 0.0f && WheelSpeed_IsActive(config, motor))
    {
        voltage.d = -phase_vel * config->model.motor_q_inductance_h * current_a.q;
        voltage.q = phase_vel * (config->model.motor_d_inductance_h * current_a.d +
                                 config->model.motor_flux_wb);
    }
    return voltage;
}

/**
 * @brief 复位速度规划、反转确认、振荡和静止计时，不改变易失 DOB 参数。
 * @param state 非空的单轴速度会话。仅由外环独占访问，复位后从下一拍重新建立规划。
 */
void WheelSpeed_Reset(WheelSpeedState *state);

/**
 * @brief 外环在长时零速保持时平滑切换到主 PLL，并保留原 PI 状态。
 * @param configuration 当前活动配置。
 * @param motor 本拍运行状态。
 * @param state 仅速度外环拥有的计时状态。
 * @param fast_rad_s 独立测速反馈，rad/s。
 * @param main_rad_s 主 PLL 连续机械速度，rad/s，不可用时传入 NAN。
 * @return 本拍速度反馈，rad/s。失去保持条件立即恢复原通道。
 */
float WheelSpeed_SelectFeedback(const MotorConfiguration *configuration,
                                const MotorControlState *motor,
                                WheelSpeedState *state,
                                float fast_rad_s,
                                float main_rad_s);

/**
 * @brief 执行一拍轮速控制。其余轴沿用公共速度环。
 * @param configuration 活动配置，调用期间保持稳定。
 * @param motor_state 单轴速度给定、负载增量及电流输出。
 * @param controller 由该轴外环独占的归一化 PI。
 * @param state 该轴独占的速度会话状态。
 * @param mechanical_velocity_rad_s 已选择的机械角速度，rad/s。
 * @param current_limit_a 本拍有效电流上限，A。
 * @return 输出有效时返回 true，失败时由上层执行原故障处理。
 */
bool WheelSpeed_Update(const MotorConfiguration *configuration,
                       MotorControlState *motor_state,
                       PiController *controller,
                       WheelSpeedState *state,
                       float mechanical_velocity_rad_s,
                       float current_limit_a);

#endif
#endif
