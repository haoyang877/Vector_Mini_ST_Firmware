#ifndef SPEED_CONTROL_H
#define SPEED_CONTROL_H

#include "motor_config.h"
#include "motor_types.h"
#include "pi_controller.h"
#include "speed_feedforward.h"

/* 速度环模块：参考斜坡、速度 PI 与可选前馈。 */

/**
 * @brief  速度参考斜坡：把 speed_ramped_rad_s 按加减速限制推进到 speed_target_rad_s。
 * @param configuration 活动配置只读视图；本次调用期间须保持稳定。
 * @param  motor_state 电机控制状态指针。
 * @note 速度模式与无感启动共用；在快速环上下文调用。
 */
void SpeedControl_UpdateRamp(const MotorConfiguration *configuration,
                             MotorControlState *motor_state);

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
                         float mechanical_velocity_rad_s);

#if WHEEL_DOB_PERCENT
/**
 * @brief 外环在长时零速保持时平滑切换到主 PLL，并保留原 PI 状态。
 * @param configuration 当前活动配置。
 * @param motor 本拍运行状态。
 * @param state 仅速度外环拥有的计时状态。
 * @param fast_rad_s 独立测速反馈，rad/s。
 * @param main_rad_s 主 PLL 连续机械速度，rad/s，不可用时传入 NAN。
 * @return 本拍速度反馈，rad/s。失去保持条件立即恢复原通道。
 */
float SpeedControl_SelectFeedback(const MotorConfiguration *configuration,
                                  const MotorControlState *motor,
                                  SpeedFeedforwardState *state,
                                  float fast_rad_s,
                                  float main_rad_s);
#endif

/**
 * @brief 运行速度外环，按显式动态限流装配可选目标整形和惯量前馈。
 * @param configuration 活动配置只读视图；本次调用期间须保持稳定。
 * @param motor_state 非空运行状态，读取目标，发布斜坡和电流参考。
 * @param controller 调用方独占的非空归一化速度 PI 状态。
 * @param state 外环独占的非空前馈状态；停机、故障或切模式后须复位。
 * @param mechanical_velocity_rad_s 机械速度反馈，rad/s。
 * @param current_limit_a 当前有效总限流，A；只允许收窄配置上限，零值关断电流。
 * @return 输入合法且输出有限时返回 true；非法输入或计算失败返回 false。
 * @note 仅运行速度模式调用。有感轮轴沿用 V4 增强 PI，包括零速保持。
 *       PI 仍以原配置电流缩放，动态限流和前馈只改变抗饱和输出区间。
 */
bool SpeedControl_UpdateOuter(const MotorConfiguration *configuration,
                              MotorControlState *motor_state,
                              PiController *controller,
                              SpeedFeedforwardState *state,
                              float mechanical_velocity_rad_s,
                              float current_limit_a);

#endif
