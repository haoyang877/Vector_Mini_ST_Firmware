#ifndef POSITION_CONTROL_H
#define POSITION_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "pi_controller.h"

/**
 * @brief 位置串级配置与统一前馈补偿参数。
 * @note 控制链路：位置误差 P + 速度参考前馈 -> 速度 PI -> + 惯量前馈 + 摩擦/阻尼补偿 -> 统一限流。
 */
typedef struct
{
    float update_period_s;
    uint16_t call_divider;
    uint16_t hold_confirm_ticks;         /**< 终点保持确认拍数，0 关闭保持态。 */
    float target_position;               /**< 本拍位置参考，rad。 */
    float reference_speed_rad_s;         /**< 本拍规划速度参考，rad/s。 */
    float reference_acceleration_rad_s2; /**< 本拍规划加速度参考，rad/s²。 */
    float position_error_window;         /**< 到位判定位置误差窗，rad。 */
    float velocity_filter_hz;            /**< 速度反馈一阶低通截止频率，Hz（0 关闭）。 */
    float maximum_speed;                 /**< 轨迹速度上限，rad/s。 */
    float speed_limit_rad_s;             /**< 速度环指令硬上限，rad/s。 */
    float position_kp;                   /**< 位置环比例增益，1/s。 */
    float position_kd;                   /**< 位置环速度阻尼系数。 */
    float speed_kp;                      /**< 速度环比例增益（归一化，乘 current_limit_a）。 */
    float speed_ki;                      /**< 速度环积分增益（归一化，乘 current_limit_a）。 */
    float current_limit_a;               /**< 标称电流上限，A。 */
    float friction_current_a;            /**< 静摩擦/阻尼前馈补偿幅值，A（0 关闭）。 */
    float inertia_gain_a_per_rad_s2;     /**< 惯量加速度前馈增益，A/(rad/s²)（0 关闭）。 */
} PositionCascadeConfig;

/** @brief 终点保持状态：普通跟踪 / 到位确认 / 静止保持（冻结积分与摩擦前馈）。 */
typedef enum
{
    POSITION_CASCADE_MOVE = 0,
    POSITION_CASCADE_SETTLE,
    POSITION_CASCADE_HOLD
} PositionCascadeHoldPhase;

/** @brief 单轴独占的位置串级控制器状态；零初始化后串行推进。 */
typedef struct
{
    PositionCascadeConfig config;
    PiController speed_controller;
    float filtered_speed_rad_s;
    float velocity_filter_alpha;
    float current_budget_a;
    float friction_feedforward_a;
    float inertia_feedforward_a;
    PositionCascadeHoldPhase hold_phase;
    uint16_t hold_settle_ticks;
    uint16_t loop_count;
    bool configured;
} PositionCascadeState;

/** @brief 位置串级单拍输出。 */
typedef struct
{
    float position_reference;
    float speed_reference;
    float speed_feedback_rad_s;
    float iq_reference;
    bool target_reached;
} PositionCascadeControlOutput;

/**
 * @brief 校验配置并以标称电流上限执行位置串级与统一前馈补偿。
 * @param state 调用方持有的实例状态。
 * @param config 非空只读配置。
 * @param measured_position 有限机械位置，rad。
 * @param measured_speed 有限机械速度，rad/s。
 * @param output 非空输出。
 * @return 输入与计算有效返回 true。
 */
bool PositionCascade_UpdateControl(PositionCascadeState *state,
                                   const PositionCascadeConfig *config,
                                   float measured_position,
                                   float measured_speed,
                                   PositionCascadeControlOutput *output);

/**
 * @brief 以独立动态电流额度执行位置串级与统一前馈补偿，保持速度 PI 物理增益口径不变。
 * @param state 调用方持有的实例状态。
 * @param config 非空只读配置。
 * @param measured_position 机械位置，rad。
 * @param measured_speed 机械速度，rad/s。
 * @param available_current_a 动态可用电流额度，A。
 * @param output 非空输出。
 * @return 输入与计算有效返回 true。
 */
bool PositionCascade_UpdateControlLimited(PositionCascadeState *state,
                                          const PositionCascadeConfig *config,
                                          float measured_position,
                                          float measured_speed,
                                          float available_current_a,
                                          PositionCascadeControlOutput *output);

/**
 * @brief 复用已生效配置更新目标位置并执行一拍。
 * @param state 已配置的实例状态。
 * @param target_position 新目标位置，rad。
 * @param measured_position 实测机械位置，rad。
 * @param measured_speed 实测机械速度，rad/s。
 * @param output 非空输出。
 * @return 成功返回 true。
 */
bool PositionCascade_UpdateTargetControl(PositionCascadeState *state,
                                         float target_position,
                                         float measured_position,
                                         float measured_speed,
                                         PositionCascadeControlOutput *output);

/**
 * @brief 复位位置串级控制器状态与全部前馈记忆。
 * @param state 调用方持有的实例状态。
 */
void PositionCascade_Reset(PositionCascadeState *state);

/**
 * @brief 查询当前已生效配置；未配置时返回 NULL。
 * @param state 调用方持有的实例状态。
 * @return 只读配置指针或 NULL。
 */
const PositionCascadeConfig *PositionCascade_GetConfiguration(const PositionCascadeState *state);

#endif
