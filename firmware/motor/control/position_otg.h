#ifndef POSITION_OTG_H
#define POSITION_OTG_H

#include <stdbool.h>

/** @brief 位置轨迹单拍参考：位置 rad、速度 rad/s、加速度 rad/s²。 */
typedef struct
{
    float position_rad, speed_rad_s, acceleration_rad_s2;
} PositionOtgReference;

/** @brief 轨迹幅值上限：速度 rad/s、加速度 rad/s²、加加速度 rad/s³。 */
typedef struct
{
    float speed_rad_s, acceleration_rad_s2, jerk_rad_s3;
} PositionOtgLimits;

/** @brief O(1) 实时加加速度受限位置规划器状态，无大段表与前台异步队列。 */
typedef struct
{
    PositionOtgReference reference;
    PositionOtgLimits limits;
    float target_rad, offset_rad, offset_comp;
    bool initialized, has_plan, finished;
} PositionOtg;

/**
 * @brief 从给定运动状态初始化或重置一个规划器。
 * @param otg 调用者持有的独立实例。
 * @param initial 当前机械位置 rad、速度 rad/s、加速度 rad/s²。
 * @return 输入有限时初始化成功，否则保留原实例。
 */
bool PositionOtg_Reset(PositionOtg *otg, PositionOtgReference initial);

/**
 * @brief 更新目标位置与运动上限，O(1) 即时生效并支持运行中随时改目标。
 * @param otg 已初始化的实例。
 * @param target_rad 有限目标机械位置，rad。
 * @param limits 速度 rad/s、加速度 rad/s²、jerk rad/s³ 的正绝对上限。
 * @return 参数合法时返回 true；否则保留旧状态并返回 false。
 */
bool PositionOtg_SetTarget(PositionOtg *otg, float target_rad, PositionOtgLimits limits);

/**
 * @brief 与 PositionOtg_SetTarget 等价，保留兼容入口。
 * @param otg 已初始化的实例。
 * @param target_rad 目标位置，rad。
 * @param limits 速度、加速度、加加速度上限。
 * @return 成功返回 true。
 */
bool PositionOtg_BuildTarget(PositionOtg *otg, float target_rad, PositionOtgLimits limits);

/**
 * @brief 以 O(1) 实时推进一拍加加速度受限轨迹并发布至 reference。
 * @param otg 已设置目标的实例；到达静止终点后 finished 为 true。
 * @param dt_s 正且有限的步长，s。
 * @return 成功返回 true，输入非法时保留原参考。
 */
bool PositionOtg_Sample(PositionOtg *otg, float dt_s);

#endif
