#ifndef VECTOR_MINI_G431_MOTOR_PRESETS_H
#define VECTOR_MINI_G431_MOTOR_PRESETS_H

#include "param_store.h"

/**
 * @brief 应用 Vector Mini ST (STM32G431) 产品电机与通信默认预设。
 * @param preset_id 预设编号（0=通用默认直驱，1=HT8115-4 轮毂/关节直驱）。
 * @param ram 待写入的用户参数 RAM 镜像指针。
 * @return 匹配到有效预设返回 true，否则返回 false。
 * @note 纯产品装配数据，零侵入 platform/ 通用平台核心；电流参数仍受 mini_g431_v1 12A 硬钳位。
 */
bool VectorMiniG431_ApplyPreset(uint32_t preset_id, UserParamRam *ram);

#endif /* VECTOR_MINI_G431_MOTOR_PRESETS_H */
