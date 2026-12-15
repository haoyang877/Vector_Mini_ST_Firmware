#ifndef YG_ROBOT_V1_JOINT_PRESETS_H
#define YG_ROBOT_V1_JOINT_PRESETS_H

#include "param_store.h"

/*
 * 产品级 6 关节电机/负载预设（0x03~0x08）：
 * - 纯产品装配数据，零侵入 platform/ 通用平台核心。
 * - 通过 AxisInitOptions.preset_fn 注入 4 级参数覆盖链：
 *     平台通用默认 -> 关节预设模板 -> Page B 用户 TLV -> 三重硬件硬钳位。
 */
bool YgRobotV1_ApplyJointPreset(uint32_t preset_id, UserParamRam *ram);

#endif /* YG_ROBOT_V1_JOINT_PRESETS_H */
