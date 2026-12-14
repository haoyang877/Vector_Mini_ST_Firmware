/* 轴记录服务只处理验证、身份与基线解析；电机值契约在 axis_config.h。 */
#ifndef MOTOR_AXIS_PROFILE_H
#define MOTOR_AXIS_PROFILE_H
#include "motor_config.h"

/**
 * @brief 按产品节点解析只读轴参数。
 * @param node_id CAN 节点地址。
 * @return 匹配的配置；保留地址返回 NULL。
 */
const MotorAxisPreset *MotorAxisProfile_ForNode(uint8_t node_id);

/**
 * @brief 建立带 CRC 的 AXS2 轴记录并检查配置范围。
 * @param output 调用方非空记录空间；不转移所有权。
 * @param joint_type 稳定轴类型编号。
 * @param config_revision 产品修订号（MOTOR_PRODUCT_AXIS_REVISION 或 0）。
 * @param minimum_position_rad 位置下界，单位 rad。
 * @param maximum_position_rad 位置上界，单位 rad。
 * @param maximum_speed_rad_s 正速度上限，单位 rad/s。
 * @return 配置有效返回 true，否则返回 false，output 不变。
 */
bool MotorAxisProfile_CreateJoint(MotorAxisProfile *output,
                                  uint32_t joint_type,
                                  uint32_t config_revision,
                                  float minimum_position_rad,
                                  float maximum_position_rad,
                                  float maximum_speed_rad_s);

/**
 * @brief 验证 AXS2 并解析产品关节控制基线。
 * @param profile 只读轴记录。
 * @param output 调用方基线空间；失败保持不变。
 * @return 产品修订有效返回 true，否则返回 false。
 */
bool MotorAxisProfile_Resolve(const MotorAxisProfile *profile, MotorJointControlConfig *output);

/**
 * @brief 校验轴记录并复制到调用方空间。
 * @param stored 只读记录；全零/全擦除表示未配置。
 * @param output 非空调用方输出；校验失败时内容不可使用。
 * @return 记录有效或未配置返回 true；损坏/未知布局返回 false。
 */
bool MotorAxisProfile_Load(const MotorAxisProfile *stored, MotorAxisProfile *output);

/**
 * @brief 从已有记录恢复轴配置，将产品关节行程收窄到当前机械范围。
 * @param stored 启动时读取的轴记录。
 * @param output 校验成功后的活动配置，失败时不可使用。
 * @return 记录校验通过且关节行程有效时返回 true；未配置沿用 Load 语义。
 */
bool MotorAxisProfile_Restore(const MotorAxisProfile *stored, MotorAxisProfile *output);

#endif
