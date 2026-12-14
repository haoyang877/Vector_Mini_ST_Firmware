#ifndef PARAMETER_VALUES_H
#define PARAMETER_VALUES_H

#include <stdbool.h>
#include <stdint.h>
#include "motor_config.h"

#define PARAMETER_PI_KP_MAX 1000.0f
#define PARAMETER_CURRENT_KI_MAX 100000.0f
#define PARAMETER_SPEED_KI_MAX 1000.0f

/** @brief 精简参数操作结果码，与 ProtocolCode 数值一一对应，零转换开销。 */
typedef enum
{
    PARAMETER_OK = 0,
    PARAMETER_UNSUPPORTED = 2,
    PARAMETER_BAD_FIELD = 4,
    PARAMETER_DENIED = 5,
    PARAMETER_BUSY = 6,
    PARAMETER_FAILED = 8,
    PARAMETER_OUT_OF_RANGE = 11
} ParameterStatus;

enum
{
    PARAMETER_VALUE_I32 = 1U,
    PARAMETER_VALUE_U32 = 2U,
    PARAMETER_ACCESS_READ = 1U,
    PARAMETER_ACCESS_WRITE_IDLE = 2U
};

/**
 * @brief 从稳定活动配置读取单个参数值。
 * @param configuration 所有者提供的稳定配置，含编码器标定。
 * @param parameter_id 参数目录编号。
 * @param value_type 输出值类型（I32 或 U32）。
 * @param raw_value 输出定点或整型原始值。
 * @return 读取结果码。
 */
ParameterStatus ParameterValue_Read(const MotorConfiguration *configuration,
                                    uint8_t parameter_id,
                                    uint8_t *value_type,
                                    uint32_t *raw_value);

/**
 * @brief 校验并将单标量参数写入停机独占配置（失败不修改配置）。
 * @param configuration APP 独占配置。
 * @param parameter_id 参数目录编号。
 * @param value_type 写入值类型（I32 或 U32）。
 * @param raw_value 原始值位模式。
 * @return 应用结果码。
 */
ParameterStatus ParameterValue_Apply(MotorConfiguration *configuration,
                                     uint8_t parameter_id,
                                     uint8_t value_type,
                                     uint32_t raw_value);

/**
 * @brief 检查当前电机配置的基础数值、轴与控制限值是否有效。
 * @param configuration 所有者提供的稳定配置；空指针无效。
 * @return 关键数值有限、范围有效且轴配置有效返回 true。
 */
bool ParameterValue_ConfigurationValid(const MotorConfiguration *configuration);

#endif
