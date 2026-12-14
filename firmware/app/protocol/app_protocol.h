#ifndef APP_PROTOCOL_H
#define APP_PROTOCOL_H

#include "motor_axis.h"
#include "yg_protocol.h"

/** @brief 可选硬件自检回调绑定（仅启用硬件自检的板级注入，避免协议层依赖诊断实现）。 */
typedef struct
{
    void *context;
    ProtocolCode (*handle)(void *context, uint8_t mode, ProtocolResponse *reply);
} AppProtocolHardwareCheck;

/** @brief 前台独占的精简统一应用协议状态。 */
typedef struct
{
    MotorAxis *axis;
    ProtocolEndpoint *endpoint;
    AppProtocolHardwareCheck hardware_check;
} AppProtocol;

/**
 * @brief 将精简应用协议处理器绑定到协议端点与所属电机轴。
 * @param adapter 此端点独占的协议状态。
 * @param endpoint 已分配的协议端点。
 * @param axis 所属电机轴实例，覆盖端点使用期。
 */
void AppProtocol_Init(AppProtocol *adapter, ProtocolEndpoint *endpoint, MotorAxis *axis);

#endif
