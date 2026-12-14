#ifndef APP_H
#define APP_H

#include <stdint.h>
#include "motor_axis.h"
#include "app_protocol.h"
#if defined(YG_APP_LOADER_IMAGE) && YG_APP_LOADER_IMAGE
#include "app_loader.h"
#endif
#include "device_identity.h"

/** @brief 由板级静态分配并零初始化，绑定后地址稳定；每个实例独占这些对象。 */
typedef struct
{
    MotorAxis axis;
    AppProtocol protocol;
    ProtocolEndpoint endpoint;
#if defined(YG_APP_LOADER_IMAGE) && YG_APP_LOADER_IMAGE
    AppLoader loader;
#endif
    DeviceIdentity identity;
    bool communication_ready;
    bool initialized;
} AppContext;

/**
 * @brief 装载配置、初始化电机和通信对象，不开放采样或功率输出。
 * @param app 板级零初始化的应用实例。
 */
void App_Init(AppContext *app);

/**
 * @brief 在 BSP 采样启动后开放通信。
 * @param app 板级零初始化的应用实例。
 */
void App_Start(AppContext *app);

/**
 * @brief 按顺序推进标定发布、通信及 Loader 交接。
 * @param app 板级零初始化的应用实例。
 */
void App_Process(AppContext *app);

/**
 * @brief 初始化 ADC 快拍的 RTT 上行通道 1。
 */
void RTT_Init(void);

/**
 * @brief ADC 完成后向通道 1 非阻塞发送采样帧。
 * @param sample_tick 已完成快拍计数。
 */
void RTT_Sampling(uint32_t sample_tick);

#endif
