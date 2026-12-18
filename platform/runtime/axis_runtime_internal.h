#ifndef PLATFORM_RUNTIME_AXIS_RUNTIME_INTERNAL_H
#define PLATFORM_RUNTIME_AXIS_RUNTIME_INTERNAL_H

#include "axis_runtime.h"

/*
 * platform/runtime 内部共享契约：
 * - 供 axis_runtime.c（20 kHz / 4 kHz 实时域）与 axis_service.c（初始化/落盘/参数服务冷域）协作；
 * - 禁止向 runtime 层外部暴露。
 */
void Axis_SyncSafetyAndFilters(AxisRuntime *axis);

#endif /* PLATFORM_RUNTIME_AXIS_RUNTIME_INTERNAL_H */
