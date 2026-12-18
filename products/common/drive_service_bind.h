#ifndef PRODUCTS_COMMON_DRIVE_SERVICE_BIND_H
#define PRODUCTS_COMMON_DRIVE_SERVICE_BIND_H

#include "axis_runtime.h"
#include "protocol_port.h"

/*
 * 产品装配层通用 DriveService 轴绑定装配器：
 * - 消除各 MCU 产品入口中重复的 svc_* 门面胶水，同时严格遵守 5 层 DAG（products -> runtime + protocol）；
 * - user_ctx 直接指向 AxisRuntime 数组，按编译期 PRODUCT_AXIS_COUNT 做零额外开销边界校验；
 * - 仅绑定通用 Axis_* 服务，产品特有身份/引导确认回调由各产品入口注入；
 * - 按产品能力宏（CFG_ENABLE_LEGACY_HOST_COMPAT / CFG_ENABLE_CYCLIC_STREAM）精确裁剪，零多余链接体积。
 */
void DriveService_BindAxes(DriveService *svc, AxisRuntime *axes);

#endif /* PRODUCTS_COMMON_DRIVE_SERVICE_BIND_H */
