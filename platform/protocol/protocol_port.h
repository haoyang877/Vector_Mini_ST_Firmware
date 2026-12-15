#ifndef PROTOCOL_PORT_H
#define PROTOCOL_PORT_H

#include "platform_types.h"
#include "safety_guard.h"

/*
 * [横9] 可插拔总线协议门面契约：
 * - 零硬件依赖、零功率板依赖、零 FOC 内部依赖。
 * - 任何协议适配器（YG v2 / MIT 8B CAN / CANopen / RS485）只通过 DriveService 交互。
 */

typedef struct
{
    uint8_t axis_count;
    void *user_ctx;
    bool (*post_command)(void *ctx, uint8_t axis, const AxisCommand *cmd);
    void (*read_telemetry)(void *ctx, uint8_t axis, AxisTelemetry *out);
    bool (*read_freeze_frame)(void *ctx, uint8_t axis, FaultFreezeFrame *out);
    PlatformStatus (*read_param)(
        void *ctx, uint8_t axis, uint16_t param_id, ParamType *out_type, uint32_t *out_raw_bits);
    PlatformStatus (*write_param)(
        void *ctx, uint8_t axis, uint16_t param_id, ParamType type, uint32_t raw_bits);
    PlatformStatus (*save_user_params)(void *ctx, uint8_t axis);
    PlatformStatus (*restore_defaults)(void *ctx, uint8_t axis);
    PlatformStatus (*request_bootloader)(void *ctx, uint8_t axis, uint32_t arg);
} DriveService;

/* 协议收发接口（注入自板级/MCU CAN，便于纯离线协议单测） */
typedef struct
{
    uint8_t bus_index;
    bool (*pop_rx)(uint8_t bus, CanFrame *out_frame);
    bool (*push_tx)(uint8_t bus, const CanFrame *frame);
} ProtocolBusLink;

PlatformStatus Protocol_Init(const DriveService *service,
                             const ProtocolBusLink *link,
                             uint8_t node_id); /* [INIT] */

void Protocol_Poll(const DriveService *service,
                   const ProtocolBusLink *link,
                   uint32_t now_ms); /* [SERVICE] */

#endif /* PROTOCOL_PORT_H */
