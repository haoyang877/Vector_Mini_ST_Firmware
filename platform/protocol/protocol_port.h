#ifndef PROTOCOL_PORT_H
#define PROTOCOL_PORT_H

#include "platform_types.h"
#include "safety_guard.h"

/*
 * [横9] 可插拔总线协议门面契约：
 * - 零硬件依赖、零功率板依赖、零 FOC 内部依赖。
 * - 任何协议适配器（YG v2 / MIT 8B CAN / CANopen / RS485）只通过 DriveService 交互。
 */

/* 设备身份与 OTA 启动状态快照（由产品层提供，协议层零硬件依赖） */
typedef struct
{
    uint8_t uid[12];
    uint32_t product_id;
    uint16_t hardware_revision;
    uint16_t boot_api;
    uint32_t app_version;
    uint32_t boot_version;
    uint32_t image_crc32;
    uint8_t boot_state; /* 0=Standalone 1=ConfirmedApp 2=TrialApp */
    uint8_t sn[16];
    uint32_t motor_type;
    bool sn_valid;
    uint32_t profile_magic;    /* Page 1[28..31]: YGI_PROFILE (0x53593549) */
    uint32_t target_layout[8]; /* Page 2: MCU/LAYOUT/ABI/SCHEMA/APP_BASE/BYTES/LOADER/ID */
} DeviceIdentityInfo;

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
    /* 可选 OTA/身份/诊断/高速录波回调（NULL 时自动回退为占位或 UNSUPPORTED） */
    void (*read_identity)(void *ctx, DeviceIdentityInfo *out);
    bool (*confirm_boot_image)(void *ctx, uint32_t version, uint32_t crc32);
    void (*read_diagnostics)(void *ctx, uint8_t axis, bool reset_peaks, AxisDiagnostics *out);
    PlatformStatus (*scope_arm)(void *ctx,
                                uint8_t axis,
                                uint8_t trigger_mode,
                                uint16_t decim,
                                uint16_t count,
                                int16_t trigger_ma,
                                AxisScopeStatus *out_status);
    PlatformStatus (*scope_read)(void *ctx,
                                 uint8_t axis,
                                 uint16_t start_idx,
                                 uint8_t max_count,
                                 ScopeSample *out_samples,
                                 uint8_t *out_count,
                                 AxisScopeStatus *out_status);
    /* 可选现役主控参数服务扩展回调（120-125 版本/已存读回/0x70 坐标指纹，NULL 自动降级） */
    PlatformStatus (*read_saved_param)(
        void *ctx, uint8_t axis, uint16_t param_id, ParamType *out_type, uint32_t *out_raw_bits);
    void (*read_param_status)(void *ctx,
                              uint8_t axis,
                              uint32_t *out_rev,
                              uint32_t *out_saved_rev,
                              uint8_t *out_flags);
    bool (*read_coord_crc)(void *ctx, uint8_t axis, bool saved_only, uint32_t *out_crc);
    /* 可选周期位置 / 4 kHz MIT 服务回调（Type 200~204，仅向日葵三轴绑定，NULL 时自动降级） */
    CyclicCtrlResult (*cyclic_control)(void *ctx,
                                       uint8_t axis,
                                       uint8_t operation,
                                       uint32_t session,
                                       const CyclicMitGains *gains,
                                       CyclicStatusSnap *out_status);
    void (*cyclic_sync)(void *ctx, uint8_t axis, uint32_t session, uint32_t master_ms);
    void (*cyclic_point)(void *ctx, uint8_t axis, const CyclicBroadcastPoint *point);
    bool (*cyclic_pop_feedback)(void *ctx, uint8_t axis, CyclicMitFeedbackFrame *out_fb);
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
