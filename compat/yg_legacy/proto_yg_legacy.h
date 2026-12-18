#ifndef PROTO_YG_LEGACY_H
#define PROTO_YG_LEGACY_H

#include "proto_yg_ext_internal.h"

/*
 * [Compat / 历史兼容隔离接口] 5 号机现役 Route A 协议适配器 (Type 101~162)：
 * - 仅在产品勾选 legacy_host_compat=true 时编译 proto_yg_legacy.c 与 proto_yg_legacy_param_job.c；
 * - 未勾选时由本头文件提供零字节 static inline 空桩，核心 proto_yg_ext.c 零 #if 侵入。
 */

#ifndef CFG_ENABLE_LEGACY_HOST_COMPAT
#define CFG_ENABLE_LEGACY_HOST_COMPAT 0
#endif

typedef enum
{
    YG_LEGACY_PASS_V5 = 0, /* 未拦截，交由 v5 原生处理器 */
    YG_LEGACY_REPLY = 1,   /* 已生成回复载荷写入 rep[*out_rep_len]，由调用方发包 */
    YG_LEGACY_CONSUMED = 2 /* 已直接发送响应/反馈或按契约静默忽略 */
} YgLegacyDispatch;

#if CFG_ENABLE_LEGACY_HOST_COMPAT
void YgLegacy_ResetSession(void);
void YgLegacy_EncodeCaps(const DriveService *svc, uint8_t rep[16]);
uint32_t YgLegacy_MapExtraFaults(uint32_t f, uint32_t base_wire);
YgLegacyDispatch YgLegacy_TryHandle(const DriveService *svc,
                                    const ProtocolBusLink *link,
                                    const yg_protocol_frame_view_t *req,
                                    uint32_t now_ms,
                                    uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                                    uint32_t *out_rep_len);
#else
static inline void YgLegacy_ResetSession(void)
{
}

static inline void YgLegacy_EncodeCaps(const DriveService *svc, uint8_t rep[16])
{
    (void)svc;
    uint32_t feats = PROTOCOL_FEATURE_PARAMETER_SERVICE | PROTOCOL_FEATURE_OUTPUT_FEEDBACK |
                     PROTOCOL_FEATURE_OUTPUT_COORDINATES | (1UL << 29U);
    YgProtocol_WriteU32Le(rep, feats);
    YgProtocol_WriteU16Le(rep + 4U, 0x000EU);
    YgProtocol_WriteU16Le(rep + 6U, 64U);
    YgProtocol_WriteU16Le(rep + 8U, 46U);
    YgProtocol_WriteU16Le(rep + 10U, 4U);
    YgProtocol_WriteU16Le(rep + 12U, 500U);
    YgProtocol_WriteU16Le(rep + 14U, 5000U);
}

static inline uint32_t YgLegacy_MapExtraFaults(uint32_t f, uint32_t base_wire)
{
    uint32_t w = base_wire;
    if ((f & FAULT_BIT_SENSORLESS) != 0U)
    {
        w |= PROTOCOL_FAULT_SENSORLESS;
    }
    if ((f & FAULT_BIT_INVALID_PARAM) != 0U)
    {
        w |= PROTOCOL_FAULT_INVALID_PARAMETERS;
    }
    if ((f & (FAULT_BIT_MOTOR_OVERTEMP | FAULT_BIT_MOSFET_OVERTEMP | FAULT_BIT_THERMAL_I2T)) != 0U)
    {
        w |= PROTOCOL_FAULT_MOTOR_OVERTEMPERATURE;
    }
    if (f != 0U && w == 0U)
    {
        w |= PROTOCOL_FAULT_UNKNOWN;
    }
    return w;
}

static inline YgLegacyDispatch YgLegacy_TryHandle(const DriveService *svc,
                                                  const ProtocolBusLink *link,
                                                  const yg_protocol_frame_view_t *req,
                                                  uint32_t now_ms,
                                                  uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                                                  uint32_t *out_rep_len)
{
    (void)svc;
    (void)link;
    (void)req;
    (void)now_ms;
    (void)rep;
    (void)out_rep_len;
    return YG_LEGACY_PASS_V5;
}
#endif

#endif /* PROTO_YG_LEGACY_H */
