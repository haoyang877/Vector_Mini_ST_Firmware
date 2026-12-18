#ifndef PROTO_YG_LEGACY_INTERNAL_H
#define PROTO_YG_LEGACY_INTERNAL_H

#include "proto_yg_legacy.h"

/*
 * [Compat / 历史兼容内部契约] 供 proto_yg_legacy.c（运动租约与反馈）
 * 与 proto_yg_legacy_param_job.c（参数目录 v1 与标定票据）内部共享。
 */

#if CFG_ENABLE_LEGACY_HOST_COMPAT

float YgLegacy_ReadParamF32Or(const DriveService *svc, uint16_t pid, bool saved, float fallback);
uint32_t YgLegacy_ReadParamU32Or(const DriveService *svc, uint16_t pid, bool saved, uint32_t fallback);

void YgLegacy_ResetJobSession(void);
uint32_t YgLegacy_HandleParamCmd(const DriveService *svc,
                                 const yg_protocol_frame_view_t *req,
                                 uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE]);
uint32_t YgLegacy_HandleJobCmd(const DriveService *svc,
                               const yg_protocol_frame_view_t *req,
                               uint32_t now_ms,
                               uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE]);

#endif /* CFG_ENABLE_LEGACY_HOST_COMPAT */

#endif /* PROTO_YG_LEGACY_INTERNAL_H */
