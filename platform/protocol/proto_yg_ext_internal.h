#ifndef PROTO_YG_EXT_INTERNAL_H
#define PROTO_YG_EXT_INTERNAL_H

#include "protocol_port.h"
#include "yg_protocol_can_id.h"
#include "yg_protocol_common.h"
#include "yg_protocol_frame_codec.h"

/*
 * YG 扩展 CAN-FD 协议族内部共享契约：
 * - 供 proto_yg_ext.c (v5 核心路由)、proto_yg_cyclic.c (Type 200~204)
 *   与 compat/yg_legacy/proto_yg_legacy.c (5 号机 Route A 兼容层) 共用；
 * - 禁止向协议层外部暴露。
 */

#define YG_EXT_MSG_GET_INFO 0x0001U
#define YG_EXT_MSG_GET_CAPS 0x0002U
#define YG_EXT_MSG_GET_STATUS 0x0003U
#define YG_EXT_MSG_BOOT_ENTER 56U
#define YG_EXT_MSG_BOOT_CONFIRM 57U
#define YG_EXT_MSG_ENABLE 101U
#define YG_EXT_MSG_CLEAR_FAULT 107U
#define YG_EXT_MSG_GET_STATE 108U
#define YG_EXT_MSG_STOP 110U
#define YG_EXT_MSG_CONTROL 116U
#define YG_EXT_MSG_START 117U
#define YG_EXT_MSG_RENEW_MOTION 118U
#define YG_EXT_MSG_READ_PARAM 120U
#define YG_EXT_MSG_WRITE_PARAM 121U
#define YG_EXT_MSG_SAVE_PARAM 122U
#define YG_EXT_MSG_READ_SAVED_PARAM 123U
#define YG_EXT_MSG_MOTION_FEEDBACK 124U
#define YG_EXT_MSG_RESTORE_DEF 125U
#define YG_EXT_MSG_OUTPUT_FEEDBACK 126U
#define YG_EXT_MSG_FREEZE_FRAME 128U
#define YG_EXT_MSG_DIAGNOSTICS 129U
#define YG_EXT_MSG_SCOPE 130U
#define YG_EXT_MSG_CALIBRATION 160U
#define YG_EXT_MSG_JOB_STATUS 161U
#define YG_EXT_MSG_JOB_CANCEL 162U
#define YG_EXT_MSG_CYCLIC_CONTROL 200U
#define YG_EXT_MSG_CYCLIC_SYNC 201U
#define YG_EXT_MSG_CYCLIC_POINT 202U
#define YG_EXT_MSG_CYCLIC_MIT_POINT 203U
#define YG_EXT_MSG_CYCLIC_MIT_FEEDBACK 204U

#define YG_FEATURE_CYCLIC_POSITION (1UL << 29U)
#define YG_FEATURE_CYCLIC_MIT (1UL << 30U)
#define YG_FEATURE_CYCLIC_MIT_TERMINAL (1UL << 31U)

#define YG_MASTER_NODE_ID 2U
#define YG_V5_STATE_SELECTOR 0x80U

#define YG_RES_OK 0U
#define YG_RES_ACCEPTED 1U
#define YG_RES_UNSUPPORTED 2U
#define YG_RES_BAD_LENGTH 3U
#define YG_RES_BAD_FIELD 4U
#define YG_RES_DENIED 5U
#define YG_RES_BUSY 6U
#define YG_RES_FORBIDDEN 7U
#define YG_RES_FAILED 8U
#define YG_RES_OUT_OF_RANGE 11U
#define YG_RES_FAULT 17U

uint8_t YgExt_GetNodeId(void);
uint32_t YgExt_NextCmdSeq(void);
bool YgExt_TxQueueHasSpace(void);
uint16_t YgExt_StatusToCode(PlatformStatus st);
int32_t YgExt_ScaleClamp(float val, float scale, int32_t max_val, uint16_t bit, uint16_t *valid);
uint32_t YgExt_MapFaultsToWire(uint32_t f);
uint8_t YgExt_MapStateToWire(AxisState st);
uint8_t YgExt_MapModeToWire(ControlMode m);

void YgExt_SendFramePrio(const ProtocolBusLink *link,
                         uint8_t priority,
                         uint8_t flags,
                         uint8_t dst_node,
                         uint16_t msg_type,
                         uint16_t seq,
                         const uint8_t *payload,
                         uint32_t payload_len);
void YgExt_SendFrame(const ProtocolBusLink *link,
                     uint8_t flags,
                     uint8_t dst_node,
                     uint16_t msg_type,
                     uint16_t seq,
                     const uint8_t *payload,
                     uint32_t payload_len);
void YgExt_SendReply(const ProtocolBusLink *link,
                     const yg_protocol_frame_view_t *req,
                     const uint8_t *payload,
                     uint32_t payload_len);

#endif /* PROTO_YG_EXT_INTERNAL_H */
