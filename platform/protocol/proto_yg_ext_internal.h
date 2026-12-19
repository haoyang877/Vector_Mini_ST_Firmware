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
#define YG_MOTOR_STATE_SELECTOR 0x01U
#define YG_ROLE_APP 1U
#define YG_CAN_PRIO_CYCLIC 2U
#define YG_CAN_PRIO_NORMAL 3U

/* 线协议轴状态与模式编码 */
#define YG_WIRE_STATE_INIT 3U
#define YG_WIRE_STATE_CALIBRATION 4U
#define YG_WIRE_STATE_IDLE 5U
#define YG_WIRE_STATE_RUNNING 6U
#define YG_WIRE_STATE_FAULT 8U

#define YG_WIRE_MODE_NONE 0U
#define YG_WIRE_MODE_TORQUE 1U
#define YG_WIRE_MODE_SPEED 2U
#define YG_WIRE_MODE_POSITION 3U
#define YG_WIRE_MODE_MIT 4U

/* 44B / 45B 状态反馈有效位掩码与无效哨兵值 */
#define YG_FB_VALID_REF_POS (1U << 0U)
#define YG_FB_VALID_POS (1U << 1U)
#define YG_FB_VALID_REF_VEL (1U << 2U)
#define YG_FB_VALID_VEL (1U << 3U)
#define YG_FB_VALID_VBUS (1U << 4U)
#define YG_FB_VALID_IBUS (1U << 5U)
#define YG_FB_VALID_IQ_REF (1U << 6U)
#define YG_FB_VALID_IQ (1U << 7U)
#define YG_FB_VALID_MOS_TEMP (1U << 8U)
#define YG_FB_VALID_MOTOR_TEMP (1U << 9U)
#define YG_FB_VALID_TORQUE_OR_VQ (1U << 10U)
#define YG_FB_VALID_DIST_OR_VD (1U << 11U)
#define YG_INVALID_I32 0x80000000U
#define YG_INVALID_I16 0x8000U

/* 协议结果码（仅存在于协议层，运行层禁止硬编码本组数值） */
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

void YgExt_EnqueueRawFrame(const ProtocolBusLink *link, const CanFrame *tx);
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

/* v5 原生 5D 业务消息统一处理器（实现于 proto_yg_v5_handlers.c） */
bool YgExt_HandleV5Message(const DriveService *svc,
                           const ProtocolBusLink *link,
                           const yg_protocol_frame_view_t *req,
                           uint32_t now_ms,
                           uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                           uint32_t *out_rep_len,
                           bool *out_consumed);

#endif /* PROTO_YG_EXT_INTERNAL_H */
