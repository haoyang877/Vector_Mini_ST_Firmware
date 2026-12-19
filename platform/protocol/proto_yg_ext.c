#include "proto_yg_ext_internal.h"
#include "byte_codec.h"
#include "proto_yg_cyclic.h"
#include "proto_yg_legacy.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/*
 * [Layer 4 / 协议层] YG 29-bit 扩展帧 CAN-FD 传输层与总路由：
 * - 零硬件依赖、零功率板依赖、零 FOC 内部依赖，仅通过 DriveService 门面交互；
 * - 5 号机现役兼容 (Type 101~162) 隔离于 compat/yg_legacy/proto_yg_legacy.c；
 * - v5 原生 5D 业务消息处理隔离于 platform/protocol/proto_yg_v5_handlers.c；
 * - 4 kHz 周期同步流 (Type 200~204) 隔离于 platform/protocol/proto_yg_cyclic.c。
 */

static uint8_t s_node_id = 1U;
static uint32_t s_cmd_seq = 0U;

/* 非阻塞软件 TX 队列：适配 AT32 CAN1 单 PTB 硬件槽位，确保背靠背双帧零丢包 */
#define YG_TX_QUEUE_CAP 4U
static CanFrame s_tx_q[YG_TX_QUEUE_CAP];
static uint8_t s_tx_head = 0U;
static uint8_t s_tx_tail = 0U;
static uint8_t s_tx_count = 0U;

static void tx_queue_flush(const ProtocolBusLink *link)
{
    while (s_tx_count > 0U && link->push_tx(link->bus_index, &s_tx_q[s_tx_tail]))
    {
        s_tx_tail = (uint8_t)((s_tx_tail + 1U) % YG_TX_QUEUE_CAP);
        s_tx_count--;
    }
}

void YgExt_EnqueueRawFrame(const ProtocolBusLink *link, const CanFrame *tx)
{
    tx_queue_flush(link);
    if (s_tx_count == 0U && link->push_tx(link->bus_index, tx))
    {
        return;
    }
    if (s_tx_count < YG_TX_QUEUE_CAP)
    {
        s_tx_q[s_tx_head] = *tx;
        s_tx_head = (uint8_t)((s_tx_head + 1U) % YG_TX_QUEUE_CAP);
        s_tx_count++;
    }
}

uint8_t YgExt_GetNodeId(void)
{
    return s_node_id;
}

uint32_t YgExt_NextCmdSeq(void)
{
    return ++s_cmd_seq;
}

bool YgExt_TxQueueHasSpace(void)
{
    return s_tx_count < YG_TX_QUEUE_CAP;
}

uint16_t YgExt_StatusToCode(PlatformStatus st)
{
    switch (st)
    {
    case PLAT_OK:
        return YG_RES_OK;
    case PLAT_ERR_INVALID_ARG:
        return YG_RES_BAD_FIELD;
    case PLAT_ERR_OUT_OF_RANGE:
        return YG_RES_OUT_OF_RANGE;
    case PLAT_ERR_DENIED_STATE:
        return YG_RES_DENIED;
    case PLAT_ERR_BUSY:
        return YG_RES_BUSY;
    case PLAT_ERR_UNSUPPORTED:
        return YG_RES_UNSUPPORTED;
    default:
        return YG_RES_FAILED;
    }
}

int32_t YgExt_ScaleClamp(float val, float scale, int32_t max_val, uint16_t bit, uint16_t *valid)
{
    if (!isfinite(val))
    {
        return -max_val - 1;
    }
    float scaled = val * scale;
    float lim = (max_val == INT32_MAX) ? 2147483648.0f : ((float)max_val + 0.5f);
    if (fabsf(scaled) >= lim)
    {
        return -max_val - 1;
    }
    *valid |= bit;
    return (int32_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
}

uint32_t YgExt_MapFaultsToWire(uint32_t f)
{
    uint32_t w = 0U;
    if ((f & (FAULT_BIT_HW_OVERCURRENT | FAULT_BIT_SW_OVERCURRENT)) != 0U)
    {
        w |= PROTOCOL_FAULT_OVERCURRENT;
    }
    if ((f & FAULT_BIT_OVERVOLTAGE) != 0U)
    {
        w |= PROTOCOL_FAULT_OVERVOLTAGE;
    }
    if ((f & FAULT_BIT_UNDERVOLTAGE) != 0U)
    {
        w |= PROTOCOL_FAULT_UNDERVOLTAGE;
    }
    if ((f & (FAULT_BIT_ROTOR_SENSOR | FAULT_BIT_OUTPUT_SENSOR)) != 0U)
    {
        w |= PROTOCOL_FAULT_ENCODER;
    }
    if ((f & FAULT_BIT_COMM_TIMEOUT) != 0U)
    {
        w |= PROTOCOL_FAULT_CAN_DISCONNECTED;
    }
    return YgLegacy_MapExtraFaults(f, w);
}

uint8_t YgExt_MapStateToWire(AxisState st)
{
    switch (st)
    {
    case AXIS_STATE_OFF:
        return YG_WIRE_STATE_IDLE;
    case AXIS_STATE_RUN:
        return YG_WIRE_STATE_RUNNING;
    case AXIS_STATE_CALIBRATE:
        return YG_WIRE_STATE_CALIBRATION;
    case AXIS_STATE_FAULT:
        return YG_WIRE_STATE_FAULT;
    default:
        return YG_WIRE_STATE_INIT;
    }
}

uint8_t YgExt_MapModeToWire(ControlMode m)
{
    switch (m)
    {
    case CTRL_MODE_TORQUE:
    case CTRL_MODE_CURRENT_IQ:
        return YG_WIRE_MODE_TORQUE;
    case CTRL_MODE_SPEED:
        return YG_WIRE_MODE_SPEED;
    case CTRL_MODE_POSITION_OTG:
        return YG_WIRE_MODE_POSITION;
    case CTRL_MODE_MIT_IMPEDANCE:
        return YG_WIRE_MODE_MIT;
    default:
        return YG_WIRE_MODE_NONE;
    }
}

static uint8_t align_can_fd_len(size_t len)
{
    static const uint8_t s_fd_lens[] = {20U, 24U, 32U, 48U, 64U};
    for (size_t i = 0U; i < sizeof(s_fd_lens); ++i)
    {
        if (len <= s_fd_lens[i])
        {
            return s_fd_lens[i];
        }
    }
    return 0U;
}

void YgExt_SendFramePrio(const ProtocolBusLink *link,
                         uint8_t priority,
                         uint8_t flags,
                         uint8_t dst_node,
                         uint16_t msg_type,
                         uint16_t seq,
                         const uint8_t *payload,
                         uint32_t payload_len)
{
    yg_protocol_can_id_fields_t idf = {
        .priority = priority,
        .source_node = s_node_id,
        .destination_node = dst_node,
    };
    uint32_t can_id = 0U;
    if (yg_protocol_can_id_encode(&idf, &can_id) != YG_PROTOCOL_OK)
    {
        return;
    }
    yg_protocol_frame_view_t msg = {
        .version = YG_PROTOCOL_VERSION,
        .flags = flags,
        .source_node = s_node_id,
        .destination_node = dst_node,
        .message_type = msg_type,
        .sequence = seq,
        .payload_length = payload_len,
        .reserved = 0U,
        .payload = payload,
    };
    CanFrame tx;
    memset(&tx, 0, sizeof(tx));
    size_t written = 0U;
    if (yg_protocol_frame_encode(&msg, tx.data, sizeof(tx.data), &written) != YG_PROTOCOL_OK)
    {
        return;
    }
    uint8_t aligned = align_can_fd_len(written);
    if (aligned == 0U)
    {
        return;
    }
    tx.id = can_id;
    tx.dlc = aligned;
    tx.flags = CAN_FRAME_FLAG_EXT_ID | CAN_FRAME_FLAG_FDF | CAN_FRAME_FLAG_BRS;
    YgExt_EnqueueRawFrame(link, &tx);
}

void YgExt_SendFrame(const ProtocolBusLink *link,
                     uint8_t flags,
                     uint8_t dst_node,
                     uint16_t msg_type,
                     uint16_t seq,
                     const uint8_t *payload,
                     uint32_t payload_len)
{
    YgExt_SendFramePrio(
        link, YG_CAN_PRIO_NORMAL, flags, dst_node, msg_type, seq, payload, payload_len);
}

void YgExt_SendReply(const ProtocolBusLink *link,
                     const yg_protocol_frame_view_t *req,
                     const uint8_t *payload,
                     uint32_t payload_len)
{
    YgExt_SendFrame(link,
                    YG_PROTOCOL_FLAGS_RESPONSE,
                    req->source_node,
                    req->message_type,
                    req->sequence,
                    payload,
                    payload_len);
}


static bool decode_rx_frame(const CanFrame *rx, yg_protocol_frame_view_t *out_req)
{
    if ((rx->flags & CAN_FRAME_FLAG_EXT_ID) == 0U || rx->dlc < 20U || rx->dlc > 64U)
    {
        return false;
    }
    yg_protocol_can_id_fields_t idf;
    if (yg_protocol_can_id_decode(rx->id, &idf) != YG_PROTOCOL_OK)
    {
        return false;
    }
    if (idf.destination_node != s_node_id && idf.destination_node != YG_PROTOCOL_BROADCAST_NODE_ID)
    {
        return false;
    }
    uint32_t wire_plen = ByteCodec_ReadU32Le(rx->data + 10U);
    if (wire_plen > YG_PROTOCOL_MAX_PAYLOAD_SIZE)
    {
        return false;
    }
    size_t exact_len = YG_PROTOCOL_HEADER_SIZE + (size_t)wire_plen + YG_PROTOCOL_TRAILER_SIZE;
    if (exact_len > rx->dlc || align_can_fd_len(exact_len) != rx->dlc)
    {
        return false;
    }
    for (size_t pi = exact_len; pi < rx->dlc; ++pi)
    {
        if (rx->data[pi] != 0U)
        {
            return false;
        }
    }
    if (yg_protocol_frame_decode(rx->data, exact_len, out_req) != YG_PROTOCOL_OK)
    {
        return false;
    }
    return out_req->destination_node == s_node_id ||
           out_req->destination_node == YG_PROTOCOL_BROADCAST_NODE_ID;
}

PlatformStatus
Protocol_Init(const DriveService *service, const ProtocolBusLink *link, uint8_t node_id)
{
    if (service == NULL || link == NULL || node_id == 0U ||
        node_id == YG_PROTOCOL_BROADCAST_NODE_ID)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    s_node_id = node_id;
    s_cmd_seq = 0U;
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_tx_count = 0U;
    YgLegacy_ResetSession();
    return PLAT_OK;
}

void Protocol_Poll(const DriveService *service, const ProtocolBusLink *link, uint32_t now_ms)
{
    tx_queue_flush(link);
    CanFrame rx;
    uint8_t budget = 8U;
    while (budget-- > 0U && (uint8_t)(YG_TX_QUEUE_CAP - s_tx_count) >= 2U &&
           link->pop_rx(link->bus_index, &rx))
    {
        yg_protocol_frame_view_t req;
        if (!decode_rx_frame(&rx, &req))
        {
            continue;
        }
        if (req.destination_node == YG_PROTOCOL_BROADCAST_NODE_ID)
        {
            YgCyclic_HandleBroadcast(service, &req);
            continue;
        }

        uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE];
        memset(rep, 0, sizeof(rep));
        uint32_t rep_len = 4U;

        if (req.message_type == YG_EXT_MSG_CYCLIC_CONTROL)
        {
            if (YgCyclic_CapsEnabled(service) || CFG_ENABLE_CYCLIC_STREAM)
            {
                rep_len = YgCyclic_HandleControl(service, &req, rep);
                YgExt_SendReply(link, &req, rep, rep_len);
            }
            continue;
        }

        YgLegacyDispatch legacy =
            YgLegacy_TryHandle(service, link, &req, now_ms, rep, &rep_len);
        if (legacy == YG_LEGACY_CONSUMED)
        {
            continue;
        }
        if (legacy == YG_LEGACY_REPLY)
        {
            YgExt_SendReply(link, &req, rep, rep_len);
            continue;
        }

        bool consumed = false;
        bool handled =
            YgExt_HandleV5Message(service, link, &req, now_ms, rep, &rep_len, &consumed);
        if (handled && !consumed)
        {
            YgExt_SendReply(link, &req, rep, rep_len);
        }
    }
    YgCyclic_PollFeedback(service, link);
    tx_queue_flush(link);
}
