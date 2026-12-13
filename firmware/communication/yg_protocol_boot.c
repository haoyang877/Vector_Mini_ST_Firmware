#include "yg_protocol.h"
#include <string.h>

#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

/* Loader 通信：命令、READY 票据、超时和物理发送确认集中于此。 */
#define BOOT_TX_TIMEOUT_MS 100U

static yg_protocol_result_t encode_loader_reply(const BootEntryReply *reply,
                                                ProtocolResponse *response);
static void discard_queued_boot_reply(ProtocolEndpoint *endpoint, CanQueue *queue);
static void finish_boot_reply(ProtocolEndpoint *endpoint, bool success);
static bool is_boot_ready_frame(ProtocolEndpoint *endpoint, const BspCanFrame *frame);

/* Loader 命令与回复 */

static yg_protocol_result_t encode_loader_reply(const BootEntryReply *reply,
                                                ProtocolResponse *response)
{
    ProtocolCode result;
    uint16_t detail = 0U;
    if (reply == NULL || response == NULL)
    {
        return YG_PROTOCOL_INVALID_ARGUMENT;
    }
    if ((reply->result == BOOT_ENTRY_READY && reply->ack_ticket == 0U) ||
        (reply->result != BOOT_ENTRY_READY && reply->ack_ticket != 0U))
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    switch (reply->result)
    {
    case BOOT_ENTRY_UNAVAILABLE:
        result = PROTOCOL_RESULT_UNSUPPORTED;
        break;
    case BOOT_ENTRY_PENDING:
        result = PROTOCOL_RESULT_ACCEPTED;
        detail = 1U;
        break;
    case BOOT_ENTRY_READY:
        result = PROTOCOL_RESULT_ACCEPTED;
        break;
    case BOOT_ENTRY_DENIED:
        result = PROTOCOL_RESULT_DENIED;
        break;
    case BOOT_ENTRY_FAILED:
        result = PROTOCOL_RESULT_FAILED;
        break;
    default:
        return YG_PROTOCOL_INVALID_FIELD;
    }
    Protocol_WriteResult(response, result, detail);
    return YG_PROTOCOL_OK;
}

yg_protocol_result_t ProtocolBoot_HandleCommand(ProtocolEndpoint *endpoint,
                                                ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    uint32_t confirm_version = 0U;
    uint32_t confirm_crc = 0U;
    uint64_t boot_epoch = 0U;
    ProtocolCode code = PROTOCOL_RESULT_OK;
    if (request->source_node != PROTOCOL_MASTER_ID)
    {
        code = PROTOCOL_RESULT_FORBIDDEN;
    }
    else if (request->payload_length != PROTOCOL_BOOT_REQUEST_SIZE)
    {
        code = PROTOCOL_RESULT_BAD_LENGTH;
    }
    else if (request->payload == NULL)
    {
        code = PROTOCOL_RESULT_BAD_FIELD;
    }
    else if (request->message_type == PROTOCOL_BOOT_CONFIRM)
    {
        confirm_version = YgProtocol_ReadU32Le(request->payload);
        confirm_crc = YgProtocol_ReadU32Le(request->payload + 4U);
    }
    else
    {
        boot_epoch = YgProtocol_ReadU64Le(request->payload);
        if (boot_epoch == 0U)
        {
            code = PROTOCOL_RESULT_BAD_FIELD;
        }
    }
    if (code == PROTOCOL_RESULT_OK)
    {
        Protocol_RecordCommand(endpoint, request, NULL);
        if (request->message_type == PROTOCOL_BOOT_CONFIRM)
        {
            endpoint->command.args.confirm.version = confirm_version;
            endpoint->command.args.confirm.image_crc32 = confirm_crc;
        }
        else
        {
            endpoint->command.args.boot_epoch = boot_epoch;
        }
    }
    if (endpoint->loader.request == NULL)
    {
        return YG_PROTOCOL_ROUTE_NOT_FOUND;
    }
    if (code != PROTOCOL_RESULT_OK)
    {
        Protocol_WriteResult(response, code, 0U);
        return YG_PROTOCOL_OK;
    }
    if (request->message_type == PROTOCOL_BOOT_CONFIRM)
    {
        code = PROTOCOL_RESULT_UNSUPPORTED;
        if (endpoint->loader.confirm != NULL)
        {
            bool confirmed =
                endpoint->loader.confirm(endpoint->loader.context, confirm_version, confirm_crc);
            code = confirmed ? PROTOCOL_RESULT_OK : PROTOCOL_RESULT_DENIED;
        }
        Protocol_WriteResult(response, code, 0U);
        return YG_PROTOCOL_OK;
    }
    if (endpoint->boot.ticket != 0U)
    {
        /* 一次只发送一个带票据的READY；重发不能替换原票据或续长其截止。 */
        Protocol_WriteResult(response, PROTOCOL_RESULT_BUSY, 0U);
        return YG_PROTOCOL_OK;
    }
    if (endpoint->loader.tx_complete == NULL)
    {
        Protocol_WriteResult(response, PROTOCOL_RESULT_UNSUPPORTED, 0U);
        return YG_PROTOCOL_OK;
    }
    const BootEntryRequest command = {.boot_epoch = boot_epoch,
                                      .source_node = request->source_node,
                                      .sequence = request->sequence};
    BootEntryReply reply = {.result = BOOT_ENTRY_FAILED};
    endpoint->loader.request(endpoint->loader.context, &command, &reply);
    if (encode_loader_reply(&reply, response) != YG_PROTOCOL_OK)
    {
        if (reply.ack_ticket != 0U)
        {
            endpoint->loader.tx_complete(endpoint->loader.context, reply.ack_ticket, false);
        }
        Protocol_WriteResult(response, PROTOCOL_RESULT_FAILED, 0U);
        return YG_PROTOCOL_OK;
    }
    if (reply.result == BOOT_ENTRY_READY)
    {
        endpoint->boot.ticket = reply.ack_ticket;
        endpoint->boot.node_id = request->destination_node;
        endpoint->boot.reply_sequence = request->sequence;
        endpoint->boot.reply_destination = request->source_node;
    }
    return YG_PROTOCOL_OK;
}

/* 发送关联、超时与确认 */

static void finish_boot_reply(ProtocolEndpoint *endpoint, bool success)
{
    uint64_t ticket = endpoint->boot.ticket;
    endpoint->boot.tx_state = BOOT_TX_IDLE;
    endpoint->boot.ticket = 0U;
    endpoint->loader.tx_complete(endpoint->loader.context, ticket, success);
}

static bool is_boot_ready_frame(ProtocolEndpoint *endpoint, const BspCanFrame *frame)
{
    /* TX 只接收已编码的帧；核对槽位中的请求身份，不再次解码或计算 CRC。 */
    return frame->length == 24U && frame->data[3] == YG_PROTOCOL_FLAGS_RESPONSE &&
           frame->data[4] == endpoint->boot.node_id &&
           frame->data[5] == endpoint->boot.reply_destination &&
           YgProtocol_ReadU16Le(frame->data + 6U) == PROTOCOL_BOOT_ENTER &&
           YgProtocol_ReadU16Le(frame->data + 8U) == endpoint->boot.reply_sequence &&
           YgProtocol_ReadU32Le(frame->data + 10U) == PROTOCOL_BOOT_REPLY_SIZE &&
           YgProtocol_ReadU32Le(frame->data + 16U) == PROTOCOL_RESULT_ACCEPTED;
}

static void discard_queued_boot_reply(ProtocolEndpoint *endpoint, CanQueue *queue)
{
    size_t slot = queue->tail;
    for (size_t i = 0U; i < queue_count(queue); ++i)
    {
        if (slot == endpoint->boot.tx_slot)
        {
            if (!is_boot_ready_frame(endpoint, &queue->storage[slot]))
            {
                return;
            }
            const size_t last = (queue->head + queue->capacity - 1U) % queue->capacity;
            /* 只有一条带票据回复；按当前队列容量有界移动，保持其余帧顺序。 */
            while (slot != last)
            {
                size_t next = (slot + 1U) % queue->capacity;
                queue->storage[slot] = queue->storage[next];
                slot = next;
            }
            queue->head = last;
            --queue->produced;
            return;
        }
        slot = (slot + 1U) % queue->capacity;
    }
}

void ProtocolBoot_TrackReply(ProtocolEndpoint *endpoint,
                             const CanQueue *queue,
                             size_t previous_head,
                             yg_protocol_result_t result,
                             uint32_t now_ms)
{
    if (endpoint->boot.tx_state != BOOT_TX_IDLE || endpoint->boot.ticket == 0U)
    {
        return;
    }
    if (result != YG_PROTOCOL_OK || queue->head == previous_head)
    {
        finish_boot_reply(endpoint, false);
        return;
    }
    endpoint->boot.tx_slot = previous_head;
    endpoint->boot.ready_ms = now_ms;
    endpoint->boot.tx_state = BOOT_TX_QUEUED;
}

void ProtocolBoot_Process(ProtocolEndpoint *endpoint, CanQueue *queue, uint32_t now_ms)
{
    if (endpoint->boot.tx_state == BOOT_TX_PENDING)
    {
        if ((uint32_t)(now_ms - endpoint->boot.ready_ms) >= BOOT_TX_TIMEOUT_MS)
        {
            finish_boot_reply(endpoint, false);
        }
        else if (!BspCan_IsTransmitBusy())
        {
            /* 先确认发送槽空闲，再读本帧终态，避免帧恰在两次读取之间完成。 */
            finish_boot_reply(endpoint, BspCan_IsTransmitComplete());
        }
    }
    if (endpoint->boot.tx_state == BOOT_TX_QUEUED &&
        (uint32_t)(now_ms - endpoint->boot.ready_ms) >= BOOT_TX_TIMEOUT_MS)
    {
        discard_queued_boot_reply(endpoint, queue);
        finish_boot_reply(endpoint, false);
    }
}

yg_protocol_result_t ProtocolBoot_SendNext(ProtocolEndpoint *endpoint, CanQueue *queue)
{
    /* 交接回复确认前不提交其它帧，硬件完成位只对应本次回复。 */
    if (endpoint->boot.tx_state == BOOT_TX_PENDING)
    {
        return YG_PROTOCOL_TRANSPORT_BUSY;
    }
    bool boot_reply =
        endpoint->boot.tx_state == BOOT_TX_QUEUED && queue->tail == endpoint->boot.tx_slot;
    if (queue->produced == queue->consumed)
    {
        if (boot_reply)
        {
            finish_boot_reply(endpoint, false);
        }
        return YG_PROTOCOL_QUEUE_EMPTY;
    }
    BspSystem_MemoryBarrier();
    const BspCanFrame *frame = &queue->storage[queue->tail];
    /* 只核对带票据的那一帧；普通回复已经在入队前编码完成。 */
    if (boot_reply && !is_boot_ready_frame(endpoint, frame))
    {
        (void)queue_drop(queue);
        finish_boot_reply(endpoint, false);
        return YG_PROTOCOL_INVALID_CAN_FRAME;
    }
    if (!BspCan_TrySend(frame))
    {
        return YG_PROTOCOL_TRANSPORT_BUSY;
    }
    (void)queue_drop(queue);
    if (boot_reply)
    {
        endpoint->boot.tx_state = BOOT_TX_PENDING;
    }
    return YG_PROTOCOL_OK;
}
