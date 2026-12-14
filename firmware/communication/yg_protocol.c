#include "yg_protocol.h"
#include "yg_protocol_can_id.h"
#include "yg_protocol_frame_codec.h"
#include <string.h>

/* 前台协议核心：CAN 帧收发、CRC/长度校验、设备信息查询与统一应用命令路由。 */
#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

#define PROCESS_BUDGET 8U
#define RX_INTERRUPT_BUDGET 3U
#define REPLY_PRIORITY 3U

static bool bytes_all_zero(const uint8_t *data, size_t count)
{
    for (size_t i = 0U; i < count; ++i)
    {
        if (data[i] != 0U)
        {
            return false;
        }
    }
    return true;
}

static uint8_t align_can_frame_length(size_t length)
{
    static const uint8_t s_lengths[] = {20U, 24U, 32U, 48U, 64U};
    for (size_t i = 0U; i < sizeof(s_lengths); ++i)
    {
        if (length <= s_lengths[i])
        {
            return s_lengths[i];
        }
    }
    return 0U;
}

static bool queue_push(CanQueue *queue, const BspCanFrame *frame)
{
    if (queue_count(queue) >= queue->capacity)
    {
        ++queue->dropped;
        return false;
    }
    BspSystem_MemoryBarrier();
    queue->storage[queue->head] = *frame;
    queue->head = (queue->head + 1U) % queue->capacity;
    BspSystem_MemoryBarrier();
    ++queue->produced;
    return true;
}

bool Protocol_Init(ProtocolEndpoint *endpoint, uint8_t node_id)
{
    if (endpoint == NULL || endpoint->ready || endpoint->started ||
        node_id == YG_PROTOCOL_BROADCAST_NODE_ID)
    {
        return false;
    }
    endpoint->rx_queue =
        (CanQueue){.storage = endpoint->rx_storage, .capacity = PROTOCOL_QUEUE_CAPACITY};
    endpoint->tx_queue =
        (CanQueue){.storage = endpoint->tx_storage, .capacity = PROTOCOL_QUEUE_CAPACITY};
    endpoint->node_id = node_id;
    endpoint->ready = true;
    return true;
}

bool Protocol_IsReady(ProtocolEndpoint *endpoint)
{
    return endpoint->ready;
}

bool Protocol_Start(ProtocolEndpoint *endpoint)
{
    if (!endpoint->ready)
    {
        return false;
    }
    if (!endpoint->started)
    {
        BspCan_Start();
        endpoint->started = true;
    }
    return true;
}

bool Protocol_QueueReceivedFrame(ProtocolEndpoint *endpoint, const BspCanFrame *frame)
{
    return endpoint->ready && frame != NULL && queue_push(&endpoint->rx_queue, frame);
}

void Protocol_RxInterrupt(ProtocolEndpoint *endpoint)
{
    BspCanFrame frame;
    for (uint8_t count = 0U; count < RX_INTERRUPT_BUDGET; ++count)
    {
        if (!BspCan_Receive(&frame))
        {
            break;
        }
        (void)Protocol_QueueReceivedFrame(endpoint, &frame);
    }
}

bool Protocol_SetInfo(ProtocolEndpoint *endpoint,
                      const ProtocolInfo *info,
                      const ProtocolCaps *capabilities)
{
    if ((info == NULL) != (capabilities == NULL))
    {
        return false;
    }
    endpoint->device.info = info != NULL ? *info : (ProtocolInfo){0};
    endpoint->device.capabilities = capabilities != NULL ? *capabilities : (ProtocolCaps){0};
    endpoint->device.device_description_available = info != NULL;
    return true;
}

bool Protocol_SetInfoPage(ProtocolEndpoint *endpoint, uint16_t page, const uint8_t payload[32])
{
    if (payload == NULL || page < 1U || page > 2U)
    {
        return false;
    }
    memcpy(endpoint->device.maintenance_pages[page - 1U], payload, 32U);
    return true;
}

static yg_protocol_result_t
encode_can_frame(const yg_protocol_message_t *message, uint8_t priority, BspCanFrame *frame)
{
    yg_protocol_can_id_fields_t fields = {.priority = priority,
                                          .source_node = message->source_node,
                                          .destination_node = message->destination_node};
    uint32_t identifier;
    size_t length;
    yg_protocol_result_t result = message->source_node == YG_PROTOCOL_BROADCAST_NODE_ID
                                      ? YG_PROTOCOL_INVALID_CAN_FRAME
                                      : yg_protocol_can_id_encode(&fields, &identifier);
    if (result == YG_PROTOCOL_OK)
    {
        result = yg_protocol_frame_encode(message, frame->data, sizeof(frame->data), &length);
    }
    if (result != YG_PROTOCOL_OK)
    {
        return result;
    }
    memset(frame->data + length, 0, sizeof(frame->data) - length);
    frame->identifier = identifier;
    frame->length = align_can_frame_length(length);
    frame->extended = true;
    frame->remote = false;
    frame->fd = true;
    frame->bitrate_switch = true;
    return YG_PROTOCOL_OK;
}

static yg_protocol_result_t
decode_can_frame(const BspCanFrame *frame, uint8_t local_node, yg_protocol_message_t *message)
{
    yg_protocol_message_t candidate;
    yg_protocol_can_id_fields_t fields;
    if (!frame->extended || frame->remote || !frame->fd || !frame->bitrate_switch ||
        frame->length < 20U || frame->length > 64U ||
        yg_protocol_can_id_decode(frame->identifier, &fields) != YG_PROTOCOL_OK ||
        fields.source_node == YG_PROTOCOL_BROADCAST_NODE_ID)
    {
        return YG_PROTOCOL_INVALID_CAN_FRAME;
    }
    uint32_t payload_length = YgProtocol_ReadU32Le(frame->data + 10U);
    if (payload_length > YG_PROTOCOL_MAX_PAYLOAD_SIZE)
    {
        return YG_PROTOCOL_INVALID_LENGTH;
    }
    size_t length = YG_PROTOCOL_HEADER_SIZE + payload_length + YG_PROTOCOL_TRAILER_SIZE;
    if (align_can_frame_length(length) != frame->length)
    {
        return YG_PROTOCOL_INVALID_LENGTH;
    }
    yg_protocol_result_t result = yg_protocol_frame_decode(frame->data, length, &candidate);
    if (result != YG_PROTOCOL_OK)
    {
        return result;
    }
    if (candidate.source_node != fields.source_node ||
        candidate.destination_node != fields.destination_node ||
        (candidate.destination_node != local_node &&
         candidate.destination_node != YG_PROTOCOL_BROADCAST_NODE_ID))
    {
        return YG_PROTOCOL_INVALID_NODE_ID;
    }
    if (!bytes_all_zero(frame->data + length, frame->length - length))
    {
        return YG_PROTOCOL_INVALID_PADDING;
    }
    *message = candidate;
    return YG_PROTOCOL_OK;
}

yg_protocol_result_t Protocol_QueueMessage(ProtocolEndpoint *endpoint,
                                           const yg_protocol_message_t *message,
                                           uint8_t priority)
{
    if (message == NULL || message->source_node != endpoint->node_id)
    {
        return YG_PROTOCOL_INVALID_NODE_ID;
    }
    yg_protocol_result_t result = encode_can_frame(message, priority, &endpoint->tx_frame);
    if (result != YG_PROTOCOL_OK)
    {
        return result;
    }
    return queue_push(&endpoint->tx_queue, &endpoint->tx_frame) ? YG_PROTOCOL_OK
                                                                : YG_PROTOCOL_QUEUE_FULL;
}

static yg_protocol_result_t handle_device_query(ProtocolEndpoint *endpoint,
                                                ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *reply = &exchange->reply;
    ProtocolWriter writer;
    if (request->message_type == PROTOCOL_GET_DEVICE_STATUS)
    {
        if (request->payload_length != 0U)
        {
            Protocol_WriteResult(reply, PROTOCOL_RESULT_BAD_LENGTH, 0U);
            return YG_PROTOCOL_OK;
        }
        const ProtocolDeviceStatus *device_status = &endpoint->device_status;
        ProtocolWriter_BeginResult(&writer,
                                   reply,
                                   device_status->epoch_valid ? PROTOCOL_RESULT_OK
                                                              : PROTOCOL_RESULT_BUSY,
                                   0U);
        ProtocolWriter_U8(&writer, device_status->role);
        ProtocolWriter_U8(&writer, device_status->boot_state);
        ProtocolWriter_U16(&writer, device_status->epoch_valid ? 1U : 0U);
        ProtocolWriter_U32(&writer, (uint32_t)device_status->boot_epoch);
        ProtocolWriter_U32(&writer, (uint32_t)(device_status->boot_epoch >> 32U));
        ProtocolWriter_End(&writer);
        return YG_PROTOCOL_OK;
    }
    if (request->payload_length != PROTOCOL_PAGE_REQUEST_SIZE ||
        YgProtocol_ReadU16Le(request->payload + 10U) != 0U)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    uint16_t page = YgProtocol_ReadU16Le(request->payload + 8U);
    if (request->message_type == PROTOCOL_GET_CAPS ? page != 0U : page > 2U)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    if (!endpoint->device.device_description_available)
    {
        Protocol_WriteResult(reply, PROTOCOL_RESULT_BUSY, 0U);
        return YG_PROTOCOL_OK;
    }
    if (request->message_type == PROTOCOL_GET_INFO)
    {
        if (page != 0U)
        {
            memcpy(reply->data, endpoint->device.maintenance_pages[page - 1U], 32U);
            reply->length = 32U;
            return YG_PROTOCOL_OK;
        }
        typedef char info_wire_ok[sizeof(ProtocolInfo) == 32U ? 1 : -1];
        (void)sizeof(info_wire_ok);
        memcpy(reply->data, &endpoint->device.info, sizeof(ProtocolInfo));
        reply->length = sizeof(ProtocolInfo);
        return YG_PROTOCOL_OK;
    }
    typedef char caps_wire_ok[sizeof(ProtocolCaps) == 16U ? 1 : -1];
    (void)sizeof(caps_wire_ok);
    memcpy(reply->data, &endpoint->device.capabilities, sizeof(ProtocolCaps));
    reply->length = sizeof(ProtocolCaps);
    return YG_PROTOCOL_OK;
}

static yg_protocol_result_t handle_can_request(ProtocolEndpoint *endpoint, const BspCanFrame *frame)
{
    ProtocolExchange *exchange = &endpoint->exchange;
    memset(exchange, 0, sizeof(*exchange));
    yg_protocol_result_t result = decode_can_frame(frame, endpoint->node_id, &exchange->request);
    if (result != YG_PROTOCOL_OK)
    {
        return result;
    }
    if ((exchange->request.flags & YG_PROTOCOL_FLAGS_FRAGMENT_MASK) != 0U ||
        !YgProtocol_IsAckUnicastRequest(&exchange->request))
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    uint16_t type = exchange->request.message_type;
    if (type == PROTOCOL_GET_INFO || type == PROTOCOL_GET_CAPS ||
        type == PROTOCOL_GET_DEVICE_STATUS)
    {
        result = handle_device_query(endpoint, exchange);
    }
    else if (type == PROTOCOL_BOOT_ENTER || type == PROTOCOL_BOOT_CONFIRM)
    {
        result = ProtocolBoot_HandleCommand(endpoint, exchange);
    }
    else if (endpoint->app_handler != NULL)
    {
        result = endpoint->app_handler(endpoint->app_context, &exchange->request, &exchange->reply);
    }
    else
    {
        result = YG_PROTOCOL_ROUTE_NOT_FOUND;
    }
    if (result != YG_PROTOCOL_OK)
    {
        return result;
    }
    const yg_protocol_message_t response = {
        .version = exchange->request.version,
        .flags = YG_PROTOCOL_FLAGS_RESPONSE,
        .source_node = endpoint->node_id,
        .destination_node = exchange->request.source_node,
        .message_type = type,
        .sequence = exchange->request.sequence,
        .payload_length = exchange->reply.length,
        .payload = exchange->reply.data,
    };
    return Protocol_QueueMessage(endpoint, &response, REPLY_PRIORITY);
}

void Protocol_Process(ProtocolEndpoint *endpoint, uint32_t now_ms)
{
    if (!endpoint->started)
    {
        return;
    }
    ProtocolBoot_Process(endpoint, &endpoint->tx_queue, now_ms);
    for (uint8_t processed = 0U; processed < PROCESS_BUDGET; ++processed)
    {
        if (queue_count(&endpoint->tx_queue) >= PROTOCOL_QUEUE_CAPACITY ||
            !queue_pop(&endpoint->rx_queue, &endpoint->rx_frame))
        {
            break;
        }
        size_t previous_head = endpoint->tx_queue.head;
        yg_protocol_result_t result = handle_can_request(endpoint, &endpoint->rx_frame);
        ProtocolBoot_TrackReply(endpoint, &endpoint->tx_queue, previous_head, result, now_ms);
        if (result == YG_PROTOCOL_QUEUE_FULL)
        {
            break;
        }
    }
    for (uint8_t sent = 0U; sent < PROCESS_BUDGET &&
                            ProtocolBoot_SendNext(endpoint, &endpoint->tx_queue) == YG_PROTOCOL_OK;
         ++sent)
    {
    }
}
