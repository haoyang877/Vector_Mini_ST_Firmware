#include "yg_protocol_internal.h"
#include "yg_protocol_can_id.h"
#include "yg_protocol_frame_codec.h"
#include <string.h>

/* 前台协议与低优先级 CAN 接收优先节省 Flash，不占用快环热区。 */
#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

/* 普通通信核心：CAN 入队、帧编解码、设备查询与命令路由。
 * RX 是中断到前台的单生产者队列；TX 只在前台访问。
 * 电机命令归 yg_protocol_motor.c，维护服务归 yg_protocol_service.c，升级归 yg_protocol_boot.c。 */
#define PROCESS_BUDGET 8U
#define RX_INTERRUPT_BUDGET 3U
#define REPLY_PRIORITY 3U

static uint8_t align_can_frame_length(size_t length);
static yg_protocol_result_t
encode_can_frame(const yg_protocol_message_t *message, uint8_t priority, BspCanFrame *frame);
static yg_protocol_result_t
decode_can_frame(const BspCanFrame *frame, uint8_t local_node, yg_protocol_message_t *message);
static bool queue_push(CanQueue *queue, const BspCanFrame *frame);
static yg_protocol_result_t handle_can_request(ProtocolEndpoint *endpoint,
                                               const BspCanFrame *frame);
static yg_protocol_result_t handle_command(ProtocolEndpoint *endpoint, ProtocolExchange *exchange);
static yg_protocol_result_t decode_page_request(const yg_protocol_message_t *message,
                                                PageRequest *request);
static yg_protocol_result_t encode_device_info(const ProtocolInfo *page,
                                               ProtocolResponse *response);
static yg_protocol_result_t handle_info_query(ProtocolEndpoint *endpoint,
                                              ProtocolExchange *exchange);
static yg_protocol_result_t encode_device_caps(const ProtocolCaps *page,
                                               ProtocolResponse *response);
static yg_protocol_result_t handle_caps_query(ProtocolEndpoint *endpoint,
                                              ProtocolExchange *exchange);
static yg_protocol_result_t encode_device_status(const ProtocolDeviceStatus *status,
                                                 ProtocolResponse *response);
static yg_protocol_result_t handle_device_status_query(ProtocolEndpoint *endpoint,
                                                       ProtocolExchange *exchange);

/* 公共内部辅助（非内联，作为全协议层错误返回尾调用以缩减代码体积） */

uint8_t *ProtocolInternal_WriteF32Array(uint8_t *dst, const float *values, unsigned count)
{
    for (unsigned i = 0U; i < count; ++i)
    {
        uint32_t bits;
        memcpy(&bits, &values[i], sizeof(bits));
        YgProtocol_WriteU32Le(dst, bits);
        dst += 4U;
    }
    return dst;
}

yg_protocol_result_t ProtocolInternal_ReplyCode(ProtocolResponse *response, ProtocolCode code)
{
    Protocol_WriteResult(response, code, 0U);
    return YG_PROTOCOL_OK;
}

yg_protocol_result_t
ProtocolInternal_ReplyStatus(ProtocolResponse *response, ProtocolStatus status, uint16_t detail)
{
    Protocol_WriteResult(response, Protocol_StatusToCode(status), detail);
    return YG_PROTOCOL_OK;
}

bool ProtocolInternal_BytesAllZero(const uint8_t *data, size_t count)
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

/* CAN 接收与前台入口 */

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
    /* ISR 仅复制整帧；前台在解码时统一检查格式和 CRC。 */
    return endpoint->ready && frame != NULL && queue_push(&endpoint->rx_queue, frame);
}

void Protocol_RxInterrupt(ProtocolEndpoint *endpoint)
{
    BspCanFrame frame;

    /* 每次最多读取 3 帧，持续输入不能把一次 ISR 拉成无界循环。 */
    for (uint8_t count = 0U; count < RX_INTERRUPT_BUDGET; ++count)
    {
        if (!BspCan_Receive(&frame))
        {
            break;
        }
        /* 中断只复制入队，帧格式、CRC 与命令处理留在前台。 */
        (void)Protocol_QueueReceivedFrame(endpoint, &frame);
    }
}

void Protocol_Process(ProtocolEndpoint *endpoint, uint32_t now_ms)
{
    uint8_t processed = 0U;
    uint8_t sent = 0U;

    if (!endpoint->started)
    {
        return;
    }
    ProtocolBoot_Process(endpoint, &endpoint->tx_queue, now_ms);
    /* 先确认或作废上一条升级回复，再处理本轮请求。 */
    while (processed < PROCESS_BUDGET)
    {
        if (ProtocolMotor_QueuePendingFeedback(endpoint) != YG_PROTOCOL_OK)
        {
            break;
        }
        /* 先留出回复及反馈空间；拥塞时保留 RX，不重新执行业务。 */
        if (PROTOCOL_QUEUE_CAPACITY - queue_count(&endpoint->tx_queue) < 2U ||
            !queue_pop(&endpoint->rx_queue, &endpoint->rx_frame))
        {
            break;
        }
        size_t previous_head = endpoint->tx_queue.head;
        yg_protocol_result_t result = handle_can_request(endpoint, &endpoint->rx_frame);
        ProtocolBoot_TrackReply(endpoint, &endpoint->tx_queue, previous_head, result, now_ms);
        if (result == YG_PROTOCOL_QUEUE_FULL ||
            ProtocolMotor_QueuePendingFeedback(endpoint) != YG_PROTOCOL_OK)
        {
            break;
        }
        ++processed;
    }
    /* 最后提交排好的回复；硬件忙时留到下一轮。 */
    while (sent < PROCESS_BUDGET &&
           ProtocolBoot_SendNext(endpoint, &endpoint->tx_queue) == YG_PROTOCOL_OK)
    {
        ++sent;
    }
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

/* 帧校验、编码与唯一命令分发 */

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

static yg_protocol_result_t
encode_can_frame(const yg_protocol_message_t *message, uint8_t priority, BspCanFrame *frame)
{
    yg_protocol_can_id_fields_t fields = {.priority = priority,
                                          .source_node = message->source_node,
                                          .destination_node = message->destination_node};
    uint32_t identifier;
    size_t length;
    if (message->source_node == YG_PROTOCOL_BROADCAST_NODE_ID || priority > 7U)
    {
        return YG_PROTOCOL_INVALID_CAN_FRAME;
    }
    yg_protocol_result_t result = yg_protocol_can_id_encode(&fields, &identifier);
    if (result != YG_PROTOCOL_OK)
    {
        return result;
    }
    result = yg_protocol_frame_encode(message, frame->data, sizeof(frame->data), &length);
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
        align_can_frame_length(frame->length) != frame->length ||
        yg_protocol_can_id_decode(frame->identifier, &fields) != YG_PROTOCOL_OK ||
        fields.source_node == YG_PROTOCOL_BROADCAST_NODE_ID)
    {
        return YG_PROTOCOL_INVALID_CAN_FRAME;
    }
    /* 先限制不可信长度再求和；codec 随后检查完整头部和双 CRC。 */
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
    if (!ProtocolInternal_BytesAllZero(frame->data + length, frame->length - length))
    {
        return YG_PROTOCOL_INVALID_PADDING;
    }
    *message = candidate;
    return YG_PROTOCOL_OK;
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

static yg_protocol_result_t handle_can_request(ProtocolEndpoint *endpoint, const BspCanFrame *frame)
{
    ProtocolExchange *exchange = &endpoint->exchange;
    memset(exchange, 0, sizeof(*exchange));
    yg_protocol_result_t result = decode_can_frame(frame, endpoint->node_id, &exchange->request);
    if (result != YG_PROTOCOL_OK)
    {
        return result;
    }
    /* APP 只处理单帧，分片属于独立 Loader。 */
    if ((exchange->request.flags & YG_PROTOCOL_FLAGS_FRAGMENT_MASK) != 0U)
    {
        return YG_PROTOCOL_INVALID_LENGTH;
    }
    result = handle_command(endpoint, exchange);
    if (result != YG_PROTOCOL_OK)
    {
        return result;
    }
    const yg_protocol_message_t response = {
        .version = exchange->request.version,
        .flags = YG_PROTOCOL_FLAGS_RESPONSE,
        .source_node = endpoint->node_id,
        .destination_node = exchange->request.source_node,
        .message_type = exchange->request.message_type,
        .sequence = exchange->request.sequence,
        .payload_length = exchange->reply.length,
        .payload = exchange->reply.data,
    };
    return Protocol_QueueMessage(endpoint, &response, REPLY_PRIORITY);
}

void Protocol_RecordCommand(ProtocolEndpoint *endpoint,
                            const yg_protocol_message_t *request,
                            const ProtocolCommandArgs *args)
{
    endpoint->command.type = request->message_type;
    endpoint->command.sequence = request->sequence;
    endpoint->command.source_node = request->source_node;
    endpoint->command.destination_node = request->destination_node;
    endpoint->command.flags = request->flags;
    if (args != NULL)
    {
        endpoint->command.args = *args;
    }
    else
    {
        volatile uint8_t *dst = (volatile uint8_t *)&endpoint->command.args;
        for (size_t i = 0U; i < sizeof(endpoint->command.args); ++i)
        {
            dst[i] = 0U;
        }
    }
}

/* 保持独立栈帧并通过直接 switch 分发，使 ARMCC 静态调用图完整可见且省去路由表常量。 */
static __attribute__((noinline)) yg_protocol_result_t handle_command(ProtocolEndpoint *endpoint,
                                                                     ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    if (!YgProtocol_IsAckUnicastRequest(request))
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    switch (request->message_type)
    {
    case PROTOCOL_GET_INFO:
        return handle_info_query(endpoint, exchange);
    case PROTOCOL_GET_CAPS:
        return handle_caps_query(endpoint, exchange);
    case PROTOCOL_GET_DEVICE_STATUS:
        return handle_device_status_query(endpoint, exchange);
    case PROTOCOL_HARDWARE_CHECK:
        return ProtocolService_HandleHardwareCheck(endpoint, exchange);
    case PROTOCOL_BOOT_ENTER:
    case PROTOCOL_BOOT_CONFIRM:
        return ProtocolBoot_HandleCommand(endpoint, exchange);
    case PROTOCOL_OUTPUT_FEEDBACK:
        return ProtocolMotor_HandleOutputFeedback(endpoint, exchange);
    case PROTOCOL_GET_MOTOR_STATE:
        return ProtocolMotor_HandleStatusQuery(endpoint, exchange);
    case PROTOCOL_ENABLE:
    case PROTOCOL_CLEAR_FAULT:
    case PROTOCOL_STOP:
        return ProtocolMotor_HandleState(endpoint, exchange);
    case PROTOCOL_CONTROL:
        return ProtocolMotor_HandleTarget(endpoint, exchange);
    case PROTOCOL_RENEW_MOTION:
        return ProtocolMotor_HandleRenewMotion(endpoint, exchange);
    case PROTOCOL_START:
        return ProtocolMotor_HandleStart(endpoint, exchange);
    case PROTOCOL_READ_SAVED_PARAMETER:
    case PROTOCOL_RESTORE_CONTROL_DEFAULTS:
    case PROTOCOL_READ_PARAMETER:
    case PROTOCOL_WRITE_PARAMETER:
    case PROTOCOL_SAVE_PARAMETER:
        return ProtocolService_HandleParameter(endpoint, exchange);
    case PROTOCOL_READ_SAVED_CALIBRATION:
    case PROTOCOL_READ_HALL_RAW:
        return ProtocolService_HandleCalibrationReadback(endpoint, exchange);
    case PROTOCOL_READ_MOTOR_CONFIGURATION:
    case PROTOCOL_PREPARE_MOTOR_CONFIGURATION:
    case PROTOCOL_COMMIT_MOTOR_CONFIGURATION:
    case PROTOCOL_ACTIVATE_MOTOR_CONFIGURATION:
        return ProtocolService_HandleConfiguration(endpoint, exchange);
    case PROTOCOL_START_JOB:
    case PROTOCOL_GET_JOB_STATUS:
    case PROTOCOL_CANCEL_JOB:
        return ProtocolMotor_HandleJob(endpoint, exchange);
    default:
        return YG_PROTOCOL_ROUTE_NOT_FOUND;
    }
}

/* 设备信息、能力与状态查询 */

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

static yg_protocol_result_t decode_page_request(const yg_protocol_message_t *message,
                                                PageRequest *request)
{
    if (message->payload_length != PROTOCOL_PAGE_REQUEST_SIZE)
    {
        return YG_PROTOCOL_INVALID_LENGTH;
    }
    const uint8_t *payload = message->payload;
    if (YgProtocol_ReadU16Le(payload + 10U) != 0U)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    request->session_id = YgProtocol_ReadU32Le(payload);
    request->request_id = YgProtocol_ReadU32Le(payload + 4U);
    request->page = YgProtocol_ReadU16Le(payload + 8U);
    return YG_PROTOCOL_OK;
}

static yg_protocol_result_t encode_device_info(const ProtocolInfo *page, ProtocolResponse *response)
{
    if (page == NULL || response == NULL)
    {
        return YG_PROTOCOL_INVALID_ARGUMENT;
    }
    ProtocolWriter w;
    ProtocolWriter_BeginRaw(&w, response);
    ProtocolWriter_PutBytes(&w, page->uid, sizeof(page->uid));
    ProtocolWriter_U32(&w, page->product_id);
    ProtocolWriter_U16(&w, page->hardware_revision);
    ProtocolWriter_U16(&w, page->boot_api);
    ProtocolWriter_U32(&w, page->application_version);
    ProtocolWriter_U32(&w, page->boot_version);
    ProtocolWriter_U32(&w, page->boot_id);
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

static yg_protocol_result_t handle_info_query(ProtocolEndpoint *endpoint,
                                              ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    PageRequest page;
    if (decode_page_request(request, &page) != YG_PROTOCOL_OK || page.page > 2U)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    Protocol_RecordCommand(endpoint, request, NULL);
    endpoint->command.args.page = page;
    if (!endpoint->device.device_description_available)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BUSY);
    }
    if (page.page != 0U)
    {
        memcpy(response->data, endpoint->device.maintenance_pages[page.page - 1U], 32U);
        response->length = 32U;
        return YG_PROTOCOL_OK;
    }
    return encode_device_info(&endpoint->device.info, response);
}

static yg_protocol_result_t encode_device_caps(const ProtocolCaps *page, ProtocolResponse *response)
{
    if (page == NULL || response == NULL)
    {
        return YG_PROTOCOL_INVALID_ARGUMENT;
    }
    ProtocolWriter w;
    ProtocolWriter_BeginRaw(&w, response);
    ProtocolWriter_U32(&w, page->features);
    ProtocolWriter_U16(&w, page->supported_modes);
    ProtocolWriter_U16(&w, page->max_full_frame);
    ProtocolWriter_U16(&w, page->max_block_data);
    ProtocolWriter_U16(&w, page->write_alignment);
    ProtocolWriter_U16(&w, page->default_watchdog_ms);
    ProtocolWriter_U16(&w, page->max_watchdog_ms);
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

static yg_protocol_result_t handle_caps_query(ProtocolEndpoint *endpoint,
                                              ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    PageRequest page;
    if (decode_page_request(request, &page) != YG_PROTOCOL_OK || page.page != 0U)
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    Protocol_RecordCommand(endpoint, request, NULL);
    endpoint->command.args.page = page;
    if (!endpoint->device.device_description_available)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BUSY);
    }
    return encode_device_caps(&endpoint->device.capabilities, response);
}

static yg_protocol_result_t encode_device_status(const ProtocolDeviceStatus *status,
                                                 ProtocolResponse *response)
{
    if ((status->role != PROTOCOL_DEVICE_ROLE_APP && status->role != PROTOCOL_DEVICE_ROLE_LOADER) ||
        status->boot_state > PROTOCOL_BOOT_STATE_LOADER ||
        (status->role == PROTOCOL_DEVICE_ROLE_APP &&
         status->boot_state == PROTOCOL_BOOT_STATE_LOADER) ||
        (status->role == PROTOCOL_DEVICE_ROLE_LOADER &&
         status->boot_state != PROTOCOL_BOOT_STATE_LOADER) ||
        (status->epoch_valid &&
         (status->boot_epoch == 0U || status->boot_state == PROTOCOL_BOOT_STATE_UNAVAILABLE)) ||
        (!status->epoch_valid &&
         (status->boot_epoch != 0U || (status->role == PROTOCOL_DEVICE_ROLE_APP &&
                                       status->boot_state != PROTOCOL_BOOT_STATE_UNAVAILABLE))))
    {
        return YG_PROTOCOL_INVALID_FIELD;
    }
    ProtocolWriter w;
    ProtocolWriter_BeginResult(
        &w, response, status->epoch_valid ? PROTOCOL_RESULT_OK : PROTOCOL_RESULT_BUSY, 0U);
    ProtocolWriter_U8(&w, status->role);
    ProtocolWriter_U8(&w, status->boot_state);
    ProtocolWriter_U16(&w, status->epoch_valid ? 1U : 0U);
    ProtocolWriter_U32(&w, (uint32_t)status->boot_epoch);
    ProtocolWriter_U32(&w, (uint32_t)(status->boot_epoch >> 32U));
    ProtocolWriter_End(&w);
    return YG_PROTOCOL_OK;
}

static yg_protocol_result_t handle_device_status_query(ProtocolEndpoint *endpoint,
                                                       ProtocolExchange *exchange)
{
    const yg_protocol_message_t *request = &exchange->request;
    ProtocolResponse *response = &exchange->reply;
    if (request->payload_length != 0U)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_BAD_LENGTH);
    }
    Protocol_RecordCommand(endpoint, request, NULL);
    if (encode_device_status(&endpoint->device_status, response) != YG_PROTOCOL_OK)
    {
        return ProtocolInternal_ReplyCode(response, PROTOCOL_RESULT_FAILED);
    }
    return YG_PROTOCOL_OK;
}
