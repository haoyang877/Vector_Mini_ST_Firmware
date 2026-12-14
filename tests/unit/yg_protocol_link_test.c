#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "bsp_can.h"
#include "bsp_system.h"
#include "yg_protocol.h"

/* 同一进程复用独立测试场景；验证精简链路收发、队列背压、拒绝帧与 Loader 交接。 */
#include "../../firmware/communication/yg_protocol.c"
#include "../../firmware/communication/yg_protocol_boot.c"
#include "protocol_test_bindings.h"

static bool fresh_link(uint8_t node)
{
    return test_reset_protocol(node);
}

static BspCanFrame sent_frame;
static bool sent;
static uint32_t irq_mask;
static unsigned critical_entries;
static unsigned app_calls;
static bool tx_blocked;
static BspCanFrame injected_frame;
static bool inject_on_unlock;
static bool inject_on_consume;
static uint16_t sent_sequences[128];
static size_t sent_count;
static unsigned can_starts;

static bool tracked_allowed;
static bool hardware_busy, hardware_complete, complete_on_busy_read;
static unsigned boot_completion_calls;
static bool boot_completion_success;
static unsigned rx_reads;
static unsigned rx_remaining;

bool BspCan_Receive(BspCanFrame *frame)
{
    ++rx_reads;
    if (rx_remaining == 0U)
    {
        return false;
    }
    --rx_remaining;
    *frame = injected_frame;
    return true;
}

bool BspCan_IsTransmitBusy(void)
{
    if (complete_on_busy_read)
    {
        complete_on_busy_read = hardware_busy = false;
        hardware_complete = true;
    }
    return hardware_busy;
}

bool BspCan_IsTransmitComplete(void)
{
    return !hardware_busy && hardware_complete;
}

void BspCan_Start(void)
{
    ++can_starts;
}

uint32_t BspSystem_EnterCritical(void)
{
    ++critical_entries;
    uint32_t previous = irq_mask;
    if (previous == 0U && inject_on_consume)
    {
        inject_on_consume = false;
        assert(Protocol_QueueReceivedFrame(&endpoint, &injected_frame));
    }
    irq_mask = 1U;
    return previous;
}

void BspSystem_ExitCritical(uint32_t state)
{
    assert(irq_mask == 1U);
    irq_mask = state;
    if (state == 0U && inject_on_unlock)
    {
        inject_on_unlock = false;
        assert(Protocol_QueueReceivedFrame(&endpoint, &injected_frame));
    }
}

void BspSystem_MemoryBarrier(void)
{
    assert(irq_mask == 0U);
    if (inject_on_consume || inject_on_unlock)
    {
        inject_on_consume = inject_on_unlock = false;
        assert(Protocol_QueueReceivedFrame(&endpoint, &injected_frame));
    }
}

bool BspCan_TrySend(const BspCanFrame *frame)
{
    assert(irq_mask == 0U);
    if (frame == NULL || sent || tx_blocked || hardware_busy)
    {
        return false;
    }
    sent_frame = *frame;
    if (tracked_allowed && frame->data[6] == PROTOCOL_BOOT_ENTER)
    {
        hardware_busy = true;
        hardware_complete = false;
    }
    sent = true;
    assert(sent_count < sizeof(sent_sequences) / sizeof(sent_sequences[0]));
    sent_sequences[sent_count++] = (uint16_t)frame->data[8] | ((uint16_t)frame->data[9] << 8U);
    return true;
}

static yg_protocol_result_t
stub_app_handler(void *context, const yg_protocol_message_t *request, ProtocolResponse *reply)
{
    (void)context;
    assert(irq_mask == 0U);
    if (request->message_type == PROTOCOL_STOP)
    {
        ++app_calls;
        Protocol_WriteResult(reply, PROTOCOL_RESULT_OK, 0U);
        return YG_PROTOCOL_OK;
    }
    return YG_PROTOCOL_ROUTE_NOT_FOUND;
}

static void enqueue_request(const yg_protocol_message_t *request)
{
    BspCanFrame packed;
    assert(encode_can_frame(request, 2U, &packed) == YG_PROTOCOL_OK);
    assert(Protocol_QueueReceivedFrame(&endpoint, &packed));
}

static void put_u16(uint8_t *buffer, uint16_t value)
{
    buffer[0] = (uint8_t)value;
    buffer[1] = (uint8_t)(value >> 8U);
}

static void put_u32(uint8_t *buffer, uint32_t value)
{
    buffer[0] = (uint8_t)value;
    buffer[1] = (uint8_t)(value >> 8U);
    buffer[2] = (uint8_t)(value >> 16U);
    buffer[3] = (uint8_t)(value >> 24U);
}

static void irq_receive_budget(void)
{
    yg_protocol_message_t request = {.version = YG_PROTOCOL_VERSION,
                                     .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     .source_node = 2U,
                                     .destination_node = 7U,
                                     .message_type = PROTOCOL_STOP};
    BspCanFrame frame;
    assert(fresh_link(7U));
    endpoint.app_handler = stub_app_handler;
    assert(encode_can_frame(&request, 3U, &frame) == YG_PROTOCOL_OK);
    injected_frame = frame;
    app_calls = 0U;
    sent_count = 0U;
    sent = false;
    rx_reads = 0U;
    rx_remaining = 5U;
    unsigned entries_before = critical_entries;
    Protocol_RxInterrupt(&endpoint);
    assert(critical_entries == entries_before);
    assert(rx_reads == 3U && rx_remaining == 2U && app_calls == 0U && !sent);
    Protocol_Process(&endpoint, 1U);
    assert(app_calls == 3U);
    entries_before = critical_entries;
    Protocol_RxInterrupt(&endpoint);
    assert(critical_entries == entries_before);
    assert(rx_reads == 6U && rx_remaining == 0U && app_calls == 3U);
    Protocol_Process(&endpoint, 2U);
    assert(app_calls == 5U);
}

static void backlog_and_interrupt_handoff(void)
{
    yg_protocol_message_t request = {.version = YG_PROTOCOL_VERSION,
                                     .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     .source_node = 2U,
                                     .destination_node = 7U,
                                     .message_type = PROTOCOL_STOP};
    BspCanFrame frame;
    assert(fresh_link(7U));
    endpoint.app_handler = stub_app_handler;
    app_calls = 0U;
    sent_count = 0U;
    sent = false;
    tx_blocked = true;
    for (unsigned index = 0U; index < 8U; ++index)
    {
        request.sequence = (uint16_t)index;
        assert(encode_can_frame(&request, 3U, &frame) == YG_PROTOCOL_OK);
        injected_frame = frame;
        assert(Protocol_QueueReceivedFrame(&endpoint, &injected_frame));
    }
    /* RX 队列 8 帧已满，最新帧丢弃；后台服务再处理这 8 帧。 */
    assert(!Protocol_QueueReceivedFrame(&endpoint, &injected_frame));
    assert(app_calls == 0U);
    Protocol_Process(&endpoint, 10U);
    assert(app_calls == 8U && sent_count == 0U);
    tx_blocked = false;
    for (unsigned i = 0U; i < 20U; ++i)
    {
        sent = false;
        Protocol_Process(&endpoint, 13U + i);
    }
    assert(app_calls == 8U && sent_count == 8U);
    for (unsigned i = 0U; i < 8U; ++i)
    {
        assert(sent_sequences[i] == i);
    }
    /* 在后台出队期间模拟 RX 中断，验证新帧不会覆盖已出队请求。 */
    assert(Protocol_QueueReceivedFrame(&endpoint, &injected_frame));
    inject_on_unlock = true;
    sent = false;
    Protocol_Process(&endpoint, 100U);
    assert(app_calls == 10U && sent_count == 9U && !inject_on_unlock && irq_mask == 0U);
    assert(Protocol_QueueReceivedFrame(&endpoint, &injected_frame));
    inject_on_consume = true;
    sent = false;
    Protocol_Process(&endpoint, 101U);
    assert(app_calls == 12U && !inject_on_consume && irq_mask == 0U);
    assert(critical_entries == 0U);
}

static void rejected_frames_do_not_execute(void)
{
    assert(fresh_link(7U));
    endpoint.app_handler = stub_app_handler;
    yg_protocol_message_t request = {.version = YG_PROTOCOL_VERSION,
                                     .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     .source_node = 2U,
                                     .destination_node = 7U,
                                     .message_type = PROTOCOL_STOP,
                                     .sequence = 700U};
    BspCanFrame frame;
    uint8_t payload[46] = {0};
    app_calls = 0U;
    sent_count = 0U;
    tx_blocked = false;
    for (unsigned variant = 0U; variant < 14U; ++variant)
    {
        request.flags = YG_PROTOCOL_FLAGS_ACK_REQUEST;
        request.destination_node = 7U;
        request.message_type = PROTOCOL_STOP;
        request.payload = NULL;
        request.payload_length = 0U;
        if (variant < 3U)
        {
            request.flags |= (uint8_t)((variant + 1U) << 6U);
            request.payload = payload;
            request.payload_length = sizeof(payload);
        }
        else if (variant == 3U)
        {
            request.destination_node = YG_PROTOCOL_BROADCAST_NODE_ID;
        }
        else if (variant == 4U)
        {
            request.flags = YG_PROTOCOL_FLAGS_RESPONSE;
        }
        else if (variant == 5U)
        {
            request.message_type = 0x7F00U;
        }
        assert(encode_can_frame(&request, 3U, &frame) == YG_PROTOCOL_OK);
        if (variant == 6U)
            frame.data[15] ^= 1U;
        if (variant == 7U)
            frame.data[17] ^= 1U;
        if (variant == 8U)
            frame.extended = false;
        if (variant == 9U)
            frame.remote = true;
        if (variant == 10U)
            frame.fd = false;
        if (variant == 11U)
            frame.bitrate_switch = false;
        if (variant == 12U)
            frame.length = 19U;
        if (variant == 13U)
            frame.identifier |= 1UL << 25U;
        assert(Protocol_QueueReceivedFrame(&endpoint, &frame));
        Protocol_Process(&endpoint, variant);
        assert(app_calls == 0U && sent_count == 0U);
        assert(queue_count(&endpoint.rx_queue) == 0U);
    }
    request.message_type = PROTOCOL_GET_INFO;
    request.flags = YG_PROTOCOL_FLAGS_ACK_REQUEST | YG_PROTOCOL_FLAGS_FRAGMENT_FIRST;
    request.payload = payload;
    request.payload_length = sizeof(payload);
    assert(encode_can_frame(&request, 3U, &frame) == YG_PROTOCOL_OK);
    assert(Protocol_QueueReceivedFrame(&endpoint, &frame));
    Protocol_Process(&endpoint, 10U);
    assert(app_calls == 0U && sent_count == 0U);
}

static void runtime_start_boundary(void)
{
    yg_protocol_message_t stop = {.version = YG_PROTOCOL_VERSION,
                                  .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                  .source_node = 2U,
                                  .destination_node = 1U,
                                  .message_type = PROTOCOL_STOP,
                                  .sequence = 200U};
    endpoint = (ProtocolEndpoint){0};
    can_starts = 0U;
    Protocol_Process(&endpoint, 1000U);
    assert(can_starts == 0U);
    assert(!Protocol_Init(&endpoint, 255U));
    assert(can_starts == 0U && !Protocol_IsReady(&endpoint));
    assert(Protocol_Init(&endpoint, 1U));
    endpoint.app_handler = stub_app_handler;
    enqueue_request(&stop);
    assert(!Protocol_Init(&endpoint, 9U));
    sent = false;
    sent_count = 0U;
    Protocol_Process(&endpoint, 999U);
    assert(can_starts == 0U && !sent);
    assert(Protocol_Start(&endpoint));
    assert(Protocol_Start(&endpoint));
    Protocol_Process(&endpoint, 999U);
    assert(can_starts == 1U && sent && sent_frame.data[4] == 1U && sent_frame.data[16] == 0U);

    /* 实际 Type 1 / seq 12 原始帧直通解析，验证 CAN 元数据、头/帧 CRC 与节点地址。 */
    const BspCanFrame captured = {.identifier = 0x0CEF0102U,
                                  .length = 32U,
                                  .extended = true,
                                  .fd = true,
                                  .bitrate_switch = true,
                                  .data = {0x5A, 0xA5, 0x01, 0x20, 0x02, 0x01, 0x01, 0x00,
                                           0x0C, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x4A,
                                           0x00, 0x00, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x00,
                                           0x00, 0x00, 0x00, 0x00, 0x95, 0x6A, 0x00, 0x00}};
    const ProtocolInfo info = {
        .uid = {0x57, 0x00, 0x46, 0x00, 0x10, 0x50, 0x4E, 0x48, 0x31, 0x30, 0x33, 0x20}};
    const ProtocolCaps capabilities = {0};
    assert(Protocol_SetInfo(&endpoint, &info, &capabilities));
    sent = false;
    sent_count = 0U;
    assert(Protocol_QueueReceivedFrame(&endpoint, &captured));
    Protocol_Process(&endpoint, 2001U);
    assert(sent && sent_count == 1U && can_starts == 1U);
    yg_protocol_message_t response;
    assert(sent_frame.identifier == 0x0CEF0201U);
    assert(decode_can_frame(&sent_frame, 2U, &response) == YG_PROTOCOL_OK);
    assert(response.version == YG_PROTOCOL_VERSION &&
           response.flags == YG_PROTOCOL_FLAGS_RESPONSE && response.source_node == 1U &&
           response.destination_node == 2U && response.message_type == PROTOCOL_GET_INFO &&
           response.sequence == 12U && response.payload_length == 32U &&
           memcmp(response.payload, info.uid, sizeof(info.uid)) == 0);
}

static unsigned confirm_calls;
static bool confirm_allowed;
static void
ready_boot_request(void *context, const BootEntryRequest *request, BootEntryReply *reply)
{
    (void)context;
    assert(request->boot_epoch == 9U);
    *reply = (BootEntryReply){.result = BOOT_ENTRY_READY, .ack_ticket = request->boot_epoch};
}

static void ready_boot_complete(void *context, uint64_t ticket, bool success)
{
    (void)context;
    assert(ticket == 9U);
    ++boot_completion_calls;
    boot_completion_success = success;
}

static void boot_ready_queue_contract(void)
{
    const BootEntryService boot_service = {NULL, ready_boot_request, ready_boot_complete, NULL};
    uint8_t nonce[8] = {9U};
    yg_protocol_message_t request = {.version = YG_PROTOCOL_VERSION,
                                     .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     .source_node = 2U,
                                     .destination_node = 7U,
                                     .message_type = PROTOCOL_STOP};
    for (unsigned scenario = 0U; scenario < 3U; ++scenario)
    {
        assert(fresh_link(7U));
        endpoint.app_handler = stub_app_handler;
        endpoint.loader = boot_service;
        tracked_allowed = true;
        hardware_busy = hardware_complete = false;
        boot_completion_calls = sent_count = 0U;
        tx_blocked = false;
        request.message_type = PROTOCOL_STOP;
        request.payload = NULL;
        request.payload_length = 0U;
        for (unsigned i = 0U; i < 7U; ++i)
        {
            sent = false;
            request.sequence = (uint16_t)i;
            enqueue_request(&request);
            Protocol_Process(&endpoint, i);
            assert(sent);
        }
        sent = false;
        tx_blocked = true;
        for (unsigned i = 0U; i < 4U; ++i)
        {
            request.sequence = (uint16_t)(50U + i);
            request.message_type = i == 2U ? PROTOCOL_BOOT_ENTER : PROTOCOL_STOP;
            request.payload = i == 2U ? nonce : NULL;
            request.payload_length = i == 2U ? sizeof(nonce) : 0U;
            enqueue_request(&request);
        }
        Protocol_Process(&endpoint, 10U);
        assert(boot_completion_calls == 0U && !hardware_busy);
        if (scenario == 1U)
        {
            Protocol_Process(&endpoint, 110U);
            assert(boot_completion_calls == 1U && !boot_completion_success);
        }
        tx_blocked = false;
        for (unsigned i = 0U; i < 4U; ++i)
        {
            sent = false;
            Protocol_Process(&endpoint, (scenario == 1U ? 111U : 11U) + i);
            if (scenario != 1U && i == 2U)
            {
                assert(hardware_busy && boot_completion_calls == 0U);
                size_t before = sent_count;
                Protocol_Process(&endpoint, 15U);
                assert(boot_completion_calls == 0U && sent_count == before);
                complete_on_busy_read = hardware_busy = scenario == 0U;
                Protocol_Process(&endpoint, 16U);
                assert(boot_completion_calls == 1U && boot_completion_success == (scenario == 0U));
            }
        }
        assert(boot_completion_calls == 1U);
        assert(sent_count == (scenario == 1U ? 10U : 11U));
        assert(sent_sequences[7] == 50U && sent_sequences[8] == 51U);
        assert(sent_sequences[9] == (scenario == 1U ? 53U : 52U));
        if (scenario != 1U)
        {
            assert(sent_sequences[10] == 53U);
        }
    }
    tracked_allowed = false;
}

static void boot_inflight_deadline(void)
{
    const BootEntryService service = {NULL, ready_boot_request, ready_boot_complete, NULL};
    uint8_t nonce[8] = {9U};
    yg_protocol_message_t request = {.version = YG_PROTOCOL_VERSION,
                                     .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     .source_node = 2U,
                                     .destination_node = 7U,
                                     .message_type = PROTOCOL_BOOT_ENTER,
                                     .payload = nonce,
                                     .payload_length = sizeof(nonce)};
    assert(fresh_link(7U));
    endpoint.loader = service;
    tracked_allowed = true;
    sent = tx_blocked = hardware_busy = hardware_complete = false;
    boot_completion_calls = sent_count = 0U;
    enqueue_request(&request);
    Protocol_Process(&endpoint, 10U);
    assert(sent_count == 1U && hardware_busy && boot_completion_calls == 0U);
    Protocol_Process(&endpoint, 109U);
    assert(boot_completion_calls == 0U);
    Protocol_Process(&endpoint, 110U);
    assert(boot_completion_calls == 1U && !boot_completion_success && hardware_busy);
    hardware_busy = false;
    hardware_complete = true;
    Protocol_Process(&endpoint, 111U);
    assert(boot_completion_calls == 1U && sent_count == 1U);
    tracked_allowed = false;
}

static void boot_request(void *context, const BootEntryRequest *request, BootEntryReply *reply)
{
    (void)context;
    (void)request;
    (void)reply;
    assert(false);
}
static void boot_tx(void *context, uint64_t ticket, bool success)
{
    (void)context;
    (void)ticket;
    (void)success;
    assert(false);
}
static bool boot_confirm(void *context, uint32_t version, uint32_t crc)
{
    (void)context;
    ++confirm_calls;
    assert(version == 0x10000U && crc == 7U);
    return confirm_allowed;
}

static void boot_confirm_and_info_contract(void)
{
    const BootEntryService service = {NULL, boot_request, boot_tx, boot_confirm};
    uint8_t identity[8] = {0U}, page[32] = {0U}, page_request[12] = {0U};
    yg_protocol_message_t request = {.version = YG_PROTOCOL_VERSION,
                                     .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     .source_node = 2U,
                                     .destination_node = 7U,
                                     .message_type = PROTOCOL_BOOT_CONFIRM,
                                     .sequence = 211U,
                                     .payload = identity,
                                     .payload_length = 8U};
    put_u32(identity, 0x10000U);
    put_u32(identity + 4U, 7U);
    for (unsigned scenario = 0U; scenario < 4U; ++scenario)
    {
        BootEntryService bound = service;
        assert(fresh_link(7U));
        bound.confirm = boot_confirm;
        endpoint.loader = bound;
        confirm_calls = sent_count = 0U;
        sent = false;
        confirm_allowed = scenario == 0U;
        request.source_node = scenario == 2U ? 1U : 2U;
        request.payload_length = scenario == 3U ? 7U : 8U;
        enqueue_request(&request);
        Protocol_Process(&endpoint, 1U);
        const uint8_t results[4] = {0U, 5U, 7U, 3U};
        assert(sent && sent_frame.data[16] == results[scenario]);
        assert(confirm_calls == (scenario < 2U ? 1U : 0U));
    }
    ProtocolInfo info = {0};
    ProtocolCaps caps = {0};
    assert(fresh_link(7U));
    assert(Protocol_SetInfo(&endpoint, &info, &caps));
    request.source_node = 2U;
    request.message_type = 1U;
    request.payload = page_request;
    request.payload_length = 12U;
    assert(!Protocol_SetInfoPage(&endpoint, 0U, page));
    assert(!Protocol_SetInfoPage(&endpoint, 3U, page));
    for (unsigned index = 1U; index <= 2U; ++index)
    {
        memset(page, (int)index, sizeof(page));
        assert(Protocol_SetInfoPage(&endpoint, (uint16_t)index, page));
        put_u16(page_request + 8U, (uint16_t)index);
        sent = false;
        sent_count = 0U;
        enqueue_request(&request);
        Protocol_Process(&endpoint, index);
        assert(sent && sent_frame.data[10] == 32U && memcmp(sent_frame.data + 16U, page, 32U) == 0);
    }
    assert(fresh_link(7U));
    assert(Protocol_SetInfo(&endpoint, &info, &caps));
    memset(page, 0, sizeof(page));
    sent = false;
    enqueue_request(&request);
    Protocol_Process(&endpoint, 3U);
    assert(sent && memcmp(sent_frame.data + 16U, page, 32U) == 0);
}

int main(void)
{
    uint8_t payload[PROTOCOL_PAGE_REQUEST_SIZE] = {0};
    yg_protocol_message_t request = {0};
    BspCanFrame request_frame = {0};
    yg_protocol_message_t response = {0};

    assert(fresh_link(7U));
    assert(Protocol_IsReady(&endpoint));

    ProtocolInfo info = {0};
    ProtocolCaps capabilities = {.features = 1U};
    assert(Protocol_SetInfo(&endpoint, &info, &capabilities));

    put_u32(payload, 0x11223344U);
    put_u32(payload + 4U, 0x55667788U);
    put_u16(payload + 8U, 0U);
    request.version = YG_PROTOCOL_VERSION;
    request.flags = YG_PROTOCOL_FLAGS_ACK_REQUEST;
    request.source_node = 1U;
    request.destination_node = 7U;
    request.message_type = PROTOCOL_GET_CAPS;
    request.sequence = 12U;
    request.payload_length = sizeof(payload);
    request.payload = payload;
    assert(encode_can_frame(&request, 2U, &request_frame) == YG_PROTOCOL_OK);
    assert(Protocol_QueueReceivedFrame(&endpoint, &request_frame));

    Protocol_Process(&endpoint, 100U);
    assert(sent && sent_frame.extended && sent_frame.fd && sent_frame.bitrate_switch);
    assert(decode_can_frame(&sent_frame, 1U, &response) == YG_PROTOCOL_OK);
    assert(response.source_node == 7U && response.destination_node == 1U &&
           response.message_type == PROTOCOL_GET_CAPS && response.sequence == 12U &&
           (response.flags & YG_PROTOCOL_FLAGS_RESPONSE) != 0U &&
           response.payload_length == sizeof(ProtocolCaps) && response.payload[0] == 1U &&
           response.payload[1] == 0U);

    /* 未挂载 app_handler 或未知类型均静默丢弃。 */
    sent = false;
    request.source_node = 2U;
    request.message_type = 111U;
    request.payload = NULL;
    request.payload_length = 0U;
    enqueue_request(&request);
    Protocol_Process(&endpoint, 201U);
    assert(!sent);

    irq_receive_budget();
    backlog_and_interrupt_handoff();
    boot_confirm_and_info_contract();
    boot_ready_queue_contract();
    boot_inflight_deadline();
    rejected_frames_do_not_execute();
    runtime_start_boundary();
    return 0;
}
