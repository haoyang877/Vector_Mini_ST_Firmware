#ifndef YG_PROTOCOL_H
#define YG_PROTOCOL_H

#include "yg_protocol_types.h"
#include "bsp_can.h"
#include "bsp_system.h"
#include "loader_entry.h"

typedef struct ProtocolEndpoint ProtocolEndpoint;

/**
 * @brief 应用层统一命令处理回调（仅前台串行调用）。
 * @param context 应用协议处理器实例。
 * @param request 已完成帧与 CRC 校验的单播请求。
 * @param reply 由处理器填写的回复载荷。
 * @return 返回 YG_PROTOCOL_OK 发送 reply，返回 ROUTE_NOT_FOUND 等则丢弃。
 */
typedef yg_protocol_result_t (*ProtocolAppHandler)(void *context,
                                                   const yg_protocol_message_t *request,
                                                   ProtocolResponse *reply);

/** @brief 固定容量环形队列。 */
typedef struct
{
    BspCanFrame *storage;
    size_t capacity;
    size_t head;
    size_t tail;
    volatile uint32_t produced;
    volatile uint32_t consumed;
    uint32_t dropped;
} CanQueue;

typedef struct
{
    ProtocolInfo info;
    uint8_t maintenance_pages[2][32];
    ProtocolCaps capabilities;
    bool device_description_available;
} DeviceMessages;

typedef enum
{
    BOOT_TX_IDLE,
    BOOT_TX_QUEUED,
    BOOT_TX_PENDING
} BootTxState;

typedef struct
{
    uint8_t node_id;
    size_t tx_slot;
    BootTxState tx_state;
    uint64_t ticket;
    uint32_t ready_ms;
    uint16_t reply_sequence;
    uint8_t reply_destination;
} BootState;

#define PROTOCOL_QUEUE_CAPACITY 8U

/** @brief 一个 CAN 端点独占的队列、身份、Loader 交接与应用回调。 */
struct ProtocolEndpoint
{
    uint8_t node_id;
    bool ready, started;
    CanQueue rx_queue, tx_queue;
    BspCanFrame rx_storage[PROTOCOL_QUEUE_CAPACITY], tx_storage[PROTOCOL_QUEUE_CAPACITY];
    BspCanFrame rx_frame, tx_frame;
    ProtocolExchange exchange;
    DeviceMessages device;
    BootState boot;
    BootEntryService loader;
    ProtocolDeviceStatus device_status;
    ProtocolAppHandler app_handler;
    void *app_context;
};

/**
 * @brief 初始化协议端点并绑定本机节点号，不启动 CAN 硬件。
 * @param endpoint 调用方持有的实例状态。
 * @param node_id 本机节点号，不能为广播地址。
 * @return 初始化成功返回 true，否则返回 false。
 */
bool Protocol_Init(ProtocolEndpoint *endpoint, uint8_t node_id);

/**
 * @brief 启动 CAN 接收，重复调用幂等。
 * @param endpoint 调用方持有的实例状态。
 * @return 已初始化返回 true，否则返回 false。
 */
bool Protocol_Start(ProtocolEndpoint *endpoint);

/**
 * @brief 查询链路是否已成功初始化。
 * @param endpoint 调用方持有的实例状态。
 * @return 已初始化返回 true，否则返回 false。
 */
bool Protocol_IsReady(ProtocolEndpoint *endpoint);

/**
 * @brief CAN FD RX FIFO0 中断入口，单次最多复制 3 帧入队。
 * @param endpoint 调用方持有的实例状态。
 */
void Protocol_RxInterrupt(ProtocolEndpoint *endpoint);

/**
 * @brief 将完整接收帧压入协议 RX 队列，由前台统一校验。
 * @param endpoint 调用方持有的实例状态。
 * @param frame 硬件端口提供的完整帧。
 * @return 成功入队返回 true，否则返回 false。
 */
bool Protocol_QueueReceivedFrame(ProtocolEndpoint *endpoint, const BspCanFrame *frame);

/**
 * @brief 主循环前台推进协议收发（有界 8 帧预算，不阻塞）。
 * @param endpoint 调用方持有的实例状态。
 * @param now_ms 单调毫秒时钟。
 */
void Protocol_Process(ProtocolEndpoint *endpoint, uint32_t now_ms);

/**
 * @brief 设置设备身份与能力快照（用于 GET_INFO / GET_CAPS）。
 * @param endpoint 调用方持有的实例状态。
 * @param info 身份与版本值，与 capabilities 同为 NULL 时清除。
 * @param capabilities 能力值。
 * @return 有效返回 true，否则返回 false。
 */
bool Protocol_SetInfo(ProtocolEndpoint *endpoint,
                      const ProtocolInfo *info,
                      const ProtocolCaps *capabilities);

/**
 * @brief 设置 GET_INFO 维护页快照（page 1 或 2）。
 * @param endpoint 调用方持有的实例状态。
 * @param page 页号（1 或 2）。
 * @param payload 32 字节只读页内容。
 * @return 成功返回 true，否则返回 false。
 */
bool Protocol_SetInfoPage(ProtocolEndpoint *endpoint, uint16_t page, const uint8_t payload[32]);

/**
 * @brief 将本机单帧消息编码并压入 TX 队列。
 * @param endpoint 调用方持有的实例状态。
 * @param message 完整消息。
 * @param priority CAN 优先级（0～7）。
 * @return 编码或入队结果。
 */
yg_protocol_result_t Protocol_QueueMessage(ProtocolEndpoint *endpoint,
                                           const yg_protocol_message_t *message,
                                           uint8_t priority);

/**
 * @brief 返回队列中待消费的帧数。
 * @param queue 已初始化队列。
 * @return 当前帧数。
 */
static inline size_t queue_count(const CanQueue *queue)
{
    return (uint32_t)(queue->produced - queue->consumed);
}

/**
 * @brief 消费队首帧。
 * @param queue 已初始化队列。
 * @return 成功消费返回 true。
 */
static inline bool queue_drop(CanQueue *queue)
{
    if (queue->produced == queue->consumed)
    {
        return false;
    }
    queue->tail = (queue->tail + 1U) % queue->capacity;
    BspSystem_MemoryBarrier();
    ++queue->consumed;
    return true;
}

/**
 * @brief 取出并消费队首帧。
 * @param queue 已初始化队列。
 * @param frame 输出帧指针。
 * @return 成功取出返回 true。
 */
static inline bool queue_pop(CanQueue *queue, BspCanFrame *frame)
{
    if (queue->produced == queue->consumed)
    {
        return false;
    }
    BspSystem_MemoryBarrier();
    *frame = queue->storage[queue->tail];
    return queue_drop(queue);
}

/**
 * @brief 处理 Loader 进入与确认命令（Type 56/57）。
 * @param endpoint 调用方持有的实例状态。
 * @param exchange 当前请求与回复缓冲。
 * @return 处理结果。
 */
yg_protocol_result_t ProtocolBoot_HandleCommand(ProtocolEndpoint *endpoint,
                                                ProtocolExchange *exchange);

/**
 * @brief 跟踪 READY 回复在 TX 队列中的槽位。
 * @param endpoint 调用方持有的实例状态。
 * @param queue TX 队列。
 * @param previous_head 入队前队列头位置。
 * @param result 请求处理结果。
 * @param now_ms 当前毫秒时钟。
 */
void ProtocolBoot_TrackReply(ProtocolEndpoint *endpoint,
                             const CanQueue *queue,
                             size_t previous_head,
                             yg_protocol_result_t result,
                             uint32_t now_ms);

/**
 * @brief 检查 Loader 交接回复的物理发送完成或超时。
 * @param endpoint 调用方持有的实例状态。
 * @param queue TX 队列。
 * @param now_ms 当前毫秒时钟。
 */
void ProtocolBoot_Process(ProtocolEndpoint *endpoint, CanQueue *queue, uint32_t now_ms);

/**
 * @brief 从 TX 队列提交下一帧到 CAN 硬件。
 * @param endpoint 调用方持有的实例状态。
 * @param queue TX 队列。
 * @return 提交结果。
 */
yg_protocol_result_t ProtocolBoot_SendNext(ProtocolEndpoint *endpoint, CanQueue *queue);

#endif
