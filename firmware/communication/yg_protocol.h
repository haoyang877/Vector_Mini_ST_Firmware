#ifndef YG_PROTOCOL_H
#define YG_PROTOCOL_H

#include "yg_protocol_types.h"
#include "bsp_can.h"
#include "bsp_system.h"
#include "loader_entry.h"

typedef struct ProtocolEndpoint ProtocolEndpoint;

/* 服务回调绑定契约（均由前台串行调用，空回调表示未实现） */

/** @brief 前台串行处理，mode=0只读，1静态，2旧动态，3含相电阻的完整检查。 */
typedef struct
{
    void *context;
    ProtocolCode (*handle)(void *context,
                           uint8_t mode,
                           uint16_t sequence,
                           uint32_t expected_run,
                           ProtocolHardwareReport *report);
    ProtocolCode (*start_configured)(void *context,
                                     uint8_t mode,
                                     uint16_t sequence,
                                     uint32_t expected_run,
                                     uint32_t revision,
                                     const uint16_t limits[16],
                                     ProtocolHardwareReport *report);
    void (*started)(void *context, uint8_t mode, uint16_t sequence);
    ProtocolCode (*measure)(void *context,
                            uint8_t item,
                            uint32_t expected_run,
                            ProtocolHardwareMeasurement *measurement);
    ProtocolCode (*resistance)(void *context,
                               uint32_t expected_run,
                               ProtocolHardwareResistance *measurement);
} ProtocolHardwareCheck;

/** @brief 只读标定诊断绑定；仅由前台串行调用，空回调表示不支持。 */
typedef struct
{
    void *context;
    ProtocolCode (*read_record)(void *context,
                                const ProtocolCalibrationRequest *request,
                                ProtocolCalibrationBlock *block,
                                uint16_t *detail);
    ProtocolCode (*read_hall)(void *context, ProtocolHallRaw *sample);
} ProtocolCalibrationReadback;

/**
 * @brief 前台串行处理型号配置，不保留请求指针。
 * @param context 配置事务所有者。
 * @param request 已完成线路格式和主站权限检查的值请求。
 * @param reply 后端必须填写业务状态，保存操作仍须复核停机、修订和范围。
 */
typedef void (*ProtocolMotorConfigurationHandler)(void *context,
                                                  const ProtocolMotorConfigurationRequest *request,
                                                  ProtocolMotorConfigurationReply *reply);

/** @brief 独立型号配置服务绑定；空回调表示固件未实现。 */
typedef struct
{
    void *context;
    ProtocolMotorConfigurationHandler handler;
} ProtocolMotorConfiguration;

/**
 * @brief 电机所有者实现的非阻塞操作，通信在校验后直接调用对应函数。
 * @param request 只读请求；返回后不可保留其指针。
 * @param reply 所有者填充的结果，必须设置 status。
 * @note 前台串行调用；状态和范围由所有者校验，不能直接把线上值写入控制变量。
 */
typedef void (*ProtocolMotorHandler)(void *context,
                                     const ProtocolCommand *request,
                                     ProtocolReply *reply);

/** @brief 电机操作均由 APP 静态提供；不支持的操作直接返回 UNSUPPORTED。 */
typedef struct
{
    void *context;
    ProtocolMotorHandler renew;
    ProtocolMotorHandler start;
    ProtocolMotorHandler target;
    ProtocolMotorHandler stop;
    ProtocolMotorHandler clear_fault;
    /** 来源正确的合法状态查询续期；不参与其他来源或控制路径。 */
    void (*host_position_keepalive)(void *context);
    /** 前台填写线路状态和有效测量。未测字段保留预置哨兵，返回是否有状态样本。 */
    bool (*read_feedback)(void *context, ProtocolFeedback *feedback);
    /** 显式查询电机编码器坐标，单位和反馈布局同常规状态。 */
    bool (*read_motor_axis)(void *context, ProtocolFeedback *feedback);
    /** Type108 显式请求元数据且快照争用时填写状态、模式和故障，测量字段保留哨兵。 */
    void (*read_status_metadata)(void *context, ProtocolFeedback *feedback);
    /** 前台读取有版本的输出轴状态；失败时通信回复BUSY。 */
    bool (*read_output)(void *context, MotorOutputFeedback *feedback);
} ProtocolMotor;

/** @brief 前台参数服务绑定，空handler返回不支持。 */
typedef struct
{
    void *context;
    /** 前台同步完成RAM或Flash业务；通信层独占线路编码。 */
    void (*handler)(void *context,
                    const ProtocolParameterRequest *request,
                    ProtocolParameterReply *reply);
} ProtocolParameters;

/**
 * @brief 业务所有者实现的非阻塞处理入口。
 * @param context 后端拥有的状态，生命周期覆盖调用。
 * @param request 只读请求；返回后不可保留其指针。
 * @param reply 后端填充的值结果，必须设置 status。
 * @note 前台串行调用；权限、状态和范围由后端校验，不得直接把线上输入写入控制变量。
 */
typedef void (*ProtocolJobHandler)(void *context,
                                   const ProtocolJobRequest *request,
                                   ProtocolJobReply *reply);

/** @brief 由组合层注入的后端绑定；handler 为 NULL 表示该能力未实现。 */
typedef struct
{
    void *context;
    ProtocolJobHandler handler;
} ProtocolJobs;

/* 端点状态与队列定义 */

/** @brief 固定容量队列；storage 与 capacity 静态初始化后保持有效。 */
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
    uint16_t type;
    uint16_t sequence;
    uint8_t source_node;
    uint8_t destination_node;
    uint8_t flags;
    ProtocolCommandArgs args;
} ProtocolReceivedCommand;

typedef struct
{
    ProtocolInfo info;
    uint8_t maintenance_pages[2][32];
    ProtocolCaps capabilities;
    bool device_description_available;
} DeviceMessages;

typedef struct
{
    uint16_t feedback_sequence;
    bool feedback_pending;
    uint8_t feedback_destination;
    ProtocolResponse feedback;
} MotorMessages;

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

/** @brief 一个 CAN 端点独占的队列、命令、身份、回调与交接状态。 */
struct ProtocolEndpoint
{
    uint8_t node_id;
    bool ready, started;
    CanQueue rx_queue, tx_queue;
    BspCanFrame rx_storage[PROTOCOL_QUEUE_CAPACITY], tx_storage[PROTOCOL_QUEUE_CAPACITY];
    /* 前台单线程独占的帧、交换与命令载荷工作区，避免在主栈上反复压入大结构体。 */
    BspCanFrame rx_frame, tx_frame;
    ProtocolExchange exchange;
    union
    {
        ProtocolCommand command;
        ProtocolFeedback feedback;
        ProtocolMotorConfigurationRequest config_request;
        ProtocolCalibrationBlock calibration_block;
        struct
        {
            union
            {
                ProtocolHardwareReport report;
                ProtocolHardwareMeasurement measurement;
                ProtocolHardwareResistance resistance;
            } data;
            uint16_t limits[16];
        } hardware_check;
    } scratch;
    DeviceMessages device;
    MotorMessages messages;
    volatile ProtocolReceivedCommand command;
    BootState boot;
    ProtocolMotor motor;
    ProtocolHardwareCheck hardware_check;
    ProtocolJobs jobs;
    ProtocolParameters parameters;
    ProtocolCalibrationReadback calibration_readback;
    ProtocolMotorConfiguration configuration;
    BootEntryService loader;
    ProtocolDeviceStatus device_status;
};

/* 收发入口：启动时 Init / Start，CAN 中断调用 RxInterrupt，主循环调用 Process */

/**
 * @brief 设置本机节点号；队列、回调和默认状态均已静态初始化，不启动硬件。
 * @param node_id 本机节点号，不能为广播地址。
 * @return 初始化成功返回 true；地址非法或已经初始化返回 false。
 * @note 仅在启动前调用；之后调用 Start，运行中不能重新初始化。
 * @param endpoint 调用方持有的实例状态。
 */
bool Protocol_Init(ProtocolEndpoint *endpoint, uint8_t node_id);

/**
 * @brief 启动 CAN 接收，重复调用不重复启动。
 * @return 已初始化返回 true，否则返回 false。
 * @note 仅在前台启动阶段调用，不启动电机。
 * @param endpoint 调用方持有的实例状态。
 */
bool Protocol_Start(ProtocolEndpoint *endpoint);

/**
 * @brief 查询链路是否已成功初始化。
 * @return 已初始化返回 true，否则返回 false。
 * @param endpoint 调用方持有的实例状态。
 */
bool Protocol_IsReady(ProtocolEndpoint *endpoint);

/**
 * @brief 唯一 CAN FD RX FIFO0 中断入口。
 * @note 单次最多取 3 帧，只复制入队；格式、CRC、分片及业务检查留在前台。
 * @param endpoint 调用方持有的实例状态。
 */
void Protocol_RxInterrupt(ProtocolEndpoint *endpoint);

/**
 * @brief 把硬件接收的帧复制到协议 RX 队列，由前台统一校验。
 * @param frame 硬件端口提供的完整帧，函数返回后不保存指针。
 * @return 帧已复制入队返回 true；未初始化、空指针或队列满返回 false。
 * @note 由唯一CAN RX IRQ生产；前台消费端负责互斥，生产端允许电机ISR抢占。
 *   不得从第二个并发生产者调用；报文格式、CRC 和命令均在前台检查。
 * @param endpoint 调用方持有的实例状态。
 */
bool Protocol_QueueReceivedFrame(ProtocolEndpoint *endpoint, const BspCanFrame *frame);

/**
 * @brief 在主循环后台推进协议收发；未 Start 时不处理。
 * @param now_ms 单调毫秒时间，用于升级回复的发送超时。
 * @note 有界，不等待 CAN 回复；型号配置提交可执行 BSP 的有界 Flash 事务。
 *       一次调用最多处理 8 个输入和 8 个发送帧。116 回复与 124 反馈
 *       成对预留发送空间；队列拥塞时保留 RX 请求，发送重试不重新执行业务。
 *       电机的目标顺序和完成语义由业务所有者决定。不得在 CAN ISR 调用。
 * @param endpoint 调用方持有的实例状态。
 */
void Protocol_Process(ProtocolEndpoint *endpoint, uint32_t now_ms);

/**
 * @brief 前台发布最近一条通过权限和载荷检查的命令到 Keil Watch。
 * @param request 已解码的请求，仅复制命令号、地址、序号和标志。
 * @param args 与命令号对应的值参数，无参数的请求传零值。
 * @param endpoint 调用方持有的实例状态。
 */
void Protocol_RecordCommand(ProtocolEndpoint *endpoint,
                            const yg_protocol_message_t *request,
                            const ProtocolCommandArgs *args);

/* 设备信息与 Loader 业务绑定 */

/**
 * @brief 设置由产品组合层确认的真实设备身份和已实现能力。
 * @param info 身份和版本值；与capabilities同时为NULL时撤销描述。
 * @param capabilities 真实可用能力值，不以候选Type或编码器存在推断功能。
 * @return 两个输入同时有效或同时为NULL时返回true，否则false。
 * @note 后台串行调用，不与 Protocol_Process 并发；复制现有值缓冲，不保留输入指针。
 *       初始化或撤销后1/2查询回复4B result6/detail0，不提供占位版本或虚构能力。
 *       不访问UID寄存器，不探测硬件；组合层从平台端口和业务所有者收集数据。
 * @param endpoint 调用方持有的实例状态。
 */
bool Protocol_SetInfo(ProtocolEndpoint *endpoint,
                      const ProtocolInfo *info,
                      const ProtocolCaps *capabilities);

/**
 * @brief 发布GET_INFO维护页快照。
 * @param page 1为生产身份与启动状态，2为目标与Flash布局。
 * @param payload 组合层编码的32B只读页，返回后不保留指针。
 * @return 页号为1或2且输入非空返回true。
 * @note 前台串行调用；通信层不访问Flash或参数所有者。
 * @param endpoint 调用方持有的实例状态。
 */
bool Protocol_SetInfoPage(ProtocolEndpoint *endpoint, uint16_t page, const uint8_t payload[32]);

/**
 * @brief 返回已入队但未消费的帧数。
 * @param queue 有效且已初始化的队列。
 * @return 当前帧数。
 */
static inline size_t queue_count(const CanQueue *queue)
{
    return (uint32_t)(queue->produced - queue->consumed);
}

/**
 * @brief 复制队首帧，不移动读指针。
 * @param queue 有效且已初始化的队列。
 * @param frame 非空输出帧。
 * @return 队列非空并复制成功时为 true。
 */
static inline bool queue_peek(const CanQueue *queue, BspCanFrame *frame)
{
    if (queue->produced == queue->consumed)
    {
        return false;
    }
    BspSystem_MemoryBarrier();
    *frame = queue->storage[queue->tail];
    return true;
}

/**
 * @brief 消费队首帧。
 * @param queue 有效且已初始化的队列。
 * @return 队列非空并消费成功时为 true。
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
 * @param queue 有效且已初始化的队列。
 * @param frame 非空输出帧。
 * @return 队列非空并取出成功时为 true。
 */
static inline bool queue_pop(CanQueue *queue, BspCanFrame *frame)
{
    if (!queue_peek(queue, frame))
    {
        return false;
    }
    return queue_drop(queue);
}

/**
 * @brief 处理已经通过通用请求校验的 Loader 命令。
 * @param exchange 已解码的单播请求及由本函数填写的回复。
 * @return 处理结果；静态配置不支持 Loader 时返回 ROUTE_NOT_FOUND。
 * @param endpoint 调用方持有的实例状态。
 */
yg_protocol_result_t ProtocolBoot_HandleCommand(ProtocolEndpoint *endpoint,
                                                ProtocolExchange *exchange);

/**
 * @brief 记录新产生的 READY 回复在发送队列中的准确位置。
 * @param queue 有效的 TX 队列。
 * @param previous_head 处理请求之前的写入位置。
 * @param result 处理请求与回复入队的结果。
 * @param now_ms 本轮前台时间，单位 ms。
 * @param endpoint 调用方持有的实例状态。
 */
void ProtocolBoot_TrackReply(ProtocolEndpoint *endpoint,
                             const CanQueue *queue,
                             size_t previous_head,
                             yg_protocol_result_t result,
                             uint32_t now_ms);

/**
 * @brief 检查交接回复是否实际发出，并清理超时的待发回复。
 * @param queue 有效的 TX 队列。
 * @param now_ms 本轮前台时间，单位 ms。
 * @param endpoint 调用方持有的实例状态。
 */
void ProtocolBoot_Process(ProtocolEndpoint *endpoint, CanQueue *queue, uint32_t now_ms);

/**
 * @brief 提交下一帧；等待交接回复完成时阻止后续帧覆盖硬件完成状态。
 * @param queue 有效的 TX 队列，帧均已通过发送编码。
 * @return 提交结果或队列空、硬件忙。
 * @param endpoint 调用方持有的实例状态。
 */
yg_protocol_result_t ProtocolBoot_SendNext(ProtocolEndpoint *endpoint, CanQueue *queue);

/**
 * @brief 将本机单帧消息复制入 TX 队列，不等待硬件发送。
 * @param message 借用的完整消息，源地址必须为本机。
 * @param priority CAN 优先级，范围 0～7。
 * @return 编码或入队结果；队满时不消费调用方数据。
 * @param endpoint 调用方持有的实例状态。
 */
yg_protocol_result_t Protocol_QueueMessage(ProtocolEndpoint *endpoint,
                                           const yg_protocol_message_t *message,
                                           uint8_t priority);

#endif
