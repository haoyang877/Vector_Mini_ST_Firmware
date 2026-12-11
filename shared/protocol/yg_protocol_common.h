#ifndef YG_PROTOCOL_COMMON_H
#define YG_PROTOCOL_COMMON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "motor_fault_codes.h"

/* APP、Loader 和主机共用的消息定义与字节操作；不包含产品权限或运行状态。 */

#define YG_PROTOCOL_MAGIC 0xA55AU
#define YG_PROTOCOL_VERSION 0x01U
#define YG_PROTOCOL_HEADER_SIZE 16U
#define YG_PROTOCOL_TRAILER_SIZE 2U
#define YG_PROTOCOL_MAX_FRAME_SIZE 64U
#define YG_PROTOCOL_MAX_PAYLOAD_SIZE                                                               \
    (YG_PROTOCOL_MAX_FRAME_SIZE - YG_PROTOCOL_HEADER_SIZE - YG_PROTOCOL_TRAILER_SIZE)
#define YG_PROTOCOL_BROADCAST_NODE_ID 0xFFU
#define YG_PROTOCOL_FLAGS_FRAGMENT_MASK 0xC0U
#define YG_PROTOCOL_FLAGS_FRAGMENT_SINGLE 0x00U
#define YG_PROTOCOL_FLAGS_FRAGMENT_FIRST 0x40U
#define YG_PROTOCOL_FLAGS_FRAGMENT_MIDDLE 0x80U
#define YG_PROTOCOL_FLAGS_FRAGMENT_LAST 0xC0U
/* 项目评审稿的请求/响应位，尚非公司正式勘误。 */
#define YG_PROTOCOL_FLAGS_ACK_REQUEST 0x20U
#define YG_PROTOCOL_FLAGS_RESPONSE 0x10U
#define YG_PROTOCOL_FLAGS_RETRY 0x04U

/** @brief 协议核心操作结果。 */
typedef enum
{
    YG_PROTOCOL_OK = 0,
    YG_PROTOCOL_INVALID_ARGUMENT,
    YG_PROTOCOL_BUFFER_TOO_SMALL,
    YG_PROTOCOL_INVALID_MAGIC,
    YG_PROTOCOL_INVALID_VERSION,
    YG_PROTOCOL_INVALID_LENGTH,
    YG_PROTOCOL_INVALID_HEADER_CRC,
    YG_PROTOCOL_INVALID_FRAME_CRC,
    YG_PROTOCOL_INVALID_NODE_ID,
    YG_PROTOCOL_INVALID_MESSAGE_TYPE,
    YG_PROTOCOL_ROUTE_NOT_FOUND,
    YG_PROTOCOL_FRAGMENT_IN_PROGRESS,
    YG_PROTOCOL_FRAGMENT_TIMEOUT,
    YG_PROTOCOL_FRAGMENT_SEQUENCE_ERROR,
    YG_PROTOCOL_FRAGMENT_STATE_ERROR,
    YG_PROTOCOL_INVALID_CAN_FRAME,
    YG_PROTOCOL_INVALID_PADDING,
    YG_PROTOCOL_QUEUE_FULL,
    YG_PROTOCOL_QUEUE_EMPTY,
    YG_PROTOCOL_TRANSPORT_BUSY,
    YG_PROTOCOL_INVALID_FIELD,
    YG_PROTOCOL_DATA_UNAVAILABLE,
} yg_protocol_result_t;

/** @brief 已解码的公司统一帧视图；payload 仍由输入缓冲区拥有。 */
typedef struct
{
    uint8_t version;
    uint8_t flags;
    uint8_t source_node;
    uint8_t destination_node;
    uint16_t message_type;
    uint16_t sequence;
    uint32_t payload_length;
    uint8_t reserved;
    const uint8_t *payload;
} yg_protocol_frame_view_t;

/** @brief 协议消息名称，语义上表示已完成帧校验的业务消息。 */
typedef yg_protocol_frame_view_t yg_protocol_message_t;

/* 固定宽度字节转换无共享状态，允许未对齐地址；容量由编解码调用方验证。 */
#if defined(__CC_ARM) && defined(FIRMWARE_TARGET_AT32_OFF) && !defined(__BIG_ENDIAN)
/* ARMCC 的 packed 访问按当前目标对齐选项生成，保持线路小端字节序。 */
#define YG_PROTOCOL_ARMCC_PACKED_LE 1
#endif

/**
 * @brief 从小端字节读取无符号 16 位值。
 * @param data 非空只读缓冲区，至少 2 字节，允许未对齐地址。
 * @return 解码后的无符号整数。
 * @note 不检查容量，无硬件、分配或共享状态，可在 ISR 调用。
 */
static inline uint16_t YgProtocol_ReadU16Le(const uint8_t *data)
{
#if defined(YG_PROTOCOL_ARMCC_PACKED_LE)
    return *(const __packed uint16_t *)data;
#else
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
#endif
}

/**
 * @brief 从小端字节读取无符号 32 位值。
 * @param data 非空只读缓冲区，至少 4 字节，允许未对齐地址。
 * @return 解码后的无符号整数。
 * @note 不检查容量，无硬件、分配或共享状态，可在 ISR 调用。
 */
static inline uint32_t YgProtocol_ReadU32Le(const uint8_t *data)
{
#if defined(YG_PROTOCOL_ARMCC_PACKED_LE)
    return *(const __packed uint32_t *)data;
#else
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8U) | ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
#endif
}

/**
 * @brief 从小端字节读取无符号 64 位值。
 * @param data 非空只读缓冲区，至少 8 字节，允许未对齐地址。
 * @return 解码后的无符号整数。
 * @note 不检查容量，无硬件、分配或共享状态，可在 ISR 调用。
 */
static inline uint64_t YgProtocol_ReadU64Le(const uint8_t *data)
{
    return (uint64_t)YgProtocol_ReadU32Le(data) |
           ((uint64_t)YgProtocol_ReadU32Le(data + 4U) << 32U);
}

/**
 * @brief 将无符号 16 位值写为小端字节。
 * @param data 非空可写缓冲区，至少 2 字节，允许未对齐地址。
 * @param value 待写入的无符号整数。
 * @note 写入小端字节序，无容量检查、硬件、分配或共享状态，可在 ISR 调用。
 */
static inline void YgProtocol_WriteU16Le(uint8_t *data, uint16_t value)
{
#if defined(YG_PROTOCOL_ARMCC_PACKED_LE)
    *(__packed uint16_t *)data = value;
#else
    data[0] = (uint8_t)(value);
    data[1] = (uint8_t)(value >> 8U);
#endif
}

/**
 * @brief 将无符号 32 位值写为小端字节。
 * @param data 非空可写缓冲区，至少 4 字节，允许未对齐地址。
 * @param value 待写入的无符号整数。
 * @note 写入小端字节序，无容量检查、硬件、分配或共享状态，可在 ISR 调用。
 */
static inline void YgProtocol_WriteU32Le(uint8_t *data, uint32_t value)
{
#if defined(YG_PROTOCOL_ARMCC_PACKED_LE)
    *(__packed uint32_t *)data = value;
#else
    data[0] = (uint8_t)(value);
    data[1] = (uint8_t)(value >> 8U);
    data[2] = (uint8_t)(value >> 16U);
    data[3] = (uint8_t)(value >> 24U);
#endif
}

/**
 * @brief 将无符号 64 位值写为小端字节。
 * @param data 非空可写缓冲区，至少 8 字节，允许未对齐地址。
 * @param value 待写入的无符号整数。
 * @note 按地址递增写入，无容量检查、硬件、分配或共享状态，可在 ISR 调用。
 */
static inline void YgProtocol_WriteU64Le(uint8_t *data, uint64_t value)
{
    YgProtocol_WriteU32Le(data, (uint32_t)value);
    YgProtocol_WriteU32Le(data + 4U, (uint32_t)(value >> 32U));
}

/**
 * @brief 检查要求确认的单播请求的通用报文条件。
 * @param message 已完成帧校验的请求；允许空指针。
 * @return 版本、保留字段、地址和 ACK_REQUEST/RETRY 标志符合约定时返回 true。
 * @note 只判断请求外层条件；不检查载荷、消息类型或业务权限，不适用于响应或广播。
 */
static inline bool YgProtocol_IsAckUnicastRequest(const yg_protocol_message_t *message)
{
    return message != NULL && message->version == YG_PROTOCOL_VERSION && message->reserved == 0U &&
           message->source_node != YG_PROTOCOL_BROADCAST_NODE_ID &&
           message->destination_node != YG_PROTOCOL_BROADCAST_NODE_ID &&
           (message->flags == YG_PROTOCOL_FLAGS_ACK_REQUEST ||
            message->flags == (YG_PROTOCOL_FLAGS_ACK_REQUEST | YG_PROTOCOL_FLAGS_RETRY));
}

/* APP 通信租约 v1；查询、重复目标和迟到续租均不延长运动许可。 */
#define PROTOCOL_READ_SAVED_PARAMETER 123U
#define PROTOCOL_RESTORE_CONTROL_DEFAULTS 125U
#define PROTOCOL_FEATURE_PARAMETER_SERVICE (1UL << 14U)
#define PROTOCOL_FEATURE_JOB_STATUS (1UL << 15U)
#define PROTOCOL_FEATURE_OUTPUT_FEEDBACK (1UL << 16U)
/* 输出坐标 v2：116目标、108/124反馈的位置/速度及kind6机械零位属于输出轴。 */
#define PROTOCOL_FEATURE_OUTPUT_COORDINATES (1UL << 26U)
#define PROTOCOL_FEATURE_MOTOR_AXIS_SPEED (1UL << 27U)
#define PROTOCOL_FEATURE_FEEDBACK_METADATA (1UL << 28U)

/* 故障位图 v2：每个原因占一个独立位，按硬件及 APP 版本与旧映射区分。 */
#define PROTOCOL_FAULT_V2_AT32_APP_VERSION 0x00010B00UL
#define PROTOCOL_FAULT_V2_STM32_APP_VERSION 0x00010700UL
#define PROTOCOL_FAULT_V2_1_AT32_APP_VERSION 0x00010B01UL
#define PROTOCOL_FAULT_V2_1_STM32_APP_VERSION 0x00010701UL
#define PROTOCOL_FAULT_V2_2_AT32_APP_VERSION 0x00010C00UL
#define PROTOCOL_FAULT_V2_2_STM32_APP_VERSION 0x00010800UL
#define PROTOCOL_FAULT_V2_3_AT32_APP_VERSION 0x00010C01UL
#define PROTOCOL_FAULT_V2_3_STM32_APP_VERSION 0x00010801UL
#define PROTOCOL_FAULT_V2_4_AT32_APP_VERSION 0x00010C02UL
#define PROTOCOL_FAULT_V2_4_STM32_APP_VERSION 0x00010802UL
/* 保留协议名称供现有调用方使用；故障值唯一来源为共用故障契约。 */
#define PROTOCOL_FAULT_OVERCURRENT MOTOR_FAULT_OVERCURRENT
#define PROTOCOL_FAULT_OVERVOLTAGE MOTOR_FAULT_OVERVOLTAGE
#define PROTOCOL_FAULT_UNDERVOLTAGE MOTOR_FAULT_UNDERVOLTAGE
#define PROTOCOL_FAULT_ENCODER MOTOR_FAULT_ENCODER
#define PROTOCOL_FAULT_CAN_DISCONNECTED MOTOR_FAULT_CAN_DISCONNECTED
#define PROTOCOL_FAULT_SENSORLESS MOTOR_FAULT_SENSORLESS
#define PROTOCOL_FAULT_INVALID_PARAMETERS MOTOR_FAULT_INVALID_PARAMETERS
#define PROTOCOL_FAULT_ENCODER_NOT_CALIBRATED MOTOR_FAULT_ENCODER_NOT_CALIBRATED
#define PROTOCOL_FAULT_BUS_OVERCURRENT MOTOR_FAULT_BUS_OVERCURRENT
#define PROTOCOL_FAULT_MOTOR_OVERTEMPERATURE MOTOR_FAULT_MOTOR_OVERTEMPERATURE
#define PROTOCOL_FAULT_CURRENT_OFFSET MOTOR_FAULT_CURRENT_OFFSET
#define PROTOCOL_FAULT_PHASE_RESISTANCE MOTOR_FAULT_PHASE_RESISTANCE
#define PROTOCOL_FAULT_PHASE_INDUCTANCE MOTOR_FAULT_PHASE_INDUCTANCE
#define PROTOCOL_FAULT_FRICTION_IDENTIFICATION MOTOR_FAULT_FRICTION_IDENTIFICATION
#define PROTOCOL_FAULT_COGGING_CALIBRATION MOTOR_FAULT_COGGING_CALIBRATION
#define PROTOCOL_FAULT_LINEAR_HALL_CALIBRATION MOTOR_FAULT_LINEAR_HALL_CALIBRATION
#define PROTOCOL_FAULT_CALIBRATION_STORAGE MOTOR_FAULT_CALIBRATION_STORAGE
#define PROTOCOL_FAULT_CALIBRATION_OVERSPEED MOTOR_FAULT_CALIBRATION_OVERSPEED
/* 位3、4、7、9、11、12、14、15、26、27、28已退役，29、30保留；不复用旧位含义。 */
#define PROTOCOL_FAULT_RETIRED_MASK MOTOR_FAULT_RETIRED_MASK
#define PROTOCOL_FAULT_UNKNOWN MOTOR_FAULT_UNKNOWN
#define PROTOCOL_FAULT_WIRE_MASK (MOTOR_FAULT_KNOWN_MASK | MOTOR_FAULT_UNKNOWN)
#define PROTOCOL_MOTOR_AXIS_SELECTOR 1U
#define PROTOCOL_STATUS_METADATA_SELECTOR 2U
#define PROTOCOL_OUTPUT_FEEDBACK 126U
#define PROTOCOL_RENEW_MOTION 118U
#define PROTOCOL_MOTION_LEASE_MS 500U
#define PROTOCOL_FEATURE_MOTION_LEASE (1UL << 13U)

#endif
