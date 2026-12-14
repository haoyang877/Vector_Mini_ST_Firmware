#ifndef YG_PROTOCOL_TYPES_H
#define YG_PROTOCOL_TYPES_H

#include "yg_protocol_common.h"
#include "../../shared/protocol/hardware_check_limits.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 统一线路与业务结果码（单一枚举，消除多层状态翻译）。 */
typedef enum
{
    PROTOCOL_RESULT_OK = 0,
    PROTOCOL_RESULT_ACCEPTED = 1,
    PROTOCOL_RESULT_UNSUPPORTED = 2,
    PROTOCOL_RESULT_BAD_LENGTH = 3,
    PROTOCOL_RESULT_BAD_FIELD = 4,
    PROTOCOL_RESULT_DENIED = 5,
    PROTOCOL_RESULT_BUSY = 6,
    PROTOCOL_RESULT_FORBIDDEN = 7,
    PROTOCOL_RESULT_FAILED = 8,
    PROTOCOL_RESULT_OUT_OF_RANGE = 11,
    PROTOCOL_RESULT_FAULT = 17,
} ProtocolCode;

/** @brief 命令回复的载荷；地址、序号和 CAN 发送由 yg_protocol.c 统一处理。 */
typedef struct
{
    uint32_t length;
    uint8_t data[YG_PROTOCOL_MAX_PAYLOAD_SIZE];
} ProtocolResponse;

/** @brief 一次命令的请求与回复，由前台处理函数持有。 */
typedef struct
{
    yg_protocol_message_t request;
    ProtocolResponse reply;
} ProtocolExchange;

/** @brief 零开销顺序小端写入游标。 */
typedef struct
{
    uint8_t *cursor;
    ProtocolResponse *response;
} ProtocolWriter;

/* 主站地址与统一命令号定义。 */
#define PROTOCOL_MASTER_ID 2U

/* 设备信息与 Loader 升级命令（与 Loader ABI 完全一致）。 */
#define PROTOCOL_GET_INFO 0x0001U
#define PROTOCOL_GET_CAPS 0x0002U
#define PROTOCOL_GET_DEVICE_STATUS 0x0003U
#define PROTOCOL_BOOT_ENTER 56U
#define PROTOCOL_BOOT_CONFIRM 57U
#define PROTOCOL_BOOT_REQUEST_SIZE 8U
#define PROTOCOL_BOOT_REPLY_SIZE 4U
#define PROTOCOL_PAGE_REQUEST_SIZE 12U
#define PROTOCOL_DEVICE_ROLE_APP 1U
#define PROTOCOL_DEVICE_ROLE_LOADER 2U
#define PROTOCOL_BOOT_STATE_UNAVAILABLE 0U
#define PROTOCOL_BOOT_STATE_CONFIRMED_APP 1U
#define PROTOCOL_BOOT_STATE_TRIAL_APP 2U
#define PROTOCOL_BOOT_STATE_LOADER 3U

/* 精简统一应用命令集。 */
#define PROTOCOL_CLEAR_FAULT 107U
#define PROTOCOL_GET_MOTOR_STATE 108U
#define PROTOCOL_STOP 110U
#define PROTOCOL_CONTROL 116U
#define PROTOCOL_START 117U
#define PROTOCOL_READ_PARAMETER 120U
#define PROTOCOL_WRITE_PARAMETER 121U
#define PROTOCOL_SAVE_PARAMETER 122U
#define PROTOCOL_HARDWARE_CHECK 127U
#define PROTOCOL_CALIBRATION 160U

#define PROTOCOL_REPLY_SIZE 4U
#define PROTOCOL_START_HOST_POSITION_UNLIMITED 1U
#define PROTOCOL_CONTROL_SIZE 16U
#define PROTOCOL_FEEDBACK_WARNING_MASK 0x8000U

/* 精简协议能力标志位。 */
#define PROTOCOL_FEATURE_LEAN_V2 (1UL << 29U)
#define PROTOCOL_FEATURE_HARDWARE_CHECK (1UL << 19U)
#define PROTOCOL_FEATURE_PHASE_RESISTANCE (1UL << 21U)
#define PROTOCOL_FEATURE_HOST_POSITION_SESSION (1UL << 18U)

/* 标定命令操作码与标定类型。 */
#define PROTOCOL_CALIB_OP_QUERY 0U
#define PROTOCOL_CALIB_OP_START 1U
#define PROTOCOL_CALIB_OP_STOP 2U
#define PROTOCOL_CALIB_KIND_ENCODER_LUT 1U
#define PROTOCOL_CALIB_KIND_ELECTRICAL_ZERO 2U
#define PROTOCOL_CALIB_KIND_MECHANICAL_ZERO 3U

/** @brief Type3 真实启动身份快照。 */
typedef struct
{
    uint64_t boot_epoch;
    uint8_t role;
    uint8_t boot_state;
    bool epoch_valid;
} ProtocolDeviceStatus;

/** @brief GET_INFO page 0 的设备身份和版本字段。 */
typedef struct
{
    uint8_t uid[12];
    uint32_t product_id;
    uint16_t hardware_revision;
    uint16_t boot_api;
    uint32_t application_version;
    uint32_t boot_version;
    uint32_t boot_id;
} ProtocolInfo;

/** @brief GET_CAPS page 0 的设备能力字段。 */
typedef struct
{
    uint32_t features;
    uint16_t supported_modes;
    uint16_t max_full_frame;
    uint16_t max_block_data;
    uint16_t write_alignment;
    uint16_t default_watchdog_ms;
    uint16_t max_watchdog_ms;
} ProtocolCaps;

/**
 * @brief 写入四字节线路结果。
 * @param reply 调用方持有的非空回复缓冲。
 * @param code 线路结果码。
 * @param detail 细节码。
 */
static inline void Protocol_WriteResult(ProtocolResponse *reply, ProtocolCode code, uint16_t detail)
{
    YgProtocol_WriteU16Le(reply->data, (uint16_t)code);
    YgProtocol_WriteU16Le(reply->data + 2U, detail);
    reply->length = PROTOCOL_REPLY_SIZE;
}

/**
 * @brief 初始化结果头写入游标（游标置于偏移 4）。
 * @param writer 游标对象。
 * @param response 目标回复缓冲。
 * @param code 线路结果码。
 * @param detail 细节码。
 */
static inline void ProtocolWriter_BeginResult(ProtocolWriter *writer,
                                              ProtocolResponse *response,
                                              ProtocolCode code,
                                              uint16_t detail)
{
    Protocol_WriteResult(response, code, detail);
    writer->response = response;
    writer->cursor = response->data + 4U;
}

/**
 * @brief 初始化原始写入游标（游标置于偏移 0）。
 * @param writer 游标对象。
 * @param response 目标回复缓冲。
 */
static inline void ProtocolWriter_BeginRaw(ProtocolWriter *writer, ProtocolResponse *response)
{
    writer->response = response;
    writer->cursor = response->data;
}

/**
 * @brief 提交当前游标位置为回复长度。
 * @param writer 游标对象。
 */
static inline void ProtocolWriter_End(const ProtocolWriter *writer)
{
    writer->response->length = (uint32_t)(writer->cursor - writer->response->data);
}

/**
 * @brief 追加 1 字节无符号整数。
 * @param writer 游标对象。
 * @param value 待写入字节。
 */
static inline void ProtocolWriter_U8(ProtocolWriter *writer, uint8_t value)
{
    *writer->cursor++ = value;
}

/**
 * @brief 按小端序追加 2 字节无符号整数。
 * @param writer 游标对象。
 * @param value 待写入半字。
 */
static inline void ProtocolWriter_U16(ProtocolWriter *writer, uint16_t value)
{
    YgProtocol_WriteU16Le(writer->cursor, value);
    writer->cursor += 2U;
}

/**
 * @brief 按小端序追加 4 字节无符号整数。
 * @param writer 游标对象。
 * @param value 待写入字。
 */
static inline void ProtocolWriter_U32(ProtocolWriter *writer, uint32_t value)
{
    YgProtocol_WriteU32Le(writer->cursor, value);
    writer->cursor += 4U;
}

/**
 * @brief 追加连续原始字节并推进游标。
 * @param writer 游标对象。
 * @param data 源数据地址。
 * @param count 字节数。
 */
static inline void ProtocolWriter_PutBytes(ProtocolWriter *writer, const void *data, size_t count)
{
    memcpy(writer->cursor, data, count);
    writer->cursor += count;
}

#endif
