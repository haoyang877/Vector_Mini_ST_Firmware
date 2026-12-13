#ifndef YG_PROTOCOL_INTERNAL_H
#define YG_PROTOCOL_INTERNAL_H

#include "yg_protocol.h"
#include <string.h>

/** @brief 零开销顺序小端写入游标：编译为 Cortex-M4 后变址存储，消除手写偏移算术。 */
typedef struct
{
    uint8_t *cursor;
    ProtocolResponse *response;
} ProtocolWriter;

/**
 * @brief 初始化回复游标并写入结果码与明细码（游标置于偏移 4）。
 * @param writer 游标对象。
 * @param response 目标回复缓冲。
 * @param code 线路结果码。
 * @param detail 附加明细码。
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
 * @brief 初始化无结果头原始回复游标（游标置于偏移 0）。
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
    writer->response->length = (size_t)(writer->cursor - writer->response->data);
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

/**
 * @brief 追加连续零字节并推进游标。
 * @param writer 游标对象。
 * @param count 零字节数。
 */
static inline void ProtocolWriter_PutZeros(ProtocolWriter *writer, size_t count)
{
    memset(writer->cursor, 0, count);
    writer->cursor += count;
}

/**
 * @brief 按小端序写入连续 IEEE-754 单精度浮点数组并返回推进后的游标。
 * @param dst 目标字节地址。
 * @param values 浮点数组首地址。
 * @param count 元素个数。
 * @return 写入结束后的下一个字节地址。
 */
uint8_t *ProtocolInternal_WriteF32Array(uint8_t *dst, const float *values, unsigned count);

/**
 * @brief 按小端序追加连续 IEEE-754 单精度浮点数组并推进游标。
 * @param writer 游标对象。
 * @param values 浮点数组首地址。
 * @param count 元素个数。
 */
static inline void
ProtocolWriter_PutF32Array(ProtocolWriter *writer, const float *values, unsigned count)
{
    writer->cursor = ProtocolInternal_WriteF32Array(writer->cursor, values, count);
}

/**
 * @brief 写入零明细的结果码回复并结束当前命令处理。
 * @param response 回复缓冲。
 * @param code 线路结果码。
 * @return 恒返回 YG_PROTOCOL_OK，便于尾调用收敛错误路径体积。
 */
yg_protocol_result_t ProtocolInternal_ReplyCode(ProtocolResponse *response, ProtocolCode code);

/**
 * @brief 将业务状态码转换为线路结果码写入回复并结束当前命令处理。
 * @param response 回复缓冲。
 * @param status 内部业务状态。
 * @param detail 附加明细码。
 * @return 恒返回 YG_PROTOCOL_OK。
 */
yg_protocol_result_t
ProtocolInternal_ReplyStatus(ProtocolResponse *response, ProtocolStatus status, uint16_t detail);

/**
 * @brief 检查一段连续字节是否全为零。
 * @param data 字节起始地址。
 * @param count 字节长度。
 * @return 全为零返回 true，否则返回 false。
 */
bool ProtocolInternal_BytesAllZero(const uint8_t *data, size_t count);

/**
 * @brief 处理电机状态类命令（ENABLE、CLEAR_FAULT、STOP）。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolMotor_HandleState(ProtocolEndpoint *endpoint,
                                               ProtocolExchange *exchange);

/**
 * @brief 处理电机启动命令（START）。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolMotor_HandleStart(ProtocolEndpoint *endpoint,
                                               ProtocolExchange *exchange);

/**
 * @brief 处理电机目标控制命令（CONTROL）。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolMotor_HandleTarget(ProtocolEndpoint *endpoint,
                                                ProtocolExchange *exchange);

/**
 * @brief 处理电机运行状态查询（GET_MOTOR_STATE）。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolMotor_HandleStatusQuery(ProtocolEndpoint *endpoint,
                                                     ProtocolExchange *exchange);

/**
 * @brief 处理输出轴反馈查询（OUTPUT_FEEDBACK）。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolMotor_HandleOutputFeedback(ProtocolEndpoint *endpoint,
                                                        ProtocolExchange *exchange);

/**
 * @brief 处理运动租约续期命令（RENEW_MOTION）。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolMotor_HandleRenewMotion(ProtocolEndpoint *endpoint,
                                                     ProtocolExchange *exchange);

/**
 * @brief 处理异步作业命令（START_JOB、GET_JOB_STATUS、CANCEL_JOB）。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolMotor_HandleJob(ProtocolEndpoint *endpoint,
                                             ProtocolExchange *exchange);

/**
 * @brief 将待发送的控制后运动反馈压入发送队列。
 * @param endpoint 协议端点实例。
 * @return 无待发或入队成功返回 YG_PROTOCOL_OK，队列满返回 YG_PROTOCOL_QUEUE_FULL。
 */
yg_protocol_result_t ProtocolMotor_QueuePendingFeedback(ProtocolEndpoint *endpoint);

/**
 * @brief 处理 Type 127 硬件自检命令。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolService_HandleHardwareCheck(ProtocolEndpoint *endpoint,
                                                         ProtocolExchange *exchange);

/**
 * @brief 处理标定块回读与线性霍尔原码查询。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolService_HandleCalibrationReadback(ProtocolEndpoint *endpoint,
                                                               ProtocolExchange *exchange);

/**
 * @brief 处理电机配置准备、查询、激活与提交命令。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolService_HandleConfiguration(ProtocolEndpoint *endpoint,
                                                         ProtocolExchange *exchange);

/**
 * @brief 处理参数读取、写入、保存与恢复默认命令。
 * @param endpoint 协议端点实例。
 * @param exchange 当前请求与回复缓冲。
 * @return 命令处理结果。
 */
yg_protocol_result_t ProtocolService_HandleParameter(ProtocolEndpoint *endpoint,
                                                     ProtocolExchange *exchange);

#endif /* YG_PROTOCOL_INTERNAL_H */
