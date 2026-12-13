#ifndef YG_PROTOCOL_INTERNAL_H
#define YG_PROTOCOL_INTERNAL_H

#include "yg_protocol.h"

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
