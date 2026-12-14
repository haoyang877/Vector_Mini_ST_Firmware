#ifndef APP_HARDWARE_CHECK_H
#define APP_HARDWARE_CHECK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "motor_axis.h"
#include "hardware_check_state.h"
#include "yg_protocol_types.h"

/** @brief 精简硬件自检单帧报告快照。 */
typedef struct
{
    uint8_t stage;
    uint8_t directions;
    uint8_t items[10];
} HardwareCheckSummary;

/** @brief 单轴硬件自检运行时实例，复用绑定轴的 maintenance union。 */
typedef struct
{
    MotorAxis *axis;
    HardwareCheckState *state;
    HardwareCheckSummary report;
    PhaseResistanceReport resistance;
    uint8_t mode;
    volatile bool capturing;
} AppHardwareCheck;

/**
 * @brief 将硬件自检实例绑定到指定轴（不启动采样或运动）。
 * @param check 板级静态持有的自检实例。
 * @param axis 板级持有的轴实例。
 */
void AppHardwareCheck_Init(AppHardwareCheck *check, MotorAxis *axis);

/**
 * @brief 处理精简 Type 127 硬件自检命令并写入回复（mode: 0查询 1静态 2驱动 3完整 4停止）。
 * @param context 已绑定的 AppHardwareCheck 实例。
 * @param mode 自检模式。
 * @param reply 回复载荷缓冲。
 * @return 协议结果码。
 */
ProtocolCode AppHardwareCheck_Handle(void *context, uint8_t mode, ProtocolResponse *reply);

/**
 * @brief 查询当前是否处于自检采样窗口。
 * @param check 已绑定的自检实例。
 * @return 处于采集期间返回 true，否则返回 false。
 */
bool AppHardwareCheck_IsCapturing(const AppHardwareCheck *check);

/**
 * @brief 20 kHz 快环直接并行采集静态噪声/母线/编码器/霍尔与驱动轨迹。
 * @param check 已绑定的自检实例，只能在 ADC 完成事件尾部调用。
 */
void AppHardwareCheck_CaptureFast(AppHardwareCheck *check);

/**
 * @brief 前台推进自检阶段、温度与相电阻检查，并在异常时请求停机。
 * @param check 已绑定的自检实例，只能在主循环前台调用。
 */
void AppHardwareCheck_Process(AppHardwareCheck *check);

#endif /* APP_HARDWARE_CHECK_H */
