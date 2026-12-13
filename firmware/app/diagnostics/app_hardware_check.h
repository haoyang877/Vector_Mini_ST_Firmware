#ifndef APP_HARDWARE_CHECK_H
#define APP_HARDWARE_CHECK_H

#include <stdbool.h>
#include <stdint.h>
#include "motor_axis.h"
#include "hardware_check_state.h"
#include "yg_protocol.h"

/**
 * @brief 单轴硬件自检运行时实例，由板级静态零初始化并独占。
 * @note 采样工作区仍复用绑定轴的 maintenance union；本结构持有跨阶段报告、限值与队列索引。
 */
typedef struct
{
    MotorAxis *axis;
    HardwareCheckWorkspace *workspace;
    HardwareCheckState *state;
    ProtocolHardwareReport report;
    PhaseResistanceReport resistance;
    uint32_t previous_run;
    uint16_t start_sequence;
    uint8_t mode;
    uint16_t limits[CHECK_LIMIT_COUNT];
    uint32_t limits_revision;
    struct
    {
        float values[11][4];
        uint32_t samples[11];
        uint8_t valid[11];
    } measurements;
    volatile uint32_t write_index;
    volatile uint32_t read_index;
    volatile bool overrun;
    volatile bool capturing;
} AppHardwareCheck;

/**
 * @brief 在 CAN 开放前将本自检实例绑定到指定轴并返回协议回调。
 * @param check 板级静态持有的自检实例，寿命覆盖协议端点。
 * @param axis 板级持有的轴实例，寿命覆盖协议端点。
 * @return 前台协议回调表，不启动采样或运动。
 */
ProtocolHardwareCheck AppHardwareCheck_Bind(AppHardwareCheck *check, MotorAxis *axis);

/**
 * @brief 查询当前是否处于自检采样窗口。
 * @param check 已绑定的自检实例。
 * @return 处于采集期间返回 true，否则返回 false。
 * @note 只读查询，可在中断与监督上下文安全读取。
 */
bool AppHardwareCheck_IsCapturing(const AppHardwareCheck *check);

/**
 * @brief 发布已完成的 ADC、SPI 与同拍功率状态，单生产者不等待。
 * @param check 已绑定的自检实例，只能在 ADC 完成事件尾部调用。
 */
void AppHardwareCheck_CaptureFast(AppHardwareCheck *check);

/**
 * @brief 前台消费快照、推进检查并在本轮拥有的驱动异常时请求停机。
 * @param check 已绑定的自检实例，只能在主循环前台调用。
 */
void AppHardwareCheck_Process(AppHardwareCheck *check);

#endif /* APP_HARDWARE_CHECK_H */
