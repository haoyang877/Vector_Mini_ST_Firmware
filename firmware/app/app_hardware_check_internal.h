#ifndef APP_HARDWARE_CHECK_INTERNAL_H
#define APP_HARDWARE_CHECK_INTERNAL_H

#include "app_hardware_check.h"
#include "board_config.h"

/* 单位：三相与母线均用 1/4 ADC cnt；角轨迹用机械圈，时间用 DWT 核心周期。 */
#define HARDWARE_CHECK_STATIC_SAMPLES (FOC_FREQ / 10U)
#define HARDWARE_CHECK_ROTOR_COUNTS 2097152
#define HARDWARE_CHECK_TWO_PI_F 6.28318530718f
#define HARDWARE_CHECK_PERIOD_CYCLES (AT32_CORE_HZ / FOC_FREQ)

enum
{
    STAGE_IDLE,
    STAGE_STATIC,
    STAGE_ARMED,
    STAGE_DRIVING,
    STAGE_DONE,
    STAGE_ABORTED,
    STAGE_RESISTANCE
};

enum
{
    RESULT_UNTESTED,
    RESULT_PASS,
    RESULT_FAIL,
    RESULT_ABSENT
};

enum
{
    ITEM_IA,
    ITEM_IB,
    ITEM_IC,
    ITEM_IBUS,
    ITEM_VBUS,
    ITEM_NTC,
    ITEM_ROTOR_STATIC,
    ITEM_HALL_STATIC,
    ITEM_ROTOR_DRIVE,
    ITEM_HALL_DRIVE
};

/**
 * @brief 计算噪声统计窗口的均值与 RMS，并返回未开方的整数方差项。
 * @param noise 已累计的噪声统计窗口。
 * @param samples 本窗口累计样本数。
 * @param mean 输出均值（单位 ADC counts）。
 * @param rms 输出均方根噪声（单位 ADC counts）。
 * @return n * sum(x^2) - sum(x)^2 整数方差项，供静默噪声门限比较。
 */
int64_t AppHardwareCheck_ReadNoise(const HardwareCheckNoiseWindow *noise,
                                   uint32_t samples,
                                   float *mean,
                                   float *rms);

/**
 * @brief 冻结指定测量项的最终显示值与有效掩码。
 * @param check 已绑定的硬件自检实例。
 * @param item 测量项索引（0..10）。
 */
void AppHardwareCheck_FreezeMeasurement(AppHardwareCheck *check, uint8_t item);

/**
 * @brief 结束当前硬件自检会话、冻结本轮测量快照并请求停止自检拥有的运动代际。
 * @param check 已绑定的硬件自检实例。
 * @param stage 终态阶段（STAGE_DONE 或 STAGE_ABORTED）。
 */
void AppHardwareCheck_EndCheck(AppHardwareCheck *check, uint8_t stage);

/**
 * @brief 在关相静态阶段消费单拍采样并累计当前检查项证据。
 * @param check 已绑定的硬件自检实例。
 * @param sample 当前消费的快环采样快照。
 */
void AppHardwareCheck_StaticSample(AppHardwareCheck *check, const HardwareCheckSample *sample);

/**
 * @brief 结算当前静态检查项并推进到下一项或进入电阻/武装阶段。
 * @param check 已绑定的硬件自检实例。
 */
void AppHardwareCheck_CompleteStaticItem(AppHardwareCheck *check);

/**
 * @brief 在驱动阶段消费单拍采样并推进正反转预热、停稳与趋势检验。
 * @param check 已绑定的硬件自检实例。
 * @param sample 当前消费的快环采样快照。
 */
void AppHardwareCheck_DriveSample(AppHardwareCheck *check, const HardwareCheckSample *sample);

/**
 * @brief 汇总正反转两段轨迹结果并结束硬件自检。
 * @param check 已绑定的硬件自检实例。
 */
void AppHardwareCheck_FinishDrive(AppHardwareCheck *check);

#endif /* APP_HARDWARE_CHECK_INTERNAL_H */
