#ifndef STM32G431_PINS_H
#define STM32G431_PINS_H

#include <stdbool.h>
#include <stdint.h>

/*
 * [维2] STM32G431CBUx 芯片级时钟、引脚、外设、中断优先级与 Flash 分区常量：
 * - 时钟：HSE 8 MHz -> PLL /2 *85 /2 = 170 MHz (AHB=APB1=APB2=170 MHz，PWR Range1 Boost)
 * - PWM：TIM1 CH1/CH2/CH3（上桥 PA8/9/10，下桥 PA7/PB0/PB1，AF6），CH4 为 ADC 内部触发
 * - ADC：ADC2 4x 硬件过采样右移 2 位（PA5=CH13 Ia, PA6=CH3 Ib, PC4=CH5 Ic, PA4=CH17 Vbus）；
 *        ADC1 软件触发内部 VREFINT（CH18），由 TIM7 2 kHz 推进
 * - 编码器：SPI2（PB12 CS, PB13 SCK, PB14 MISO, PB15 MOSI, AF5, Mode1 16-bit），默认 TLE5012B 3 线半双工
 * - CAN-FD：FDCAN1（PB8 RX / BOOT0, PB9 TX, AF9, PCLK1 170 MHz，默认 500K/2M，可选 1M/5M）
 * - Flash 5D 分仓（严格位于 0x0801C000..0x0801E7FF，绝不触碰 0x0801F800 生产身份页）：
 *     Page A  (FactoryCalib XIP): 0x0801C000 (6 KiB = 页 56..58)
 *     Page B1 (UserParam TLV A):  0x0801D800 (2 KiB = 页 59)
 *     Page B2 (UserParam TLV B):  0x0801E000 (2 KiB = 页 60)
 */

#define G431_HSE_HZ 8000000U
#define G431_CORE_HZ 170000000U
#define G431_SLOW_TIMER_HZ 2000U

#define G431_PWM_PHASE_A_MASK (TIM_CCER_CC1E | TIM_CCER_CC1NE)
#define G431_PWM_PHASE_B_MASK (TIM_CCER_CC2E | TIM_CCER_CC2NE)
#define G431_PWM_PHASE_C_MASK (TIM_CCER_CC3E | TIM_CCER_CC3NE)
#define G431_PWM_ALL_PHASE_MASK                                                                    \
    (G431_PWM_PHASE_A_MASK | G431_PWM_PHASE_B_MASK | G431_PWM_PHASE_C_MASK)

#define G431_FLASH_BASE_ADDR 0x08000000U
#define G431_FLASH_PAGE_BYTES 2048U
#define G431_FLASH_FACTORY_ADDR 0x0801C000U
#define G431_FLASH_FACTORY_BYTES 6144U /* 3 * 2 KiB */
#define G431_FLASH_USER_A_ADDR 0x0801D800U
#define G431_FLASH_USER_B_ADDR 0x0801E000U
#define G431_FLASH_USER_BYTES 2048U
#define G431_FLASH_END_ADDR 0x0801E800U

#define G431_LOADER_APP_BASE 0x08004000U
#define G431_BOOT_MAILBOX_ADDR 0x20007FE0U

/* 中断优先级（数值越小越高）：ADC 快环最高，PendSV/TIM7 外环居中，FDCAN/SysTick 最低 */
#define G431_IRQ_PRIO_ADC 0U
#define G431_IRQ_PRIO_OUTER 2U
#define G431_IRQ_PRIO_TIM7 2U
#define G431_IRQ_PRIO_CAN 3U
#define G431_IRQ_PRIO_SYSTICK 3U

/**
 * @brief 确认并清除 ADC2 20 kHz 注入序列结束标志（JEOS）。
 * @return 若本次中断确为完整注入转换完成返回 true，否则返回 false。
 * @note 仅在 ADC1_2_IRQHandler 入口调用。
 */
bool McuG4_AdcCompleteFast(void);

/**
 * @brief 处理 TIM7 2 kHz 慢速监督中断并触发下一次内部参考电压转换。
 * @note 仅在 TIM7_IRQHandler 入口调用。
 */
void McuG4_OnTim7Irq(void);

/**
 * @brief 推进 1 ms 毫秒时基计数。
 * @note 仅在 SysTick_Handler 入口调用。
 */
void McuG4_OnSysTick(void);

/**
 * @brief 处理 FDCAN1 FIFO0 接收中断并将报文压入无锁环形缓冲。
 * @note 仅在 FDCAN1_IT0_IRQHandler 入口调用。
 */
void McuG4_OnCanRxIrq(void);

/**
 * @brief 致命异常紧急停机：关中断、立即高阻关波并死循环停机。
 * @note 供 HardFault/MemManage/BusFault/UsageFault/NMI 调用。
 */
void McuG4_EmergencyHalt(void);

/**
 * @brief 读取 STM32G431 96-bit 芯片唯一序列号（UID）。
 * @param uid 输出 12 字节小端 UID 缓冲区。
 */
void McuG4_ReadUid(uint8_t uid[12]);

/**
 * @brief 从 LoaderApp 描述符读取整包镜像 CRC32。
 * @return 独立 APP 返回 0；LoaderApp 返回描述符记录的 CRC32。
 */
uint32_t McuG4_ReadImageCrc32(void);

/**
 * @brief 查询当前镜像的 Loader 启动确认状态。
 * @return 0=Standalone，1=已确认 APP，2=试运行 APP。
 */
uint8_t McuG4_GetBootState(void);

/**
 * @brief 核对版本、CRC32 与关相状态后双字写入镜像确认标记。
 * @param version 预期镜像版本号。
 * @param crc32 预期镜像 CRC32。
 * @return 确认成功或已确认返回 true，否则返回 false。
 * @note 仅在 PWM 确认关断的前台主循环调用。
 */
bool McuG4_ConfirmAppImage(uint32_t version, uint32_t crc32);

#endif /* STM32G431_PINS_H */
