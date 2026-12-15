#ifndef AT32F456_PINS_H
#define AT32F456_PINS_H

#include <stdbool.h>
#include <stdint.h>

/*
 * [维2] AT32F456CCU7 芯片级时钟、引脚、外设、中断优先级与 Flash 分区常量：
 * - 时钟：HEXT 8 MHz -> PLL x90 / 1 / 4 = 180 MHz (AHB=APB1=APB2=180 MHz, APB3=45 MHz)
 * - PWM：TMR1 CH2/CH3/CH4（上桥 PA9/10/11，下桥 PB0/1/4，AF1），CH1 为内部 ADC 触发
 * - ADC：ADC1 4x 过采样（PA0/1/2/3 = Ia/Ib/Ic/Vbus）；ADC2（PA4=Ibus, PA5/6=Hall, PA7=NTC）
 * - 编码器：SPI2 + DMA2 CH1/CH2（PB12 CS, PB13 SCK, PB14 MISO, PB15 MOSI, AF5, Mode3, 16-bit）
 * - CAN-FD：CAN1（PB8 RX, PB9 TX, AF9）
 * - 状态灯：PC13（红）/ PC14（蓝）低电平点亮
 * - Flash 5D 分仓（严格位于 0x0801C000..0x0801E7FF，绝不触碰 0x0801F800 生产身份页）：
 *     Page A  (FactoryCalib XIP): 0x0801C000 (6 KiB = 3 扇区)
 *     Page B1 (UserParam TLV A):  0x0801D800 (2 KiB = 1 扇区)
 *     Page B2 (UserParam TLV B):  0x0801E000 (2 KiB = 1 扇区)
 */

#define AT32_CORE_HZ 180000000U
#define AT32_PLL_MUL 90U
#define AT32_PLL_PRE_DIV 1U
#define AT32_SLOW_TIMER_HZ 2000U

#define AT32_PWM_PHASE_A_MASK 0x0050U
#define AT32_PWM_PHASE_B_MASK 0x0500U
#define AT32_PWM_PHASE_C_MASK 0x5000U
#define AT32_PWM_ALL_PHASE_MASK 0x5550U
#define AT32_PWM_MOE_MASK 0x8000U

#define AT32_FLASH_SECTOR_BYTES 2048U
#define AT32_FLASH_FACTORY_ADDR 0x0801C000U
#define AT32_FLASH_FACTORY_BYTES 6144U /* 3 * 2 KiB */
#define AT32_FLASH_USER_A_ADDR 0x0801D800U
#define AT32_FLASH_USER_B_ADDR 0x0801E000U
#define AT32_FLASH_USER_BYTES 2048U
#define AT32_FLASH_END_ADDR 0x0801E800U

#define AT32_LOADER_APP_BASE 0x08004000U
#define AT32_BOOT_MAILBOX_ADDR 0x20016FE0U

/* 中断优先级（数值越小越高）：ADC 快环最高，PendSV/TMR6 外环居中，CAN/SysTick 最低 */
#define AT32_IRQ_PRIO_ADC 0U
#define AT32_IRQ_PRIO_OUTER 2U
#define AT32_IRQ_PRIO_TMR6 2U
#define AT32_IRQ_PRIO_CAN 3U
#define AT32_IRQ_PRIO_SYSTICK 3U

/* 供产品层 ISR 向量与 OTA 身份/确认桥接调用的片上钩子 */
bool McuAt32_AdcCompleteFast(void);
void McuAt32_OnTmr6Irq(void);
void McuAt32_OnSysTick(void);
void McuAt32_OnCanRxIrq(void);
void McuAt32_EmergencyHalt(void);
void McuAt32_ReadUid(uint8_t uid[12]);
uint32_t McuAt32_ReadImageCrc32(void);
uint8_t McuAt32_GetBootState(void);
bool McuAt32_ConfirmAppImage(uint32_t version, uint32_t crc32);

#endif /* AT32F456_PINS_H */
