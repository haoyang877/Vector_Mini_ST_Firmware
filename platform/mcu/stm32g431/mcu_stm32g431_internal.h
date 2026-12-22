#ifndef PLATFORM_MCU_STM32G431_INTERNAL_H
#define PLATFORM_MCU_STM32G431_INTERNAL_H

#include "mcu_hal.h"
#include "stm32g431_pins.h"

#include "stm32g4xx.h"

/*
 * STM32G431 MCU 驱动私有片内协作契约：
 * - 仅限 platform/mcu/stm32g431/ 内部 power / can / flash 三模块使用；
 * - 对上层保持 mcu_hal.h + stm32g431_pins.h 接口完全稳定。
 */

bool McuG4_WaitRegBits(volatile const uint32_t *reg, uint32_t mask, uint32_t expected);
void McuG4_GpioConfigPin(
    GPIO_TypeDef *port, uint32_t pin, uint32_t mode, uint32_t pull, uint32_t af);
void McuG4_EnableIrq(IRQn_Type irqn, uint32_t priority);
void McuG4_AdcStartTriggers(void);
void McuG4_AdcStopTriggers(void);
bool McuG4_CanInit(void);
void McuG4_CanStart(void);
bool McuG4_IsLoaderPresent(void);
uint32_t McuG4_TrialStartedMs(void);

#endif /* PLATFORM_MCU_STM32G431_INTERNAL_H */
