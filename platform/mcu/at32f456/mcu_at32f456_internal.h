#ifndef PLATFORM_MCU_AT32F456_INTERNAL_H
#define PLATFORM_MCU_AT32F456_INTERNAL_H

#include "at32f456_pins.h"
#include "mcu_hal.h"

#include "at32f45x.h"

/*
 * AT32F456 MCU 驱动私有片内协作契约：
 * - 仅限 platform/mcu/at32f456/ 内部 power / can / flash 三模块使用；
 * - 对上层保持 mcu_hal.h + at32f456_pins.h 接口完全稳定。
 */

void McuAt32_AdcStartTriggers(void);
void McuAt32_AdcStopTriggers(void);
void McuAt32_CanInit(void);
void McuAt32_CanStart(void);
bool McuAt32_IsLoaderPresent(void);

#endif /* PLATFORM_MCU_AT32F456_INTERNAL_H */
