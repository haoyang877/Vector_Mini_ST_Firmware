#ifndef CRITICAL_SECTION_H
#define CRITICAL_SECTION_H

#include <stdint.h>

/*
 * [Layer 0 / 基础原语] 最小原子临界区与内存屏障契约：
 * - 让纯算法/安全模块（如 safety_guard）无需依赖整份包含 PWM/ADC/CAN/Flash 的 mcu_hal.h；
 * - 由各 MCU HAL（或 PC 仿真 mcu_sim）提供对应符号实现。
 */

uint32_t Mcu_CriticalEnter(void);           /* [ANY] 关中断并保存 PRIMASK */
void Mcu_CriticalExit(uint32_t saved_mask); /* [ANY] 恢复 PRIMASK */
void Mcu_MemoryBarrier(void);               /* [ANY] 编译器与硬件数据屏障 */

#endif /* CRITICAL_SECTION_H */
