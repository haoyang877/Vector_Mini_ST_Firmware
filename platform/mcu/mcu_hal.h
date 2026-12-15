#ifndef MCU_HAL_H
#define MCU_HAL_H

#include "platform_types.h"

/*
 * [维2] MCU 芯片原语契约：
 * - 零物理单位：仅输出原始 ADC/SPI/ABZ/Hall 码，不包含分流电阻或母线分压。
 * - 热路径零虚函数：实机 MCU 编译可走 static inline 直写寄存器；PC 仿真实现同一组符号。
 * - 全接口显式传 axis/bus 索引，支持一板单轴或双轴。
 */

typedef enum
{
    MCU_ADC_IA = 0,
    MCU_ADC_IB,
    MCU_ADC_IC,
    MCU_ADC_VBUS,
    MCU_ADC_IBUS,
    MCU_ADC_TEMP_MOSFET,
    MCU_ADC_TEMP_MOTOR,
    MCU_ADC_AUX_SIN,
    MCU_ADC_AUX_COS,
    MCU_ADC_CH_COUNT,
} McuAdcChannel;

/* Flash 分区与硬件写入粒度（兼容 STM32G4 8B 写入与 AT32F456 4B 写入） */
typedef struct
{
    uint32_t page_size_bytes;
    uint32_t write_align_bytes;
    uint32_t factory_page_addr; /* Page A: 出厂标定区（XIP 只读，调参不擦） */
    uint32_t factory_page_bytes;
    uint32_t user_page_a_addr; /* Page B1: 用户 TLV A 页 */
    uint32_t user_page_b_addr; /* Page B2: 用户 TLV B 页 */
    uint32_t user_page_bytes;
} McuFlashLayout;

/* ─── 系统生命周期与时基 ─── */
PlatformStatus Mcu_Init(void);                            /* [INIT] */
void Mcu_StartIrqs(void);                                 /* [INIT] */
uint32_t Mcu_TimeMs(void);                                /* [ATOMIC] */
uint32_t Mcu_CyclesNow(void);                             /* [ATOMIC] */
uint32_t Mcu_CyclesPerUs(void);                           /* [ATOMIC] */
uint32_t Mcu_CriticalEnter(void);                         /* [ANY] */
void Mcu_CriticalExit(uint32_t saved_mask);               /* [ANY] */
void Mcu_MemoryBarrier(void);                             /* [ANY] */
void Mcu_WatchdogKick(void);                              /* [SERVICE] */
void Mcu_TriggerOuterIrq(uint8_t axis);                   /* [FAST_ISR] */
void Mcu_RequestBootloader(uint32_t magic, uint32_t arg); /* [SERVICE] */
void Mcu_SystemReset(void);                               /* [SERVICE] */

/* ─── 功率级 PWM 与硬件刹车 ─── */
PlatformStatus Mcu_PwmConfigure(uint8_t axis, uint32_t freq_hz, uint16_t deadtime_ns); /* [INIT] */
void Mcu_PwmSetDuty(uint8_t axis, float duty_a, float duty_b, float duty_c); /* [FAST_ISR] */
void Mcu_PwmEnable(uint8_t axis);                                            /* [FAST_ISR] */
void Mcu_PwmDisable(uint8_t axis);                              /* [ANY] 立即高阻关波 */
void Mcu_PwmBrakeLowside(uint8_t axis);                         /* [FAST_ISR] 三下桥阻尼 */
void Mcu_PwmSelectPhases(uint8_t axis, uint8_t phase_mask_abc); /* [FAST_ISR] 单/两相选通 */
bool Mcu_PwmIsDisabled(uint8_t axis);                           /* [ATOMIC] 读寄存器确认关波 */
bool Mcu_PwmHwFaultActive(uint8_t axis);                        /* [FAST_ISR] BKIN 锁存状态 */
void Mcu_PwmHwFaultClear(uint8_t axis);                         /* [CTRL_ISR] 关波清错复位 */
void Mcu_BrakeResistorSetDuty(uint8_t axis, float duty);        /* [FAST_ISR] 母线泄放 PWM */

/* ─── ADC 原始码采样 ─── */
void Mcu_AdcReadFast(uint8_t axis, uint16_t raw_out[MCU_ADC_CH_COUNT]); /* [FAST_ISR] */
uint16_t Mcu_AdcReadSlow(uint8_t axis, McuAdcChannel channel);          /* [CTRL_ISR] */

/* ─── 多传感器片上原语 ─── */
void Mcu_SpiBeginXfer(uint8_t bus, const uint8_t *tx, uint8_t len); /* [FAST_ISR] 重叠传输发起 */
bool Mcu_SpiFinishXfer(uint8_t bus, uint8_t *rx, uint8_t len);      /* [FAST_ISR] 重叠传输收尾 */
uint32_t Mcu_AbzReadCounter(uint8_t axis);                          /* [FAST_ISR] 正交计数器 */
bool Mcu_AbzPollIndexCapture(uint8_t axis, uint32_t *captured);     /* [FAST_ISR] Z 脉冲锁存 */
uint8_t Mcu_HallReadState(uint8_t axis, uint32_t *edge_cycles);     /* [FAST_ISR] 3-bit 霍尔 */

/* ─── CAN / CAN-FD 总线 ─── */
PlatformStatus
Mcu_CanConfigure(uint8_t bus, uint32_t nominal_bps, uint32_t data_bps); /* [INIT/SERVICE] */
bool Mcu_CanPopRx(uint8_t bus, CanFrame *out_frame);                    /* [SERVICE] */
bool Mcu_CanPushTx(uint8_t bus, const CanFrame *frame);                 /* [SERVICE] */
void Mcu_CanPollRecovery(uint8_t bus);                                  /* [SERVICE] Bus-Off 恢复 */

/* ─── Flash 持久化与 XIP 原地映射 ─── */
const McuFlashLayout *Mcu_FlashGetLayout(void);                             /* [ATOMIC] */
const void *Mcu_FlashXipPtr(uint32_t addr);                                 /* [ATOMIC] */
PlatformStatus Mcu_FlashErasePage(uint32_t page_addr);                      /* [SERVICE] */
PlatformStatus Mcu_FlashWrite(uint32_t addr, const void *data, size_t len); /* [SERVICE] */

/* ─── 状态指示灯 ─── */
void Mcu_StatusLedSet(uint8_t pattern_code); /* [SERVICE] */

#endif /* MCU_HAL_H */
