#include "mcu_stm32g431_internal.h"

#include <stddef.h>
#include <string.h>

/*
 * [维2] STM32G431CBUx FDCAN1 驱动（纯冷路径 -Oz 非 LTO）：
 * - 负责 170 MHz 500K/2M 与 1M/5M 位时序配置、消息 RAM 布局、SPSC 接收环、TX FIFO 与 Bus-Off 恢复。
 */

#define G431_CAN_RX_RING_SIZE 16U

/* STM32G4 FDCAN 固定消息 RAM 偏移：28 标准 + 8 扩展过滤，3x72B RX0，3x72B RX1，3x8B TXE，3x72B TX */
#define G431_FDCAN_RX0_OFFSET (28U * 4U + 8U * 8U)
#define G431_FDCAN_TX_OFFSET (G431_FDCAN_RX0_OFFSET + 6U * 72U + 3U * 8U)
#define G431_FDCAN_RAM_WORDS ((G431_FDCAN_TX_OFFSET + 3U * 72U) / 4U)
#define G431_FDCAN_ELEM_BYTES 72U

static const uint8_t s_can_dlc_len[16] = {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

static CanFrame s_can_rx_ring[G431_CAN_RX_RING_SIZE];
static volatile uint8_t s_can_rx_head = 0U;
static volatile uint8_t s_can_rx_tail = 0U;
static bool s_can_started = false;

static bool fdcan_configure_internal(uint32_t nominal_bps, uint32_t data_bps)
{
    /* 170 MHz PCLK1，固定每比特 17 TQ (1 + 12 + 4)：支持 500K/2M (G431 默认) 与 1M/5M */
    uint32_t nbrp = (nominal_bps >= 1000000U) ? 10U : 20U;
    uint32_t dbrp = (data_bps >= 4000000U) ? 2U : 5U;

    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL_Msk) | RCC_CCIPR_FDCANSEL_1; /* PCLK1 */
    RCC->APB1ENR1 |= RCC_APB1ENR1_FDCANEN;
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    (void)RCC->APB1ENR1;

    McuG4_GpioConfigPin(GPIOB, 8U, 2U, 0U, 9U); /* PB8 FDCAN1_RX (AF9) */
    McuG4_GpioConfigPin(GPIOB, 9U, 2U, 0U, 9U); /* PB9 FDCAN1_TX (AF9) */

    NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
    FDCAN1->IE = 0U;
    FDCAN1->ILE = 0U;
    FDCAN1->CCCR &= ~FDCAN_CCCR_CSR;
    if (!McuG4_WaitRegBits(&FDCAN1->CCCR, FDCAN_CCCR_CSA, 0U))
    {
        return false;
    }
    FDCAN1->CCCR |= FDCAN_CCCR_INIT;
    if (!McuG4_WaitRegBits(&FDCAN1->CCCR, FDCAN_CCCR_INIT, FDCAN_CCCR_INIT))
    {
        return false;
    }
    FDCAN1->CCCR |= FDCAN_CCCR_CCE;
    FDCAN_CONFIG->CKDIV = 0U;
    FDCAN1->CCCR = (FDCAN1->CCCR & ~(FDCAN_CCCR_DAR | FDCAN_CCCR_TXP | FDCAN_CCCR_TEST |
                                     FDCAN_CCCR_MON | FDCAN_CCCR_ASM)) |
                   FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE | FDCAN_CCCR_PXHD;
    FDCAN1->NBTP = ((1U - 1U) << FDCAN_NBTP_NSJW_Pos) | ((12U - 1U) << FDCAN_NBTP_NTSEG1_Pos) |
                   ((4U - 1U) << FDCAN_NBTP_NTSEG2_Pos) | ((nbrp - 1U) << FDCAN_NBTP_NBRP_Pos);
    FDCAN1->DBTP = ((1U - 1U) << FDCAN_DBTP_DSJW_Pos) | ((12U - 1U) << FDCAN_DBTP_DTSEG1_Pos) |
                   ((4U - 1U) << FDCAN_DBTP_DTSEG2_Pos) | ((dbrp - 1U) << FDCAN_DBTP_DBRP_Pos);
    FDCAN1->TXBC = 0U; /* TX FIFO 模式 */

    /* 清零消息 RAM；接收全部标准与扩展数据帧，拒收远程帧，由上层协议按节点过滤 */
    volatile uint32_t *ram = (volatile uint32_t *)SRAMCAN_BASE;
    for (uint32_t i = 0U; i < G431_FDCAN_RAM_WORDS; ++i)
    {
        ram[i] = 0U;
    }
    FDCAN1->RXGFC = FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;
    FDCAN1->IR = UINT32_MAX;
    FDCAN1->ILS = 0U;
    s_can_rx_head = 0U;
    s_can_rx_tail = 0U;

    NVIC_SetPriority(FDCAN1_IT0_IRQn, G431_IRQ_PRIO_CAN);
    NVIC_ClearPendingIRQ(FDCAN1_IT0_IRQn);
    NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    return true;
}

bool McuG4_CanInit(void)
{
    s_can_started = false;
    return fdcan_configure_internal(500000U, 2000000U);
}

void McuG4_CanStart(void)
{
    FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
    (void)McuG4_WaitRegBits(&FDCAN1->CCCR, FDCAN_CCCR_INIT, 0U);
    FDCAN1->IE = FDCAN_IE_RF0NE;
    FDCAN1->ILE = FDCAN_ILE_EINT0;
    s_can_started = true;
}

PlatformStatus Mcu_CanConfigure(uint8_t bus, uint32_t nominal_bps, uint32_t data_bps)
{
    if (bus != 0U)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    bool was_started = s_can_started;
    if (!fdcan_configure_internal(nominal_bps, data_bps))
    {
        return PLAT_ERR_IO;
    }
    if (was_started)
    {
        McuG4_CanStart();
    }
    return PLAT_OK;
}

bool Mcu_CanPopRx(uint8_t bus, CanFrame *out_frame)
{
    if (bus != 0U || out_frame == NULL || s_can_rx_tail == s_can_rx_head)
    {
        return false;
    }
    __DMB();
    *out_frame = s_can_rx_ring[s_can_rx_tail];
    __DMB();
    s_can_rx_tail = (uint8_t)((s_can_rx_tail + 1U) % G431_CAN_RX_RING_SIZE);
    return true;
}

bool Mcu_CanPushTx(uint8_t bus, const CanFrame *frame)
{
    if (bus != 0U || frame == NULL || !s_can_started || frame->dlc > 64U)
    {
        return false;
    }
    if ((FDCAN1->TXFQS & FDCAN_TXFQS_TFQF) != 0U)
    {
        return false;
    }
    uint8_t dlc_code = 0U;
    while (dlc_code < 15U && s_can_dlc_len[dlc_code] < frame->dlc)
    {
        ++dlc_code;
    }
    uint32_t idx = (FDCAN1->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    volatile uint32_t *tx =
        (volatile uint32_t *)(SRAMCAN_BASE + G431_FDCAN_TX_OFFSET + idx * G431_FDCAN_ELEM_BYTES);
    bool is_ext = (frame->flags & CAN_FRAME_FLAG_EXT_ID) != 0U;
    bool is_fdf = (frame->flags & CAN_FRAME_FLAG_FDF) != 0U;
    bool is_brs = (frame->flags & CAN_FRAME_FLAG_BRS) != 0U;

    tx[0] = is_ext ? ((1UL << 30U) | (frame->id & 0x1FFFFFFFU)) : ((frame->id & 0x7FFU) << 18U);
    tx[1] =
        ((uint32_t)dlc_code << 16U) | (is_fdf ? (1UL << 21U) : 0U) | (is_brs ? (1UL << 20U) : 0U);
    for (uint8_t off = 0U; off < frame->dlc; off += 4U)
    {
        uint32_t word = 0U;
        uint8_t cnt = (uint8_t)(frame->dlc - off);
        if (cnt > 4U)
        {
            cnt = 4U;
        }
        memcpy(&word, frame->data + off, cnt);
        tx[2U + (off / 4U)] = word;
    }
    __DMB();
    FDCAN1->TXBAR = (1UL << idx);
    return true;
}

void Mcu_CanPollRecovery(uint8_t bus)
{
    if (bus != 0U || !s_can_started)
    {
        return;
    }
    if ((FDCAN1->PSR & FDCAN_PSR_BO) != 0U || (FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0U)
    {
        FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
    }
}

void McuG4_OnCanRxIrq(void)
{
    uint32_t pending = FDCAN1->IR & FDCAN1->IE;
    FDCAN1->IR = pending;

    uint8_t budget = 4U;
    while (budget-- > 0U && (FDCAN1->RXF0S & FDCAN_RXF0S_F0FL) != 0U)
    {
        uint32_t idx = (FDCAN1->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
        volatile uint32_t *rx = (volatile uint32_t *)(SRAMCAN_BASE + G431_FDCAN_RX0_OFFSET +
                                                      idx * G431_FDCAN_ELEM_BYTES);
        uint32_t h0 = rx[0];
        uint32_t h1 = rx[1];
        bool is_ext = (h0 & (1UL << 30U)) != 0U;
        bool is_rtr = (h0 & (1UL << 29U)) != 0U;
        bool is_fdf = (h1 & (1UL << 21U)) != 0U;
        bool is_brs = (h1 & (1UL << 20U)) != 0U;
        uint8_t dlc_code = (uint8_t)((h1 >> 16U) & 0xFU);

        uint8_t next = (uint8_t)((s_can_rx_head + 1U) % G431_CAN_RX_RING_SIZE);
        if (!is_rtr && next != s_can_rx_tail)
        {
            CanFrame frame;
            memset(&frame, 0, sizeof(frame));
            frame.id = is_ext ? (h0 & 0x1FFFFFFFU) : ((h0 >> 18U) & 0x7FFU);
            frame.dlc = is_fdf ? s_can_dlc_len[dlc_code] : (dlc_code > 8U ? 8U : dlc_code);
            frame.flags =
                (uint8_t)((is_ext ? CAN_FRAME_FLAG_EXT_ID : 0U) |
                          (is_fdf ? CAN_FRAME_FLAG_FDF : 0U) | (is_brs ? CAN_FRAME_FLAG_BRS : 0U));
            for (uint8_t off = 0U; off < frame.dlc; off += 4U)
            {
                uint32_t word = rx[2U + (off / 4U)];
                uint8_t cnt = (uint8_t)(frame.dlc - off);
                if (cnt > 4U)
                {
                    cnt = 4U;
                }
                memcpy(frame.data + off, &word, cnt);
            }
            s_can_rx_ring[s_can_rx_head] = frame;
            __DMB();
            s_can_rx_head = next;
        }
        FDCAN1->RXF0A = idx;
    }
}
