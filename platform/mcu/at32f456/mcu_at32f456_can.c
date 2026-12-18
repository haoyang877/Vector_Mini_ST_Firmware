#include "mcu_at32f456_internal.h"

#include "at32f456_can_timing.h"

#include <stddef.h>
#include <string.h>

/*
 * [维2] AT32F456CCU7 CAN1-FD 驱动（纯冷路径 -Oz 非 LTO）：
 * - 负责位时序配置、全通滤网、无锁 SPSC 接收环形队列、单 PTB 发送与 Bus-Off 自动恢复。
 */

#define AT32_CAN_RX_RING_SIZE 16U

static const uint8_t s_can_dlc_len[16] = {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

static CanFrame s_can_rx_ring[AT32_CAN_RX_RING_SIZE];
static volatile uint8_t s_can_rx_head = 0U;
static volatile uint8_t s_can_rx_tail = 0U;
static bool s_can_started = false;

static void can_apply_profile(uint8_t profile)
{
    At32CanTiming bits = At32Can_BitTiming(profile);
    can_bittime_type timing;
    can_bittime_default_para_init(&timing);
    timing.bittime_div = bits.divider;
    timing.ac_bts1_size = bits.nominal_seg1;
    timing.ac_bts2_size = bits.nominal_seg2;
    timing.ac_rsaw_size = bits.nominal_seg2;
    timing.fd_bts1_size = bits.data_seg1;
    timing.fd_bts2_size = bits.data_seg2;
    timing.fd_rsaw_size = bits.data_seg2;
    timing.fd_ssp_offset = bits.ssp_offset;
    can_bittime_set(CAN1, &timing);
}

void McuAt32_CanInit(void)
{
    crm_periph_clock_enable(CRM_CAN1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    crm_can_clock_select(CRM_CAN1, CRM_CAN_CLOCK_SOURCE_PCLK);
    can_reset(CAN1);
    can_software_reset(CAN1, TRUE);

    gpio_init_type pins;
    gpio_default_para_init(&pins);
    pins.gpio_mode = GPIO_MODE_MUX;
    pins.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    pins.gpio_pull = GPIO_PULL_NONE;
    pins.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
    pins.gpio_pins = GPIO_PINS_8 | GPIO_PINS_9;
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE8, GPIO_MUX_9);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE9, GPIO_MUX_9);
    gpio_init(GPIOB, &pins);

    can_apply_profile(CAN_BITRATE_DEFAULT_PROFILE);
    can_fd_iso_mode_enable(CAN1, TRUE);
    can_mode_set(CAN1, CAN_MODE_COMMUNICATE);
    can_receive_all_enable(CAN1, FALSE);
    can_rxbuf_overflow_mode_set(CAN1, CAN_RXBUF_OVERFLOW_BE_LOSE);

    /* 接收所有标准帧与扩展帧数据帧（AT32 掩码位 1=忽略、0=比较），由协议适配器按节点过滤 */
    can_filter_config_type filter;
    can_filter_default_para_init(&filter);
    filter.code_para.id_type = CAN_ID_STANDARD;
    filter.mask_para.id_type = TRUE;
    filter.code_para.frame_type = CAN_FRAME_DATA;
    filter.mask_para.frame_type = FALSE;
    filter.mask_para.id = 0x1FFFFFFFU;
    filter.mask_para.data_length = 0xFU;
    filter.mask_para.fd_format = TRUE;
    filter.mask_para.fd_rate_switch = TRUE;
    filter.mask_para.fd_error_state = TRUE;
    for (uint32_t i = 0U; i < 16U; ++i)
    {
        can_filter_enable(CAN1, (can_filter_type)i, FALSE);
    }
    can_filter_set(CAN1, CAN_FILTER_NUM_0, &filter);
    can_filter_enable(CAN1, CAN_FILTER_NUM_0, TRUE);

    can_interrupt_enable(CAN1, CAN_ALL_INT, FALSE);
    can_flag_clear(CAN1, CAN_TPIF_FLAG | CAN_AIF_FLAG | CAN_EIF_FLAG | CAN_EPIF_FLAG);
    NVIC_SetPriority(CAN1_RX_IRQn, AT32_IRQ_PRIO_CAN);
    NVIC_ClearPendingIRQ(CAN1_RX_IRQn);
    NVIC_EnableIRQ(CAN1_RX_IRQn);
    s_can_started = false;
}

void McuAt32_CanStart(void)
{
    CAN1->ctrlstat_bit.reset = FALSE;
    CAN1->lbtcfg = (CAN1->lbtcfg & ~0x77000000U) | ((uint32_t)CAN_RE_TRANS_TIMES_1 << 28U) |
                   ((uint32_t)CAN_RE_ARBI_TIMES_UNLIMIT << 24U);
    CAN1->inten |= CAN_RIE_INT;
    s_can_started = true;
}

PlatformStatus Mcu_CanConfigure(uint8_t bus, uint32_t nominal_bps, uint32_t data_bps)
{
    if (bus != 0U)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    uint32_t key = ((nominal_bps / 1000U) << 16U) | (data_bps / 1000U);
    uint8_t profile = CanBitrate_Profile(key);
    if (profile >= CAN_BITRATE_PROFILE_COUNT)
    {
        profile = CAN_BITRATE_DEFAULT_PROFILE;
    }
    bool was_running = s_can_started;
    CAN1->ctrlstat_bit.reset = TRUE;
    can_apply_profile(profile);
    if (was_running)
    {
        McuAt32_CanStart();
    }
    return PLAT_OK;
}

bool Mcu_CanPopRx(uint8_t bus, CanFrame *out_frame)
{
    if (bus != 0U || out_frame == NULL || s_can_rx_head == s_can_rx_tail)
    {
        return false;
    }
    *out_frame = s_can_rx_ring[s_can_rx_tail];
    __DMB();
    s_can_rx_tail = (uint8_t)((s_can_rx_tail + 1U) % AT32_CAN_RX_RING_SIZE);
    return true;
}

bool Mcu_CanPushTx(uint8_t bus, const CanFrame *frame)
{
    if (bus != 0U || frame == NULL || CAN1->ctrlstat_bit.tpe || CAN1->ctrlstat_bit.tpa)
    {
        return false;
    }
    uint8_t dlc = 0U;
    while (dlc < 15U && s_can_dlc_len[dlc] < frame->dlc)
    {
        ++dlc;
    }
    bool is_ext = (frame->flags & CAN_FRAME_FLAG_EXT_ID) != 0U;
    bool is_fdf = (frame->flags & CAN_FRAME_FLAG_FDF) != 0U || frame->dlc > 8U;
    bool is_brs = (frame->flags & CAN_FRAME_FLAG_BRS) != 0U;

    volatile uint8_t *ctrl = (volatile uint8_t *)&CAN1->ctrlstat;
    ctrl[1] &= 0x60U;
    CAN1->tbid = is_ext ? (frame->id & 0x1FFFFFFFU) : ((frame->id & 0x7FFU) << 18U);
    CAN1->tbfmt = 0U;
    CAN1->tbfmt_bit.ide = is_ext;
    CAN1->tbfmt_bit.rmf = FALSE;
    CAN1->tbfmt_bit.dlc = dlc;
    CAN1->tbfmt_bit.fdf = is_fdf;
    CAN1->tbfmt_bit.brs = is_brs;

    volatile uint32_t *tbdat = CAN1->tbdat;
    for (uint8_t off = 0U; off < frame->dlc; off += 4U)
    {
        uint32_t word = 0U;
        uint8_t cnt = (uint8_t)(frame->dlc - off);
        if (cnt > 4U)
        {
            cnt = 4U;
        }
        memcpy(&word, frame->data + off, cnt);
        tbdat[off / 4U] = word;
    }
    CAN1->tbtyp = 0U;
    CAN1->reserved8 = 0U;
    CAN1->sts = CAN_TPIF_FLAG | CAN_AIF_FLAG;
    ctrl[1] = (ctrl[1] & 0xE0U) | CAN_TRANSMIT_PTB;
    return true;
}

void Mcu_CanPollRecovery(uint8_t bus)
{
    if (bus != 0U || !s_can_started)
    {
        return;
    }
    if (CAN1->ctrlstat_bit.busoff)
    {
        CAN1->ctrlstat_bit.reset = TRUE;
        CAN1->ctrlstat_bit.reset = FALSE;
        CAN1->inten |= CAN_RIE_INT;
    }
}

void McuAt32_OnCanRxIrq(void)
{
    CAN1->sts = CAN_RIF_FLAG;
    while (CAN1->ctrlstat_bit.rstat != CAN_RXBUF_STATUS_EMPTY)
    {
        uint8_t next = (uint8_t)((s_can_rx_head + 1U) % AT32_CAN_RX_RING_SIZE);
        CanFrame frame;
        memset(&frame, 0, sizeof(frame));
        bool is_ext = CAN1->rbfmt_bit.ide != 0U;
        bool is_fdf = CAN1->rbfmt_bit.fdf != 0U;
        bool is_brs = CAN1->rbfmt_bit.brs != 0U;
        bool is_rmf = CAN1->rbfmt_bit.rmf != 0U;
        uint8_t dlc = CAN1->rbfmt_bit.dlc;
        frame.id = is_ext ? (CAN1->rbid & 0x1FFFFFFFU) : ((CAN1->rbid >> 18U) & 0x7FFU);
        frame.dlc = is_fdf ? s_can_dlc_len[dlc] : (dlc > 8U ? 8U : dlc);
        frame.flags =
            (uint8_t)((is_ext ? CAN_FRAME_FLAG_EXT_ID : 0U) | (is_fdf ? CAN_FRAME_FLAG_FDF : 0U) |
                      (is_brs ? CAN_FRAME_FLAG_BRS : 0U));
        volatile uint32_t *rbdat = CAN1->rbdat;
        for (uint8_t off = 0U; !is_rmf && off < frame.dlc; off += 4U)
        {
            uint32_t word = rbdat[off / 4U];
            uint8_t cnt = (uint8_t)(frame.dlc - off);
            if (cnt > 4U)
            {
                cnt = 4U;
            }
            memcpy(frame.data + off, &word, cnt);
        }
        volatile uint8_t *ctrl = (volatile uint8_t *)&CAN1->ctrlstat;
        ctrl[3] |= 0x10U;

        if (!is_rmf && next != s_can_rx_tail)
        {
            s_can_rx_ring[s_can_rx_head] = frame;
            __DMB();
            s_can_rx_head = next;
        }
    }
}
