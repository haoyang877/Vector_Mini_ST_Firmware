#include "at32f456_pins.h"
#include "mcu_hal.h"

#include "at32f456_can_timing.h"
#include "at32f45x.h"
#include "image_format.h"
#include "image_mailbox.h"

#include <stddef.h>
#include <string.h>

/*
 * [维2] AT32F456CCU7 实机芯片原语驱动层：
 * - 零物理单位换算：仅输出/写入原始 ADC/SPI/PWM/CAN/Flash 码。
 * - 20 kHz 热路径全直写寄存器（TMR1 / ADC1 / ADC2 / SPI2+DMA2 / DWT），由链接脚本置入 ER_FAST SRAM。
 * - 冷路径（时钟/外设初始化、Flash 擦写、CAN 位时序、OTA 邮箱）标记 noinline 留在 Flash。
 */

#if defined(__clang__)
#define AT32_COLD __attribute__((noinline, minsize))
#else
#define AT32_COLD __attribute__((noinline))
#endif

#define AT32_SPI_MAX_WORDS 3U
#define AT32_CAN_RX_RING_SIZE 16U
#define AT32_FLASH_WAIT_POLLS 1000000U
#define AT32_FLASH_ERR_FLAGS (FLASH_PRGMERR_FLAG | FLASH_EPPERR_FLAG)

extern const uint32_t __Vectors;

static const McuFlashLayout s_flash_layout = {
    .page_size_bytes = AT32_FLASH_SECTOR_BYTES,
    .write_align_bytes = 4U,
    .factory_page_addr = AT32_FLASH_FACTORY_ADDR,
    .factory_page_bytes = AT32_FLASH_FACTORY_BYTES,
    .user_page_a_addr = AT32_FLASH_USER_A_ADDR,
    .user_page_b_addr = AT32_FLASH_USER_B_ADDR,
    .user_page_bytes = AT32_FLASH_USER_BYTES,
};

static const uint8_t s_can_dlc_len[16] = {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

static volatile uint32_t s_time_ms = 0U;
static volatile uint16_t s_motor_ntc_raw = 0U;
static float s_pwm_period_f = (float)(AT32_CORE_HZ / (2U * 20000U));

/* SPI2 + DMA2 重叠传输半字缓冲区（MSB 优先 16-bit 帧） */
static volatile uint16_t s_spi_tx_hw[AT32_SPI_MAX_WORDS];
static volatile uint16_t s_spi_rx_hw[AT32_SPI_MAX_WORDS];
static const uint8_t *s_spi_cached_tx = NULL;
static uint8_t s_spi_cached_len = 0U;
static uint32_t s_spi_start_cycles = 0U;
static uint8_t s_spi_active_words = 0U;

/* CAN1 接收无锁单生产/单消费环形队列（CAN1_RX_IRQ 写，主循环 Protocol_Poll 读） */
static CanFrame s_can_rx_ring[AT32_CAN_RX_RING_SIZE];
static volatile uint8_t s_can_rx_head = 0U;
static volatile uint8_t s_can_rx_tail = 0U;
static bool s_can_started = false;
static bool s_flash_blocked = false;
static bool s_loader_present = false;

/* ─────────────────────────── 内部硬件初始化（冷路径） ─────────────────────────── */

static AT32_COLD void wait_crm_flag(uint32_t flag)
{
    while (crm_flag_get(flag) != SET)
    {
    }
}

static AT32_COLD void clock_init(void)
{
    flash_psr_set(FLASH_WAIT_CYCLE_5);
    crm_periph_clock_enable(CRM_PWC_PERIPH_CLOCK, TRUE);
    pwc_ldo_output_voltage_set(PWC_LDO_OUTPUT_1V3);
    crm_clock_source_enable(CRM_CLOCK_SOURCE_HEXT, TRUE);
    wait_crm_flag(CRM_HEXT_STABLE_FLAG);
    crm_pll_config(CRM_PLL_SOURCE_HEXT, AT32_PLL_MUL, AT32_PLL_PRE_DIV, CRM_PLL_FP_4);
    crm_clock_source_enable(CRM_CLOCK_SOURCE_PLL, TRUE);
    wait_crm_flag(CRM_PLL_STABLE_FLAG);
    crm_ahb_div_set(CRM_AHB_DIV_1);
    crm_apb1_div_set(CRM_APB1_DIV_1);
    crm_apb2_div_set(CRM_APB2_DIV_1);
    crm_apb3_div_set(CRM_APB3_DIV_4);
    crm_auto_step_mode_enable(TRUE);
    crm_sysclk_switch(CRM_SCLK_PLL);
    while (crm_sysclk_switch_status_get() != CRM_SCLK_PLL)
    {
    }
    crm_auto_step_mode_enable(FALSE);
    system_core_clock_update();
}

static AT32_COLD void status_led_init(void)
{
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    /* 低电平点亮：初始化全部拉高熄灭 */
    GPIOC->scr = (uint32_t)(GPIO_PINS_13 | GPIO_PINS_14);
    gpio_init_type pins;
    gpio_default_para_init(&pins);
    pins.gpio_pins = GPIO_PINS_13 | GPIO_PINS_14;
    pins.gpio_mode = GPIO_MODE_OUTPUT;
    pins.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    pins.gpio_pull = GPIO_PULL_NONE;
    pins.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
    gpio_init(GPIOC, &pins);
}

static AT32_COLD void pwm_init(uint32_t freq_hz, uint16_t deadtime_ns)
{
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, TRUE);
    tmr_reset(TMR1);

    /* 上电先将 6 路功率引脚下拉低并预置 SPI2 CS 高，杜绝毛刺直通 */
    gpio_bits_reset(GPIOA, GPIO_PINS_9 | GPIO_PINS_10 | GPIO_PINS_11);
    gpio_bits_reset(GPIOB, GPIO_PINS_0 | GPIO_PINS_1 | GPIO_PINS_4);
    gpio_bits_set(GPIOB, GPIO_PINS_12);

    gpio_init_type pins;
    gpio_default_para_init(&pins);
    pins.gpio_mode = GPIO_MODE_OUTPUT;
    pins.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    pins.gpio_pull = GPIO_PULL_DOWN;
    pins.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
    pins.gpio_pins = GPIO_PINS_9 | GPIO_PINS_10 | GPIO_PINS_11;
    gpio_init(GPIOA, &pins);
    pins.gpio_pins = GPIO_PINS_0 | GPIO_PINS_1 | GPIO_PINS_4;
    gpio_init(GPIOB, &pins);
    pins.gpio_pins = GPIO_PINS_12;
    pins.gpio_pull = GPIO_PULL_UP;
    gpio_init(GPIOB, &pins);

    uint32_t period = AT32_CORE_HZ / (2U * freq_hz);
    s_pwm_period_f = (float)period;
    tmr_base_init(TMR1, period, 0U);
    tmr_cnt_dir_set(TMR1, TMR_COUNT_TWO_WAY_2);
    tmr_clock_source_div_set(TMR1, TMR_CLOCK_DIV1);
    tmr_period_buffer_enable(TMR1, TRUE);

    tmr_output_config_type output;
    tmr_output_default_para_init(&output);
    output.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
    output.oc_output_state = FALSE;
    output.occ_output_state = FALSE;
    output.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
    output.occ_polarity = TMR_OUTPUT_ACTIVE_HIGH;
    output.oc_idle_state = FALSE;
    output.occ_idle_state = FALSE;

    const tmr_channel_select_type chs[3] = {
        TMR_SELECT_CHANNEL_2, TMR_SELECT_CHANNEL_3, TMR_SELECT_CHANNEL_4};
    for (unsigned i = 0U; i < 3U; ++i)
    {
        tmr_output_channel_config(TMR1, chs[i], &output);
        tmr_channel_value_set(TMR1, chs[i], period / 2U);
        tmr_output_channel_buffer_enable(TMR1, chs[i], TRUE);
    }

    uint32_t dt_counts = ((AT32_CORE_HZ / 1000000U) * (uint32_t)deadtime_ns) / 1000U;
    if (dt_counts > 127U)
    {
        dt_counts = 127U;
    }
    tmr_brkdt_config_type brkdt;
    tmr_brkdt_default_para_init(&brkdt);
    brkdt.auto_output_enable = FALSE;
    brkdt.fcsoen_state = TRUE;
    brkdt.fcsodis_state = TRUE;
    brkdt.brk_enable = FALSE;
    brkdt.deadtime = (uint8_t)dt_counts;
    tmr_brkdt_config(TMR1, &brkdt);
    tmr_output_enable(TMR1, FALSE);

    /* CH1 专供内部 ADC 触发，无外部引脚输出 */
    tmr_output_config_type trig;
    tmr_output_default_para_init(&trig);
    trig.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_B;
    trig.oc_output_state = FALSE;
    trig.occ_output_state = FALSE;
    tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_1, &trig);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, (AT32_CORE_HZ * 9U) / (20U * freq_hz));
    tmr_primary_mode_select(TMR1, TMR_PRIMARY_SEL_C1ORAW);

    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE9, GPIO_MUX_1);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE10, GPIO_MUX_1);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE11, GPIO_MUX_1);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE0, GPIO_MUX_1);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE1, GPIO_MUX_1);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE4, GPIO_MUX_1);

    pins.gpio_mode = GPIO_MODE_MUX;
    pins.gpio_pull = GPIO_PULL_DOWN;
    pins.gpio_pins = GPIO_PINS_9 | GPIO_PINS_10 | GPIO_PINS_11;
    gpio_init(GPIOA, &pins);
    pins.gpio_pins = GPIO_PINS_0 | GPIO_PINS_1 | GPIO_PINS_4;
    gpio_init(GPIOB, &pins);
}

static AT32_COLD void slow_timer_init(void)
{
    crm_periph_clock_enable(CRM_TMR6_PERIPH_CLOCK, TRUE);
    tmr_reset(TMR6);
    tmr_base_init(TMR6, (1000000U / AT32_SLOW_TIMER_HZ) - 1U, (AT32_CORE_HZ / 1000000U) - 1U);
    tmr_primary_mode_select(TMR6, TMR_PRIMARY_SEL_OVERFLOW);
    tmr_flag_clear(TMR6, TMR_OVF_FLAG);
}

static AT32_COLD void adc_calibrate(adc_type *adc)
{
    adc_enable(adc, TRUE);
    while (adc_flag_get(adc, ADC_RDY_FLAG) == RESET)
    {
    }
    adc_calibration_init(adc);
    while (adc_calibration_init_status_get(adc) != RESET)
    {
    }
    adc_calibration_start(adc);
    while (adc_calibration_status_get(adc) != RESET)
    {
    }
}

static AT32_COLD void adc_init(void)
{
    crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_ADC2_PERIPH_CLOCK, TRUE);

    gpio_init_type gpio;
    gpio_default_para_init(&gpio);
    gpio.gpio_mode = GPIO_MODE_ANALOG;
    gpio.gpio_pull = GPIO_PULL_NONE;
    gpio.gpio_pins = GPIO_PINS_0 | GPIO_PINS_1 | GPIO_PINS_2 | GPIO_PINS_3 | GPIO_PINS_4 |
                     GPIO_PINS_5 | GPIO_PINS_6 | GPIO_PINS_7;
    gpio_init(GPIOA, &gpio);

    adc_reset();
    adc_common_config_type common;
    adc_common_default_para_init(&common);
    common.combine_mode = ADC_INDEPENDENT_MODE;
    common.div = ADC_HCLK_DIV_3; /* 180 MHz / 3 = 60 MHz */
    common.common_dma_mode = ADC_COMMON_DMAMODE_DISABLE;
    common.tempervintrv_state = FALSE;
    adc_common_config(&common);

    adc_base_config_type base;
    adc_base_default_para_init(&base);
    base.sequence_mode = TRUE;
    base.repeat_mode = FALSE;
    base.data_align = ADC_RIGHT_ALIGNMENT;
    base.ordinary_channel_length = 1U;
    adc_base_config(ADC1, &base);
    adc_base_config(ADC2, &base);
    adc_resolution_set(ADC1, ADC_RESOLUTION_12B);
    adc_resolution_set(ADC2, ADC_RESOLUTION_12B);

    /* ADC1 抢占序列：PA0/1/2 相电流 + PA3 母线电压，4x 硬件累加不右移 (0..16380) */
    adc_preempt_channel_length_set(ADC1, 4U);
    adc_preempt_channel_set(ADC1, ADC_CHANNEL_0, 1U, ADC_SAMPLETIME_12_5);
    adc_preempt_channel_set(ADC1, ADC_CHANNEL_1, 2U, ADC_SAMPLETIME_12_5);
    adc_preempt_channel_set(ADC1, ADC_CHANNEL_2, 3U, ADC_SAMPLETIME_12_5);
    adc_preempt_channel_set(ADC1, ADC_CHANNEL_3, 4U, ADC_SAMPLETIME_2_5);
    adc_oversample_ratio_shift_set(ADC1, ADC_OVERSAMPLE_RATIO_4, ADC_OVERSAMPLE_SHIFT_0);
    adc_preempt_oversample_enable(ADC1, TRUE);
    adc_preempt_conversion_trigger_set(
        ADC1, ADC_PREEMPT_TRIG_TMR1TRGOUT, ADC_PREEMPT_TRIG_EDGE_NONE);
    adc_convert_fail_auto_abort_enable(ADC1, TRUE);

    /* ADC2 抢占序列：PA4 母线电流 + PA5/PA6 线性霍尔 SIN/COS（单次 12-bit） */
    adc_preempt_channel_length_set(ADC2, 3U);
    adc_preempt_channel_set(ADC2, ADC_CHANNEL_4, 1U, ADC_SAMPLETIME_47_5);
    adc_preempt_channel_set(ADC2, ADC_CHANNEL_5, 2U, ADC_SAMPLETIME_47_5);
    adc_preempt_channel_set(ADC2, ADC_CHANNEL_6, 3U, ADC_SAMPLETIME_47_5);
    adc_preempt_oversample_enable(ADC2, FALSE);
    adc_preempt_conversion_trigger_set(
        ADC2, ADC_PREEMPT_TRIG_TMR1TRGOUT, ADC_PREEMPT_TRIG_EDGE_NONE);
    adc_convert_fail_auto_abort_enable(ADC2, TRUE);

    /* ADC2 普通序列：PA7 电机绕组 NTC，由 TMR6 2 kHz 触发 */
    adc_ordinary_channel_set(ADC2, ADC_CHANNEL_7, 1U, ADC_SAMPLETIME_640_5);
    adc_ordinary_conversion_trigger_set(
        ADC2, ADC_ORDINARY_TRIG_TMR6TRGOUT, ADC_ORDINARY_TRIG_EDGE_NONE);

    adc_calibrate(ADC1);
    adc_calibrate(ADC2);

    adc_interrupt_enable(ADC1, ADC_PCCE_INT, TRUE);
    NVIC_SetPriority(ADC1_2_IRQn, AT32_IRQ_PRIO_ADC);
    NVIC_EnableIRQ(ADC1_2_IRQn);
}

static AT32_COLD void adc_start_triggers(void)
{
    adc_flag_clear(ADC1, ADC_PCCE_FLAG | ADC_TCF_FLAG | ADC_OCCO_FLAG | ADC_OCCE_FLAG);
    adc_flag_clear(ADC2, ADC_PCCE_FLAG | ADC_TCF_FLAG | ADC_OCCO_FLAG | ADC_OCCE_FLAG);
    NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    adc_ordinary_conversion_trigger_set(
        ADC2, ADC_ORDINARY_TRIG_TMR6TRGOUT, ADC_ORDINARY_TRIG_EDGE_RISING);
    adc_preempt_conversion_trigger_set(
        ADC1, ADC_PREEMPT_TRIG_TMR1TRGOUT, ADC_PREEMPT_TRIG_EDGE_RISING);
    adc_preempt_conversion_trigger_set(
        ADC2, ADC_PREEMPT_TRIG_TMR1TRGOUT, ADC_PREEMPT_TRIG_EDGE_RISING);
}

static AT32_COLD void adc_stop_triggers(void)
{
    adc_preempt_conversion_trigger_set(
        ADC1, ADC_PREEMPT_TRIG_TMR1TRGOUT, ADC_PREEMPT_TRIG_EDGE_NONE);
    adc_preempt_conversion_trigger_set(
        ADC2, ADC_PREEMPT_TRIG_TMR1TRGOUT, ADC_PREEMPT_TRIG_EDGE_NONE);
    adc_ordinary_conversion_trigger_set(
        ADC2, ADC_ORDINARY_TRIG_TMR6TRGOUT, ADC_ORDINARY_TRIG_EDGE_NONE);
    adc_conversion_stop(ADC2);
    adc_conversion_stop(ADC1);
    while (adc_conversion_stop_status_get(ADC1) != RESET ||
           adc_conversion_stop_status_get(ADC2) != RESET)
    {
    }
}

static AT32_COLD void spi_encoder_init(void)
{
    crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_SPI2_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_DMA2_PERIPH_CLOCK, TRUE);

    gpio_bits_set(GPIOB, GPIO_PINS_12);
    gpio_init_type pins;
    gpio_default_para_init(&pins);
    pins.gpio_mode = GPIO_MODE_OUTPUT;
    pins.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    pins.gpio_pull = GPIO_PULL_UP;
    pins.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
    pins.gpio_pins = GPIO_PINS_12;
    gpio_init(GPIOB, &pins);

    pins.gpio_mode = GPIO_MODE_MUX;
    pins.gpio_pins = GPIO_PINS_13 | GPIO_PINS_14 | GPIO_PINS_15;
    gpio_init(GPIOB, &pins);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE13, GPIO_MUX_5);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE14, GPIO_MUX_5);
    gpio_pin_mux_config(GPIOB, GPIO_PINS_SOURCE15, GPIO_MUX_5);

    spi_i2s_reset(SPI2);
    spi_init_type spi;
    spi_default_para_init(&spi);
    spi.transmission_mode = SPI_TRANSMIT_FULL_DUPLEX;
    spi.master_slave_mode = SPI_MODE_MASTER;
    spi.mclk_freq_division = SPI_MCLK_DIV_16; /* 180 MHz / 16 = 11.25 MHz (MT6835 上限 16 MHz) */
    spi.first_bit_transmission = SPI_FIRST_BIT_MSB;
    spi.frame_bit_num = SPI_FRAME_16BIT;
    spi.clock_polarity = SPI_CLOCK_POLARITY_HIGH;
    spi.clock_phase = SPI_CLOCK_PHASE_2EDGE;
    spi.cs_mode_selection = SPI_CS_SOFTWARE_MODE;
    spi_init(SPI2, &spi);
    spi_software_cs_internal_level_set(SPI2, SPI_SWCS_INTERNAL_LEVEL_HIGHT);
    spi_enable(SPI2, TRUE);

    dma_reset(DMA2_CHANNEL1);
    dma_reset(DMA2_CHANNEL2);
    dma_init_type cfg;
    dma_default_para_init(&cfg);
    cfg.peripheral_base_addr = (uint32_t)(uintptr_t)&SPI2->dt;
    cfg.direction = DMA_DIR_PERIPHERAL_TO_MEMORY;
    cfg.memory_base_addr = (uint32_t)(uintptr_t)s_spi_rx_hw;
    cfg.buffer_size = AT32_SPI_MAX_WORDS;
    cfg.peripheral_data_width = DMA_PERIPHERAL_DATA_WIDTH_HALFWORD;
    cfg.memory_data_width = DMA_MEMORY_DATA_WIDTH_HALFWORD;
    cfg.memory_inc_enable = TRUE;
    cfg.priority = DMA_PRIORITY_HIGH;
    dma_init(DMA2_CHANNEL1, &cfg);

    cfg.direction = DMA_DIR_MEMORY_TO_PERIPHERAL;
    cfg.memory_base_addr = (uint32_t)(uintptr_t)s_spi_tx_hw;
    cfg.priority = DMA_PRIORITY_MEDIUM;
    dma_init(DMA2_CHANNEL2, &cfg);

    dmamux_enable(DMA2, TRUE);
    dmamux_init(DMA2MUX_CHANNEL1, DMAMUX_DMAREQ_ID_SPI2_RX);
    dmamux_init(DMA2MUX_CHANNEL2, DMAMUX_DMAREQ_ID_SPI2_TX);
}

static AT32_COLD void can_apply_profile(uint8_t profile)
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

static AT32_COLD void can_init(void)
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

/* ─────────────────────────── 系统生命周期与时基 ─────────────────────────── */

AT32_COLD PlatformStatus Mcu_Init(void)
{
    /* 若以 LoaderApp 方式从 0x08004000 启动，立即将中断向量表重定位到 APP 起始地址 */
    if ((uint32_t)(uintptr_t)&__Vectors == AT32_LOADER_APP_BASE)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        SCB->VTOR = AT32_LOADER_APP_BASE;
        __DSB();
        __ISB();
        __set_PRIMASK(primask);
        s_loader_present = true;
    }

    clock_init();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    status_led_init();
    pwm_init(20000U, 200U);
    slow_timer_init();
    adc_init();
    spi_encoder_init();
    can_init();
    return PLAT_OK;
}

AT32_COLD void Mcu_StartIrqs(void)
{
    (void)SysTick_Config(AT32_CORE_HZ / 1000U);
    NVIC_SetPriority(SysTick_IRQn, AT32_IRQ_PRIO_SYSTICK);
    NVIC_SetPriority(PendSV_IRQn, AT32_IRQ_PRIO_OUTER);

    tmr_flag_clear(TMR6, TMR_OVF_FLAG);
    tmr_interrupt_enable(TMR6, TMR_OVF_INT, TRUE);
    NVIC_SetPriority(TMR6_DAC_GLOBAL_IRQn, AT32_IRQ_PRIO_TMR6);
    NVIC_EnableIRQ(TMR6_DAC_GLOBAL_IRQn);

    /* 启动 CAN1 收发与 RX 中断 */
    CAN1->ctrlstat_bit.reset = FALSE;
    CAN1->lbtcfg = (CAN1->lbtcfg & ~0x77000000U) | ((uint32_t)CAN_RE_TRANS_TIMES_1 << 28U) |
                   ((uint32_t)CAN_RE_ARBI_TIMES_UNLIMIT << 24U);
    CAN1->inten |= CAN_RIE_INT;
    s_can_started = true;

    adc_start_triggers();
    tmr_counter_enable(TMR1, TRUE);
    tmr_counter_enable(TMR6, TRUE);
}

uint32_t Mcu_TimeMs(void)
{
    return s_time_ms;
}

PLAT_FAST_FUNC uint32_t Mcu_CyclesNow(void)
{
    return DWT->CYCCNT;
}

uint32_t Mcu_CyclesPerUs(void)
{
    return AT32_CORE_HZ / 1000000U;
}

PLAT_FAST_FUNC uint32_t Mcu_CriticalEnter(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

PLAT_FAST_FUNC void Mcu_CriticalExit(uint32_t saved_mask)
{
    __set_PRIMASK(saved_mask);
}

PLAT_FAST_FUNC void Mcu_MemoryBarrier(void)
{
    __DMB();
}

void Mcu_WatchdogKick(void)
{
    WDT->cmd = 0xAAAAU;
}

PLAT_FAST_FUNC void Mcu_TriggerOuterIrq(uint8_t axis)
{
    (void)axis;
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}

AT32_COLD void Mcu_RequestBootloader(uint32_t magic, uint32_t arg)
{
    (void)magic;
    Mcu_PwmDisable(0U);
    if (!s_loader_present || !Mcu_PwmIsDisabled(0U))
    {
        return;
    }
    /* 等待 Type 56 READY 回复帧物理发送完毕再复位进 Loader，避免主机丢 ACK */
    uint32_t tx_wait_start = s_time_ms;
    while (CAN1->ctrlstat_bit.tpe && (uint32_t)(s_time_ms - tx_wait_start) < 20U)
    {
    }
    BootMailboxMessage msg = {.command = YG_BOOT_ENTER, .node = (arg & 0xFFU)};
    uint8_t raw[YGIM_BYTES];
    if (!BootMailbox_Encode(&msg, raw))
    {
        return;
    }
    volatile uint8_t *mailbox = (volatile uint8_t *)(uintptr_t)AT32_BOOT_MAILBOX_ADDR;
    *(volatile uint32_t *)mailbox = 0U;
    __DMB();
    for (uint32_t i = 4U; i < YGIM_BYTES; ++i)
    {
        mailbox[i] = raw[i];
    }
    __DMB();
    *(volatile uint32_t *)mailbox = YGIM_MAGIC;
    __DSB();
    NVIC_SystemReset();
}

AT32_COLD void Mcu_SystemReset(void)
{
    Mcu_PwmDisable(0U);
    __DSB();
    NVIC_SystemReset();
}

/* ─────────────────────────── 功率级 PWM 与硬件刹车 ─────────────────────────── */

AT32_COLD PlatformStatus Mcu_PwmConfigure(uint8_t axis, uint32_t freq_hz, uint16_t deadtime_ns)
{
    if (axis != 0U || freq_hz < 10000U || freq_hz > 40000U)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    Mcu_PwmDisable(0U);
    uint32_t period = AT32_CORE_HZ / (2U * freq_hz);
    s_pwm_period_f = (float)period;
    TMR1->pr = period;
    TMR1->c1dt = (AT32_CORE_HZ * 9U) / (20U * freq_hz);
    TMR1->c2dt = period / 2U;
    TMR1->c3dt = period / 2U;
    TMR1->c4dt = period / 2U;

    uint32_t dt_counts = ((AT32_CORE_HZ / 1000000U) * (uint32_t)deadtime_ns) / 1000U;
    if (dt_counts > 127U)
    {
        dt_counts = 127U;
    }
    TMR1->brk = (TMR1->brk & ~0xFFU) | dt_counts;
    return PLAT_OK;
}

PLAT_FAST_FUNC void Mcu_PwmSetDuty(uint8_t axis, float duty_a, float duty_b, float duty_c)
{
    (void)axis;
    float period = s_pwm_period_f;
    TMR1->c2dt = (uint16_t)(duty_a * period);
    TMR1->c3dt = (uint16_t)(duty_b * period);
    TMR1->c4dt = (uint16_t)(duty_c * period);
}

PLAT_FAST_FUNC void Mcu_PwmEnable(uint8_t axis)
{
    (void)axis;
    TMR1->cctrl |= AT32_PWM_ALL_PHASE_MASK;
    TMR1->brk |= AT32_PWM_MOE_MASK;
}

PLAT_FAST_FUNC void Mcu_PwmDisable(uint8_t axis)
{
    (void)axis;
    TMR1->brk &= ~AT32_PWM_MOE_MASK;
    TMR1->cctrl &= ~AT32_PWM_ALL_PHASE_MASK;
}

AT32_COLD void Mcu_PwmBrakeLowside(uint8_t axis)
{
    (void)axis;
    TMR1->c2dt = 0U;
    TMR1->c3dt = 0U;
    TMR1->c4dt = 0U;
    TMR1->cctrl |= AT32_PWM_ALL_PHASE_MASK;
    TMR1->brk |= AT32_PWM_MOE_MASK;
}

AT32_COLD void Mcu_PwmSelectPhases(uint8_t axis, uint8_t phase_mask_abc)
{
    (void)axis;
    uint32_t ch = ((phase_mask_abc & 1U) != 0U ? AT32_PWM_PHASE_A_MASK : 0U) |
                  ((phase_mask_abc & 2U) != 0U ? AT32_PWM_PHASE_B_MASK : 0U) |
                  ((phase_mask_abc & 4U) != 0U ? AT32_PWM_PHASE_C_MASK : 0U);
    TMR1->cctrl = (TMR1->cctrl & ~AT32_PWM_ALL_PHASE_MASK) | ch;
    if (ch != 0U)
    {
        TMR1->brk |= AT32_PWM_MOE_MASK;
    }
    else
    {
        TMR1->brk &= ~AT32_PWM_MOE_MASK;
    }
}

PLAT_FAST_FUNC bool Mcu_PwmIsDisabled(uint8_t axis)
{
    (void)axis;
    return (TMR1->cctrl & AT32_PWM_ALL_PHASE_MASK) == 0U || (TMR1->brk & AT32_PWM_MOE_MASK) == 0U;
}

PLAT_FAST_FUNC bool Mcu_PwmHwFaultActive(uint8_t axis)
{
    (void)axis;
    return (TMR1->ists & TMR_BRK_FLAG) != 0U;
}

void Mcu_PwmHwFaultClear(uint8_t axis)
{
    (void)axis;
    TMR1->ists = (uint32_t)~TMR_BRK_FLAG;
}

void Mcu_BrakeResistorSetDuty(uint8_t axis, float duty)
{
    (void)axis;
    (void)duty;
}

/* ─────────────────────────── ADC 原始码采样 ─────────────────────────── */

PLAT_FAST_FUNC void Mcu_AdcReadFast(uint8_t axis, uint16_t raw_out[MCU_ADC_CH_COUNT])
{
    (void)axis;
    raw_out[MCU_ADC_IA] = (uint16_t)ADC1->pdt1;
    raw_out[MCU_ADC_IB] = (uint16_t)ADC1->pdt2;
    raw_out[MCU_ADC_IC] = (uint16_t)ADC1->pdt3;
    raw_out[MCU_ADC_VBUS] = (uint16_t)ADC1->pdt4;
    raw_out[MCU_ADC_IBUS] = (uint16_t)ADC2->pdt1;
    raw_out[MCU_ADC_TEMP_MOSFET] = 0U;
    raw_out[MCU_ADC_TEMP_MOTOR] = s_motor_ntc_raw;
    raw_out[MCU_ADC_AUX_SIN] = (uint16_t)ADC2->pdt2;
    raw_out[MCU_ADC_AUX_COS] = (uint16_t)ADC2->pdt3;
}

uint16_t Mcu_AdcReadSlow(uint8_t axis, McuAdcChannel channel)
{
    (void)axis;
    if (channel == MCU_ADC_TEMP_MOTOR)
    {
        return s_motor_ntc_raw;
    }
    return 0U;
}

/* ─────────────────────────── SPI2 + DMA2 重叠编码器采样 ─────────────────────────── */

static inline void spi_cs_delay(void)
{
    __NOP();
    __NOP();
    __NOP();
    __NOP();
}

PLAT_FAST_FUNC void Mcu_SpiBeginXfer(uint8_t bus, const uint8_t *tx, uint8_t len)
{
    if (bus != 0U || tx == NULL || len == 0U || len > (AT32_SPI_MAX_WORDS * 2U))
    {
        s_spi_active_words = 0U;
        return;
    }
    uint8_t words = (uint8_t)((len + 1U) >> 1U);
    if (tx != s_spi_cached_tx || len != s_spi_cached_len)
    {
        for (uint8_t i = 0U; i < words; ++i)
        {
            uint8_t hi = tx[i * 2U];
            uint8_t lo = (uint8_t)((i * 2U + 1U) < len ? tx[i * 2U + 1U] : 0U);
            s_spi_tx_hw[i] = (uint16_t)(((uint16_t)hi << 8U) | (uint16_t)lo);
        }
        s_spi_cached_tx = tx;
        s_spi_cached_len = len;
    }
    s_spi_active_words = words;

    DMA2->clr = 0xFFU;
    DMA2_CHANNEL1->dtcnt = words;
    DMA2_CHANNEL2->dtcnt = words;
    GPIOB->clr = GPIO_PINS_12;
    spi_cs_delay();
    __DMB();
    s_spi_start_cycles = DWT->CYCCNT;
    DMA2_CHANNEL1->ctrl |= 1U;
    DMA2_CHANNEL2->ctrl |= 1U;
    SPI2->ctrl2 |= 3U;
}

static AT32_COLD void spi_recover_timeout(void)
{
    spi_enable(SPI2, FALSE);
    (void)SPI2->dt;
    (void)SPI2->sts;
    spi_cs_delay();
    GPIOB->scr = GPIO_PINS_12;
    spi_enable(SPI2, TRUE);
    s_spi_active_words = 0U;
}

PLAT_FAST_FUNC bool Mcu_SpiFinishXfer(uint8_t bus, uint8_t *rx, uint8_t len)
{
    if (bus != 0U || rx == NULL || s_spi_active_words == 0U)
    {
        return false;
    }
    uint32_t timeout = 4U * (uint32_t)s_spi_active_words * 16U * 16U;
    bool timed_out = false;
    while (DMA2_CHANNEL1->dtcnt != 0U || (SPI2->sts & SPI_I2S_BF_FLAG) != 0U)
    {
        if ((DWT->CYCCNT - s_spi_start_cycles) >= timeout)
        {
            timed_out = true;
            break;
        }
    }

    SPI2->ctrl2 &= ~3U;
    DMA2_CHANNEL2->ctrl &= ~1U;
    DMA2_CHANNEL1->ctrl &= ~1U;
    if (timed_out)
    {
        spi_recover_timeout();
        return false;
    }
    spi_cs_delay();
    GPIOB->scr = GPIO_PINS_12;

    __DMB();
    if (s_spi_active_words == 3U && len == 6U)
    {
        uint16_t w0 = s_spi_rx_hw[0];
        uint16_t w1 = s_spi_rx_hw[1];
        uint16_t w2 = s_spi_rx_hw[2];
        rx[0] = (uint8_t)(w0 >> 8U);
        rx[1] = (uint8_t)(w0 & 0xFFU);
        rx[2] = (uint8_t)(w1 >> 8U);
        rx[3] = (uint8_t)(w1 & 0xFFU);
        rx[4] = (uint8_t)(w2 >> 8U);
        rx[5] = (uint8_t)(w2 & 0xFFU);
    }
    else
    {
        for (uint8_t i = 0U; i < s_spi_active_words; ++i)
        {
            uint16_t hw = s_spi_rx_hw[i];
            if ((i * 2U) < len)
            {
                rx[i * 2U] = (uint8_t)(hw >> 8U);
            }
            if ((i * 2U + 1U) < len)
            {
                rx[i * 2U + 1U] = (uint8_t)(hw & 0xFFU);
            }
        }
    }
    s_spi_active_words = 0U;
    return true;
}

uint32_t Mcu_AbzReadCounter(uint8_t axis)
{
    (void)axis;
    return 0U;
}

bool Mcu_AbzPollIndexCapture(uint8_t axis, uint32_t *captured)
{
    (void)axis;
    (void)captured;
    return false;
}

uint8_t Mcu_HallReadState(uint8_t axis, uint32_t *edge_cycles)
{
    (void)axis;
    if (edge_cycles != NULL)
    {
        *edge_cycles = 0U;
    }
    return 0U;
}

/* ─────────────────────────── CAN-FD 总线收发与恢复 ─────────────────────────── */

AT32_COLD PlatformStatus Mcu_CanConfigure(uint8_t bus, uint32_t nominal_bps, uint32_t data_bps)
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
        CAN1->ctrlstat_bit.reset = FALSE;
        CAN1->lbtcfg = (CAN1->lbtcfg & ~0x77000000U) | ((uint32_t)CAN_RE_TRANS_TIMES_1 << 28U) |
                       ((uint32_t)CAN_RE_ARBI_TIMES_UNLIMIT << 24U);
        CAN1->inten |= CAN_RIE_INT;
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

AT32_COLD void Mcu_CanPollRecovery(uint8_t bus)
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

/* ─────────────────────────── Flash 5D 分仓擦写与 XIP ─────────────────────────── */

static AT32_COLD bool flash_wait_ready(bool require_odf)
{
    if (s_flash_blocked)
    {
        return false;
    }
    uint32_t polls = AT32_FLASH_WAIT_POLLS;
    while (flash_flag_get(FLASH_OBF_FLAG) != RESET)
    {
        if (--polls == 0U)
        {
            s_flash_blocked = true;
            return false;
        }
    }
    bool ok = flash_flag_get(AT32_FLASH_ERR_FLAGS) == RESET &&
              (!require_odf || flash_flag_get(FLASH_ODF_FLAG) != RESET);
    flash_flag_clear(FLASH_ODF_FLAG | AT32_FLASH_ERR_FLAGS);
    return ok;
}

const McuFlashLayout *Mcu_FlashGetLayout(void)
{
    return &s_flash_layout;
}

const void *Mcu_FlashXipPtr(uint32_t addr)
{
    if (addr < AT32_FLASH_FACTORY_ADDR || addr >= AT32_FLASH_END_ADDR)
    {
        return NULL;
    }
    return (const void *)(uintptr_t)addr;
}

AT32_COLD PlatformStatus Mcu_FlashErasePage(uint32_t page_addr)
{
    uint32_t erase_bytes = 0U;
    if (page_addr == AT32_FLASH_FACTORY_ADDR)
    {
        erase_bytes = AT32_FLASH_FACTORY_BYTES;
    }
    else if (page_addr == AT32_FLASH_USER_A_ADDR || page_addr == AT32_FLASH_USER_B_ADDR)
    {
        erase_bytes = AT32_FLASH_USER_BYTES;
    }
    else
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }

    if (__get_IPSR() != 0U)
    {
        return PLAT_ERR_DENIED_STATE;
    }
    if (s_flash_blocked)
    {
        return PLAT_ERR_IO;
    }

    uint32_t key = Mcu_CriticalEnter();
    if (!Mcu_PwmIsDisabled(0U))
    {
        Mcu_CriticalExit(key);
        return PLAT_ERR_DENIED_STATE;
    }

    bool ok = flash_wait_ready(false);
    if (ok)
    {
        flash_unlock();
        ok = !FLASH->ctrl_bit.oplk;
    }
    if (ok)
    {
        adc_stop_triggers();
        for (uint32_t off = 0U; ok && off < erase_bytes; off += AT32_FLASH_SECTOR_BYTES)
        {
            FLASH->ctrl_bit.secers = TRUE;
            FLASH->addr = page_addr + off;
            FLASH->ctrl_bit.erstr = TRUE;
            ok = flash_wait_ready(true);
            if (!s_flash_blocked)
            {
                FLASH->ctrl_bit.secers = FALSE;
            }
        }
        if (!s_flash_blocked)
        {
            flash_lock();
            adc_start_triggers();
        }
    }
    if (!ok)
    {
        Mcu_PwmDisable(0U);
    }
    Mcu_CriticalExit(key);
    return ok ? PLAT_OK : PLAT_ERR_IO;
}

AT32_COLD PlatformStatus Mcu_FlashWrite(uint32_t addr, const void *data, size_t len)
{
    if (data == NULL || len == 0U || (addr & 3U) != 0U || addr < AT32_FLASH_FACTORY_ADDR ||
        addr >= AT32_FLASH_END_ADDR || len > (size_t)(AT32_FLASH_END_ADDR - addr))
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }
    uintptr_t src = (uintptr_t)data;
    if (src >= AT32_FLASH_FACTORY_ADDR && src < AT32_FLASH_END_ADDR)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (__get_IPSR() != 0U)
    {
        return PLAT_ERR_DENIED_STATE;
    }
    if (s_flash_blocked)
    {
        return PLAT_ERR_IO;
    }

    uint32_t key = Mcu_CriticalEnter();
    if (!Mcu_PwmIsDisabled(0U))
    {
        Mcu_CriticalExit(key);
        return PLAT_ERR_DENIED_STATE;
    }

    bool ok = flash_wait_ready(false);
    if (ok)
    {
        flash_unlock();
        ok = !FLASH->ctrl_bit.oplk;
    }
    if (ok)
    {
        adc_stop_triggers();
        const uint8_t *bytes = (const uint8_t *)data;
        for (size_t off = 0U; ok && off < len; off += 4U)
        {
            uint32_t word = UINT32_MAX;
            size_t cnt = len - off;
            if (cnt > 4U)
            {
                cnt = 4U;
            }
            memcpy(&word, bytes + off, cnt);
            FLASH->ctrl_bit.fprgm = TRUE;
            *(volatile uint32_t *)(uintptr_t)(addr + (uint32_t)off) = word;
            ok = flash_wait_ready(true);
            if (!s_flash_blocked)
            {
                FLASH->ctrl_bit.fprgm = FALSE;
            }
        }
        if (!s_flash_blocked)
        {
            flash_lock();
            ok = ok && (memcmp((const void *)(uintptr_t)addr, data, len) == 0);
            adc_start_triggers();
        }
    }
    if (!ok)
    {
        Mcu_PwmDisable(0U);
    }
    Mcu_CriticalExit(key);
    return ok ? PLAT_OK : PLAT_ERR_IO;
}

/* ─────────────────────────── 状态灯与 ISR 片上钩子 ─────────────────────────── */

void Mcu_StatusLedSet(uint8_t pattern_code)
{
    bool red = (pattern_code == 3U || pattern_code == 4U);
    bool blue = (pattern_code == 1U || pattern_code == 4U);
    uint32_t on = (red ? (uint32_t)GPIO_PINS_13 : 0U) | (blue ? (uint32_t)GPIO_PINS_14 : 0U);
    /* 高 16 位清零拉低点亮，低 16 位置位拉高熄灭 */
    GPIOC->scr = (on << 16U) | ((uint32_t)(GPIO_PINS_13 | GPIO_PINS_14) & ~on);
}

PLAT_FAST_FUNC bool McuAt32_AdcCompleteFast(void)
{
    if ((ADC1->sts & ADC_PCCE_FLAG) == 0U)
    {
        return false;
    }
    if ((ADC2->sts & ADC_PCCE_FLAG) == 0U)
    {
        ADC1->sts = ~ADC_PCCE_FLAG;
        return false;
    }
    ADC1->sts = ~ADC_PCCE_FLAG;
    ADC2->sts = ~ADC_PCCE_FLAG;
    return true;
}

PLAT_FAST_FUNC void McuAt32_OnTmr6Irq(void)
{
    if ((TMR6->ists & TMR_OVF_FLAG) != 0U)
    {
        TMR6->ists = ~TMR_OVF_FLAG;
        if ((ADC2->sts & ADC_OCCE_FLAG) != 0U)
        {
            s_motor_ntc_raw = (uint16_t)ADC2->odt;
            ADC2->sts = ~(ADC_OCCE_FLAG | ADC_OCCO_FLAG);
        }
    }
}

PLAT_FAST_FUNC void McuAt32_OnSysTick(void)
{
    ++s_time_ms;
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

AT32_COLD void McuAt32_EmergencyHalt(void)
{
    __disable_irq();
    Mcu_PwmDisable(0U);
    __DSB();
    for (;;)
    {
        __WFI();
    }
}

static uint32_t read_be32_flash(const volatile uint8_t *p)
{
    return ((uint32_t)p[0] << 24U) | ((uint32_t)p[1] << 16U) | ((uint32_t)p[2] << 8U) |
           (uint32_t)p[3];
}

static bool descriptor_marker_valid(uint32_t offset, uint32_t magic)
{
    const volatile uint8_t *p =
        (const volatile uint8_t *)(uintptr_t)(AT32_LOADER_APP_BASE + 0x200U + offset);
    return read_be32_flash(p) == magic && read_be32_flash(p + 4U) == ~magic;
}

AT32_COLD void McuAt32_ReadUid(uint8_t uid[12])
{
    if (uid == NULL)
    {
        return;
    }
    const volatile uint32_t *words = (const volatile uint32_t *)0x1FFFF7E8U;
    for (uint32_t w = 0U; w < 3U; ++w)
    {
        uint32_t val = words[w];
        for (uint32_t b = 0U; b < 4U; ++b)
        {
            uid[w * 4U + b] = (uint8_t)(val >> (b * 8U));
        }
    }
}

AT32_COLD uint32_t McuAt32_ReadImageCrc32(void)
{
    if (!s_loader_present)
    {
        return 0U;
    }
    const volatile uint8_t *p =
        (const volatile uint8_t *)(uintptr_t)(AT32_LOADER_APP_BASE + 0x200U +
                                              YGI_DESCRIPTOR_CRC_OFFSET);
    return read_be32_flash(p);
}

AT32_COLD uint8_t McuAt32_GetBootState(void)
{
    if (!s_loader_present)
    {
        return 0U; /* Standalone */
    }
    bool confirmed = descriptor_marker_valid(YGI_ACTIVATION_OFFSET, YGI_ACTIVATION_MAGIC) &&
                     descriptor_marker_valid(YGI_ATTEMPT_OFFSET, YGI_ATTEMPT_MAGIC) &&
                     descriptor_marker_valid(YGI_CONFIRM_OFFSET, YGI_CONFIRM_MAGIC);
    return confirmed ? 1U : 2U; /* 1=ConfirmedApp, 2=TrialApp */
}

AT32_COLD bool McuAt32_ConfirmAppImage(uint32_t version, uint32_t crc32)
{
    if (!s_loader_present || !Mcu_PwmIsDisabled(0U))
    {
        return false;
    }
    const volatile uint8_t *desc =
        (const volatile uint8_t *)(uintptr_t)(AT32_LOADER_APP_BASE + 0x200U);
    if (read_be32_flash(desc + 28U) != version ||
        read_be32_flash(desc + YGI_DESCRIPTOR_CRC_OFFSET) != crc32 ||
        !descriptor_marker_valid(YGI_ACTIVATION_OFFSET, YGI_ACTIVATION_MAGIC) ||
        !descriptor_marker_valid(YGI_ATTEMPT_OFFSET, YGI_ATTEMPT_MAGIC))
    {
        return false;
    }
    if (McuAt32_GetBootState() == 1U)
    {
        return true;
    }
    uint32_t addr = AT32_LOADER_APP_BASE + 0x200U + YGI_CONFIRM_OFFSET;
    if (read_be32_flash((const volatile uint8_t *)(uintptr_t)addr) != UINT32_MAX ||
        read_be32_flash((const volatile uint8_t *)(uintptr_t)(addr + 4U)) != UINT32_MAX)
    {
        return false;
    }
    uint8_t raw[8];
    for (uint32_t i = 0U; i < 4U; ++i)
    {
        raw[i] = (uint8_t)(YGI_CONFIRM_MAGIC >> (24U - i * 8U));
        raw[i + 4U] = (uint8_t)(~YGI_CONFIRM_MAGIC >> (24U - i * 8U));
    }
    uint32_t words[2];
    memcpy(words, raw, sizeof(words));

    uint32_t key = Mcu_CriticalEnter();
    bool ok = Mcu_PwmIsDisabled(0U) && flash_wait_ready(false);
    if (ok)
    {
        flash_unlock();
        ok = !FLASH->ctrl_bit.oplk;
    }
    if (ok)
    {
        adc_stop_triggers();
        for (uint32_t i = 0U; ok && i < 2U; ++i)
        {
            FLASH->ctrl_bit.fprgm = TRUE;
            *(volatile uint32_t *)(uintptr_t)(addr + i * 4U) = words[i];
            ok = flash_wait_ready(true);
            if (!s_flash_blocked)
            {
                FLASH->ctrl_bit.fprgm = FALSE;
            }
        }
        if (!s_flash_blocked)
        {
            flash_lock();
            adc_start_triggers();
        }
    }
    Mcu_CriticalExit(key);
    return ok && McuAt32_GetBootState() == 1U;
}
