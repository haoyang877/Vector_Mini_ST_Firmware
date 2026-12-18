#include "mcu_at32f456_internal.h"

#include <stddef.h>
#include <string.h>

/*
 * [维2] AT32F456CCU7 核心实时外设驱动（时钟 / TIM1 PWM / ADC1-2 / SPI2+DMA2 / DWT）：
 * - 零物理单位换算：仅输出/写入原始 ADC/SPI/PWM 寄存器码。
 * - 20 kHz 热路径全直写寄存器并放入 ER_FAST SRAM；冷路径初始化标记 PLAT_COLD_FUNC 留在 Flash。
 */

#define AT32_COLD PLAT_COLD_FUNC
#define AT32_SPI_MAX_WORDS 3U

extern const uint32_t __Vectors;

static volatile uint32_t s_time_ms = 0U;
static volatile uint16_t s_motor_ntc_raw = 0U;
static float s_pwm_period_f = (float)(AT32_CORE_HZ / (2U * 20000U));
static bool s_loader_present = false;

/* SPI2 + DMA2 重叠传输半字缓冲区（MSB 优先 16-bit 帧） */
static volatile uint16_t s_spi_tx_hw[AT32_SPI_MAX_WORDS];
static volatile uint16_t s_spi_rx_hw[AT32_SPI_MAX_WORDS];
static const uint8_t *s_spi_cached_tx = NULL;
static uint8_t s_spi_cached_len = 0U;
static uint32_t s_spi_start_cycles = 0U;
static uint8_t s_spi_active_words = 0U;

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

    /* CH1 专供内部 ADC1+ADC2 同源并行触发，无外部引脚输出：
     * 双 ADC 并行将三相 4x 采样总窗由 5.00 us 压至 3.33 us（Ia+Ib 0..1.67 us 同步，Ic 1.67..3.33 us），
     * 故取 300 ticks (1.67 us) 使三相窗严格关于 PWM 波峰居中，下桥采样上限提至 92.6%。 */
    uint32_t trig_cmp = (period > 350U) ? (period - 300U) : (period / 2U);
    tmr_output_config_type trig;
    tmr_output_default_para_init(&trig);
    trig.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_B;
    trig.oc_output_state = FALSE;
    trig.occ_output_state = FALSE;
    tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_1, &trig);
    tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, trig_cmp);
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

    /* ADC1 + ADC2 同源 TMR1_TRGOUT 硬件并行抢占采样（均开 4x 硬件累加不右移 0..16380）：
     * - t = 0.00..1.67 us：ADC1 采 PA0(Ia) 与 ADC2 采 PA1(Ib) 严格同拍并行（0.00 us 相间时刻差）；
     * - t = 1.67..3.33 us：ADC1 采 PA2(Ic)，同时 ADC2 采 PA4(Ibus)；三相电流总窗缩减 33.3%；
     * - t = 3.33..4.33 us：ADC1 完成 PA3(Vbus)；ADC2 继续采 PA5/PA6 4x 降噪线性霍尔至 6.27 us 并触发中断。 */
    adc_preempt_channel_length_set(ADC1, 3U);
    adc_preempt_channel_set(ADC1, ADC_CHANNEL_0, 1U, ADC_SAMPLETIME_12_5);
    adc_preempt_channel_set(ADC1, ADC_CHANNEL_2, 2U, ADC_SAMPLETIME_12_5);
    adc_preempt_channel_set(ADC1, ADC_CHANNEL_3, 3U, ADC_SAMPLETIME_2_5);
    adc_oversample_ratio_shift_set(ADC1, ADC_OVERSAMPLE_RATIO_4, ADC_OVERSAMPLE_SHIFT_0);
    adc_ordinary_oversample_enable(ADC1, FALSE);
    adc_preempt_oversample_enable(ADC1, TRUE);
    adc_preempt_conversion_trigger_set(
        ADC1, ADC_PREEMPT_TRIG_TMR1TRGOUT, ADC_PREEMPT_TRIG_EDGE_NONE);
    adc_convert_fail_auto_abort_enable(ADC1, TRUE);

    /* ADC2 抢占序列：PA1(Ib) + PA4(Ibus) + PA5/PA6(线性霍尔 SIN/COS)，普通通道 PA7(NTC) 保持单次 12-bit */
    adc_preempt_channel_length_set(ADC2, 4U);
    adc_preempt_channel_set(ADC2, ADC_CHANNEL_1, 1U, ADC_SAMPLETIME_12_5);
    adc_preempt_channel_set(ADC2, ADC_CHANNEL_4, 2U, ADC_SAMPLETIME_6_5);
    adc_preempt_channel_set(ADC2, ADC_CHANNEL_5, 3U, ADC_SAMPLETIME_12_5);
    adc_preempt_channel_set(ADC2, ADC_CHANNEL_6, 4U, ADC_SAMPLETIME_12_5);
    adc_oversample_ratio_shift_set(ADC2, ADC_OVERSAMPLE_RATIO_4, ADC_OVERSAMPLE_SHIFT_0);
    adc_ordinary_oversample_enable(ADC2, FALSE);
    adc_preempt_oversample_enable(ADC2, TRUE);
    adc_preempt_conversion_trigger_set(
        ADC2, ADC_PREEMPT_TRIG_TMR1TRGOUT, ADC_PREEMPT_TRIG_EDGE_NONE);
    adc_convert_fail_auto_abort_enable(ADC2, TRUE);

    /* ADC2 普通序列：PA7 电机绕组 NTC，由 TMR6 2 kHz 触发（oosen=0 保持 12-bit 兼容） */
    adc_ordinary_channel_set(ADC2, ADC_CHANNEL_7, 1U, ADC_SAMPLETIME_640_5);
    adc_ordinary_conversion_trigger_set(
        ADC2, ADC_ORDINARY_TRIG_TMR6TRGOUT, ADC_ORDINARY_TRIG_EDGE_NONE);

    adc_calibrate(ADC1);
    adc_calibrate(ADC2);

    /* ADC2 (6.27 us) 严格晚于 ADC1 (4.33 us) 完成，由 ADC2 PCCE 统一触发 20 kHz 快环 ISR 杜绝半拍竞态 */
    adc_interrupt_enable(ADC2, ADC_PCCE_INT, TRUE);
    NVIC_SetPriority(ADC1_2_IRQn, AT32_IRQ_PRIO_ADC);
    NVIC_EnableIRQ(ADC1_2_IRQn);
}

AT32_COLD void McuAt32_AdcStartTriggers(void)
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

AT32_COLD void McuAt32_AdcStopTriggers(void)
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

/* ─────────────────────────── 系统生命周期与时基 ─────────────────────────── */

bool McuAt32_IsLoaderPresent(void)
{
    return s_loader_present;
}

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
    McuAt32_CanInit();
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

    McuAt32_CanStart();
    McuAt32_AdcStartTriggers();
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
    TMR1->c1dt = (period > 350U) ? (period - 300U) : (period / 2U);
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
    uint16_t c_a = (uint16_t)(duty_a * period + 0.5f);
    uint16_t c_b = (uint16_t)(duty_b * period + 0.5f);
    uint16_t c_c = (uint16_t)(duty_c * period + 0.5f);
    /* 原子影子装载锁（ctrl1.ovfen=1 暂禁 UEV），杜绝三相 CCR 跨半周期撕裂 */
    TMR1->ctrl1 |= (1UL << 1U);
    TMR1->c2dt = c_a;
    TMR1->c3dt = c_b;
    TMR1->c4dt = c_c;
    TMR1->ctrl1 &= ~(1UL << 1U);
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
    raw_out[MCU_ADC_IB] = (uint16_t)ADC2->pdt1;
    raw_out[MCU_ADC_IC] = (uint16_t)ADC1->pdt2;
    raw_out[MCU_ADC_VBUS] = (uint16_t)ADC1->pdt3;
    /* IBUS 与输出轴线性霍尔 SIN/COS 经 4x 硬件过采样四舍五入归回 12-bit，兼顾 -3 dB 降噪与出厂标定零偏移 */
    raw_out[MCU_ADC_IBUS] = (uint16_t)((ADC2->pdt2 + 2U) >> 2U);
    raw_out[MCU_ADC_TEMP_MOSFET] = 0U;
    raw_out[MCU_ADC_TEMP_MOTOR] = s_motor_ntc_raw;
    raw_out[MCU_ADC_AUX_SIN] = (uint16_t)((ADC2->pdt3 + 2U) >> 2U);
    raw_out[MCU_ADC_AUX_COS] = (uint16_t)((ADC2->pdt4 + 2U) >> 2U);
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
    if ((ADC2->sts & ADC_PCCE_FLAG) == 0U)
    {
        return false;
    }
    if ((ADC1->sts & ADC_PCCE_FLAG) == 0U)
    {
        ADC2->sts = ~ADC_PCCE_FLAG;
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
