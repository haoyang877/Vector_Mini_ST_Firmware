#include "mcu_stm32g431_internal.h"

#include <stddef.h>
#include <string.h>

/*
 * [维2] STM32G431CBUx 核心实时外设驱动（纯 CMSIS，零 HAL 链接开销）：
 * - 负责 170 MHz 时钟、TIM1 互补 PWM、ADC2 4x 硬件过采样、SPI2 TLE5012B/DMA1 与 DWT 时基；
 * - 20 kHz 热路径进入零等待 CCM-SRAM；冷路径初始化标记 PLAT_COLD_FUNC 留在 Flash。
 */

#define G431_COLD PLAT_COLD_FUNC

extern const uint32_t __Vectors;

static volatile uint32_t s_time_ms = 0U;
static volatile uint16_t s_vrefint_raw = 0U;
static uint32_t s_trial_started_ms = 0U;
static float s_pwm_period_f = (float)(G431_CORE_HZ / (2U * 20000U));
static bool s_loader_present = false;

/* SPI2 重叠传输状态（兼容 TLE5012B 2 字节半双工与多字节 4 线 DMA1 全双工） */
static uint8_t s_spi_pending_len = 0U;
static bool s_spi_half_duplex = false;
static uint16_t s_spi_tx_words[3];
static uint16_t s_spi_rx_words[3];

/* ─────────────────────────── 底层辅助原语（冷路径） ─────────────────────────── */

static G431_COLD void delay_cycles(uint32_t loops)
{
    while (loops-- > 0U)
    {
        __NOP();
    }
}

G431_COLD bool McuG4_WaitRegBits(volatile const uint32_t *reg, uint32_t mask, uint32_t expected)
{
    uint32_t remaining = 4000000U;
    while ((*reg & mask) != expected)
    {
        if (--remaining == 0U)
        {
            return false;
        }
    }
    return true;
}

G431_COLD void
McuG4_GpioConfigPin(GPIO_TypeDef *port, uint32_t pin, uint32_t mode, uint32_t pull, uint32_t af)
{
    uint32_t shift = pin * 2U;
    uint32_t mask = 3U << shift;
    port->OTYPER &= ~(1UL << pin);
    port->OSPEEDR = (port->OSPEEDR & ~mask) | (2UL << shift); /* High speed */
    port->PUPDR = (port->PUPDR & ~mask) | (pull << shift);
    if (mode == 2U)
    {
        uint32_t af_idx = pin >> 3U;
        uint32_t af_shift = (pin & 7U) * 4U;
        port->AFR[af_idx] = (port->AFR[af_idx] & ~(0xFUL << af_shift)) | (af << af_shift);
    }
    port->MODER = (port->MODER & ~mask) | (mode << shift);
}

static G431_COLD void clock_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;

    /* 切换到 Range 1 Boost 模式以支持 170 MHz 主频 */
    PWR->CR1 = (PWR->CR1 & ~PWR_CR1_VOS_Msk) | PWR_CR1_VOS_0;
    PWR->CR5 &= ~PWR_CR5_R1MODE;
    (void)McuG4_WaitRegBits(&PWR->SR2, PWR_SR2_VOSF, 0U);

    /* Flash 4 等待周期 + ART 预取/指令缓存/数据缓存使能 */
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY_Msk) | FLASH_ACR_LATENCY_4WS | FLASH_ACR_PRFTEN |
                 FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    (void)McuG4_WaitRegBits(&FLASH->ACR, FLASH_ACR_LATENCY_Msk, FLASH_ACR_LATENCY_4WS);

    /* 若热复位前已处于 PLL，先安全退回 HSI 再重配 */
    if ((RCC->CFGR & RCC_CFGR_SWS_Msk) == RCC_CFGR_SWS_PLL)
    {
        RCC->CR |= RCC_CR_HSION;
        (void)McuG4_WaitRegBits(&RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY);
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_HSI;
        (void)McuG4_WaitRegBits(&RCC->CFGR, RCC_CFGR_SWS_Msk, RCC_CFGR_SWS_HSI);
    }
    RCC->CR &= ~RCC_CR_PLLON;
    (void)McuG4_WaitRegBits(&RCC->CR, RCC_CR_PLLRDY, 0U);

    /* 启动 8 MHz HSE 晶振，配置 PLL: 8 MHz / 2 * 85 / 2 = 170 MHz */
    RCC->CR |= RCC_CR_HSEON;
    (void)McuG4_WaitRegBits(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY);

    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE | (1UL << RCC_PLLCFGR_PLLM_Pos) |
                   (85UL << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    (void)McuG4_WaitRegBits(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY);

    /* ST 规范：超过 80 MHz 切换必须经 HPRE=DIV2 过渡至少 1 us 再升至 DIV1 */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE_Msk) | RCC_CFGR_HPRE_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL;
    (void)McuG4_WaitRegBits(&RCC->CFGR, RCC_CFGR_SWS_Msk, RCC_CFGR_SWS_PLL);
    delay_cycles(200U);
    RCC->CFGR &= ~(RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE1_Msk | RCC_CFGR_PPRE2_Msk);
    SystemCoreClock = G431_CORE_HZ;
}

static G431_COLD void pwm_init(uint32_t freq_hz, uint16_t deadtime_ns)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    /* FD6288Q 无独立使能：先锁存六路低电平再切推挽，杜绝上电毛刺直通 */
    GPIOA->BSRR = (0x0780UL << 16U); /* PA7, PA8, PA9, PA10 */
    GPIOB->BSRR = (0x0003UL << 16U); /* PB0, PB1 */
    for (uint32_t pin = 7U; pin <= 10U; ++pin)
    {
        McuG4_GpioConfigPin(GPIOA, pin, 1U, 2U, 0U); /* Output PP + Pull-down */
    }
    McuG4_GpioConfigPin(GPIOB, 0U, 1U, 2U, 0U);
    McuG4_GpioConfigPin(GPIOB, 1U, 1U, 2U, 0U);

    RCC->APB2RSTR |= RCC_APB2RSTR_TIM1RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_TIM1RST;

    uint32_t period = G431_CORE_HZ / (2U * freq_hz);
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_0; /* 中心对齐模式 1 */
    /* MMS = 111 (OC4REF -> TRGO)：不依赖 BDTR.MOE，关波态也能稳定 20 kHz 触发 ADC2 注入采样 */
    TIM1->CR2 = TIM_CR2_MMS_2 | TIM_CR2_MMS_1 | TIM_CR2_MMS_0;
    TIM1->PSC = 0U;
    TIM1->ARR = period;
    s_pwm_period_f = (float)period;
    TIM1->RCR = 0U;

    /* CH1/2/3 PWM1 + 预装载使能；CH4 PWM1 提前 456 ticks (2.68 us) 触发，使 5.36 us 三相 4x 采样严格关于波峰对称居中 */
    TIM1->CCMR1 = TIM_CCMR1_OC1PE | (6UL << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC2PE |
                  (6UL << TIM_CCMR1_OC2M_Pos);
    TIM1->CCMR2 = TIM_CCMR2_OC3PE | (6UL << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC4PE |
                  (6UL << TIM_CCMR2_OC4M_Pos);
    TIM1->CCR1 = period / 2U;
    TIM1->CCR2 = period / 2U;
    TIM1->CCR3 = period / 2U;
    TIM1->CCR4 = (period > 500U) ? (period - 456U) : (period / 2U);
    TIM1->CCER = 0U; /* 默认全部六路与触发关闭 */

    uint32_t dt_counts = ((G431_CORE_HZ / 1000000U) * (uint32_t)deadtime_ns) / 1000U;
    if (dt_counts > 127U)
    {
        dt_counts = 127U;
    }
    TIM1->BDTR = dt_counts; /* MOE=0 保持关波 */
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0U;

    /* 切换六路功率引脚到 TIM1 AF6（由于 MOE=0 且 CCER=0，引脚保持低电平关闭） */
    for (uint32_t pin = 7U; pin <= 10U; ++pin)
    {
        McuG4_GpioConfigPin(GPIOA, pin, 2U, 0U, 6U);
    }
    McuG4_GpioConfigPin(GPIOB, 0U, 2U, 0U, 6U);
    McuG4_GpioConfigPin(GPIOB, 1U, 2U, 0U, 6U);
}

static G431_COLD void slow_timer_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM7EN;
    (void)RCC->APB1ENR1;
    TIM7->CR1 = TIM_CR1_ARPE;
    TIM7->PSC = (G431_CORE_HZ / 1000000U) - 1U; /* 1 MHz 计数 */
    TIM7->ARR = (1000000U / G431_SLOW_TIMER_HZ) - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
    TIM7->DIER = 0U;
}

static G431_COLD void adc_calibrate_and_enable(ADC_TypeDef *adc)
{
    adc->CR &= ~ADC_CR_DEEPPWD;
    adc->CR |= ADC_CR_ADVREGEN;
    delay_cycles(4000U); /* >= 20 us 稳压器建立时间 */

    adc->CR &= ~ADC_CR_ADCALDIF;
    adc->CR |= ADC_CR_ADCAL;
    (void)McuG4_WaitRegBits(&adc->CR, ADC_CR_ADCAL, 0U);
    delay_cycles(32U); /* >= 4 个 ADC 周期 */

    adc->ISR = ADC_ISR_ADRDY;
    adc->CR |= ADC_CR_ADEN;
    (void)McuG4_WaitRegBits(&adc->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY);
}

static G431_COLD void adc_init(void)
{
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_ADC12SEL_Msk) | RCC_CCIPR_ADC12SEL_1; /* SYSCLK */
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOCEN | RCC_AHB2ENR_ADC12EN;
    (void)RCC->AHB2ENR;

    /* 模拟引脚：PA4(Vbus CH17), PA5(Ia CH13), PA6(Ib CH3), PC4(Ic CH5) */
    McuG4_GpioConfigPin(GPIOA, 4U, 3U, 0U, 0U);
    McuG4_GpioConfigPin(GPIOA, 5U, 3U, 0U, 0U);
    McuG4_GpioConfigPin(GPIOA, 6U, 3U, 0U, 0U);
    McuG4_GpioConfigPin(GPIOC, 4U, 3U, 0U, 0U);

    /* ADC12 公共时钟：同步 HCLK/4 = 42.5 MHz，使能内部 VREFINT */
    ADC12_COMMON->CCR = (ADC_CCR_CKMODE_1 | ADC_CCR_CKMODE_0) | ADC_CCR_VREFEN;

    /* ADC2：注入 4 通道 Ia(CH13)/Ib(CH3)/Ic(CH5)/Vbus(CH17)，禁用上下文队列 (JQDIS)，TIM1_TRGO(OC4REF) 下降沿触发，4x 过采样不右移保留 14-bit (0..16380) */
    ADC2->CFGR = ADC_CFGR_JQDIS;
    ADC2->CFGR2 = ADC_CFGR2_JOVSE | ADC_CFGR2_OVSR_0;
    ADC2->SMPR1 = (1UL << ADC_SMPR1_SMP3_Pos) | (1UL << ADC_SMPR1_SMP5_Pos); /* 6.5 cycles */
    ADC2->SMPR2 =
        (1UL << ADC_SMPR2_SMP13_Pos) | (2UL << ADC_SMPR2_SMP17_Pos); /* 6.5 / 12.5 cycles */
    ADC2->JSQR = (3UL << ADC_JSQR_JL_Pos) | (2UL << ADC_JSQR_JEXTEN_Pos) |
                 (13UL << ADC_JSQR_JSQ1_Pos) | (3UL << ADC_JSQR_JSQ2_Pos) |
                 (5UL << ADC_JSQR_JSQ3_Pos) | (17UL << ADC_JSQR_JSQ4_Pos);
    adc_calibrate_and_enable(ADC2);

    /* ADC1：注入单通道内部 VREFINT (CH18)，禁用上下文队列 (JQDIS)，软件触发 */
    ADC1->CFGR = ADC_CFGR_JQDIS;
    ADC1->CFGR2 = 0U;
    ADC1->SMPR2 = (7UL << ADC_SMPR2_SMP18_Pos); /* 640.5 cycles */
    ADC1->JSQR = (18UL << ADC_JSQR_JSQ1_Pos);
    adc_calibrate_and_enable(ADC1);

    NVIC_SetPriority(ADC1_2_IRQn, G431_IRQ_PRIO_ADC);
    NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    NVIC_EnableIRQ(ADC1_2_IRQn);
}

G431_COLD void McuG4_AdcStartTriggers(void)
{
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    ADC2->IER = ADC_IER_JEOSIE;
    ADC2->CR |= ADC_CR_JADSTART;
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC1->CR |= ADC_CR_JADSTART;
    TIM1->CCER |= TIM_CCER_CC4E;
}

G431_COLD void McuG4_AdcStopTriggers(void)
{
    TIM1->CCER &= ~TIM_CCER_CC4E;
    ADC2->IER &= ~ADC_IER_JEOSIE;
    if ((ADC2->CR & ADC_CR_JADSTART) != 0U)
    {
        ADC2->CR |= ADC_CR_JADSTP;
        (void)McuG4_WaitRegBits(&ADC2->CR, ADC_CR_JADSTP, 0U);
    }
    if ((ADC1->CR & ADC_CR_JADSTART) != 0U)
    {
        ADC1->CR |= ADC_CR_JADSTP;
        (void)McuG4_WaitRegBits(&ADC1->CR, ADC_CR_JADSTP, 0U);
    }
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
}

static G431_COLD void spi_encoder_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_SPI2EN;
    (void)RCC->APB1ENR1;

    RCC->APB1RSTR1 |= RCC_APB1RSTR1_SPI2RST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_SPI2RST;

    /* PB12 CS 预置高电平，PB13/14/15 配为 SPI2 AF5 */
    GPIOB->BSRR = (1UL << 12U);
    McuG4_GpioConfigPin(GPIOB, 12U, 1U, 1U, 0U);
    McuG4_GpioConfigPin(GPIOB, 13U, 2U, 0U, 5U);
    McuG4_GpioConfigPin(GPIOB, 14U, 2U, 0U, 5U);
    McuG4_GpioConfigPin(GPIOB, 15U, 2U, 0U, 5U);

    /* Mode 1 (CPOL=0, CPHA=1), 16-bit, PCLK1/32 = 5.31 MHz（严格对齐现役 TLE5012B 驱动） */
    SPI2->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_CPHA | SPI_CR1_BR_2;
    SPI2->CR2 = SPI_CR2_DS; /* 16-bit */
    SPI2->CR1 |= SPI_CR1_SPE;

    /* 预配 DMA1 Ch1(SPI2_RX, req=12) + Ch2(SPI2_TX, req=13)，供 4 线全双工磁编零等待异步重叠 */
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    (void)RCC->AHB1ENR;
    DMA1_Channel1->CCR = 0U;
    DMA1_Channel2->CCR = 0U;
    DMAMUX1_Channel0->CCR = 12U; /* DMA_REQUEST_SPI2_RX */
    DMAMUX1_Channel1->CCR = 13U; /* DMA_REQUEST_SPI2_TX */
    DMA1_Channel1->CPAR = (uint32_t)&SPI2->DR;
    DMA1_Channel1->CMAR = (uint32_t)s_spi_rx_words;
    DMA1_Channel1->CCR = DMA_CCR_MINC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0; /* 16-bit P->M */
    DMA1_Channel2->CPAR = (uint32_t)&SPI2->DR;
    DMA1_Channel2->CMAR = (uint32_t)s_spi_tx_words;
    DMA1_Channel2->CCR =
        DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0; /* 16-bit M->P */
}

/* ─────────────────────────── 系统生命周期与时基 ─────────────────────────── */

bool McuG4_IsLoaderPresent(void)
{
    return s_loader_present;
}

uint32_t McuG4_TrialStartedMs(void)
{
    return s_trial_started_ms;
}

G431_COLD PlatformStatus Mcu_Init(void)
{
    if ((uint32_t)(uintptr_t)&__Vectors == G431_LOADER_APP_BASE)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        SCB->VTOR = G431_LOADER_APP_BASE;
        __DSB();
        __ISB();
        __set_PRIMASK(primask);
        s_loader_present = true;
    }

    clock_init();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    pwm_init(20000U, 250U);
    slow_timer_init();
    adc_init();
    spi_encoder_init();
    if (!McuG4_CanInit())
    {
        return PLAT_ERR_IO;
    }
    s_trial_started_ms = s_time_ms;
    return PLAT_OK;
}

G431_COLD void Mcu_StartIrqs(void)
{
    (void)SysTick_Config(G431_CORE_HZ / 1000U);
    NVIC_SetPriority(SysTick_IRQn, G431_IRQ_PRIO_SYSTICK);
    NVIC_SetPriority(PendSV_IRQn, G431_IRQ_PRIO_OUTER);

    TIM7->SR = 0U;
    TIM7->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM7_IRQn, G431_IRQ_PRIO_TIM7);
    NVIC_ClearPendingIRQ(TIM7_IRQn);
    NVIC_EnableIRQ(TIM7_IRQn);

    McuG4_CanStart();
    McuG4_AdcStartTriggers();
    TIM1->CR1 |= TIM_CR1_CEN;
    TIM7->CR1 |= TIM_CR1_CEN;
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
    return G431_CORE_HZ / 1000000U;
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

G431_COLD void Mcu_WatchdogKick(void)
{
    /* 调试器断开可能清除 DEMCR.TRCENA，主循环零开销自恢复 DWT 周期计数 */
    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U ||
        (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    /* 继承看门狗仅在已确认或 5 s 试运行窗口内喂狗，试运行异常时允许看门狗复位回退 Loader */
    if (!s_loader_present || McuG4_GetBootState() == 1U ||
        (uint32_t)(s_time_ms - s_trial_started_ms) < 5000U)
    {
        IWDG->KR = 0xAAAAU;
    }
}

PLAT_FAST_FUNC void Mcu_TriggerOuterIrq(uint8_t axis)
{
    (void)axis;
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}

G431_COLD void Mcu_SystemReset(void)
{
    Mcu_PwmDisable(0U);
    __DSB();
    NVIC_SystemReset();
}

/* ─────────────────────────── 功率级 PWM 与硬件刹车 ─────────────────────────── */

G431_COLD PlatformStatus Mcu_PwmConfigure(uint8_t axis, uint32_t freq_hz, uint16_t deadtime_ns)
{
    if (axis != 0U || freq_hz < 10000U || freq_hz > 40000U)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    Mcu_PwmDisable(0U);
    uint32_t period = G431_CORE_HZ / (2U * freq_hz);
    TIM1->ARR = period;
    s_pwm_period_f = (float)period;
    TIM1->CCR1 = period / 2U;
    TIM1->CCR2 = period / 2U;
    TIM1->CCR3 = period / 2U;
    TIM1->CCR4 = (period > 500U) ? (period - 456U) : (period / 2U);

    uint32_t dt_counts = ((G431_CORE_HZ / 1000000U) * (uint32_t)deadtime_ns) / 1000U;
    if (dt_counts > 127U)
    {
        dt_counts = 127U;
    }
    TIM1->BDTR = (TIM1->BDTR & ~TIM_BDTR_DTG_Msk) | dt_counts;
    TIM1->EGR = TIM_EGR_UG;
    return PLAT_OK;
}

PLAT_FAST_FUNC void Mcu_PwmSetDuty(uint8_t axis, float duty_a, float duty_b, float duty_c)
{
    (void)axis;
    float arr = s_pwm_period_f;
    uint16_t c1 = (uint16_t)(duty_a * arr + 0.5f);
    uint16_t c2 = (uint16_t)(duty_b * arr + 0.5f);
    uint16_t c3 = (uint16_t)(duty_c * arr + 0.5f);
    /* 原子影子装载锁（UDIS=1 暂禁 UEV），杜绝三相 CCR 跨半周期撕裂 */
    TIM1->CR1 |= TIM_CR1_UDIS;
    TIM1->CCR1 = c1;
    TIM1->CCR2 = c2;
    TIM1->CCR3 = c3;
    TIM1->CR1 &= ~TIM_CR1_UDIS;
}

PLAT_FAST_FUNC void Mcu_PwmEnable(uint8_t axis)
{
    (void)axis;
    TIM1->CCER |= G431_PWM_ALL_PHASE_MASK;
    TIM1->BDTR |= TIM_BDTR_MOE;
}

PLAT_FAST_FUNC void Mcu_PwmDisable(uint8_t axis)
{
    (void)axis;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CCER &= ~G431_PWM_ALL_PHASE_MASK;
}

G431_COLD void Mcu_PwmBrakeLowside(uint8_t axis)
{
    (void)axis;
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
    TIM1->CCR3 = 0U;
    TIM1->CCER |= G431_PWM_ALL_PHASE_MASK;
    TIM1->BDTR |= TIM_BDTR_MOE;
}

G431_COLD void Mcu_PwmSelectPhases(uint8_t axis, uint8_t phase_mask_abc)
{
    (void)axis;
    uint32_t ch = (((phase_mask_abc & 1U) != 0U) ? G431_PWM_PHASE_A_MASK : 0U) |
                  (((phase_mask_abc & 2U) != 0U) ? G431_PWM_PHASE_B_MASK : 0U) |
                  (((phase_mask_abc & 4U) != 0U) ? G431_PWM_PHASE_C_MASK : 0U);
    TIM1->CCER = (TIM1->CCER & ~G431_PWM_ALL_PHASE_MASK) | ch;
    if (ch != 0U)
    {
        TIM1->BDTR |= TIM_BDTR_MOE;
    }
    else
    {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
    }
}

PLAT_FAST_FUNC bool Mcu_PwmIsDisabled(uint8_t axis)
{
    (void)axis;
    return (TIM1->CCER & G431_PWM_ALL_PHASE_MASK) == 0U && (TIM1->BDTR & TIM_BDTR_MOE) == 0U;
}

PLAT_FAST_FUNC bool Mcu_PwmHwFaultActive(uint8_t axis)
{
    (void)axis;
    return (TIM1->SR & TIM_SR_BIF) != 0U;
}

void Mcu_PwmHwFaultClear(uint8_t axis)
{
    (void)axis;
    TIM1->SR = ~TIM_SR_BIF;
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
    raw_out[MCU_ADC_IA] = (uint16_t)ADC2->JDR1;
    raw_out[MCU_ADC_IB] = (uint16_t)ADC2->JDR2;
    raw_out[MCU_ADC_IC] = (uint16_t)ADC2->JDR3;
    raw_out[MCU_ADC_VBUS] = (uint16_t)ADC2->JDR4;
    raw_out[MCU_ADC_IBUS] = 0U;
    raw_out[MCU_ADC_TEMP_MOSFET] = 0U;
    raw_out[MCU_ADC_TEMP_MOTOR] = 0U;
    raw_out[MCU_ADC_AUX_SIN] = 0U;
    raw_out[MCU_ADC_AUX_COS] = 0U;
}

uint16_t Mcu_AdcReadSlow(uint8_t axis, McuAdcChannel channel)
{
    (void)axis;
    if (channel == MCU_ADC_TEMP_MOSFET)
    {
        return s_vrefint_raw;
    }
    return 0U;
}

/* ─────────────────────────── 多传感器片上原语（SPI2 TLE5012B） ─────────────────────────── */

static G431_COLD void spi_begin_dma4(const uint8_t *tx, uint8_t len)
{
    /* 通用 4 线全双工 DMA1 16-bit 异步重叠收发（与后续 ADC/换算并行，零轮询阻塞） */
    uint8_t words = (uint8_t)(len >> 1U);
    for (uint8_t i = 0U; i < words; ++i)
    {
        s_spi_tx_words[i] = (uint16_t)(((uint16_t)tx[i * 2U] << 8U) | tx[i * 2U + 1U]);
    }
    DMA1_Channel1->CCR &= ~DMA_CCR_EN;
    DMA1_Channel2->CCR &= ~DMA_CCR_EN;
    DMA1->IFCR = 0xFFU;
    DMA1_Channel1->CNDTR = words;
    DMA1_Channel2->CNDTR = words;
    __DMB();
    DMA1_Channel1->CCR |= DMA_CCR_EN;
    DMA1_Channel2->CCR |= DMA_CCR_EN;
    SPI2->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
}

static G431_COLD bool spi_finish_dma4(uint8_t *rx, uint8_t len)
{
    uint32_t guard = 4000U;
    while ((DMA1_Channel1->CNDTR != 0U || (SPI2->SR & SPI_SR_BSY) != 0U) && guard-- > 0U)
    {
    }
    SPI2->CR2 &= ~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    DMA1_Channel1->CCR &= ~DMA_CCR_EN;
    DMA1_Channel2->CCR &= ~DMA_CCR_EN;
    GPIOB->BSRR = (1UL << 12U);
    uint8_t words = (uint8_t)(len >> 1U);
    for (uint8_t i = 0U; i < words; ++i)
    {
        uint16_t w = s_spi_rx_words[i];
        rx[i * 2U] = (uint8_t)(w >> 8U);
        rx[i * 2U + 1U] = (uint8_t)(w & 0xFFU);
    }
    s_spi_pending_len = 0U;
    return guard > 0U;
}

PLAT_FAST_FUNC void Mcu_SpiBeginXfer(uint8_t bus, const uint8_t *tx, uint8_t len)
{
    if (bus != 0U || tx == NULL || len < 2U || len > 6U || (len & 1U) != 0U)
    {
        s_spi_pending_len = 0U;
        return;
    }
    s_spi_pending_len = len;
    s_spi_half_duplex = (len == 2U);

    /* 拉低 PB12 CS */
    GPIOB->BSRR = (1UL << 12U) << 16U;

    if (s_spi_half_duplex)
    {
        /* TLE5012B 3 线半双工 SSC：发 16-bit 读命令 -> 释放 MOSI 为输入 -> 发 dummy clock 重叠接收 */
        uint16_t cmd = (uint16_t)(((uint16_t)tx[0] << 8U) | tx[1]);
        while ((SPI2->SR & SPI_SR_TXE) == 0U)
        {
        }
        *(__IO uint16_t *)&SPI2->DR = cmd;
        while ((SPI2->SR & SPI_SR_RXNE) == 0U)
        {
        }
        (void)*(__IO uint16_t *)&SPI2->DR;
        while ((SPI2->SR & SPI_SR_BSY) != 0U)
        {
        }
        GPIOB->MODER &= ~(3UL << (2U * 15U)); /* 释放 PB15 MOSI */
        __NOP();
        __NOP();
        *(__IO uint16_t *)&SPI2->DR = 0U; /* 启动传感器回传，与后续电流采样计算重叠 */
    }
    else
    {
        spi_begin_dma4(tx, len);
    }
}

PLAT_FAST_FUNC bool Mcu_SpiFinishXfer(uint8_t bus, uint8_t *rx, uint8_t len)
{
    if (bus != 0U || rx == NULL || len == 0U || len != s_spi_pending_len)
    {
        return false;
    }
    if (s_spi_half_duplex)
    {
        uint32_t guard = 2000U;
        while ((SPI2->SR & SPI_SR_RXNE) == 0U && guard-- > 0U)
        {
        }
        uint16_t word = *(__IO uint16_t *)&SPI2->DR;
        while ((SPI2->SR & SPI_SR_BSY) != 0U)
        {
        }
        /* 恢复 PB15 MOSI 为 AF5 推挽并释放 CS */
        GPIOB->MODER = (GPIOB->MODER & ~(3UL << (2U * 15U))) | (2UL << (2U * 15U));
        GPIOB->BSRR = (1UL << 12U);
        rx[0] = (uint8_t)(word >> 8U);
        rx[1] = (uint8_t)(word & 0xFFU);
        s_spi_pending_len = 0U;
        return guard > 0U;
    }
    return spi_finish_dma4(rx, len);
}

uint32_t Mcu_AbzReadCounter(uint8_t axis)
{
    (void)axis;
    return 0U;
}

bool Mcu_AbzPollIndexCapture(uint8_t axis, uint32_t *captured)
{
    (void)axis;
    if (captured != NULL)
    {
        *captured = 0U;
    }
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
    /* Vector Mini ST STM32G431 原板无板载状态 LED */
    (void)pattern_code;
}

PLAT_FAST_FUNC bool McuG4_AdcCompleteFast(void)
{
    if ((ADC2->ISR & ADC_ISR_JEOS) == 0U)
    {
        return false;
    }
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    return true;
}

G431_COLD void McuG4_OnTim7Irq(void)
{
    if ((TIM7->SR & TIM_SR_UIF) != 0U)
    {
        TIM7->SR = ~TIM_SR_UIF;
        if ((ADC1->ISR & ADC_ISR_JEOS) != 0U)
        {
            s_vrefint_raw = (uint16_t)ADC1->JDR1;
            ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
        }
        if ((ADC1->CR & ADC_CR_JADSTART) == 0U)
        {
            ADC1->CR |= ADC_CR_JADSTART;
        }
    }
}

PLAT_FAST_FUNC void McuG4_OnSysTick(void)
{
    ++s_time_ms;
}

G431_COLD void McuG4_EmergencyHalt(void)
{
    __disable_irq();
    Mcu_PwmDisable(0U);
    __DSB();
    for (;;)
    {
        __WFI();
    }
}
