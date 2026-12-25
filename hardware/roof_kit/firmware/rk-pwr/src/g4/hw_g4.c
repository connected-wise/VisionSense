/* SPDX-License-Identifier: Apache-2.0 */
#include "board.h"

#define I2C_LIMIT 600u /* us for one transfer. The longest takes 130 us at 400 kHz */
#define ADC_LIMIT 2000u

static bool wait_us(volatile const uint32_t *reg, uint32_t mask, uint32_t value, uint32_t us)
{
    const uint32_t start = rk_micros();
    while ((*reg & mask) != value) {
        if (rk_micros() - start > us)
            return false;
    }
    return true;
}

/* ------------------------------------------------------------------ converters */
/* Injected sequences of four channels, because every channel has its own result register then and no DMA is needed. ADC1 and ADC2 change
   between two lists, ADC3 has one. VREFINT on ADC1 channel 18 and the temperature sensor on ADC1 channel 16: (memory). */
#define ADC1_VSENSE 16u
#define ADC1_VREFINT 18u
#define SEQ(a, b, c, d) \
    (3uL << ADC_JSQR_JL_Pos | (uint32_t)(a) << ADC_JSQR_JSQ1_Pos | (uint32_t)(b) << ADC_JSQR_JSQ2_Pos | (uint32_t)(c) << ADC_JSQR_JSQ3_Pos | (uint32_t)(d) << ADC_JSQR_JSQ4_Pos)
static const uint32_t seq1[2] = {SEQ(RK_MUX_A_ADC1_CH, RK_V_BAT_ADC1_CH, RK_V_PROT_ADC1_CH, ADC1_VREFINT), SEQ(RK_MUX_A_ADC1_CH, RK_V_BAT_ADC1_CH, ADC1_VSENSE, ADC1_VREFINT)};
static const uint32_t seq2[2] = {SEQ(RK_MUX_B_ADC2_CH, RK_V_23_ADC2_CH, RK_V_12_ADC2_CH, RK_T_A_ADC2_CH), SEQ(RK_MUX_B_ADC2_CH, RK_V_23_ADC2_CH, RK_IGN_ADC_ADC2_CH, RK_T_B_ADC2_CH)};
static const uint32_t seq3 = SEQ(RK_STOP_STATE_ADC3_CH, RK_T_FE_ADC3_CH, RK_STOP_STATE_ADC3_CH, RK_T_FE_ADC3_CH);

static meas_raw_t raw;
static uint8_t mux_now, mux_scanned, list, scans;
static bool scan_running, adc_good;

static bool adc_start(ADC_TypeDef *a)
{
    a->CR = 0; /* out of deep power down */
    a->CR = ADC_CR_ADVREGEN;
    rk_delay_us(20); /* start of the regulator (memory) */
    a->CR |= ADC_CR_ADCAL;
    if (!wait_us(&a->CR, ADC_CR_ADCAL, 0, 1000))
        return false;
    rk_delay_us(1); /* ADEN may follow the calibration only after some clocks (memory) */
    a->ISR = ADC_ISR_ADRDY;
    a->CR |= ADC_CR_ADEN;
    if (!wait_us(&a->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY, 1000))
        return false;
    a->CFGR = ADC_CFGR_JQDIS; /* no queue for the injected lists */
    a->SMPR1 = 0x3fffffffu;   /* 640.5 clocks for every channel. 4 channels take 61 us at 42.5 MHz */
    a->SMPR2 = 0x07ffffffu;
    return true;
}

static bool adc_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN | RCC_AHB2ENR_ADC345EN;
    (void)RCC->AHB2ENR;
    ADC12_COMMON->CCR = ADC_CCR_CKMODE | ADC_CCR_VREFEN | ADC_CCR_VSENSESEL; /* core clock / 4 = 42.5 MHz */
    ADC345_COMMON->CCR = ADC_CCR_CKMODE;
    const bool good = adc_start(ADC1) && adc_start(ADC2) && adc_start(ADC3);
    ADC3->JSQR = seq3;
    scan_running = false;
    scans = 0;
    adc_good = good;
    return good;
}

meas_factory_t board_factory(void)
{
    /* Addresses and conditions (30 C, 110 C, 3.0 V): (memory). They are not in the device header. */
    const volatile uint16_t *vref = (const volatile uint16_t *)0x1fff75aau, *t30 = (const volatile uint16_t *)0x1fff75a8u, *t110 = (const volatile uint16_t *)0x1fff75cau;
    return (meas_factory_t){.vref = *vref, .temp30 = *t30, .temp110 = *t110};
}

bool hw_adc_read(meas_raw_t *r)
{
    const uint32_t done = ADC1->ISR & ADC2->ISR & ADC3->ISR & ADC_ISR_JEOS;
    bool fresh = false;

    if (!adc_good)
        return false;
    if (scan_running && done == 0u) { /* never ends: start all three again with the next call */
        adc_good = adc_init();
        return false;
    }
    if (scan_running) {
        fresh = true;
        raw.mux[0] = (uint16_t)ADC1->JDR1;
        raw.mux[1] = (uint16_t)ADC2->JDR1;
        raw.channel = mux_scanned;
        raw.v_bat = (uint16_t)ADC1->JDR2;
        raw.vref = (uint16_t)ADC1->JDR4;
        raw.v_bus = (uint16_t)ADC2->JDR2;
        raw.stop = (uint16_t)((ADC3->JDR1 + ADC3->JDR3) / 2u);
        raw.t_fe = (uint16_t)((ADC3->JDR2 + ADC3->JDR4) / 2u);
        if (list == 0u) {
            raw.v_prot = (uint16_t)ADC1->JDR3;
            raw.v_cam = (uint16_t)ADC2->JDR3;
            raw.t_a = (uint16_t)ADC2->JDR4;
        } else {
            raw.temp = (uint16_t)ADC1->JDR3;
            raw.ign = (uint16_t)ADC2->JDR3;
            raw.t_b = (uint16_t)ADC2->JDR4;
        }
        if (scans < 2u)
            scans++;
        list ^= 1u;
    }
    mux_scanned = mux_now;
    ADC1->JSQR = seq1[list];
    ADC2->JSQR = seq2[list];
    ADC1->ISR = ADC2->ISR = ADC3->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC1->CR |= ADC_CR_JADSTART;
    ADC2->CR |= ADC_CR_JADSTART;
    ADC3->CR |= ADC_CR_JADSTART;
    scan_running = true;
    if (!fresh || scans < 2u) /* both lists have to be there once */
        return false;
    *r = raw;
    return true;
}

void hw_adc_mux(uint8_t channel)
{
    static const uint32_t pins = 1uL << RK_MUX_S0_PIN | 1uL << RK_MUX_S1_PIN | 1uL << RK_MUX_S2_PIN; /* all on port B */
    if (scan_running) {
        const uint32_t start = rk_micros();
        while ((ADC1->ISR & ADC2->ISR & ADC3->ISR & ADC_ISR_JEOS) == 0u && rk_micros() - start < ADC_LIMIT) {
        }
    }
    const uint32_t on = ((channel & 1u) != 0u ? 1uL << RK_MUX_S0_PIN : 0u) | ((channel & 2u) != 0u ? 1uL << RK_MUX_S1_PIN : 0u) | ((channel & 4u) != 0u ? 1uL << RK_MUX_S2_PIN : 0u);
    RK_MUX_S0_PORT->BSRR = on | (pins & ~on) << 16;
    mux_now = channel;
}

/* ------------------------------------------------------------------ pins */
static volatile uint8_t ovp_count;

static bool pin(const rk_pin_t *p) { return rk_gpio_read(p->port, p->pin); }

void hw_pins_read(hw_pins_t *p)
{
    p->pwr_en = pin(&board_pins[RK_AT_PWR_EN]);
    p->fe_fault = !pin(&board_pins[RK_AT_FE_FLT]);
    p->ovp = pin(&board_pins[RK_AT_OVP]);
    p->ovp_events = ovp_count;
}

void EXTI15_10_IRQHandler(void);
void EXTI15_10_IRQHandler(void)
{
    const uint32_t f = EXTI->PR1 & (EXTI_PR1_PIF15 | EXTI_PR1_PIF11);
    EXTI->PR1 = f;
    if ((f & EXTI_PR1_PIF15) != 0u)
        ovp_count++;
}
void EXTI9_5_IRQHandler(void);
void EXTI9_5_IRQHandler(void) { EXTI->PR1 = EXTI_PR1_PIF9; } /* only used to wake up */

void hw_en_main(bool on) { rk_gpio_write(RK_EN_MAIN_PORT, RK_EN_MAIN_PIN, on); }
void hw_sup_ok(bool on) { rk_gpio_write(RK_SUP_OK_PORT, RK_SUP_OK_PIN, on); }

static void pins_mode(uint32_t a, uint32_t b, bool run, uint8_t *now)
{
    if (*now == (run ? 1u : 0u))
        return;
    *now = run ? 1u : 0u;
    void (*const set)(const rk_pin_t *) = run ? rk_pin_run : rk_pin_start;
    set(&board_pins[a]);
    set(&board_pins[b]);
}
static uint8_t sync_now = 2, uart_now = 2;
void hw_sync(bool on) { pins_mode(RK_AT_SYNC_A, RK_AT_SYNC_B, on, &sync_now); } /* the timer runs all the time, the pins are low without it */
void hw_uart_on(bool on) { pins_mode(RK_AT_UART_TX, RK_AT_UART_RX, on, &uart_now); }

/* ------------------------------------------------------------------ timers */
#define FAN_PERIOD (RK_SYSCLK_HZ / 25000u) /* 25 kHz, usual for 4 wire fans (memory) */
#define SYNC_PERIOD ((RK_SYSCLK_HZ + 130000u) / 260000u)
#define FAN_PULSES 2u /* per turn, usual (memory). Check with the fan of the BOM */
#define TACH_LOST 200000u /* us, below 150 rpm */

static uint32_t tach_last[2], tach_seen[2], tach_period[2];
static bool tach_have[2];

static void timers_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN | RCC_APB1ENR1_TIM3EN | RCC_APB1ENR1_TIM6EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    /* TIM1: SYNC_A on channel 1, SYNC_B on its complement. */
    TIM1->ARR = SYNC_PERIOD - 1u;
    TIM1->CCR1 = SYNC_PERIOD / 2u;
    TIM1->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_CEN;

    /* TIM3: high at the pin pulls the PWM line of the fan low. */
    TIM3->ARR = FAN_PERIOD - 1u;
    TIM3->CCR1 = TIM3->CCR2 = 0;
    TIM3->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 = TIM_CR1_CEN;

    /* TIM2: microseconds, capture of rising edges on channels 2 and 3 with the longest filter. */
    TIM2->PSC = RK_SYSCLK_HZ / 1000000u - 1u;
    TIM2->ARR = UINT32_MAX;
    TIM2->CCMR1 = TIM_CCMR1_CC2S_0 | TIM_CCMR1_IC2F;
    TIM2->CCMR2 = TIM_CCMR2_CC3S_0 | TIM_CCMR2_IC3F;
    TIM2->CCER = TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    TIM2->CR1 = TIM_CR1_CEN;
}

void hw_fan_duty(unsigned fan, uint8_t percent)
{
    const uint32_t high = FAN_PERIOD * (100u - (percent > 100u ? 100u : percent)) / 100u;
    if (fan == 0u)
        TIM3->CCR1 = high;
    else
        TIM3->CCR2 = high;
}

/* Polled every millisecond. The shortest period is some milliseconds, so no edge gets lost. */
uint16_t hw_fan_rpm(unsigned fan)
{
    const uint32_t flag = fan == 0u ? TIM_SR_CC2IF : TIM_SR_CC3IF;

    if ((TIM2->SR & flag) != 0u) {
        const uint32_t at = fan == 0u ? TIM2->CCR2 : TIM2->CCR3; /* reading clears the flag */
        const uint32_t d = at - tach_last[fan];
        if (tach_have[fan] && d >= 1000u) /* more than 30000 rpm is noise */
            tach_period[fan] = tach_period[fan] == 0u ? d : tach_period[fan] + (d >> 2) - (tach_period[fan] >> 2);
        tach_last[fan] = tach_seen[fan] = at;
        tach_have[fan] = true;
    }
    /* The counter is read after the capture. The other way round an edge in between would look like one of an hour ago. */
    if (tach_have[fan] && TIM2->CNT - tach_seen[fan] > TACH_LOST) {
        tach_have[fan] = false;
        tach_period[fan] = 0;
    }
    return tach_period[fan] == 0u ? 0u : (uint16_t)(60000000u / FAN_PULSES / tach_period[fan]);
}

static void (*tick_fn)(uint32_t now);
static uint32_t tick_sum, tick_longest;

void TIM6_DAC_IRQHandler(void);
void TIM6_DAC_IRQHandler(void)
{
    const uint32_t start = rk_micros();
    TIM6->SR = 0;
    tick_fn(rk_millis());
    const uint32_t t = rk_micros() - start;
    tick_sum += t;
    if (t > tick_longest)
        tick_longest = t;
}

void board_tick_start(void (*tick)(uint32_t now))
{
    tick_fn = tick;
    TIM6->PSC = RK_SYSCLK_HZ / 1000000u - 1u;
    TIM6->ARR = 999;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, 8); /* below the receivers and the clock */
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}
void board_tick_stop(void)
{
    TIM6->CR1 = 0;
    NVIC_DisableIRQ(TIM6_DAC_IRQn);
    __DSB();
    __ISB();
}
uint32_t board_tick_time(uint32_t *longest)
{
    const uint32_t m = rk_irq_save();
    const uint32_t t = tick_sum;
    tick_sum = 0;
    *longest = tick_longest;
    rk_irq_restore(m);
    return t;
}

/* ------------------------------------------------------------------ I2C1 */
static void i2c_init(void)
{
    RCC->CR |= RCC_CR_HSION;
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_I2C1SEL) | RCC_CCIPR_I2C1SEL_1; /* 16 MHz oscillator, so the timing is the same in the off state (memory) */
    RCC->APB1ENR1 |= RCC_APB1ENR1_I2C1EN;
    (void)RCC->APB1ENR1;
    I2C1->CR1 = 0;
    /* 125 ns per step: low 11, high 4, data setup 4, data hold 2 steps. About 400 kHz with the edges. */
    I2C1->TIMINGR = 1uL << I2C_TIMINGR_PRESC_Pos | 3uL << I2C_TIMINGR_SCLDEL_Pos | 2uL << I2C_TIMINGR_SDADEL_Pos | 3uL << I2C_TIMINGR_SCLH_Pos | 10uL << I2C_TIMINGR_SCLL_Pos;
    rk_pin_run(&board_pins[RK_AT_SCL]);
    rk_pin_run(&board_pins[RK_AT_SDA]);
    I2C1->CR1 = I2C_CR1_PE;
}

static bool i2c_wait(uint32_t flag, uint32_t start)
{
    for (;;) {
        const uint32_t f = I2C1->ISR;
        if ((f & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) != 0u)
            return false;
        if ((f & flag) != 0u)
            return true;
        if (rk_micros() - start > I2C_LIMIT)
            return false;
    }
}

static bool i2c_run(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
    const uint32_t start = rk_micros(), a = (uint32_t)addr << 1;

    if ((I2C1->ISR & I2C_ISR_BUSY) != 0u)
        return false;
    I2C1->CR2 = a | (uint32_t)wn << I2C_CR2_NBYTES_Pos | (rn == 0u ? I2C_CR2_AUTOEND : 0u) | I2C_CR2_START;
    for (size_t i = 0; i < wn; i++) {
        if (!i2c_wait(I2C_ISR_TXIS, start))
            return false;
        I2C1->TXDR = w[i];
    }
    if (rn != 0u) {
        if (!i2c_wait(I2C_ISR_TC, start))
            return false;
        I2C1->CR2 = a | I2C_CR2_RD_WRN | (uint32_t)rn << I2C_CR2_NBYTES_Pos | I2C_CR2_AUTOEND | I2C_CR2_START;
        for (size_t i = 0; i < rn; i++) {
            if (!i2c_wait(I2C_ISR_RXNE, start))
                return false;
            r[i] = (uint8_t)I2C1->RXDR;
        }
    }
    return i2c_wait(I2C_ISR_STOPF, start);
}

int hw_i2c(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
    const bool good = i2c_run(addr, w, wn, r, rn);
    I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    return good ? 0 : -1;
}

/* An expander that was interrupted in the middle of a byte holds SDA low until it gets the rest of its clocks. Its reset pin is not
   connected, so nine pulses and a stop condition are the only way. */
void hw_i2c_recover(void)
{
    static const rk_pin_t scl = {RK_SCL_PORT, RK_SCL_PIN, RK_MODE_OD, 1, RK_MODE_OD, 0}, sda = {RK_SDA_PORT, RK_SDA_PIN, RK_MODE_OD, 1, RK_MODE_OD, 0};

    I2C1->CR1 = 0;
    rk_pin_start(&scl);
    rk_pin_start(&sda);
    for (unsigned i = 0; i < 9u && !pin(&sda); i++) {
        rk_gpio_write(scl.port, scl.pin, false);
        rk_delay_us(5);
        rk_gpio_write(scl.port, scl.pin, true);
        rk_delay_us(5);
    }
    rk_gpio_write(scl.port, scl.pin, false);
    rk_delay_us(2);
    rk_gpio_write(sda.port, sda.pin, false);
    rk_delay_us(3);
    rk_gpio_write(scl.port, scl.pin, true);
    rk_delay_us(3);
    rk_gpio_write(sda.port, sda.pin, true);
    rk_delay_us(3);
    rk_pin_run(&board_pins[RK_AT_SCL]);
    rk_pin_run(&board_pins[RK_AT_SDA]);
    I2C1->CR1 = I2C_CR1_PE;
}

/* ------------------------------------------------------------------ rest */
uint32_t hw_lock(void) { return rk_irq_save(); }
void hw_unlock(uint32_t state) { rk_irq_restore(state); }
void hw_wdt_kick(void) { rk_iwdg_kick(); }
bool hw_uart_send(const uint8_t *data, size_t len) { return rk_uart1_send(data, len); }
size_t hw_uart_read(uint8_t *data, size_t cap, uint64_t *time_ns)
{
    *time_ns = rk_uart1_rx_time();
    return rk_uart1_read(data, cap);
}
uint32_t hw_millis(void) { return rk_millis(); }
uint64_t hw_time_ns(void) { return rk_uptime_ns(); }

bool board_init(void)
{
    timers_init();
    rk_pin_run(&board_pins[RK_AT_PWM0]);
    rk_pin_run(&board_pins[RK_AT_PWM1]);
    rk_pin_run(&board_pins[RK_AT_TACH0]);
    rk_pin_run(&board_pins[RK_AT_TACH1]);
    i2c_init();
    /* OVP on PC15 counts by interrupt: the cut lets go by itself and could be shorter than a tick. */
    SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~SYSCFG_EXTICR4_EXTI15) | SYSCFG_EXTICR4_EXTI15_PC;
    EXTI->RTSR1 |= EXTI_RTSR1_RT15;
    EXTI->PR1 = EXTI_PR1_PIF15;
    EXTI->IMR1 |= EXTI_IMR1_IM15;
    NVIC_SetPriority(EXTI15_10_IRQn, 3);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
    return adc_init() && (FLASH->OPTR & FLASH_OPTR_DBANK) != 0u;
}

/* ------------------------------------------------------------------ off state */
#define WAKE_LINE EXTI_IMR1_IM20 /* RTC wake-up timer (memory) */

void RTC_WKUP_IRQHandler(void);
void RTC_WKUP_IRQHandler(void)
{
    RTC->SCR = RTC_SCR_CWUTF;
    EXTI->PR1 = WAKE_LINE;
}

static void rtc_start(void)
{
    RCC->CSR |= RCC_CSR_LSION; /* the watchdog uses it already */
    RCC->APB1ENR1 |= RCC_APB1ENR1_RTCAPBEN;
    PWR->CR1 |= PWR_CR1_DBP;
    if ((RCC->BDCR & RCC_BDCR_RTCSEL) != RCC_BDCR_RTCSEL_1) { /* 32 kHz internal. The choice can be made once per reset of the domain */
        RCC->BDCR |= RCC_BDCR_BDRST;
        RCC->BDCR &= ~RCC_BDCR_BDRST;
        RCC->BDCR = RCC_BDCR_RTCSEL_1;
    }
    RCC->BDCR |= RCC_BDCR_RTCEN;
    RTC->WPR = 0xca;
    RTC->WPR = 0x53;
    RTC->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
    (void)wait_us(&RTC->ICSR, RTC_ICSR_WUTWF, RTC_ICSR_WUTWF, 1000);
    RTC->CR &= ~RTC_CR_WUCKSEL; /* clock / 16 = 2 kHz */
    RTC->WUTR = 2000u - 1u;
    RTC->SCR = RTC_SCR_CWUTF;
    RTC->CR |= RTC_CR_WUTIE | RTC_CR_WUTE;
    RTC->WPR = 0xff;
}

static void adc_sleep(void)
{
    ADC_TypeDef *const all[3] = {ADC1, ADC2, ADC3};
    for (size_t i = 0; i < 3u; i++) {
        if ((all[i]->CR & ADC_CR_ADEN) != 0u) {
            all[i]->CR |= ADC_CR_ADDIS;
            (void)wait_us(&all[i]->CR, ADC_CR_ADEN, 0, 100);
        }
        all[i]->CR = 0;
        all[i]->CR = ADC_CR_DEEPPWD;
    }
    ADC12_COMMON->CCR &= ~(ADC_CCR_VREFEN | ADC_CCR_VSENSESEL);
}

void board_off_enter(void)
{
    rk_iwdg_start(8000);
    NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
    NVIC_DisableIRQ(USART1_IRQn);
    TIM1->CR1 = TIM2->CR1 = TIM3->CR1 = 0;
    rk_pins_start(board_pins, PIN_COUNT); /* also takes the current out of the gates of the fan transistors */
    rk_pin_run(&board_pins[RK_AT_SCL]);
    rk_pin_run(&board_pins[RK_AT_SDA]);
    /* Down to the 16 MHz oscillator, the only clock after a wake-up. rk_millis and rk_micros run 10.6 times slower from here on. */
    RCC->CFGR &= ~RCC_CFGR_SW;
    (void)wait_us(&RCC->CFGR, RCC_CFGR_SWS, 0, 1000);
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON);
    PWR->CR5 |= PWR_CR5_R1MODE;
    rtc_start();

    /* PB9 both edges, PA11 falling edge: the transceiver in standby passes a wake-up pattern on. */
    SYSCFG->EXTICR[2] = (SYSCFG->EXTICR[2] & ~(SYSCFG_EXTICR3_EXTI9 | SYSCFG_EXTICR3_EXTI11)) | SYSCFG_EXTICR3_EXTI9_PB | SYSCFG_EXTICR3_EXTI11_PA;
    EXTI->IMR1 &= ~EXTI_IMR1_IM15;
    EXTI->RTSR1 |= EXTI_RTSR1_RT9 | WAKE_LINE;
    EXTI->FTSR1 |= EXTI_FTSR1_FT9 | EXTI_FTSR1_FT11;
    EXTI->PR1 = EXTI_PR1_PIF9 | EXTI_PR1_PIF11 | EXTI_PR1_PIF15 | WAKE_LINE;
    EXTI->IMR1 |= EXTI_IMR1_IM9 | EXTI_IMR1_IM11 | WAKE_LINE;
    PWR->CR1 = (PWR->CR1 & ~PWR_CR1_LPMS) | PWR_CR1_LPMS_STOP1;
}

unsigned board_off_wait(void)
{
    unsigned wake = 0;
    uint32_t f;

    adc_sleep();
    __disable_irq(); /* the flags are read here, the handlers are not needed */
    f = EXTI->PR1;
    if ((f & (EXTI_PR1_PIF9 | EXTI_PR1_PIF11 | WAKE_LINE)) == 0u) {
        SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk; /* a waiting tick would end the sleep at once */
        SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
        SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
        NVIC_EnableIRQ(RTC_WKUP_IRQn);
        NVIC_EnableIRQ(EXTI9_5_IRQn);
        __DSB();
        __WFI(); /* wakes up with interrupts masked too */
        __ISB();
        SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
        SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
        f = EXTI->PR1;
    }
    if ((f & WAKE_LINE) != 0u)
        wake |= WAKE_TIMER;
    if ((f & EXTI_PR1_PIF9) != 0u)
        wake |= WAKE_PIN;
    if ((f & EXTI_PR1_PIF11) != 0u)
        wake |= WAKE_CAN;
    RTC->SCR = RTC_SCR_CWUTF;
    EXTI->PR1 = f;
    NVIC_ClearPendingIRQ(RTC_WKUP_IRQn);
    NVIC_ClearPendingIRQ(EXTI9_5_IRQn);
    NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
    __enable_irq();
    (void)adc_init();
    return wake;
}
