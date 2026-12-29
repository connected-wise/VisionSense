/* SPDX-License-Identifier: Apache-2.0 */
#include "board.h"

#include <string.h>

#include "rk_proto.h"

const rk_pin_t board_pins[PIN_COUNT] = {RF_PIN_TABLE(RK_PIN_ENTRY)};
static const rk_pin_t *const off_pin = &board_pins[RK_AT_OFF];

static bool high(unsigned pin) { return rk_gpio_read(board_pins[pin].port, board_pins[pin].pin); }

bool board_early(void)
{
    rk_pins_start(board_pins, PIN_COUNT);
    for (unsigned i = 0; i < 100u; i++) /* some us for the inputs. The clock of rk_delay_us does not run yet */
        __NOP();
    const uint8_t cause = rk_reset_cause();
    const bool resume = cause != RKP_RESET_CAUSE_POWER && cause != RKP_RESET_CAUSE_BROWN_OUT && high(RK_AT_FE_PG);
    /* A resistor pulls OFF high within 100 ms, a capacitor holds the switch until then. */
    rk_gpio_write(off_pin->port, off_pin->pin, !resume);
    rk_pin_run(off_pin);
    return resume;
}

void board_switch(bool on) { rk_gpio_write(off_pin->port, off_pin->pin, !on); }

void board_lamps(bool run, bool err)
{
    rk_gpio_write(board_pins[RK_AT_LED_RUN].port, board_pins[RK_AT_LED_RUN].pin, !run);
    rk_gpio_write(board_pins[RK_AT_LED_ERR].port, board_pins[RK_AT_LED_ERR].pin, !err);
}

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
/* Injected lists, because every channel has its own result register then. VREFINT is ADC1 channel 18. */
#define SEQ(a, b, c, d) \
    (3uL << ADC_JSQR_JL_Pos | (uint32_t)(a) << ADC_JSQR_JSQ1_Pos | (uint32_t)(b) << ADC_JSQR_JSQ2_Pos | (uint32_t)(c) << ADC_JSQR_JSQ3_Pos | (uint32_t)(d) << ADC_JSQR_JSQ4_Pos)
static bool scanning;

static bool adc_start(ADC_TypeDef *a, uint32_t list)
{
    a->CR = 0; /* out of deep power down */
    a->CR = ADC_CR_ADVREGEN;
    rk_delay_us(20); /* start of the regulator (memory) */
    a->CR |= ADC_CR_ADCAL;
    if (!wait_us(&a->CR, ADC_CR_ADCAL, 0, 1000))
        return false;
    rk_delay_us(1);
    a->ISR = ADC_ISR_ADRDY;
    a->CR |= ADC_CR_ADEN;
    if (!wait_us(&a->ISR, ADC_ISR_ADRDY, ADC_ISR_ADRDY, 1000))
        return false;
    a->CFGR = ADC_CFGR_JQDIS;
    a->SMPR1 = 0x3fffffffu; /* 640.5 clocks for every channel. 4 channels take 61 us at 42.5 MHz */
    a->SMPR2 = 0x07ffffffu;
    a->JSQR = list;
    return true;
}

bool board_adc_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN | RCC_AHB2ENR_ADC345EN;
    (void)RCC->AHB2ENR;
    ADC12_COMMON->CCR = ADC_CCR_CKMODE | ADC_CCR_VREFEN; /* core clock / 4 */
    ADC345_COMMON->CCR = ADC_CCR_CKMODE;
    scanning = false;
    return adc_start(ADC1, SEQ(CH_IMON_F_ADC1, CH_V_BAT_ADC1, CH_V_OUT_ADC1, 18u)) && adc_start(ADC2, SEQ(CH_V_24_ADC2, CH_IGN_ADC2, CH_V_24_ADC2, CH_IGN_ADC2)) &&
           adc_start(ADC3, SEQ(CH_T_FE_ADC3, CH_T_FE_ADC3, CH_T_FE_ADC3, CH_T_FE_ADC3));
}

bool board_adc_read(meas_raw_t *r)
{
    const bool done = scanning && (ADC1->ISR & ADC2->ISR & ADC3->ISR & ADC_ISR_JEOS) != 0u;

    if (scanning && !done) { /* one millisecond was enough for ten scans */
        (void)board_adc_init();
        return false;
    }
    if (done) {
        r->i_bat = (uint16_t)ADC1->JDR1;
        r->v_bat = (uint16_t)ADC1->JDR2;
        r->v_out = (uint16_t)ADC1->JDR3;
        r->vref = (uint16_t)ADC1->JDR4;
        r->v_24 = (uint16_t)((ADC2->JDR1 + ADC2->JDR3) / 2u);
        r->v_ign = (uint16_t)((ADC2->JDR2 + ADC2->JDR4) / 2u);
        r->t_fe = (uint16_t)((ADC3->JDR1 + ADC3->JDR2 + ADC3->JDR3 + ADC3->JDR4) / 4u);
    }
    ADC1->ISR = ADC2->ISR = ADC3->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC1->CR |= ADC_CR_JADSTART;
    ADC2->CR |= ADC_CR_JADSTART;
    ADC3->CR |= ADC_CR_JADSTART;
    scanning = true;
    return done;
}

/* ------------------------------------------------------------------ CAN, 500 kbit/s */
/* This board sends classic frames only. The radars on the same bus send CAN FD, and a node that cannot read those destroys them. So the
   FD mode is on, and the fast phase must have the rate of the radars: 2 Mbit/s until their data sheet says something else. */
/* Layout of the message memory as in ../../rk-pwr/src/g4/can_g4.c: 28 standard filters, receive queue 0 with 3 and 3 transmit buffers,
   18 words per frame (memory). */
#define RAM_RX0 (SRAMCAN_BASE + 0x0b0u)
#define RAM_TX (SRAMCAN_BASE + 0x278u)
#define RAM_SIZE 0x350u
#define FRAME_BYTES 72u
#define CLOCK_DIV 5u /* 34 MHz. 68 steps per bit, sample at 81 % */
#define N_SEG1 54u
#define N_SEG2 13u
#define D_SEG1 12u /* 17 steps per fast bit, sample at 76 % */
#define D_SEG2 4u
_Static_assert(RK_SYSCLK_HZ / CLOCK_DIV / (1u + N_SEG1 + N_SEG2) == 500000u && RK_SYSCLK_HZ / CLOCK_DIV / (1u + D_SEG1 + D_SEG2) == 2000000u, "bit rates");
static volatile uint32_t *word(uint32_t addr) { return (volatile uint32_t *)(uintptr_t)addr; }
static uint32_t off_at;

void board_can_init(uint16_t accept)
{
    rk_gpio_write(board_pins[RK_AT_CAN_STB].port, board_pins[RK_AT_CAN_STB].pin, false);
    rk_pin_run(&board_pins[RK_AT_CAN_STB]);
    RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL) | RCC_CCIPR_FDCANSEL_1; /* PCLK1 (memory) */
    RCC->APB1ENR1 |= RCC_APB1ENR1_FDCANEN;
    (void)RCC->APB1ENR1;
    FDCAN1->CCCR &= ~FDCAN_CCCR_CSR;
    FDCAN1->CCCR |= FDCAN_CCCR_INIT;
    (void)wait_us(&FDCAN1->CCCR, FDCAN_CCCR_INIT, FDCAN_CCCR_INIT, 1000);
    FDCAN1->CCCR |= FDCAN_CCCR_CCE;
    FDCAN1->CCCR |= FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE;
    for (uint32_t i = 0; i < RAM_SIZE; i += 4u)
        *word(SRAMCAN_BASE + i) = 0;
    FDCAN1->NBTP = (N_SEG2 - 1u) << FDCAN_NBTP_NSJW_Pos | (CLOCK_DIV - 1u) << FDCAN_NBTP_NBRP_Pos | (N_SEG1 - 1u) << FDCAN_NBTP_NTSEG1_Pos | (N_SEG2 - 1u) << FDCAN_NBTP_NTSEG2_Pos;
    FDCAN1->DBTP = (CLOCK_DIV - 1u) << FDCAN_DBTP_DBRP_Pos | (D_SEG1 - 1u) << FDCAN_DBTP_DTSEG1_Pos | (D_SEG2 - 1u) << FDCAN_DBTP_DTSEG2_Pos | (D_SEG2 - 1u) << FDCAN_DBTP_DSJW_Pos;
    /* One mask filter for the one identifier that this board listens to, into queue 0. Everything else is dropped. */
    *word(SRAMCAN_BASE) = 2uL << 30 | 1uL << 27 | (uint32_t)accept << 16 | 0x7ffu;
    FDCAN1->RXGFC = 1uL << FDCAN_RXGFC_LSS_Pos | 2uL << FDCAN_RXGFC_ANFE_Pos | 2uL << FDCAN_RXGFC_ANFS_Pos | 1uL << FDCAN_RXGFC_RRFE_Pos | 1uL << FDCAN_RXGFC_RRFS_Pos;
    rk_pin_run(&board_pins[RK_AT_CAN_RX]);
    rk_pin_run(&board_pins[RK_AT_CAN_TX]);
    FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
}

bool board_can_read(board_can_t *f)
{
    if ((FDCAN1->RXF0S & FDCAN_RXF0S_F0FL) == 0u)
        return false;
    const uint32_t n = (FDCAN1->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos, at = RAM_RX0 + n * FRAME_BYTES;
    const uint32_t len = *word(at + 4u) >> 16 & 15u, data[2] = {*word(at + 8u), *word(at + 12u)};
    f->id = (uint16_t)(*word(at) >> 18 & 0x7ffu);
    f->len = (uint8_t)(len > 8u ? 8u : len);
    memcpy(f->data, data, 8);
    FDCAN1->RXF0A = n;
    return true;
}

void board_can_send(uint16_t id, const uint8_t data[8])
{
    uint32_t w[2];

    if ((FDCAN1->TXFQS & FDCAN_TXFQS_TFQF) != 0u) { /* nobody answers. The old frames are worth nothing */
        FDCAN1->TXBCR = 7u;
        return;
    }
    const uint32_t n = (FDCAN1->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos, at = RAM_TX + n * FRAME_BYTES;
    memcpy(w, data, 8);
    *word(at) = (uint32_t)id << 18;
    *word(at + 4u) = 8uL << 16;
    *word(at + 8u) = w[0];
    *word(at + 12u) = w[1];
    FDCAN1->TXBAR = 1uL << n;
}

void board_can_poll(uint32_t now)
{
    if ((FDCAN1->PSR & FDCAN_PSR_BO) == 0u) {
        off_at = now;
    } else if (now - off_at >= 1000u) { /* back after 128 idle phases of the bus */
        off_at = now;
        FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
    }
}

/* ------------------------------------------------------------------ sleep */
#define WAKE_LINE EXTI_IMR1_IM20 /* RTC wake-up timer (memory) */

void RTC_WKUP_IRQHandler(void);
void RTC_WKUP_IRQHandler(void)
{
    RTC->SCR = RTC_SCR_CWUTF;
    EXTI->PR1 = WAKE_LINE;
}
void EXTI2_IRQHandler(void);
void EXTI2_IRQHandler(void) { EXTI->PR1 = EXTI_PR1_PIF2; }

static void rtc_each_second(void)
{
    RCC->CSR |= RCC_CSR_LSION; /* the watchdog uses it already */
    RCC->APB1ENR1 |= RCC_APB1ENR1_RTCAPBEN;
    PWR->CR1 |= PWR_CR1_DBP;
    if ((RCC->BDCR & RCC_BDCR_RTCSEL) != RCC_BDCR_RTCSEL_1) { /* 32 kHz internal */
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

void board_sleep(void)
{
    ADC_TypeDef *const all[3] = {ADC1, ADC2, ADC3};
    GPIO_TypeDef *const port = board_pins[RK_AT_IGN].port;
    const uint32_t pin = board_pins[RK_AT_IGN].pin;

    rk_iwdg_start(8000);
    FDCAN1->CCCR |= FDCAN_CCCR_INIT;
    rk_pins_start(board_pins, PIN_COUNT); /* resistors hold the switch open and the CAN driver in standby */
    for (size_t i = 0; i < 3u; i++) {
        if ((all[i]->CR & ADC_CR_ADEN) != 0u) {
            all[i]->CR |= ADC_CR_ADDIS;
            (void)wait_us(&all[i]->CR, ADC_CR_ADEN, 0, 100);
        }
        all[i]->CR = 0;
        all[i]->CR = ADC_CR_DEEPPWD;
    }
    ADC12_COMMON->CCR &= ~ADC_CCR_VREFEN;
    port->MODER &= ~(3uL << (2u * pin)); /* the divider gives a clear high from 9.3 V on */
    /* Down to the 16 MHz oscillator, the only clock after a wake-up. */
    RCC->CFGR &= ~RCC_CFGR_SW;
    (void)wait_us(&RCC->CFGR, RCC_CFGR_SWS, 0, 1000);
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON);
    PWR->CR5 |= PWR_CR5_R1MODE;
    rtc_each_second();
    SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~SYSCFG_EXTICR1_EXTI2) | SYSCFG_EXTICR1_EXTI2_PB;
    EXTI->RTSR1 |= EXTI_RTSR1_RT2 | WAKE_LINE;
    EXTI->PR1 = EXTI_PR1_PIF2 | WAKE_LINE;
    EXTI->IMR1 |= EXTI_IMR1_IM2 | WAKE_LINE;
    PWR->CR1 = (PWR->CR1 & ~PWR_CR1_LPMS) | PWR_CR1_LPMS_STOP1;
    SysTick->CTRL = 0;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    NVIC_EnableIRQ(RTC_WKUP_IRQn);
    NVIC_EnableIRQ(EXTI2_IRQn);
    while (!rk_gpio_read(port, pin)) {
        rk_iwdg_kick();
        __DSB();
        __WFI();
        __ISB();
    }
    NVIC_SystemReset(); /* the clean way back to full speed */
}
