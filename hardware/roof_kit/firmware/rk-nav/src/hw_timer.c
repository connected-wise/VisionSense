/* SPDX-License-Identifier: Apache-2.0 */
/* TIM2: channel 1 captures the PPS of the receiver, channel 2 the data ready edge of the IMU, channel 3 makes the camera trigger and
   channel 4 the own PPS. The edges are made and stamped by the timer alone, the interrupt only reads and prepares. */
#include "hw.h"
#include "rk_port.h"

/* Output compare modes of OCxM, from stm32g4xx_ll_tim.h of the maker. The reset value 0 keeps the pin as it is. */
#define ON_MATCH_HIGH 1u
#define ON_MATCH_LOW 2u
#define FORCE_LOW 4u

static uint64_t near; /* a recent tick, only used with interrupts off */

static uint64_t extend(uint32_t value)
{
    near = tb_extend(near, value);
    return near;
}

uint64_t hw_timer_tick(void)
{
    const uint32_t m = rk_irq_save();
    const uint64_t t = extend(TIM2->CNT);
    rk_irq_restore(m);
    return t;
}

void hw_timer_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    (void)RCC->APB1ENR1;
    TIM2->CR1 = 0;
    TIM2->PSC = 0;
    TIM2->ARR = UINT32_MAX;
    TIM2->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0; /* inputs TI1 and TI2, no filter, every rising edge */
    TIM2->CCMR2 = FORCE_LOW << TIM_CCMR2_OC3M_Pos | FORCE_LOW << TIM_CCMR2_OC4M_Pos;
    TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    TIM2->DIER = 0;
    TIM2->CR1 = TIM_CR1_CEN;
    NVIC_SetPriority(TIM2_IRQn, 0);
    NVIC_EnableIRQ(TIM2_IRQn);
}

void hw_timer_compare(unsigned channel, pulse_order_t o)
{
    const uint32_t enable = channel == 0u ? TIM_DIER_CC3IE : TIM_DIER_CC4IE, pos = channel == 0u ? TIM_CCMR2_OC3M_Pos : TIM_CCMR2_OC4M_Pos;
    volatile uint32_t *const ccr = channel == 0u ? &TIM2->CCR3 : &TIM2->CCR4;
    const uint32_t mode = o.level ? ON_MATCH_HIGH : ON_MATCH_LOW, tick = (uint32_t)o.tick;

    if (!o.arm) {
        /* The pin is low, but the edge that waits in the registers would still come out, and nobody would end it. */
        TIM2->DIER &= ~enable;
        TIM2->CCMR2 = (TIM2->CCMR2 & ~(7u << pos)) | FORCE_LOW << pos;
        return;
    }
    if ((TIM2->DIER & enable) != 0u && *ccr == tick && (TIM2->CCMR2 >> pos & 7u) == mode)
        return; /* nothing new. The edge may be out already with its interrupt waiting, so the flag must stay */
    *ccr = tick;
    TIM2->CCMR2 = (TIM2->CCMR2 & ~(7u << pos)) | mode << pos;
    if ((TIM2->DIER & enable) == 0u) {
        TIM2->SR = ~(channel == 0u ? TIM_SR_CC3IF : TIM_SR_CC4IF); /* from an old match, the counter comes round every 25 s */
        TIM2->DIER |= enable;
    }
}

static void capture(uint32_t enable, volatile const uint32_t *ccr, uint32_t over, bool on)
{
    const uint32_t m = rk_irq_save();
    if (on && (TIM2->DIER & enable) == 0u) {
        (void)*ccr; /* clears the flag of an old edge */
        TIM2->SR = ~over;
        TIM2->DIER |= enable;
    } else if (!on) {
        TIM2->DIER &= ~enable;
    }
    rk_irq_restore(m);
}
void hw_timer_pps_capture(bool on) { capture(TIM_DIER_CC1IE, &TIM2->CCR1, TIM_SR_CC1OF, on); }
void hw_timer_imu_capture(bool on) { capture(TIM_DIER_CC2IE, &TIM2->CCR2, TIM_SR_CC2OF, on); }

void TIM2_IRQHandler(void);
void TIM2_IRQHandler(void)
{
    const uint32_t flags = TIM2->SR & TIM2->DIER; /* CCxIF and CCxIE have the same places */

    (void)extend(TIM2->CNT);
    if ((flags & TIM_SR_CC1IF) != 0u) {
        const uint64_t t = tb_extend(near, TIM2->CCR1); /* the read clears the flag */
        TIM2->SR = ~TIM_SR_CC1OF;
        hw_on_pps(t);
    }
    if ((flags & TIM_SR_CC2IF) != 0u) {
        const uint64_t t = tb_extend(near, TIM2->CCR2);
        const bool over = (TIM2->SR & TIM_SR_CC2OF) != 0u;
        if (over)
            TIM2->SR = ~TIM_SR_CC2OF;
        hw_on_imu_edge(t, over ? 1u : 0u);
    }
    if ((flags & TIM_SR_CC3IF) != 0u) {
        TIM2->SR = ~TIM_SR_CC3IF;
        hw_on_compare(0);
    }
    if ((flags & TIM_SR_CC4IF) != 0u) {
        TIM2->SR = ~TIM_SR_CC4IF;
        hw_on_compare(1);
    }
}
