/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_port.h"

#include "rk_proto.h"

/* ------------------------------------------------------------------ time */
static volatile uint32_t ticks_low, ticks_high;
static uint32_t core_hz;

void SysTick_Handler(void)
{
    if (++ticks_low == 0u)
        ticks_high++;
}

/* Milliseconds and the core cycles since the last tick, read so that they belong together. */
static uint64_t now(uint32_t *cycles)
{
    const uint32_t m = rk_irq_save();
    uint64_t ms = ((uint64_t)ticks_high << 32) | ticks_low;
    uint32_t val = SysTick->VAL;
    if ((SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0u) { /* the tick is over, but its interrupt has not run yet */
        val = SysTick->VAL;
        ms++;
    }
    rk_irq_restore(m);
    *cycles = SysTick->LOAD - val;
    return ms;
}

uint32_t rk_millis(void) { return ticks_low; }

uint32_t rk_micros(void)
{
    uint32_t c;
    const uint64_t ms = now(&c);
    return (uint32_t)(ms * 1000u) + c / (core_hz / 1000000u);
}

uint64_t rk_uptime_ns(void)
{
    uint32_t c;
    const uint64_t ms = now(&c);
    return ms * 1000000u + (uint64_t)c * 1000u / (core_hz / 1000000u);
}

void rk_delay_us(uint32_t us)
{
    const uint32_t start = rk_micros();
    while (rk_micros() - start < us) {
    }
}

/* ------------------------------------------------------------------ clock */
static bool wait_for(volatile const uint32_t *reg, uint32_t mask, uint32_t value, uint32_t loops)
{
    while ((*reg & mask) != value) {
        if (loops-- == 0u)
            return false;
    }
    return true;
}

bool rk_clock_init(uint32_t hse_hz)
{
    /* The chip runs from its 16 MHz oscillator here. The start of a crystal takes a few ms, 100 ms is the limit used. */
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    PWR->CR3 |= PWR_CR3_UCPD_DBDIS; /* else the USB-C dead battery resistors load PB4 and PB6 */
    RCC->CR |= RCC_CR_HSEON;
    const bool crystal = wait_for(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY, 400000u);
    if (!crystal)
        RCC->CR &= ~RCC_CR_HSEON;
    const uint32_t in = crystal ? hse_hz : 16000000u;

    /* Range 1 boost is needed above 150 MHz. */
    PWR->CR5 &= ~PWR_CR5_R1MODE;
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_4WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    (void)wait_for(&FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_LATENCY_4WS, 10000u);

    /* 4 MHz x 85 / 2 = 170 MHz. Both crystals, 24 and 16 MHz, are multiples of 4 MHz. */
    RCC->CR &= ~RCC_CR_PLLON;
    (void)wait_for(&RCC->CR, RCC_CR_PLLRDY, 0, 100000u);
    RCC->PLLCFGR = ((in / 4000000u - 1u) << RCC_PLLCFGR_PLLM_Pos) | (85uL << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLREN |
                   (crystal ? RCC_PLLCFGR_PLLSRC_HSE : RCC_PLLCFGR_PLLSRC_HSI);
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_for(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY, 100000u))
        rk_crash(RK_CRASH_CLOCK, 0, 0);
    /* Go up in two steps: half speed for more than 1 us, then full speed. */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | RCC_CFGR_HPRE_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    if (!wait_for(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL, 100000u))
        rk_crash(RK_CRASH_CLOCK, 1, 0);
    for (volatile uint32_t i = 0; i < 100u; i++) {
    }
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    if (crystal)
        RCC->CR |= RCC_CR_CSSON; /* a crystal that stops gives an NMI */
    core_hz = RK_SYSCLK_HZ;
    (void)SysTick_Config(core_hz / 1000u);
    NVIC_SetPriority(SysTick_IRQn, 1);
    return crystal;
}

/* ------------------------------------------------------------------ pins */
static void pin_mode(const rk_pin_t *p, uint8_t mode)
{
    static const uint8_t moder[] = {0, 1, 1, 2, 2, 3, 0};
    GPIO_TypeDef *g = p->port;
    const uint32_t two = 3uL << (2u * p->pin), one = 1uL << p->pin;

    if (mode == RK_MODE_SYS)
        return;
    const uint32_t m = rk_irq_save();
    g->PUPDR &= ~two; /* no pull resistors. A board that wants one sets it after this */
    if (mode == RK_MODE_OD || mode == RK_MODE_AFOD)
        g->OTYPER |= one;
    else
        g->OTYPER &= ~one;
    g->OSPEEDR = (g->OSPEEDR & ~two) | (1uL << (2u * p->pin));
    if (mode == RK_MODE_AF || mode == RK_MODE_AFOD)
        g->AFR[p->pin / 8u] = (g->AFR[p->pin / 8u] & ~(15uL << (4u * (p->pin % 8u)))) | ((uint32_t)p->af << (4u * (p->pin % 8u)));
    g->MODER = (g->MODER & ~two) | ((uint32_t)moder[mode] << (2u * p->pin));
    rk_irq_restore(m);
}

void rk_pins_start(const rk_pin_t *p, size_t count)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN | RCC_AHB2ENR_GPIOFEN | RCC_AHB2ENR_GPIOGEN;
    (void)RCC->AHB2ENR;
    for (size_t i = 0; i < count; i++)
        rk_pin_start(&p[i]);
}

void rk_pin_start(const rk_pin_t *p)
{
    if (p->start == RK_MODE_SYS)
        return;
    rk_gpio_write(p->port, p->pin, p->level != 0u); /* before the output driver goes on */
    pin_mode(p, p->start);
}

void rk_pin_run(const rk_pin_t *p) { pin_mode(p, p->run); }

/* ------------------------------------------------------------------ crash record and reset */
#define CRASH_MAGIC 0x43524153u
RK_NOINIT static rk_crash_record_t crash;

static void crash_open(void)
{
    if (crash.magic != CRASH_MAGIC) {
        crash = (rk_crash_record_t){.magic = CRASH_MAGIC, .wdt_task = UINT32_MAX};
    }
}

__NO_RETURN void rk_crash(rk_crash_t kind, uint32_t a, uint32_t b)
{
    __disable_irq();
    crash_open();
    crash.kind = (uint32_t)kind;
    crash.pc = a;
    crash.lr = b;
    crash.cfsr = SCB->CFSR;
    crash.hfsr = SCB->HFSR;
    crash.bfar = SCB->BFAR;
    __DSB();
    NVIC_SystemReset();
}

void rk_crash_note_task(uint32_t task)
{
    crash_open();
    crash.wdt_task = task;
}

rk_crash_record_t rk_crash_take(void)
{
    rk_crash_record_t r = crash;
    if (r.magic != CRASH_MAGIC)
        r = (rk_crash_record_t){.wdt_task = UINT32_MAX};
    crash.magic = 0;
    return r;
}

/* Takes the stack frame of the code that failed. A frame outside of the SRAM (stack overflow) is not read. */
__attribute__((used)) static void fault(const uint32_t *frame)
{
    const uint32_t at = (uint32_t)(uintptr_t)frame;
    const bool good = at >= SRAM1_BASE && at <= SRAM1_BASE + 96u * 1024u - 32u;
    rk_crash(RK_CRASH_FAULT, good ? frame[6] : at, good ? frame[5] : 0u);
}

/* The main stack may be the reason of the fault, so the handler moves it to the top of the SRAM before it calls C code. */
__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile("mrs r0, msp\n"
                   "ldr r1, =0x20018000\n"
                   "msr msp, r1\n"
                   "b %0\n" ::"i"(fault));
}

uint8_t rk_reset_cause(void)
{
    const uint32_t f = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    if ((f & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF)) != 0u)
        return RKP_RESET_CAUSE_WATCHDOG;
    if ((f & RCC_CSR_SFTRSTF) != 0u) {
        if (crash.magic == CRASH_MAGIC && crash.kind != RK_CRASH_NONE)
            return crash.kind == RK_CRASH_UPDATE ? RKP_RESET_CAUSE_UPDATE : RKP_RESET_CAUSE_CRASH;
        return RKP_RESET_CAUSE_SOFTWARE;
    }
    if ((f & RCC_CSR_LPWRRSTF) != 0u)
        return RKP_RESET_CAUSE_LOW_POWER;
    if ((f & RCC_CSR_OBLRSTF) != 0u)
        return RKP_RESET_CAUSE_OPTION_BYTES;
    if ((f & RCC_CSR_BORRSTF) != 0u) /* also after power on, the chip has no other flag for it */
        return RKP_RESET_CAUSE_POWER;
    return (f & RCC_CSR_PINRSTF) != 0u ? RKP_RESET_CAUSE_PIN : RKP_RESET_CAUSE_UNKNOWN;
}

void rk_iwdg_start(uint32_t ms)
{
    const uint32_t reload = ms < 10u ? 5u : ms > 8000u ? 4000u : ms / 2u;

    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;
    IWDG->KR = 0xccccu; /* start, this also starts the oscillator */
    IWDG->KR = 0x5555u; /* allow the next two writes */
    IWDG->PR = 4u;      /* 32 kHz / 64 = 500 Hz */
    IWDG->RLR = reload;
    (void)wait_for(&IWDG->SR, IWDG_SR_PVU | IWDG_SR_RVU, 0, 1000000u);
    rk_iwdg_kick();
}

void rk_uid(uint8_t uid[12])
{
    const volatile uint8_t *p = (const volatile uint8_t *)UID_BASE;
    for (size_t i = 0; i < 12u; i++)
        uid[i] = p[i];
}

extern uint32_t _stack_bottom, _stack_top;
#define STACK_MARK 0xc5c5c5c5u

/* Runs from Reset_Handler through main, so only the part below the present stack pointer may be painted. */
static void paint_stack(void)
{
    const uint32_t *end = (const uint32_t *)(uintptr_t)(__get_MSP() - 64u);
    for (uint32_t *p = &_stack_bottom; p < end; p++)
        *p = STACK_MARK;
}

uint32_t rk_stack_free(void)
{
    static bool painted;
    const uint32_t *p = &_stack_bottom;

    if (!painted) {
        painted = true;
        paint_stack();
    }
    while (p != &_stack_top && *p == STACK_MARK)
        p++;
    return (uint32_t)((uintptr_t)p - (uintptr_t)&_stack_bottom);
}
