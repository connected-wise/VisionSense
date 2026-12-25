/* SPDX-License-Identifier: Apache-2.0 */
/* What both boards need from the STM32G474: clock, time, pins, reset cause, watchdog, crash record, flash and the UART to the module.
   Register names come from the CMSIS device header. Sequences and key values without another note are general knowledge of the reference
   manual RM0440. They were not run on a chip. */
#ifndef RK_PORT_H
#define RK_PORT_H
#include "stm32g474xx.h"

#include "rk_flash.h"

#define RK_CCM_CODE __attribute__((section(".ccm"), noinline))
#define RK_NOINIT __attribute__((section(".noinit")))
#define RK_SYSCLK_HZ 170000000u

/* ---- flash map, see README.md */
#define RK_PAGE 2048u
#define RK_SLOT_RUN 0x08008000u
#define RK_SLOT_DOWNLOAD 0x08040000u
#define RK_SLOT_BYTES (224u * 1024u)
#define RK_FLASH_PARAM_A 0x08078000u
#define RK_FLASH_PARAM_B 0x08078800u
#define RK_FLASH_LOG 0x08079000u
#define RK_FLASH_LOG_PAGES 8u /* 512 events */
#define RK_FLASH_FREE 0x0807d000u /* 12 KB for the board */

/* ---- clock and time */
/* 170 MHz from the crystal, or from the internal oscillator when the crystal does not start. False for the second case. Starts the 1 ms tick. */
bool rk_clock_init(uint32_t hse_hz);
uint32_t rk_millis(void);
uint32_t rk_micros(void);
uint64_t rk_uptime_ns(void);
void rk_delay_us(uint32_t us);

static inline uint32_t rk_irq_save(void)
{
    const uint32_t m = __get_PRIMASK();
    __disable_irq();
    return m;
}
static inline void rk_irq_restore(uint32_t m) { __set_PRIMASK(m); }

/* ---- pins, from the tables in pins/rk_*_pins.h */
typedef enum { RK_MODE_IN, RK_MODE_OUT, RK_MODE_OD, RK_MODE_AF, RK_MODE_AFOD, RK_MODE_AN, RK_MODE_SYS } rk_pin_mode_t;
typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin, start, level, run, af;
} rk_pin_t;
/* static const rk_pin_t pins[] = {RK_PWR_PIN_TABLE(RK_PIN_ENTRY)};
   enum {RK_PWR_PIN_TABLE(RK_PIN_INDEX)}; then pins[RK_AT_UART_TX] is one entry of the table. */
#define RK_PIN_ENTRY(name, port, bit, package, start, level, run, af) {GPIO##port, bit, RK_MODE_##start, level, RK_MODE_##run, af},
#define RK_PIN_INDEX(name, port, bit, package, start, level, run, af) RK_AT_##name,
/* Switches the clocks of the ports on and puts every pin into its start mode. */
void rk_pins_start(const rk_pin_t *p, size_t count);
/* Puts one pin into its run mode or back into its start mode. */
void rk_pin_run(const rk_pin_t *p);
void rk_pin_start(const rk_pin_t *p);
static inline void rk_gpio_write(GPIO_TypeDef *port, uint32_t pin, bool high) { port->BSRR = high ? 1uL << pin : 1uL << (pin + 16u); }
static inline bool rk_gpio_read(const GPIO_TypeDef *port, uint32_t pin) { return (port->IDR & (1uL << pin)) != 0u; }

/* ---- reset, watchdog, crash record */
typedef enum { RK_CRASH_NONE = 0, RK_CRASH_FAULT = 1, RK_CRASH_IRQ = 2, RK_CRASH_MAIN_ENDED = 3, RK_CRASH_CLOCK = 4, RK_CRASH_ASSERT = 5, RK_CRASH_UPDATE = 6 } rk_crash_t;
typedef struct {
    uint32_t magic;
    uint32_t kind; /* rk_crash_t */
    uint32_t pc, lr;
    uint32_t cfsr, hfsr, bfar;
    uint32_t wdt_task; /* task that made the watchdog fail, or 0xffffffff */
} rk_crash_record_t;
/* Fills the record and resets the chip. */
__NO_RETURN void rk_crash(rk_crash_t kind, uint32_t a, uint32_t b);
/* Call before the last watchdog service is skipped. */
void rk_crash_note_task(uint32_t task);
/* The record of the last run. kind is RK_CRASH_NONE when there was none. Clears it. */
rk_crash_record_t rk_crash_take(void);
/* An rkp_reset_cause. Clears the flags of the chip, so call it once. */
uint8_t rk_reset_cause(void);
/* Independent watchdog from the 32 kHz oscillator, 10 to 8000 ms. It cannot be stopped again. Holds while a debugger has stopped the core. */
void rk_iwdg_start(uint32_t ms);
static inline void rk_iwdg_kick(void) { IWDG->KR = 0xaaaau; }
void rk_uid(uint8_t uid[12]);
/* Bytes of the stack that were never used. */
uint32_t rk_stack_free(void);

/* ---- flash of the chip as rk_flash_t. Refuses to work if the option bytes do not select two banks. */
const rk_flash_t *rk_flash_g4(void);

/* ---- USART1 on PA9 and PA10 with DMA1 channels 1 and 2, the link to the module */
void rk_uart1_init(uint32_t baud);
bool rk_uart1_send(const uint8_t *data, size_t len); /* false: no room for all of it */
size_t rk_uart1_read(uint8_t *data, size_t cap);     /* the ring holds 44 ms at 921600 baud */
uint64_t rk_uart1_rx_time(void);                     /* rk_uptime_ns when the last byte before a pause came in. For TIME_RESP */
uint32_t rk_uart1_errors(void);                      /* overrun, noise, framing */
bool rk_uart1_idle(void);                            /* everything has left the pin */

void NMI_Handler(void);
void HardFault_Handler(void);
void SysTick_Handler(void);
void Default_Handler(void);
#endif
