/* SPDX-License-Identifier: Apache-2.0 */
/* Program for the first power-on of a board. Console: J12, 115200 baud, 8N1, 3.3 V levels. Do not connect RK-NET. */
#include "board.h"
#include "console.h"
#include "rk_fw_info.h"
#include "rk_proto.h"

RK_FW_INFO(RK_BOARD_ID, RK_VERSION_MAJOR, RK_VERSION_MINOR, RK_VERSION_PATCH, RK_BUILD_ID, RKP_SCHEMA);

static console_t console;

/* The printf of the C library asks for this. There is no heap, and none of the formats here needs one. */
void *_sbrk(ptrdiff_t n);
void *_sbrk(ptrdiff_t n)
{
    (void)n;
    return (void *)-1;
}

int main(void)
{
    rk_pins_start(board_pins, PIN_COUNT);
    keep_erase(KEEP_STORE); /* the program that comes after this one must not take over anything */
    console.reset_cause = rk_reset_cause();
    (void)rk_crash_take();
    rk_iwdg_start(500);
    console.crystal = rk_clock_init(RK_HSE_HZ);
    console.self_test = board_init();
    rk_uart1_init(115200);
    hw_uart_on(true);
    rk_uid(console.uid);
    const meas_factory_t f = board_factory();
    console_init(&console, &f, rk_millis());

    uint32_t last = rk_millis();
    for (;;) {
        uint8_t buf[32];
        uint64_t t;
        const size_t n = hw_uart_read(buf, sizeof buf, &t);
        for (size_t i = 0; i < n; i++)
            console_char(&console, (char)buf[i], rk_millis());
        if (rk_millis() != last) {
            last = rk_millis();
            console_tick(&console, last);
        }
        if (console.sleep) {
            const uint32_t start = rk_millis();
            while (!rk_uart1_idle() && rk_millis() - start < 100u) {
            }
            for (uint32_t i = 0; i < 12u; i++)
                expand_tick(&console.expand, RK_OUTEXP_ALL_OFF, RK_SYSEXP_CAN_STB | RK_SYSEXP_OFF_12V, last + i);
            board_off_enter();
            while ((board_off_wait() & WAKE_PIN) == 0u)
                rk_iwdg_kick();
            NVIC_SystemReset();
        }
        __WFI();
    }
}
