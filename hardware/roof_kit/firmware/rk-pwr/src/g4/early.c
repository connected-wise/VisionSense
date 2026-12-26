/* SPDX-License-Identifier: Apache-2.0 */
#include "board.h"
#include "rk_proto.h"

const rk_pin_t board_pins[PIN_COUNT] = {RK_PWR_PIN_TABLE(RK_PIN_ENTRY)};

void board_early(early_t *e, bool loader)
{
    /* The boot loader clears the reset flags of the chip, so the program sees them only when it runs without a boot loader. */
    handover_read(e, KEEP_STORE, loader, (RCC->CSR & RCC_CSR_BORRSTF) != 0u);
    if (keep_hold(&e->k)) {
        RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
        (void)RCC->AHB2ENR;
        rk_gpio_write(RK_EN_MAIN_PORT, RK_EN_MAIN_PIN, true);
        RK_EN_MAIN_PORT->MODER = (RK_EN_MAIN_PORT->MODER & ~(3uL << (2u * RK_EN_MAIN_PIN))) | (1uL << (2u * RK_EN_MAIN_PIN));
        rk_pins_start(board_pins, RK_AT_EN_MAIN);
        rk_pins_start(&board_pins[RK_AT_EN_MAIN + 1], PIN_COUNT - RK_AT_EN_MAIN - 1u);
    } else {
        rk_pins_start(board_pins, PIN_COUNT);
    }
    handover_take(e, KEEP_STORE, loader, rk_reset_cause());
}
