/* SPDX-License-Identifier: Apache-2.0 */
#include "board.h"
#include "rk_proto.h"

const rk_pin_t board_pins[PIN_COUNT] = {RK_PWR_PIN_TABLE(RK_PIN_ENTRY)};

void board_early(early_t *e, bool loader)
{
    /* The boot loader clears the reset flags of the chip, so the program sees them only when it runs without a boot loader. */
    const bool power = (RCC->CSR & RCC_CSR_BORRSTF) != 0u;
    keep_t *k = &e->k;

    e->known = keep_load(KEEP_STORE, k) && !power;
    if (!e->known)
        *k = (keep_t){.reset_cause = CAUSE_NOT_SET};
    /* Not a new restart: the boot loader has reset the chip itself, or has just started the program. */
    const bool same = loader ? k->go == GO_START || k->go == GO_STAY : k->loader != 0u;
    if (!same && k->bus_on != 0u && k->starts < UINT8_MAX)
        k->starts++;
    if (keep_hold(k)) {
        RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
        (void)RCC->AHB2ENR;
        rk_gpio_write(RK_EN_MAIN_PORT, RK_EN_MAIN_PIN, true);
        RK_EN_MAIN_PORT->MODER = (RK_EN_MAIN_PORT->MODER & ~(3uL << (2u * RK_EN_MAIN_PIN))) | (1uL << (2u * RK_EN_MAIN_PIN));
        rk_pins_start(board_pins, RK_AT_EN_MAIN);
        rk_pins_start(&board_pins[RK_AT_EN_MAIN + 1], PIN_COUNT - RK_AT_EN_MAIN - 1u);
    } else {
        rk_pins_start(board_pins, PIN_COUNT);
    }
    const uint8_t cause = rk_reset_cause();
    e->cause = same && k->reset_cause != CAUSE_NOT_SET ? k->reset_cause : cause;
    e->slot = same ? k->slot : (uint8_t)RKP_SLOT_NO_LOADER;
    e->go = loader ? k->go : 0u;
    k->loader = 0;
    k->go = 0;
    k->slot = RKP_SLOT_NO_LOADER;
    k->reset_cause = CAUSE_NOT_SET;
    if (e->known) /* without power before, the program has nothing to remember yet */
        keep_save(KEEP_STORE, k);
}
