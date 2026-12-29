/* SPDX-License-Identifier: Apache-2.0 */
/* RF-PWR: measures, lets pwr.c decide, sets the switch, talks to the computer over CAN. One pass per millisecond. */
#include "board.h"
#include "rk_fw_info.h"
#include "rk_version.h"

RK_FW_INFO(BOARD_ID, RK_VERSION_MAJOR, RK_VERSION_MINOR, RK_VERSION_PATCH, RK_BUILD_ID, 0u);

/* Steady green: running. Slow green: waiting or stopping. Red blinks as often as the number of the reason, then a pause. */
static void lamps(const pwr_t *p, uint32_t now)
{
    const uint32_t t = now % 4000u;
    const bool slow = now % 1000u < 500u;
    const bool green = p->state == PWR_RUN || ((p->state == PWR_WAIT || p->state == PWR_START || p->state == PWR_STOP) && slow);
    board_lamps(green, p->why != WHY_NONE && t / 300u < (uint32_t)p->why && t % 300u < 150u);
}

int main(void)
{
    const bool resume = board_early();
    pwr_t p;
    pwr_in_t in = {.t_fe = MEAS_BROKEN};
    meas_raw_t raw = {0};
    uint8_t frame[8];
    board_can_t rx;
    uint32_t last, measured;

    rk_iwdg_start(500);
    (void)rk_clock_init(RK_HSE_HZ); /* without the crystal the CAN bit rate is off by up to 1 %, the switch works as always */
    (void)board_adc_init();
    board_can_init(CAN_HOST);
    last = measured = rk_millis();
    pwr_init(&p, resume, last);
    /* No decision before the first values. */
    while (!board_adc_read(&raw) && rk_millis() - last < 50u)
        rk_delay_us(200);

    for (;;) {
        while (rk_millis() == last)
            __WFI();
        last++;
        rk_iwdg_kick();
        if (board_adc_read(&raw)) {
            meas(&raw, *(const volatile uint16_t *)0x1fff75aau, &in);
            measured = last;
        } else if (last - measured > 100u) {
            in.t_fe = MEAS_BROKEN; /* the converter is dead: orderly stop, no new start */
        }
        in.good = rk_gpio_read(board_pins[RK_AT_FE_PG].port, board_pins[RK_AT_FE_PG].pin);
        in.fault = !rk_gpio_read(board_pins[RK_AT_FE_FLT].port, board_pins[RK_AT_FE_FLT].pin);
        while (board_can_read(&rx)) {
            if (rx.id == CAN_HOST)
                pwr_host(&p, rx.data, rx.len, last);
        }
        board_switch(pwr_tick(&p, &in, last));
        if (last % 100u == 0u) {
            pwr_status(&p, &in, frame);
            board_can_send(CAN_STATUS, frame);
        }
        if (last % 1000u == 50u) {
            pwr_values(&p, &in, RK_VERSION_MAJOR << 4 | RK_VERSION_MINOR, last, frame);
            board_can_send(CAN_VALUES, frame);
        }
        board_can_poll(last);
        lamps(&p, last);
        if (pwr_idle(&p, last))
            board_sleep();
    }
}
