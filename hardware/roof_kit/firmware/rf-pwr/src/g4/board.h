/* SPDX-License-Identifier: Apache-2.0 */
/* The parts of the STM32G474 that only RF-PWR uses. Clock, time, pins and watchdog come from common/stm32g474.
   Register names come from the CMSIS device header. Facts marked (memory) are general knowledge of RM0440 and must be compared with it
   before the first start. Nothing here has run on a chip. */
#ifndef BOARD_H
#define BOARD_H
#include "meas.h"
#include "pins.h"
#include "rk_port.h"

enum { RF_PIN_TABLE(RK_PIN_INDEX) PIN_COUNT };
extern const rk_pin_t board_pins[PIN_COUNT];

/* First thing after a reset: all pins to their start state. The switch stays as it was if resume is true. */
bool board_early(void);
bool board_adc_init(void);
/* Values of the scan before, and starts the next one. False if there are none. */
bool board_adc_read(meas_raw_t *r);
void board_switch(bool on);
void board_lamps(bool run, bool err);

typedef struct {
    uint16_t id;
    uint8_t len, data[8];
} board_can_t;
void board_can_init(uint16_t accept);
bool board_can_read(board_can_t *f);
void board_can_send(uint16_t id, const uint8_t data[8]);
void board_can_poll(uint32_t now); /* restarts the controller after a bus error */

/* Everything off, Stop 1 until the ignition comes. Ends with a reset of the chip. */
__NO_RETURN void board_sleep(void);
#endif
