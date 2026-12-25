/* SPDX-License-Identifier: Apache-2.0 */
/* Parts of the register layer that main.c, the boot loader and the bring-up program call directly. The rest is in hw.h.
   Register names come from the CMSIS device header. Facts marked (memory) come from general knowledge of RM0440 or of the datasheet and
   must be compared with them before the first start. Nothing here has run on a chip. */
#ifndef BOARD_H
#define BOARD_H
#include "hw.h"
#include "keep.h"
#include "rk_port.h"
#include "rk_pwr_pins.h"

enum { RK_PWR_PIN_TABLE(RK_PIN_INDEX) PIN_COUNT };
extern const rk_pin_t board_pins[PIN_COUNT];

#define KEEP_STORE ((volatile keep_store_t *)KEEP_ADDR)
#define SLOT_NOT_SET 0xffu

#define CAUSE_NOT_SET 0xffu
#define GO_START 1u /* keep.go: start the program without another check */
#define GO_STAY 2u  /* stay in the boot loader and wait for a program */

typedef struct {
    keep_t k;
    bool known;          /* the record was good and the chip kept its supply */
    uint8_t cause, slot; /* enum rkp_reset_cause, enum rkp_slot */
    uint8_t go;          /* for the boot loader: what the record asked for */
} early_t;
/* First thing after a reset, within microseconds: EN_MAIN goes high again if the converters ran, then all other pins get their start
   state. loader: called by the boot loader. The program calls it too, and finds what the loader has written down. */
void board_early(early_t *e, bool loader);

/* Clocks and modes of all peripherals of hw.h. After rk_clock_init. False if a converter does not calibrate. */
bool board_init(void);
meas_factory_t board_factory(void);
/* 1 ms interrupt that calls tick with rk_millis. */
void board_tick_start(void (*tick)(uint32_t now));
void board_tick_stop(void);
/* Microseconds in the tick since the last call, and the longest one since the start. */
uint32_t board_tick_time(uint32_t *longest);

/* CAN FD at 500 kbit/s and 2 Mbit/s. */
void board_can_init(void);

/* Off state: everything to its start state, 16 MHz, Stop 1 for one second at most. After board_off_enter only a reset leads back. */
#define WAKE_TIMER 1u
#define WAKE_PIN 2u
#define WAKE_CAN 4u
void board_off_enter(void);
unsigned board_off_wait(void);
#endif
