/* SPDX-License-Identifier: Apache-2.0 */
/* Text console for the first power-on of a board, section 11 of electronics/rk-pwr/DESIGN.md. Nothing switches on by itself. */
#ifndef CONSOLE_H
#define CONSOLE_H
#include "expand.h"
#include "hw.h"

#define QUIET_LIMIT 600000u /* ms without a character, then everything goes off */
#define BUS_START_MIN 9000
#define BUS_START_MAX 30000
#define BUS_READY 20000
#define TOO_WARM 9500

typedef struct {
    meas_t meas;
    expand_t expand;
    hw_pins_t pins;
    uint16_t out;  /* levels for U28 */
    uint8_t sys;   /* levels for U30 */
    uint8_t duty[2], mux;
    bool en, sync, sup_ok, adc_ok, locked, watch, sleep, hang;
    uint32_t last_char, next_watch, ticks;
    char line[48];
    uint8_t len;
    /* told by main.c */
    bool crystal, self_test;
    uint8_t reset_cause;
    uint8_t uid[12];
} console_t;

void console_init(console_t *c, const meas_factory_t *f, uint32_t now);
void console_tick(console_t *c, uint32_t now); /* every millisecond, from the main loop */
void console_char(console_t *c, char ch, uint32_t now);
/* Everything off, in the order cameras, carrier, converters. */
void console_all_off(console_t *c, const char *why);
#endif
