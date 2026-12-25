/* SPDX-License-Identifier: Apache-2.0 */
/* The three I2C expanders. Writes the output register before the direction register, because the output latches are high after power on.
   Reads the settings back, finds an expander that was reset or a blocked bus, and repairs both. */
#ifndef EXPAND_H
#define EXPAND_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    /* Write wn bytes, then read rn bytes after a repeated start. 0 when good. Must return within 1 ms. */
    int (*transfer)(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn);
    void (*recover)(void); /* clock pulses until the bus is free, then a new start of the controller */

    bool ok;       /* all three answered in the last round */
    uint16_t in;   /* U29 */
    uint8_t sys;   /* U30 */
    uint32_t errors, repairs;
    /* internal */
    uint16_t out_sent;
    uint8_t sys_sent, slot, bad;
    bool set_up, sent;
    uint32_t next_try, next_check;
} expand_t;

void expand_init(expand_t *e, int (*transfer)(uint8_t, const uint8_t *, size_t, uint8_t *, size_t), void (*recover)(void), uint32_t now);
/* One step per millisecond: at most one write and one read. outexp and sysexp are the wanted levels, sys_inputs is always kept as input. */
void expand_tick(expand_t *e, uint16_t outexp, uint8_t sysexp, uint32_t now);
#endif
