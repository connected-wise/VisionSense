/* SPDX-License-Identifier: Apache-2.0 */
/* All that the program needs from the chip. hw_g4.c and can_g4.c do it on the board, tests/plant.c does it on a computer.
   Functions marked (tick) are called from the control tick only. */
#ifndef HW_H
#define HW_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "meas.h"

/* ---- measurements (tick) */
/* The scan that was started one tick ago, then starts the next one. False if there is none or if the converters do not answer. */
bool hw_adc_read(meas_raw_t *r);
/* Waits for the end of the scan, then switches both multiplexers, so they have most of a millisecond to settle. */
void hw_adc_mux(uint8_t channel);

/* ---- pins (tick) */
typedef struct {
    bool pwr_en, fe_fault, ovp;
    uint8_t ovp_events; /* rising edges of OVP, wraps */
} hw_pins_t;
void hw_pins_read(hw_pins_t *p);
void hw_en_main(bool on);
void hw_sup_ok(bool on);
void hw_sync(bool on);  /* 260 kHz on SYNC_A and SYNC_B, half a period apart */
void hw_uart_on(bool on); /* off: TX is an input, it must not feed the module while that is off */

/* ---- fans (tick) */
void hw_fan_duty(unsigned fan, uint8_t percent);
uint16_t hw_fan_rpm(unsigned fan);

/* ---- expanders (tick), see expand.h */
int hw_i2c(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn);
void hw_i2c_recover(void);

/* ---- rest */
uint32_t hw_lock(void); /* keeps the control tick out */
void hw_unlock(uint32_t state);
void hw_wdt_kick(void);

/* ---- service CAN (main loop) */
typedef struct {
    uint32_t id;
    uint8_t len, data[64];
    uint64_t time_ns;
} hw_can_frame_t;
bool hw_can_send(uint32_t id, const uint8_t *data, size_t len);
size_t hw_can_free(void);
bool hw_can_read(hw_can_frame_t *f);
bool hw_can_poll(void); /* false while the controller is off the bus because of errors */

/* ---- service UART (main loop) */
bool hw_uart_send(const uint8_t *data, size_t len);
size_t hw_uart_read(uint8_t *data, size_t cap, uint64_t *time_ns);

/* ---- time (main loop) */
uint32_t hw_millis(void);
uint64_t hw_time_ns(void);
#endif
