/* SPDX-License-Identifier: Apache-2.0 */
/* What the board must remember over a restart of the processor. The converters and the expander outputs run on without the processor,
   so the program that starts has to know what is on. Two copies in the SRAM: a reset in the middle of a write leaves the other one.
   The boot loader and the program use the same address and the same layout, see shared.ld. A short dip of the supply resets the chip and the
   expanders but can leave the SRAM as it was, so a reset by the supply must erase both copies first (handover.h). */
#ifndef KEEP_H
#define KEEP_H
#include <stdbool.h>
#include <stdint.h>

#define KEEP_ADDR 0x20017c00u
#define KEEP_STARTS_MAX 3u /* more restarts than this within KEEP_GOOD_MS: the bus is not held any more */
#define KEEP_GOOD_MS 60000u

typedef struct {
    uint32_t sequence;
    uint8_t bus_on; /* EN_MAIN is high */
    uint8_t step;   /* pwr_step_t */
    uint8_t reason; /* rkp_power_reason */
    uint8_t starts; /* restarts with the bus on, cleared after KEEP_GOOD_MS */
    /* written by the boot loader for the program */
    uint8_t loader;      /* 1: a boot loader ran before the program */
    uint8_t slot;        /* rkp_slot */
    uint8_t go;          /* one of the GO_ values in handover.h */
    uint8_t reset_cause; /* the first cause, kept over the reset of the boot loader. 0xff: none */
    /* power logic */
    uint16_t outexp, want; /* output levels of U28, channels that shall be on */
    uint8_t sysexp;        /* output levels of U30 */
    uint8_t carrier;       /* car_state_t */
    uint8_t carrier_restarts;
    uint8_t retries, sags, ovp;
    bool ignition_seen, loop_seen, flat, block, host_ready, host_seen;
    uint32_t carrier_ms; /* since the carrier came on. While it is off: since it went off, up to the 10 s that it has to stay off */
    uint32_t locked;     /* outputs that stay off after too many trips, bits of enum rkp_channel */
    uint32_t hold_ms;    /* what is left of the service hold, 0: none */
    uint32_t crc;
} keep_t;
_Static_assert(sizeof(keep_t) == 44u, "no gaps, the program compares whole records");

typedef struct {
    keep_t copy[2];
} keep_store_t;

/* The newest good copy. False if there is none, then out holds zeros. */
bool keep_load(const volatile keep_store_t *s, keep_t *out);
/* Writes over the older copy. */
void keep_save(volatile keep_store_t *s, keep_t *k);
void keep_erase(volatile keep_store_t *s);
/* True if a restart shall leave the converters running. */
static inline bool keep_hold(const keep_t *k) { return k->bus_on != 0u && k->starts <= KEEP_STARTS_MAX; }
#endif
