/* SPDX-License-Identifier: Apache-2.0 */
/* Event log: a ring of 32 byte entries over several flash pages. New events wait in memory, because erasing a page takes about 25 ms.
   rk_evlog_add may be called from the main loop only, not from an interrupt. */
#ifndef RK_EVLOG_H
#define RK_EVLOG_H
#include "rk_flash.h"

#define RK_EVLOG_QUEUE 16u

typedef struct {
    uint32_t index; /* counts all events from 1, survives a restart */
    uint16_t start; /* number of the start of the board */
    uint16_t code;
    uint64_t time_ns;
    int32_t value;
    uint32_t uptime_ms;
    uint8_t source, severity, flags, reserved;
    uint32_t crc;
} rk_event_t;
_Static_assert(sizeof(rk_event_t) == 32u, "size of an event");

typedef struct {
    const rk_flash_t *flash;
    uint32_t base;
    uint32_t slots; /* in all pages */
    uint32_t pos;   /* next slot to write */
    uint32_t next_index;
    uint16_t start;
    uint32_t lost; /* events that found the queue full or the flash broken */
    rk_event_t queue[RK_EVLOG_QUEUE];
    uint8_t head, used, failures;
} rk_evlog_t;

/* pages must be 2 or more. Reads the whole log to find its end. */
void rk_evlog_init(rk_evlog_t *l, const rk_flash_t *flash, uint32_t base, uint32_t pages);
/* index, start and crc of e are filled in. Returns the index. */
uint32_t rk_evlog_add(rk_evlog_t *l, const rk_event_t *e);
/* Writes one waiting event. Returns true while there is more to write. Call it from a slow task. */
bool rk_evlog_flush(rk_evlog_t *l);
/* Finds the stored event with the smallest index that is not below from. False if there is none. */
bool rk_evlog_read(const rk_evlog_t *l, uint32_t from, rk_event_t *e);
/* Erases all pages. The index goes on counting. */
bool rk_evlog_clear(rk_evlog_t *l);
#endif
