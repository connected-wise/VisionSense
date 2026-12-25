/* SPDX-License-Identifier: Apache-2.0 */
/* Watchdog over several tasks. The hardware watchdog is only served while every task checks in within its own limit. */
#ifndef RK_WDT_H
#define RK_WDT_H
#include <stdbool.h>
#include <stdint.h>

#define RK_WDT_MAX 16u
#define RK_WDT_NONE 0xffu

typedef struct {
    uint32_t limit[RK_WDT_MAX]; /* ms */
    uint32_t last[RK_WDT_MAX];
    uint8_t count;
    uint8_t failed; /* first task that missed its limit, else RK_WDT_NONE */
} rk_wdt_t;

void rk_wdt_init(rk_wdt_t *w);
/* Returns the number for rk_wdt_checkin, RK_WDT_NONE if the table is full. */
uint8_t rk_wdt_add(rk_wdt_t *w, uint32_t limit_ms, uint32_t now_ms);
void rk_wdt_checkin(rk_wdt_t *w, uint8_t id, uint32_t now_ms);
/* True: serve the hardware watchdog. After one failure it stays false, so the reset comes even if the task wakes up again. */
bool rk_wdt_ok(rk_wdt_t *w, uint32_t now_ms);
#endif
