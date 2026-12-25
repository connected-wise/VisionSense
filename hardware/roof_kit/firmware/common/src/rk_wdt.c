/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_wdt.h"

void rk_wdt_init(rk_wdt_t *w)
{
    w->count = 0;
    w->failed = RK_WDT_NONE;
}

uint8_t rk_wdt_add(rk_wdt_t *w, uint32_t limit_ms, uint32_t now_ms)
{
    if (w->count >= RK_WDT_MAX)
        return RK_WDT_NONE;
    w->limit[w->count] = limit_ms;
    w->last[w->count] = now_ms;
    return w->count++;
}

void rk_wdt_checkin(rk_wdt_t *w, uint8_t id, uint32_t now_ms)
{
    if (id < w->count)
        w->last[id] = now_ms;
}

bool rk_wdt_ok(rk_wdt_t *w, uint32_t now_ms)
{
    for (uint8_t i = 0; i < w->count && w->failed == RK_WDT_NONE; i++) {
        if (now_ms - w->last[i] > w->limit[i])
            w->failed = i;
    }
    return w->failed == RK_WDT_NONE;
}
