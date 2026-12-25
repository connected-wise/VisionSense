/* SPDX-License-Identifier: Apache-2.0 */
#include "expand.h"

#include <string.h>

#include "rk_pwr_pins.h"

/* Register numbers of the PCAL6416A and the TCA9534: Linux drivers/gpio/gpio-pca953x.c. A 16 bit part has two bytes per register.
   The number of the extended registers follows pca953x_recalc_addr there: 0x23 becomes 0x46, 0x24 becomes 0x48, 0x25 becomes 0x4a. */
#define P16_INPUT 0x00u
#define P16_OUTPUT 0x02u
#define P16_INVERT 0x04u
#define P16_DIRECTION 0x06u
#define P16_PULL_ENABLE 0x46u
#define P16_PULL_SELECT 0x48u
#define P16_INT_MASK 0x4au
#define P8_INPUT 0x00u
#define P8_OUTPUT 0x01u
#define P8_INVERT 0x02u
#define P8_DIRECTION 0x03u

#define SYS_INPUTS ((uint8_t)~RK_SYSEXP_OUTPUTS)
#define OUT_INPUTS 0x8000u /* P1.7 of U28 is not used */

void expand_init(expand_t *e, int (*transfer)(uint8_t, const uint8_t *, size_t, uint8_t *, size_t), void (*recover)(void), uint32_t now)
{
    memset(e, 0, sizeof *e);
    e->transfer = transfer;
    e->recover = recover;
    e->next_try = e->next_check = now;
}

static bool write16(expand_t *e, uint8_t addr, uint8_t reg, uint16_t v)
{
    const uint8_t w[3] = {reg, (uint8_t)v, (uint8_t)(v >> 8)};
    return e->transfer(addr, w, sizeof w, NULL, 0) == 0;
}

static bool read16(expand_t *e, uint8_t addr, uint8_t reg, uint16_t *v)
{
    uint8_t r[2];
    if (e->transfer(addr, &reg, 1, r, sizeof r) != 0)
        return false;
    *v = (uint16_t)(r[0] | (uint32_t)r[1] << 8);
    return true;
}

static bool write8(expand_t *e, uint8_t reg, uint8_t v)
{
    const uint8_t w[2] = {reg, v};
    return e->transfer(RK_SYSEXP_ADDR, w, sizeof w, NULL, 0) == 0;
}

static bool read8(expand_t *e, uint8_t reg, uint8_t *v) { return e->transfer(RK_SYSEXP_ADDR, &reg, 1, v, 1) == 0; }

/* Outputs first, then the directions. The same levels again do no harm when the expander still has them from before a restart. */
static bool set_up(expand_t *e, uint16_t out, uint8_t sys)
{
    if (!write16(e, RK_OUTEXP_ADDR, P16_OUTPUT, out) || !write16(e, RK_OUTEXP_ADDR, P16_INVERT, 0) || !write16(e, RK_OUTEXP_ADDR, P16_DIRECTION, OUT_INPUTS) ||
        !write8(e, P8_OUTPUT, sys) || !write8(e, P8_INVERT, 0) || !write8(e, P8_DIRECTION, SYS_INPUTS) ||
        !write16(e, RK_INEXP_ADDR, P16_DIRECTION, 0xffff) || !write16(e, RK_INEXP_ADDR, P16_INVERT, 0) ||
        !write16(e, RK_INEXP_ADDR, P16_PULL_SELECT, 0xffff) || !write16(e, RK_INEXP_ADDR, P16_PULL_ENABLE, RK_INEXP_PULLUPS))
        return false;
    e->out_sent = out;
    e->sys_sent = sys;
    e->sent = true;
    return true;
}

/* True if the expanders still have what was written. */
static bool verify(expand_t *e, unsigned part, bool *same)
{
    uint16_t a, b;
    uint8_t c, d;

    switch (part) {
    case 0:
        if (!read16(e, RK_OUTEXP_ADDR, P16_OUTPUT, &a) || !read16(e, RK_OUTEXP_ADDR, P16_DIRECTION, &b))
            return false;
        *same = a == e->out_sent && b == OUT_INPUTS;
        return true;
    case 1:
        if (!read8(e, P8_OUTPUT, &c) || !read8(e, P8_DIRECTION, &d))
            return false;
        *same = c == e->sys_sent && d == SYS_INPUTS;
        return true;
    default:
        if (!read16(e, RK_INEXP_ADDR, P16_PULL_ENABLE, &a) || !read16(e, RK_INEXP_ADDR, P16_DIRECTION, &b))
            return false;
        *same = a == RK_INEXP_PULLUPS && b == 0xffffu;
        return true;
    }
}

static void failed(expand_t *e, uint32_t now)
{
    e->errors++;
    e->set_up = false;
    if (e->bad < 255u)
        e->bad++;
    if (e->bad >= 3u)
        e->ok = false; /* one or two lost transfers are no fault */
    e->recover();
    e->next_try = now + (e->bad < 10u ? 2u : 20u);
}

void expand_tick(expand_t *e, uint16_t outexp, uint8_t sysexp, uint32_t now)
{
    if (!e->set_up) {
        if (now - e->next_try >= 0x80000000u)
            return;
        if (!set_up(e, outexp, sysexp) || !read16(e, RK_INEXP_ADDR, P16_INPUT, &e->in) || !read8(e, P8_INPUT, &e->sys)) {
            failed(e, now);
            return;
        }
        e->set_up = e->ok = true;
        e->bad = 0;
        e->next_check = now + 100u;
        return;
    }
    if (outexp != e->out_sent) {
        if (!write16(e, RK_OUTEXP_ADDR, P16_OUTPUT, outexp)) {
            failed(e, now);
            return;
        }
        e->out_sent = outexp;
    }
    if (sysexp != e->sys_sent) {
        if (!write8(e, P8_OUTPUT, sysexp)) {
            failed(e, now);
            return;
        }
        e->sys_sent = sysexp;
    }
    bool good;
    e->slot++;
    if (now - e->next_check < 0x80000000u) {
        bool same = false;
        good = verify(e, e->slot % 3u, &same);
        e->next_check = now + 33u;
        if (good && !same) { /* lost its settings, for example by a disturbance. It will be written again */
            e->repairs++;
            e->set_up = false;
            e->next_try = now;
        }
    } else {
        good = (e->slot & 1u) != 0u ? read16(e, RK_INEXP_ADDR, P16_INPUT, &e->in) : read8(e, P8_INPUT, &e->sys);
    }
    if (!good)
        failed(e, now);
    else
        e->bad = 0;
}
