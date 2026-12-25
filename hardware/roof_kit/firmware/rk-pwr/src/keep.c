/* SPDX-License-Identifier: Apache-2.0 */
#include "keep.h"

#include <stddef.h>
#include <string.h>

#include "rk_crc32.h"

/* The seed keeps a block of zeros from being valid. */
static uint32_t sum(const keep_t *k) { return rk_crc32(0x4b454550u, k, offsetof(keep_t, crc)); }

static void copy_out(const volatile keep_t *from, keep_t *to)
{
    const volatile uint32_t *f = (const volatile uint32_t *)from;
    uint32_t w[sizeof(keep_t) / 4u];

    _Static_assert(sizeof(keep_t) % 4u == 0u, "size of the record");
    for (size_t i = 0; i < sizeof w / sizeof w[0]; i++)
        w[i] = f[i];
    memcpy(to, w, sizeof *to);
}

bool keep_load(const volatile keep_store_t *s, keep_t *out)
{
    keep_t k[2];
    bool good[2];

    for (size_t i = 0; i < 2u; i++) {
        copy_out(&s->copy[i], &k[i]);
        good[i] = k[i].crc == sum(&k[i]);
    }
    if (!good[0] && !good[1]) {
        memset(out, 0, sizeof *out);
        out->reset_cause = 0xffu;
        return false;
    }
    const bool second = good[1] && (!good[0] || k[1].sequence - k[0].sequence < 0x80000000u);
    *out = k[second ? 1 : 0];
    return true;
}

void keep_save(volatile keep_store_t *s, keep_t *k)
{
    uint32_t w[sizeof(keep_t) / 4u];

    k->sequence++;
    k->crc = sum(k);
    memcpy(w, k, sizeof w);
    volatile uint32_t *to = (volatile uint32_t *)&s->copy[k->sequence % 2u];
    for (size_t i = 0; i < sizeof w / sizeof w[0]; i++)
        to[i] = w[i];
}

void keep_erase(volatile keep_store_t *s)
{
    keep_t k;

    for (size_t i = 0; i < 2u; i++) {
        copy_out(&s->copy[i], &k);
        s->copy[i].crc = ~sum(&k);
    }
}
