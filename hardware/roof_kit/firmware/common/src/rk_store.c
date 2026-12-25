/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_store.h"

#include <string.h>

#include "rk_crc32.h"

#define MAGIC 0x524b5354u /* RKST */

typedef struct {
    uint32_t magic, sequence, length, data_crc, reserved, header_crc;
} header_t;
_Static_assert(sizeof(header_t) == RK_STORE_HEADER, "size of the store header");

bool rk_flash_blank(const rk_flash_t *f, uint32_t addr, size_t len)
{
    uint8_t w[RK_FLASH_WORD];

    for (size_t i = 0; i < len; i += sizeof w) {
        if (f->read(f->ctx, addr + (uint32_t)i, w, sizeof w) != 0)
            return false;
        for (size_t k = 0; k < sizeof w; k++) {
            if (w[k] != 0xffu)
                return false;
        }
    }
    return true;
}

static uint32_t header_crc(const header_t *h) { return rk_crc32(0, h, offsetof(header_t, header_crc)); }

/* Checks one copy. compare may be NULL, else same tells if the content is equal to it. */
static bool check(const rk_store_t *s, unsigned i, header_t *h, const uint8_t *compare, size_t len, bool *same)
{
    const rk_flash_t *f = s->flash;
    uint8_t w[32];
    uint32_t crc = 0;

    if (f->read(f->ctx, s->addr[i], h, sizeof *h) != 0 || h->magic != MAGIC || h->header_crc != header_crc(h) || h->length > f->page_size - sizeof *h)
        return false;
    bool equal = compare != NULL && len == h->length;
    for (uint32_t at = 0; at < h->length; at += (uint32_t)sizeof w) {
        const size_t n = h->length - at < sizeof w ? h->length - at : sizeof w;
        if (f->read(f->ctx, s->addr[i] + (uint32_t)sizeof *h + at, w, n) != 0)
            return false;
        crc = rk_crc32(crc, w, n);
        equal = equal && memcmp(w, compare + at, n) == 0;
    }
    if (same != NULL)
        *same = equal;
    return crc == h->data_crc;
}

void rk_store_init(rk_store_t *s, const rk_flash_t *flash, uint32_t page_a, uint32_t page_b)
{
    *s = (rk_store_t){.flash = flash, .addr = {page_a, page_b}, .current = 2};
}

rk_store_result_t rk_store_load(rk_store_t *s, void *data, size_t cap, size_t *len)
{
    header_t h[2];
    bool good[2];

    for (unsigned i = 0; i < 2u; i++)
        good[i] = check(s, i, &h[i], NULL, 0, NULL);
    s->current = 2;
    *len = 0;
    if (!good[0] && !good[1])
        return RK_STORE_EMPTY;
    unsigned i = good[1] ? 1u : 0u;
    if (good[0] && good[1])
        i = h[1].sequence - h[0].sequence < 0x80000000u ? 1u : 0u;
    s->current = (uint8_t)i;
    s->sequence = h[i].sequence;
    if (h[i].length > cap || s->flash->read(s->flash->ctx, s->addr[i] + RK_STORE_HEADER, data, h[i].length) != 0)
        return RK_STORE_ERROR;
    *len = h[i].length;
    return good[0] && good[1] ? RK_STORE_OK : RK_STORE_ONE_COPY;
}

rk_store_result_t rk_store_save(rk_store_t *s, const void *data, size_t len)
{
    const rk_flash_t *f = s->flash;
    const uint8_t *p = data;
    const unsigned to = s->current == 0u ? 1u : 0u;
    const uint32_t addr = s->addr[to];
    header_t h;
    bool same = false;

    if (len > f->page_size - sizeof h)
        return RK_STORE_ERROR;
    if (s->current < 2u && check(s, s->current, &h, p, len, &same) && same)
        return RK_STORE_OK;
    if (f->erase(f->ctx, addr) != 0)
        return RK_STORE_ERROR;
    for (size_t at = 0; at < len; at += RK_FLASH_WORD) {
        uint8_t w[RK_FLASH_WORD] = {0};
        memcpy(w, p + at, len - at < sizeof w ? len - at : sizeof w);
        if (f->program(f->ctx, addr + RK_STORE_HEADER + (uint32_t)at, w, sizeof w) != 0)
            return RK_STORE_ERROR;
    }
    /* The header comes last. Without it the copy does not count. */
    h = (header_t){.magic = MAGIC, .sequence = s->current < 2u ? s->sequence + 1u : 1u, .length = (uint32_t)len, .data_crc = rk_crc32(0, data, len)};
    h.header_crc = header_crc(&h);
    header_t back;
    if (f->program(f->ctx, addr, &h, sizeof h) != 0 || !check(s, to, &back, p, len, &same) || !same)
        return RK_STORE_ERROR;
    s->current = (uint8_t)to;
    s->sequence = h.sequence;
    return RK_STORE_OK;
}
