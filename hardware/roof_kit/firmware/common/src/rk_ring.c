/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_ring.h"

#include <string.h>

/* Acquire and release make sure that the other side sees the bytes before it sees the new counter. */
static uint32_t get(const uint32_t *p) { return __atomic_load_n(p, __ATOMIC_ACQUIRE); }
static void set(uint32_t *p, uint32_t v) { __atomic_store_n(p, v, __ATOMIC_RELEASE); }

bool rk_ring_init(rk_ring_t *r, uint8_t *buf, uint32_t size)
{
    if (buf == NULL || size == 0u || (size & (size - 1u)) != 0u)
        return false;
    r->buf = buf;
    r->size = size;
    r->head = 0;
    r->tail = 0;
    return true;
}

uint32_t rk_ring_used(const rk_ring_t *r) { return get(&r->head) - get(&r->tail); }
uint32_t rk_ring_free(const rk_ring_t *r) { return r->size - rk_ring_used(r); }

bool rk_ring_write(rk_ring_t *r, const uint8_t *data, uint32_t len)
{
    const uint32_t head = r->head, at = head & (r->size - 1u);

    if (len > r->size - (head - get(&r->tail)))
        return false;
    const uint32_t first = len < r->size - at ? len : r->size - at;
    memcpy(&r->buf[at], data, first);
    memcpy(r->buf, data + first, len - first);
    set(&r->head, head + len);
    return true;
}

uint32_t rk_ring_peek(const rk_ring_t *r, const uint8_t **data)
{
    const uint32_t tail = r->tail, at = tail & (r->size - 1u);
    const uint32_t used = get(&r->head) - tail;

    *data = &r->buf[at];
    return used < r->size - at ? used : r->size - at;
}

void rk_ring_skip(rk_ring_t *r, uint32_t len) { set(&r->tail, r->tail + len); }

uint32_t rk_ring_read(rk_ring_t *r, uint8_t *data, uint32_t len)
{
    uint32_t done = 0;

    while (done < len) {
        const uint8_t *p;
        uint32_t n = rk_ring_peek(r, &p);
        if (n == 0u)
            break;
        if (n > len - done)
            n = len - done;
        memcpy(data + done, p, n);
        rk_ring_skip(r, n);
        done += n;
    }
    return done;
}
