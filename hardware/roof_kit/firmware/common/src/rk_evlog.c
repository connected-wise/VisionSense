/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_evlog.h"

#include "rk_crc32.h"

#define MAX_FAILURES 8u

static uint32_t event_crc(const rk_event_t *e) { return rk_crc32(0, e, offsetof(rk_event_t, crc)); }
static uint32_t slot_addr(const rk_evlog_t *l, uint32_t slot) { return l->base + slot * (uint32_t)sizeof(rk_event_t); }

static bool read_slot(const rk_evlog_t *l, uint32_t slot, rk_event_t *e)
{
    return l->flash->read(l->flash->ctx, slot_addr(l, slot), e, sizeof *e) == 0;
}

void rk_evlog_init(rk_evlog_t *l, const rk_flash_t *flash, uint32_t base, uint32_t pages)
{
    rk_event_t e;

    *l = (rk_evlog_t){.flash = flash, .base = base, .slots = pages * flash->page_size / (uint32_t)sizeof(rk_event_t), .next_index = 1, .start = 1};
    for (uint32_t i = 0; i < l->slots; i++) {
        if (read_slot(l, i, &e) && e.index != UINT32_MAX && e.index >= l->next_index && e.crc == event_crc(&e)) {
            l->next_index = e.index + 1u;
            l->start = (uint16_t)(e.start + 1u);
            l->pos = (i + 1u) % l->slots;
        }
    }
}

uint32_t rk_evlog_add(rk_evlog_t *l, const rk_event_t *e)
{
    const uint32_t index = l->next_index++;

    if (l->used >= RK_EVLOG_QUEUE) {
        l->lost++;
        return index;
    }
    rk_event_t *q = &l->queue[(l->head + l->used) % RK_EVLOG_QUEUE];
    *q = *e;
    q->index = index;
    q->start = l->start;
    q->crc = event_crc(q);
    l->used++;
    return index;
}

/* Finds a slot that can take 32 bytes. Slots that a power cut left half written are passed over. */
static bool prepare(rk_evlog_t *l)
{
    const uint32_t per_page = l->flash->page_size / (uint32_t)sizeof(rk_event_t);

    for (uint32_t i = 0; i < per_page; i++) {
        const uint32_t addr = slot_addr(l, l->pos);
        if (l->pos % per_page == 0u) {
            if (rk_flash_blank(l->flash, addr, l->flash->page_size))
                return true;
            if (l->flash->erase(l->flash->ctx, addr) == 0 && rk_flash_blank(l->flash, addr, l->flash->page_size))
                return true;
            l->pos = (l->pos + per_page) % l->slots; /* a page that cannot be erased must not block the log */
            return false;
        }
        if (rk_flash_blank(l->flash, addr, sizeof(rk_event_t)))
            return true;
        l->pos = (l->pos + 1u) % l->slots;
    }
    return false;
}

bool rk_evlog_flush(rk_evlog_t *l)
{
    if (l->used == 0u)
        return false;
    const rk_event_t *q = &l->queue[l->head];
    rk_event_t back;
    const bool ready = prepare(l);
    const bool done = ready && l->flash->program(l->flash->ctx, slot_addr(l, l->pos), q, sizeof *q) == 0 && read_slot(l, l->pos, &back) &&
                      back.index == q->index && back.crc == q->crc && event_crc(&back) == q->crc;
    if (ready)
        l->pos = (l->pos + 1u) % l->slots;
    if (!done && ++l->failures < MAX_FAILURES)
        return true;
    if (!done)
        l->lost++;
    l->failures = 0;
    l->head = (uint8_t)((l->head + 1u) % RK_EVLOG_QUEUE);
    l->used--;
    return l->used != 0u;
}

bool rk_evlog_read(const rk_evlog_t *l, uint32_t from, rk_event_t *e)
{
    rk_event_t t;
    bool found = false;

    for (uint32_t i = 0; i < l->slots; i++) {
        if (read_slot(l, i, &t) && t.index >= from && t.index != UINT32_MAX && (!found || t.index < e->index) && t.crc == event_crc(&t)) {
            *e = t;
            found = true;
        }
    }
    return found;
}

bool rk_evlog_clear(rk_evlog_t *l)
{
    bool good = true;

    for (uint32_t at = 0; at < l->slots * (uint32_t)sizeof(rk_event_t); at += l->flash->page_size)
        good = l->flash->erase(l->flash->ctx, l->base + at) == 0 && good;
    l->pos = 0;
    return good;
}
