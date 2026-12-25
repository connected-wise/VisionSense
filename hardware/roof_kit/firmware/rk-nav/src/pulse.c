/* SPDX-License-Identifier: Apache-2.0 */
#include "pulse.h"

#include <string.h>

void pulse_init(pulse_t *p, const pulse_set_t *set)
{
    memset(p, 0, sizeof *p);
    p->set = *set;
}

/* The first edge of the grid that is not before tick from. */
static void find(pulse_t *p, const tb_line_t *l, uint64_t from)
{
    const int64_t t = (int64_t)(from - l->edge) - (int64_t)p->phase_ns * 17 / 100;
    const int64_t second = t >= 0 ? t / (int64_t)TB_HZ : -1 - (-t) / (int64_t)TB_HZ;
    const uint32_t rest = (uint32_t)(t - second * (int64_t)TB_HZ);

    p->second = l->second + (uint32_t)(int32_t)second;
    p->k = rest / (TB_HZ / p->rate); /* the edge before, or one too early */
    if (p->k >= p->rate)
        p->k = p->rate - 1u;
    for (;;) {
        p->next = tb_edge(l, p->second, p->k, p->rate, p->phase_ns);
        if ((int64_t)(p->next - from) >= 0)
            return;
        if (++p->k >= p->rate) {
            p->k = 0;
            p->second++;
        }
    }
}

/* Plans the next rising edge. again: the one that waits already is planned a second time. */
static pulse_order_t plan(pulse_t *p, const tb_line_t *l, uint64_t now, bool again)
{
    const bool same = p->any && p->rate == p->set.rate && p->phase_ns == p->set.phase_ns;

    if (!p->set.on || p->set.rate == 0u) {
        p->armed = p->any = false;
        return (pulse_order_t){.arm = false};
    }
    p->rate = p->set.rate;
    p->phase_ns = p->set.phase_ns;
    const uint32_t period = TB_HZ / p->rate;
    if (same && !again && ++p->k >= p->rate) {
        p->k = 0;
        p->second++;
    }
    if (same)
        p->next = tb_edge(l, p->second, p->k, p->rate, p->phase_ns);
    const uint64_t soonest = now + PULSE_MARGIN;
    const uint64_t gap = p->next - p->last_rise;
    const bool regular = same && gap > period - period / 10u && gap < period + period / 10u;
    const bool too_late = (int64_t)(p->next - soonest) < 0;
    /* Off the grid after a step of the time, new settings or a late interrupt. The new gap is never shorter than 0.9 periods. */
    if (!regular || too_late) {
        const uint64_t earliest = p->last_rise + period - period / 10u;
        if (regular)
            p->late++;
        find(p, l, p->any && (int64_t)(earliest - soonest) > 0 ? earliest : soonest);
        p->skipped = p->any && p->next - p->last_rise > period + period / 10u;
    }
    p->armed = true;
    p->high = false;
    return (pulse_order_t){.arm = true, .level = true, .tick = p->next};
}

pulse_order_t pulse_next(pulse_t *p, const tb_line_t *l, uint64_t now)
{
    if (!p->armed || p->high) /* start, or the pulse is over */
        return plan(p, l, now, false);

    /* The rising edge is out. */
    const uint32_t h = p->head;
    p->last_rise = p->next;
    p->any = true;
    if (h - p->tail < PULSE_RING) {
        const int64_t in = (int64_t)((uint64_t)p->k * 1000000000u / p->rate) + p->phase_ns;
        pulse_edge_t *e = &p->ring[h % PULSE_RING];
        *e = (pulse_edge_t){.tick = p->next, .second = p->second, .in_second_ns = (uint32_t)in, .frame = p->frame, .width_us = p->set.width_us,
                            .state = l->state, .tai = l->tai, .skipped = p->skipped};
        if (in < 0) {
            e->second--;
            e->in_second_ns += 1000000000u;
        } else if (in >= 1000000000) {
            e->second++;
            e->in_second_ns -= 1000000000u;
        }
        __atomic_store_n(&p->head, h + 1u, __ATOMIC_RELEASE);
    } else {
        p->ring_lost++;
    }
    p->frame++;
    p->skipped = false;
    p->high = true;
    p->next += (uint64_t)p->set.width_us * TB_US;
    if ((int64_t)(p->next - now) < (int64_t)PULSE_MARGIN)
        p->next = now + PULSE_MARGIN;
    return (pulse_order_t){.arm = true, .level = false, .tick = p->next};
}

pulse_order_t pulse_replan(pulse_t *p, const tb_line_t *l, uint64_t now)
{
    if (p->armed && p->high)
        return (pulse_order_t){.arm = true, .level = false, .tick = p->next};
    /* Close: the edge stays as it is in the registers. It may be out already, then its interrupt does the rest. Twice the margin, because the
       line moves by up to 10 us and an edge that comes nearer must not be left out. */
    if (p->armed && (int64_t)(p->next - now) < 2 * (int64_t)PULSE_MARGIN)
        return (pulse_order_t){.arm = true, .level = true, .tick = p->next};
    return plan(p, l, now, p->armed);
}

bool pulse_take(pulse_t *p, pulse_edge_t *e)
{
    if (p->tail == __atomic_load_n(&p->head, __ATOMIC_ACQUIRE))
        return false;
    *e = p->ring[p->tail % PULSE_RING];
    p->tail++;
    return true;
}
