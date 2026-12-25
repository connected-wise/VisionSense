/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_sched.h"

#define WINDOW_US 1000000u

void rk_sched_init(rk_sched_t *s, rk_task_t *task, size_t count, uint32_t (*micros)(void), uint32_t now_ms)
{
    *s = (rk_sched_t){.task = task, .count = count, .micros = micros, .window_start = micros()};
    for (size_t i = 0; i < count; i++) {
        task[i].due = now_ms + task[i].offset_ms;
        task[i].runs = task[i].late = task[i].worst_us = 0;
    }
}

uint32_t rk_sched_poll(rk_sched_t *s, uint32_t now_ms)
{
    uint32_t wait = UINT32_MAX;

    for (size_t i = 0; i < s->count; i++) {
        rk_task_t *t = &s->task[i];
        const uint32_t behind = now_ms - t->due;
        if (behind < 0x80000000u) {
            const uint32_t start = s->micros();
            t->run(t->arg);
            const uint32_t took = s->micros() - start;
            t->runs++;
            if (took > t->worst_us)
                t->worst_us = took;
            s->busy_us += took;
            /* Lost periods are counted and not made up, so a long task cannot cause a burst. */
            t->late += behind / t->period_ms;
            t->due += (behind / t->period_ms + 1u) * t->period_ms;
        }
        const uint32_t left = t->due - now_ms;
        if (left < wait)
            wait = left;
    }
    const uint32_t window = s->micros() - s->window_start;
    if (window >= WINDOW_US) {
        const uint32_t load = s->busy_us / (window / 100u);
        s->load = (uint8_t)(load > 100u ? 100u : load);
        s->busy_us = 0;
        s->window_start += window;
    }
    return wait;
}
