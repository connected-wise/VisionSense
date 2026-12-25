/* SPDX-License-Identifier: Apache-2.0 */
/* Cooperative scheduler: a table of tasks with fixed periods, run from the main loop in table order. A task must return quickly. */
#ifndef RK_SCHED_H
#define RK_SCHED_H
#include <stddef.h>
#include <stdint.h>

typedef struct {
    const char *name;
    void (*run)(void *arg);
    void *arg;
    uint32_t period_ms; /* at least 1 */
    uint32_t offset_ms; /* first run after the start, spreads the load */
    /* set by the scheduler */
    uint32_t due;
    uint32_t runs;
    uint32_t late;     /* periods that were lost */
    uint32_t worst_us; /* longest run */
} rk_task_t;

typedef struct {
    rk_task_t *task;
    size_t count;
    uint32_t (*micros)(void); /* wraps at 2^32 */
    uint32_t window_start, busy_us;
    uint8_t load; /* percent of the last second */
} rk_sched_t;

void rk_sched_init(rk_sched_t *s, rk_task_t *task, size_t count, uint32_t (*micros)(void), uint32_t now_ms);
/* Runs every task that is due once. Returns the milliseconds until the next task is due, 0 if one is due already. */
uint32_t rk_sched_poll(rk_sched_t *s, uint32_t now_ms);
#endif
