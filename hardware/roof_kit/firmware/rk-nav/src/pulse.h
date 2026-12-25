/* SPDX-License-Identifier: Apache-2.0 */
/* Plans the edges of one compare channel: the camera trigger or the own PPS. The compare hardware makes the edge, the interrupt behind it
   asks for the next one. So the delay of the interrupt never moves an edge. No hardware access here. */
#ifndef PULSE_H
#define PULSE_H
#include "timebase.h"

#define PULSE_RING 16u
#define PULSE_MARGIN 3400u /* 20 us: planning and writing the registers takes about 5 to 9 us. A closer edge could be missed */

typedef struct {
    uint64_t tick;   /* planned rising edge */
    uint32_t second; /* second of the output time it belongs to */
    uint32_t in_second_ns;
    uint32_t frame; /* counts every edge since the start */
    uint32_t width_us;
    uint8_t state; /* tb_state_t */
    bool tai, skipped;
} pulse_edge_t;

typedef struct {
    bool on;
    uint8_t rate; /* edges per second */
    uint32_t width_us;
    int32_t phase_ns; /* after the grid */
} pulse_set_t;

typedef struct {
    pulse_set_t set;          /* wanted, takes effect with the next rising edge */
    bool armed, high;         /* high: the next edge is the falling one */
    uint64_t next, last_rise; /* ticks */
    bool any;                 /* last_rise is valid */
    uint32_t second, k, frame;
    uint8_t rate;
    int32_t phase_ns;
    bool skipped;
    uint32_t late; /* edges that were left out because the interrupt came too late */
    pulse_edge_t ring[PULSE_RING];
    volatile uint32_t head;
    uint32_t tail;
    uint32_t ring_lost;
} pulse_t;

/* What the compare channel has to do next. */
typedef struct {
    bool arm;
    bool level; /* level of the pin from this tick on */
    uint64_t tick;
} pulse_order_t;

void pulse_init(pulse_t *p, const pulse_set_t *set);
/* After a compare match, or to start. now is read after the match. Interrupt level, or interrupts off. */
pulse_order_t pulse_next(pulse_t *p, const tb_line_t *l, uint64_t now);
/* New settings, or the time has made a step: plans the waiting rising edge again. A pulse that is high ends as planned. Interrupts off. */
pulse_order_t pulse_replan(pulse_t *p, const tb_line_t *l, uint64_t now);
/* Main loop: finished edges in order. */
bool pulse_take(pulse_t *p, pulse_edge_t *e);
#endif
