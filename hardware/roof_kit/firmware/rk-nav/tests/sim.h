/* SPDX-License-Identifier: Apache-2.0 */
/* The world around the timer: a crystal with offset, temperature and noise, and the relation between true time and timer ticks.
   True time runs in ns from 0. Second 0 of the simulation is TAI second SIM_TAI. The crystal is constant during 1 ms. */
#ifndef SIM_H
#define SIM_H
#include <math.h>

#include "check.h"
#include "timebase.h"

#define SIM_TAI 1800000000u
#define SIM_MS 1000000

typedef struct {
    double offset_ppm;  /* at the start temperature */
    double ppm_per_k;   /* spec.yaml and analysis/timing.py: 0.5 */
    double (*kelvin)(double s); /* temperature of the crystal against the start, NULL: constant */
    double walk_ppb;    /* random walk of the frequency, one sigma after 1 s */
    /* state */
    double walk;
    int64_t t;    /* begin of the present ms, ns */
    double ticks; /* at t */
    double rate;  /* ticks per ns in this ms */
} sim_clock_t;

static inline double gauss(void) { return sqrt(-2.0 * log(uniform() + 1e-300)) * cos(6.283185307179586 * uniform()); }

static inline void sim_rate(sim_clock_t *c)
{
    const double s = (double)c->t * 1e-9;
    const double ppm = c->offset_ppm + c->ppm_per_k * (c->kelvin ? c->kelvin(s) : 0.0) + c->walk;
    c->rate = 0.17 * (1.0 + ppm * 1e-6);
}
static inline void sim_start(sim_clock_t *c, double first_tick)
{
    c->t = 0;
    c->walk = 0;
    c->ticks = first_tick;
    sim_rate(c);
}
static inline void sim_step(sim_clock_t *c) /* to the next ms */
{
    c->ticks += c->rate * SIM_MS;
    c->t += SIM_MS;
    c->walk += c->walk_ppb * 1e-3 * sqrt(1e-3) * gauss();
    sim_rate(c);
}
static inline double sim_ticks_at(const sim_clock_t *c, double t) { return c->ticks + (t - (double)c->t) * c->rate; }
static inline double sim_time_of(const sim_clock_t *c, double ticks) { return (double)c->t + (ticks - c->ticks) / c->rate; }
/* The counter value that the capture hardware stores for an event at time t. */
static inline uint64_t sim_capture(const sim_clock_t *c, double t) { return (uint64_t)ceil(sim_ticks_at(c, t)); }
#endif
