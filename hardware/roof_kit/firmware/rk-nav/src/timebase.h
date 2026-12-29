/* SPDX-License-Identifier: Apache-2.0 */
/* Time base of the board. The crystal is measured against the PPS of the receiver with a filter for phase, frequency and frequency drift.
   Two time scales come out of it:
     - the model, the best estimate of GNSS time,
     - the output time, a straight line for every second. All time stamps, the trigger and the own PPS use it. It never goes faster or
       slower than the model by more than TB_SLEW, so it returns from holdover without a jump.
   No hardware access here. Times are ticks of the 170 MHz timer, extended to 64 bits. */
#ifndef TIMEBASE_H
#define TIMEBASE_H
#include <stdbool.h>
#include <stdint.h>

#define TB_HZ 170000000u
#define TB_MS (TB_HZ / 1000u)
#define TB_US (TB_HZ / 1000000u)
#define TB_GATE_PPM 50u          /* DESIGN.md 12.2: a PPS further away than this from the last one is wrong. Also the limit for the crystal */
#define TB_SLEW 1700.0f          /* ticks per second, 10 ppm: 50 us are gone after 5 s */
#define TB_STEP_LIMIT 170000     /* 1 ms. A larger difference is not slewed but stepped */
#define TB_MARGIN (20u * TB_MS)  /* wait this much longer for the xPPSOffset block than it took before */
#define TB_BLOCK (500u * TB_MS)  /* a block that comes later after its PPS is not used */
#define TB_LOST_BLOCKS 5u        /* xPPSOffset blocks that may be missing in a row */
#define TB_MISSED 3u             /* seconds without a good pulse until the search starts again */
#define TB_GOOD 10u              /* good pulses in a row for LOCKED */
#define TB_MAX_SYNC_AGE 2u       /* s. An older PPS runs on the clock of the receiver alone */
#define TB_LOCK_PHASE 8.5f       /* 50 ns, half of the limit in DESIGN.md 11, step 12 */
#define TB_DRIFT_TAU 60.0f       /* s. In holdover the last drift fades out. See README.md */
#define TB_CAPTURES 32u /* PPS_STORM in nav.c lets 20 edges through in 0.1 s */
#define TB_TRAINS 32u

typedef enum { TB_FREE_RUN = 0, TB_ACQUIRING = 1, TB_LOCKED = 2, TB_HOLDOVER = 3 } tb_state_t; /* same numbers as enum rkp_time_state */

/* One second of the output time. Interrupts read it, so it is replaced with interrupts off. */
typedef struct {
    uint64_t edge;   /* tick at which the second began, full ticks */
    float frac;      /* rest, -0.5 to 0.5 */
    float dev;       /* length of the second minus TB_HZ */
    float dev_after; /* the same for the seconds behind it, needed until the next line is there */
    uint32_t second; /* TAI seconds since 1970 if tai is set, else seconds since the start */
    bool tai;
    uint8_t state; /* tb_state_t */
} tb_line_t;

/* From the xPPSOffset block that follows every PPS. */
typedef struct {
    uint32_t tai_second; /* second that began with the PPS, 0 if the receiver does not know it */
    float offset_ns;     /* pulse minus true second */
    uint8_t sync_age;    /* s */
    bool usable;         /* time scale GPS */
} tb_info_t;

enum { TB_EV_SECOND = 1u, TB_EV_STATE = 2u, TB_EV_REJECTED = 4u, TB_EV_STEP = 8u, TB_EV_JITTER = 16u }; /* result of tb_poll */

/* Edges with the distance of one second. Which of them is the PPS shows the xPPSOffset block that follows every pulse. */
typedef struct {
    uint64_t first, last;
    uint8_t n; /* pulses with a block, 0 also means that the place is free if open is false */
    bool open; /* the last pulse has no block yet */
} tb_train_t;

typedef struct {
    tb_line_t line;
    /* model: edge of the second that line describes */
    uint64_t m_edge;
    float m_frac, freq, drift; /* ticks, ticks per s, ticks per s^2 */
    float p[6];                /* covariance: pp pf pd ff fd dd */
    bool tracking;             /* the PPS drives the filter */
    bool freq_known;
    bool labelled; /* line.second came from the receiver */
    uint8_t good, missed, outliers, wrong_label;
    bool crystal_bad; /* the PPS shows a crystal further away than TB_GATE_PPM */
    tb_train_t train[TB_TRAINS]; /* search for a PPS */
    /* capture ring, written by the interrupt */
    volatile uint64_t capture[TB_CAPTURES];
    volatile uint32_t head;
    uint32_t tail;
    volatile uint32_t overrun;
    uint32_t overrun_seen;
    /* receiver information */
    tb_info_t info;
    uint64_t info_tick;
    bool info_new;
    uint32_t block_delay; /* ticks from the PPS to its block, slowly forgotten maximum */
    uint8_t last_age;
    /* results */
    float pps_error_ns; /* last accepted PPS minus model, before the correction */
    float slew;         /* output minus model at the begin of the second, ticks */
    float jitter;       /* mean square of pps_error, ticks^2 */
    float bias;         /* mean of pps_error, ticks */
    uint32_t pps_count; /* accepted pulses */
    uint32_t rejected;  /* pulses that were not used, and edges that found no place in the ring */
    uint32_t holdover_s;
    uint32_t limit_s; /* parameter HOLDOVER_LIMIT */
    int32_t delay_ns; /* parameter PPS_DELAY, taken off the capture */
    int64_t step_ns;  /* size of the last step, 0 if it is not known */
    bool expired;     /* holdover went over its limit */
    bool hold_step;   /* set from outside: a recording runs, its time stamps must not jump. A step waits until this is false */
} timebase_t;

void tb_init(timebase_t *t, uint64_t now, uint32_t limit_s);
/* Interrupt: a rising edge of the PPS pin. */
void tb_capture(timebase_t *t, uint64_t tick);
/* Main loop: the block that belongs to the last PPS. */
void tb_info(timebase_t *t, const tb_info_t *info, uint64_t now);
/* Main loop, at least every 5 ms. Returns TB_EV_x. publish takes the new line over with interrupts off. */
uint32_t tb_poll(timebase_t *t, uint64_t now, void (*publish)(void *ctx, const tb_line_t *line, bool step), void *ctx);
/* The label of the seconds was found to be wrong by n seconds. The caller publishes t->line after it. */
void tb_relabel(timebase_t *t, int32_t n);
/* One sigma of the model against the receiver, ns. */
float tb_sigma_ns(const timebase_t *t);
/* True if the output second is within limit ns of the model and the model follows the PPS. */
bool tb_aligned(const timebase_t *t, float limit_ns);

/* Tick of edge k of rate edges in a second, phase_ns after the grid. */
uint64_t tb_edge(const tb_line_t *l, uint32_t second, uint32_t k, uint32_t rate, int32_t phase_ns);
/* ns since the begin of l->second, may be negative. */
int64_t tb_ns(const tb_line_t *l, uint64_t tick);
/* TAI in ns. Only if l->tai is set. */
uint64_t tb_tai_ns(const tb_line_t *l, uint64_t tick);
/* The 64 bit tick closest to near for a 32 bit counter value. */
static inline uint64_t tb_extend(uint64_t near, uint32_t value) { return near + (uint64_t)(int64_t)(int32_t)(value - (uint32_t)near); }
/* ns since the start of the timer. */
static inline uint64_t tb_uptime_ns(uint64_t tick) { return tick / 17u * 100u + tick % 17u * 100u / 17u; }
#endif
