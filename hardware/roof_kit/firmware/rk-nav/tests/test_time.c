/* SPDX-License-Identifier: Apache-2.0 */
/* Time base, trigger and PPS switch against a simulated crystal and receiver. The limits come from electronics/rk-nav/DESIGN.md (100 ns for
   the trigger edge) and from analysis/README.md (10 us after 69 s and 50 us after 155 s of holdover). */
#include <string.h>

#include "mux.h"
#include "pulse.h"
#include "sim.h"

typedef enum { RX_GOOD, RX_DEAD, RX_COASTS } rx_state_t; /* coasting: the PPS goes on from the clock of the receiver, its age grows */

typedef struct {
    const char *name; /* NULL: no line in the output */
    double seconds;
    sim_clock_t clock;
    double jitter_ns, quant_ns;
    double loss_start, loss_end; /* no GNSS between them */
    bool dies;                   /* the receiver stops at once instead of coasting for 60 s */
    double wrong_every;          /* s between extra pulses, on average */
    int noise;                   /* extra pulses in every second, evenly spread, each second at another place */
    double block_ms;             /* from the pulse to its xPPSOffset block. 0: 3 to 8 ms */
    double block_jump_at;        /* s. From here on the blocks come 200 ms later */
    double offset_ns;            /* constant part of xPPSOffset: the pulse comes this much after the second, and the receiver says so */
    double cable_ns;             /* delay between receiver and timer, also given as PPS_DELAY */
    double shift_at, shift_ns;   /* one second with a shifted pulse */
    bool shift_stays;            /* all pulses from there on */
    double miss_at;              /* one second without a pulse */
    double lose_block;           /* probability */
    double first_fix;            /* s */
    double coast_ppb;            /* error of the receiver clock while it coasts */
    uint32_t limit_s;
    unsigned stall_ms;           /* the main loop is blocked this long, every 50 ms */
} scenario_t;

typedef struct {
    double lock_at, relock_at;
    double first_edge_max, first_edge_rms, grid_max; /* ns against true time while locked */
    double pps_to_edge_max;                          /* ns between the PPS edge on the pin and the first trigger edge */
    double cable_gap_min, cable_gap_max;             /* s between pulses on the cable after the first lock */
    double holdover_err_69, holdover_err_155, holdover_max;
    double stamp_max;                                /* error of a time stamp while locked */
    double return_step_max;                          /* largest change of the output error in one second after GNSS is back */
    unsigned long frames, short_gaps, long_gaps, glitches, locked_edges, uneven, pairs, pairs_over; /* uneven: gaps on the cable that are off by more than 15 us */
    double lock_lost;
    uint32_t rejected, states[4];
    double own_err_max, freq_max; /* ppm, while locked */
    bool crystal_bad;
} result_t;

typedef struct {
    pulse_t p;
    pulse_order_t o;
    bool level;
    double rise_t;
} channel_t;

static tb_line_t line;
static channel_t ch[2]; /* trigger, own PPS */
static uint64_t now_tick;

static void publish(void *ctx, const tb_line_t *l, bool stepped)
{
    (void)ctx;
    line = *l;
    if (stepped) {
        for (int i = 0; i < 2; i++)
            ch[i].o = pulse_replan(&ch[i].p, &line, now_tick);
    }
}

static double true_second(double t) { return round(t * 1e-9) * 1e9; }

static result_t run(const scenario_t *s)
{
    static timebase_t tb;
    sim_clock_t c = s->clock;
    result_t r;
    memset(&r, 0, sizeof r);
    r.cable_gap_min = 1e9;
    r.lock_at = r.relock_at = r.lock_lost = -1;
    sim_start(&c, 12345.0 + (double)below(1000000));
    tb_init(&tb, (uint64_t)c.ticks, s->limit_s ? s->limit_s : 155u);
    tb.delay_ns = (int32_t)s->cable_ns;
    line = tb.line;
    memset(ch, 0, sizeof ch);
    pulse_init(&ch[0].p, &(pulse_set_t){.on = true, .rate = 30, .width_us = 1000});
    pulse_init(&ch[1].p, &(pulse_set_t){.on = true, .rate = 1, .width_us = 100000});
    for (int i = 0; i < 2; i++)
        ch[i].o = pulse_next(&ch[i].p, &line, (uint64_t)c.ticks);
    mux_t mux;
    mux_init(&mux);

    bool gnss_level = false, cable = false;
    double cable_rise = -1, last_pps = -1, edge_sum2 = 0, last_err = 0;
    double pps_rise = -1, pps_fall = -1, extra = -1;
    int64_t pps_for = -1;
    tb_info_t info;
    double info_at = -1, noise_at = 0;
    const double first = s->first_fix > 0 ? s->first_fix : 2.0;
    const long steps = (long)(s->seconds * 1000.0);

    for (long ms = 0; ms < steps; ms++) {
        const double t0 = (double)c.t, t1 = t0 + SIM_MS;
        /* receiver: the pulse of the second that starts within the next ms */
        const int64_t sec = (int64_t)floor((t0 + 0.5 * SIM_MS) * 1e-9 + 0.5);
        const double tsec = (double)sec;
        if (pps_for < sec && fabs((double)sec * 1e9 - t0) < 2.0 * SIM_MS && (double)sec * 1e9 - 100000.0 < t1) {
            pps_for = sec;
            const bool lost = tsec >= s->loss_start && tsec < s->loss_end;
            const double age = lost ? tsec - s->loss_start : 0.0;
            const bool pulse = tsec >= first && !(lost && (s->dies || age > 60.0)) && !(s->miss_at > 0 && tsec == s->miss_at);
            if (pulse) {
                const double quant = (uniform() * 2.0 - 1.0) * s->quant_ns;
                pps_rise = tsec * 1e9 + quant + s->offset_ns + s->cable_ns + gauss() * s->jitter_ns + 200.0 + age * s->coast_ppb;
                if (s->shift_at > 0 && (tsec == s->shift_at || (s->shift_stays && tsec > s->shift_at)))
                    pps_rise += s->shift_ns;
                pps_rise -= 200.0;
                if (pps_rise < t0)
                    pps_rise = t0;
                pps_fall = pps_rise + 1e8;
                info = (tb_info_t){.tai_second = SIM_TAI + (uint32_t)sec, .offset_ns = (float)(quant + s->offset_ns), .sync_age = (uint8_t)age, .usable = true};
                const double later = s->block_jump_at > 0 && tsec >= s->block_jump_at ? 2e8 : 0;
                info_at = uniform() < s->lose_block ? -1 : tsec * 1e9 + later + (s->block_ms > 0 ? s->block_ms * 1e6 : 3e6) + uniform() * 5e6;
            }
        }
        if (s->wrong_every > 0 && uniform() < 1e-3 / s->wrong_every)
            extra = t0 + uniform() * SIM_MS;
        if (s->noise != 0 && fmod(t0 * 1e-9 + noise_at, 1.0 / s->noise) < 1e-3)
            extra = t0 + uniform() * SIM_MS;
        if (s->noise != 0 && ms % 1000 == 500)
            noise_at = uniform();
        /* events of this ms in order */
        for (;;) {
            double t = t1;
            int what = -1;
            if (pps_rise >= t0 && pps_rise < t) {
                t = pps_rise;
                what = 0;
            }
            if (pps_fall >= t0 && pps_fall < t) {
                t = pps_fall;
                what = 1;
            }
            if (extra >= t0 && extra < t) {
                t = extra;
                what = 4;
            }
            for (int i = 0; i < 2; i++) {
                const double e = ch[i].o.arm ? sim_time_of(&c, (double)ch[i].o.tick) : t1;
                if (e < t && e >= t0 - 1000.0) {
                    t = e;
                    what = 2 + i;
                }
            }
            if (what < 0)
                break;
            if (what == 0) {
                gnss_level = true;
                last_pps = pps_rise;
                tb_capture(&tb, sim_capture(&c, pps_rise));
                pps_rise = -1;
            } else if (what == 1) {
                gnss_level = false;
                pps_fall = -1;
            } else if (what == 4) { /* a spike on the PPS input, too short for the cable */
                tb_capture(&tb, sim_capture(&c, extra));
                extra = -1;
            } else {
                channel_t *k = &ch[what - 2];
                k->level = k->o.level;
                if (k->level) {
                    const double gap = (t - k->rise_t) * 1e-9 * k->p.rate;
                    if (r.lock_at >= 0 && k->rise_t > 0 && k->rise_t * 1e-9 > r.lock_at + 2.0) {
                        r.short_gaps += gap < 0.99;
                        r.long_gaps += gap > 1.01;
                    }
                    k->rise_t = t;
                    if (what == 2 && line.state == TB_LOCKED) {
                        const double grid = t * 30e-9, err = (grid - round(grid)) / 30e-9;
                        r.frames++;
                        if (fabs(err) > r.grid_max)
                            r.grid_max = fabs(err);
                        if (k->p.k == 0u) {
                            const double e0 = t - true_second(t);
                            if (fabs(e0) > r.first_edge_max)
                                r.first_edge_max = fabs(e0);
                            edge_sum2 += e0 * e0;
                            r.locked_edges++;
                        }
                    }
                    if (what == 3 && line.tai) {
                        const double e0 = fabs(t - true_second(t));
                        if (e0 > r.own_err_max)
                            r.own_err_max = e0;
                    }
                }
                /* interrupt latency up to 20 us */
                k->o = pulse_next(&k->p, &line, (uint64_t)sim_ticks_at(&c, t + 200.0 + uniform() * 20000.0));
            }
            /* the first trigger edge and the PPS edge, both on pins. The later one of the two counts */
            const double other = what == 2 && ch[0].level && ch[0].p.k == 0u ? last_pps : what == 0 && ch[0].p.any && ch[0].p.k == 0u ? ch[0].rise_t : -1;
            if (line.state == TB_LOCKED && other > 0 && fabs(t - other) < 1e6) {
                r.pps_to_edge_max = fmax(r.pps_to_edge_max, fabs(t - other));
                r.pairs++;
                r.pairs_over += fabs(t - other) > 100.0;
            }
            const bool level = mux.own ? ch[1].level : gnss_level;
            if (level && !cable) {
                if (cable_rise > 0 && r.lock_at >= 0 && cable_rise * 1e-9 > r.lock_at + 1.0) {
                    const double gap = (t - cable_rise) * 1e-9;
                    r.cable_gap_min = fmin(r.cable_gap_min, gap);
                    r.cable_gap_max = fmax(r.cable_gap_max, gap);
                    r.uneven += fabs(gap - 1.0) > 15e-6;
                }
                cable_rise = t;
            }
            cable = level;
        }
        sim_step(&c);
        now_tick = (uint64_t)c.ticks;
        if (info_at >= 0 && info_at < (double)c.t) {
            if (s->stall_ms == 0u || (ms % 50) >= (long)s->stall_ms) {
                tb_info(&tb, &info, now_tick);
                info_at = -1;
            }
        }
        if (s->stall_ms != 0u && (ms % 50) < (long)s->stall_ms)
            continue;
        const uint32_t ev = tb_poll(&tb, now_tick, publish, NULL);
        const double ts = (double)c.t * 1e-9;
        if (mux_poll(&mux, &line, tb_aligned(&tb, 100.0f), now_tick, gnss_level, ch[1].level)) {
            const bool level = mux.own ? ch[1].level : gnss_level;
            r.glitches += level != cable || level;
        }
        if (line.state == TB_LOCKED && r.lock_at < 0)
            r.lock_at = ts;
        if (line.state == TB_LOCKED)
            r.freq_max = fmax(r.freq_max, fabs((double)tb.freq) / 170.0);
        r.crystal_bad = r.crystal_bad || tb.crystal_bad;
        if (line.state != TB_LOCKED && r.lock_at >= 0 && r.lock_lost < 0)
            r.lock_lost = ts;
        if (line.state == TB_LOCKED && s->loss_end > 0 && ts > s->loss_end && r.relock_at < 0)
            r.relock_at = ts;
        if (ev & TB_EV_SECOND) {
            r.states[line.state]++;
            const uint64_t at = now_tick - below(TB_HZ / 100u);
            const double err = (double)(int64_t)(tb_tai_ns(&line, at) - (uint64_t)SIM_TAI * 1000000000u) - sim_time_of(&c, (double)at);
            if (line.state == TB_LOCKED)
                r.stamp_max = fmax(r.stamp_max, fabs(err));
            if (line.tai && r.lock_lost > 0) {
                const double since = ts - (s->loss_start > 0 ? s->loss_start : r.lock_lost);
                if (since <= 69.5)
                    r.holdover_err_69 = fmax(r.holdover_err_69, fabs(err));
                if (since <= 155.5)
                    r.holdover_err_155 = fmax(r.holdover_err_155, fabs(err));
                r.holdover_max = fmax(r.holdover_max, fabs(err));
                if (s->loss_end > 0 && ts > s->loss_end + 1.0)
                    r.return_step_max = fmax(r.return_step_max, fabs(err - last_err));
            }
            last_err = err;
        }
    }
    r.first_edge_rms = r.locked_edges ? sqrt(edge_sum2 / (double)r.locked_edges) : 0;
    r.rejected = tb.rejected;
    if (s->name == NULL)
        return r;
    printf("%-34s lock %5.1f s  first edge max %6.1f rms %5.1f ns  to PPS %6.1f  grid %6.1f  stamp %6.1f  rejected %u  states %u %u %u %u\n", s->name, r.lock_at, r.first_edge_max,
           r.first_edge_rms, r.pps_to_edge_max, r.grid_max, r.stamp_max, r.rejected, r.states[0], r.states[1], r.states[2], r.states[3]);
    if (s->loss_end > 0 || r.lock_lost > 0)
        printf("%-34s holdover error 69 s %7.0f ns, 155 s %7.0f ns, max %7.0f ns  back %5.1f s  step/s %6.0f ns  cable %.6f to %.6f s  glitches %lu\n", "", r.holdover_err_69,
               r.holdover_err_155, r.holdover_max, r.relock_at, r.return_step_max, r.cable_gap_min, r.cable_gap_max, r.glitches);
    return r;
}

/* Temperature of the crystal in K against the start. */
static double ramp(double s) { return s * 0.5 / 60.0; }                                         /* 0.5 K per minute, analysis/README.md */
static double ramp_at_loss(double s) { return s < 300.0 ? 0.0 : (s - 300.0) * 0.5 / 60.0; }      /* begins with the loss */
static double ramp_stops(double s) { return (s < 300.0 ? s : 300.0) * 0.5 / 60.0; }             /* ends with the loss */
static double ramp_turns(double s) { return (s < 300.0 ? s : 600.0 - s) * 0.5 / 60.0; }         /* turns with the loss */
static double warm_up(double s) { return s < 20.0 ? s * 0.1 : 2.0; }                            /* 0.05 ppm/s for 20 s, analysis/timing.py */
static double run_away(double s) { return s * 0.4; }                                             /* a broken crystal: 0.2 ppm/s */
static double swing(double s) { return 2.0 * sin(s / 38.2); }                                   /* up to 3 K per minute */

/* Holdover error over time for the table in README.md: worst of several runs. */
static void holdover_table(void)
{
    static const struct {
        const char *name;
        double (*kelvin)(double s);
    } k[] = {{"constant temperature", NULL}, {"ramp starts at the loss", ramp_at_loss}, {"ramp goes on", ramp}, {"ramp stops at the loss", ramp_stops}, {"ramp turns at the loss", ramp_turns}};
    static const double at[] = {10, 30, 69, 100, 155, 300};
    enum { RUNS = 8, TIMES = sizeof at / sizeof at[0] };

    printf("\nholdover error in us, worst of %d runs, 0.5 K per minute at 0.5 ppm/K\n%-26s", RUNS, "s without GNSS");
    for (int j = 0; j < TIMES; j++)
        printf("%8.0f", at[j]);
    printf("\n");
    for (size_t i = 0; i < sizeof k / sizeof k[0]; i++) {
        double worst[TIMES] = {0};
        for (int n = 0; n < RUNS; n++) {
            timebase_t tb;
            sim_clock_t c = {.offset_ppm = uniform() * 20.0 - 10.0, .ppm_per_k = 0.5, .walk_ppb = 0.1, .kelvin = k[i].kelvin};
            sim_start(&c, 1000.0);
            tb_init(&tb, 1000, 1000);
            line = tb.line;
            pulse_init(&ch[0].p, &(pulse_set_t){0});
            pulse_init(&ch[1].p, &(pulse_set_t){0});
            for (long ms = 1; ms <= 601000; ms++) {
                sim_step(&c);
                const long sec = ms / 1000;
                now_tick = (uint64_t)c.ticks;
                if (sec >= 2 && sec <= 300 && ms % 1000 == 0) {
                    tb_capture(&tb, sim_capture(&c, (double)c.t + gauss() * 20.0));
                }
                if (sec >= 2 && sec <= 300 && ms % 1000 == 5)
                    tb_info(&tb, &(tb_info_t){.tai_second = SIM_TAI + (uint32_t)sec, .usable = true}, now_tick);
                (void)tb_poll(&tb, now_tick, publish, NULL);
                for (int j = 0; j < TIMES; j++) {
                    if (ms == 300000 + (long)(at[j] * 1000.0)) {
                        CHECK(line.state == TB_HOLDOVER);
                        const double err = (double)(int64_t)(tb_tai_ns(&line, now_tick) - (uint64_t)SIM_TAI * 1000000000u) - (double)c.t;
                        worst[j] = fmax(worst[j], fabs(err) * 1e-3);
                    }
                }
            }
        }
        printf("%-26s", k[i].name);
        for (int j = 0; j < TIMES; j++)
            printf("%8.2f", worst[j]);
        printf("\n");
        if (k[i].kelvin == ramp_at_loss) { /* the case of analysis/README.md: 10 us after 69 s, 50 us after 155 s */
            CHECK(worst[2] > 9.5 && worst[2] < 10.6);
            CHECK(worst[4] > 48.0 && worst[4] < 52.0);
        } else if (k[i].kelvin != ramp_turns) {
            CHECK(worst[2] < 9.5 && worst[4] < 32.0);
        }
    }
}

/* Every run: locked in time, the edge within the limit, a time stamp within the limit, no pulse lost or doubled. */
static result_t good(const scenario_t *s)
{
    const result_t r = run(s);
    CHECK(r.lock_at > 0 && r.lock_at < (s->first_fix > 0 ? s->first_fix : 2.0) + 15.0);
    CHECK(r.first_edge_max < 100.0 && r.grid_max < 120.0 && r.stamp_max < 100.0);
    CHECK(r.short_gaps == 0 && r.long_gaps == 0 && r.glitches == 0);
    return r;
}

static void functions(void)
{
    /* The grid of a second with every offset of the crystal: edge 0 on the second, edge 30 is edge 0 of the next one, sum without rest. */
    for (int i = 0; i < 20000; i++) {
        const tb_line_t l = {.edge = ((uint64_t)below(1000000) << 20) + below(1u << 20), .frac = (float)uniform() - 0.5f, .dev = (float)(uniform() * 20000.0 - 10000.0),
                             .second = SIM_TAI, .tai = true, .dev_after = (float)(uniform() * 20000.0 - 10000.0)};
        const uint32_t k = below(30);
        const double want = (double)l.frac + ((double)TB_HZ + (double)l.dev) * (k / 30.0);
        const uint64_t e = tb_edge(&l, SIM_TAI, k, 30, 0);
        CHECK(fabs((double)(e - l.edge) - want) < 0.51 + 0.01);
        CHECK(llabs((long long)(tb_edge(&l, SIM_TAI + 1u, 0, 30, 0) - tb_edge(&l, SIM_TAI, 0, 30, 1000000000))) <= 1);
        const int64_t ns = tb_ns(&l, e);
        CHECK(llabs((long long)ns - (long long)(k * 1000000000.0 / 30.0)) <= 4);
        const uint64_t after = tb_edge(&l, SIM_TAI + 2u, k, 30, 0);
        CHECK(fabs((double)(after - l.edge) - (2.0 + k / 30.0) * TB_HZ - (double)l.frac - (double)l.dev - (double)l.dev_after * (1.0 + k / 30.0)) < 0.55);
        CHECK(llabs((long long)tb_ns(&l, after) - (long long)((60.0 + k) * 1e9 / 30.0)) <= 5);
        const uint64_t before = l.edge - below(TB_HZ);
        const double exact = ((double)(int64_t)(before - l.edge) - (double)l.frac) * 1e9 / ((double)TB_HZ + (double)l.dev);
        CHECK(fabs((double)tb_ns(&l, before) - exact) < 2.0);
    }
    CHECK(tb_extend(0x1fffffff0u, 0x10u) == 0x200000010u && tb_extend(0x200000010u, 0xfffffff0u) == 0x1fffffff0u);
    CHECK(tb_uptime_ns(170000000) == 1000000000u && tb_uptime_ns(17) == 100);
}

/* The main loop was away for too long: edges without room are counted and reported once. */
static void full_ring(void)
{
    timebase_t tb;

    tb_init(&tb, 0, 1000);
    for (unsigned i = 0; i < TB_CAPTURES + 5u; i++)
        tb_capture(&tb, 1000u * i);
    CHECK((tb_poll(&tb, TB_MS, publish, NULL) & TB_EV_REJECTED) != 0u && tb.rejected == 5u);
    CHECK((tb_poll(&tb, 2u * TB_MS, publish, NULL) & TB_EV_REJECTED) == 0u && tb.rejected == 5u);
}

int main(void)
{
    scenario_t s;
    result_t r;

    functions();
    full_ring();
#define SCENARIO(...) (scenario_t){.seconds = 600, .clock.ppm_per_k = 0.5, .clock.walk_ppb = 0.1, .jitter_ns = 20, .quant_ns = 10, .clock.offset_ppm = __VA_ARGS__}
    s = SCENARIO(10.0, .name = "constant temperature");
    (void)good(&s);
    s = SCENARIO(-10.0, .name = "crystal -10 ppm, ramp", .clock.kelvin = ramp);
    (void)good(&s);
    s = SCENARIO(45.0, .name = "crystal +45 ppm");
    (void)good(&s);
    s = SCENARIO(10.0, .name = "warm-up, fix after 30 s", .clock.kelvin = warm_up, .first_fix = 30);
    (void)good(&s);
    s = SCENARIO(10.0, .name = "spikes on the PPS, one per 5 s", .wrong_every = 5);
    r = good(&s);
    CHECK(r.rejected > 50 && r.states[TB_HOLDOVER] == 0);
    s = SCENARIO(10.0, .name = "one PPS 10 us late", .shift_at = 300, .shift_ns = 10000);
    r = good(&s);
    CHECK(r.rejected == 1 && r.states[TB_HOLDOVER] <= TB_GOOD + 1u && r.holdover_max < 200.0);
    /* The limit of 50 ppm (DESIGN.md 12.2): a crystal that is further away never locks, and a PPS that jumps further is not followed before
       ten pulses in a row agree with each other. */
    s = SCENARIO(100.0, .name = "crystal +100 ppm");
    s.seconds = 60;
    r = run(&s);
    CHECK(r.lock_at < 0 && r.states[TB_LOCKED] == 0 && r.states[TB_HOLDOVER] == 0);
    s = SCENARIO(10.0, .name = "PPS stays 60 us late", .shift_at = 300, .shift_ns = 60000, .shift_stays = true);
    r = run(&s);
    CHECK(r.rejected >= TB_MISSED && r.states[TB_HOLDOVER] >= TB_MISSED + 10u && r.short_gaps == 0 && r.glitches == 0);
    /* The first late pulse is on the cable before anybody can know it, and the board goes back to its own time after it. No other jump. */
    CHECK(r.uneven == 2 && r.cable_gap_min > 0.99993 && r.cable_gap_max < 1.00007);
    s = SCENARIO(10.0, .name = "one PPS missing", .miss_at = 300);
    r = good(&s);
    CHECK(r.states[TB_HOLDOVER] <= TB_GOOD + 1u && r.holdover_max < 200.0 && r.cable_gap_max > 1.9 && r.cable_gap_max < 2.1);
    s = SCENARIO(10.0, .name = "10 % of the blocks lost", .lose_block = 0.1);
    r = good(&s);
    CHECK(r.states[TB_HOLDOVER] == 0);
    s = SCENARIO(10.0, .name = "main loop blocked 25 of 50 ms", .stall_ms = 25, .clock.kelvin = ramp);
    (void)good(&s);

    /* Sign of the two corrections: with the wrong one the edge is off by 600 and by 800 ns. */
    s = SCENARIO(10.0, .name = "pulse 300 ns late, xPPSOffset says so", .offset_ns = 300);
    (void)good(&s);
    s = SCENARIO(10.0, .name = "400 ns of cable, PPS_DELAY 400", .cable_ns = 400);
    (void)good(&s);
    /* Nobody has measured yet when the block comes. The board accepts up to 500 ms. */
    static const double late[] = {25, 60, 150, 450};
    for (size_t i = 0; i < sizeof late / sizeof late[0]; i++) {
        char name[40];
        (void)snprintf(name, sizeof name, "blocks %.0f ms after the pulse", late[i]);
        s = SCENARIO(-10.0, .name = name, .block_ms = late[i], .clock.kelvin = ramp);
        r = good(&s);
        CHECK(r.states[TB_HOLDOVER] == 0);
    }
    s = SCENARIO(10.0, .name = "blocks 200 ms later from 300 s on", .block_jump_at = 300);
    r = good(&s);
    CHECK(r.states[TB_HOLDOVER] == 0);
    /* Noise on the PPS line. The limit of nav.c that stops the capture is not part of this program, see test_pps_noise in test_nav.c. */
    static const int noise[] = {1, 7, 8, 9, 12, 20, 60, 30, 150};
    for (size_t i = 0; i < sizeof noise / sizeof noise[0]; i++) {
        char name[40];
        (void)snprintf(name, sizeof name, "%d extra edges in every second", noise[i]);
        s = SCENARIO(10.0, .name = name, .noise = noise[i], .block_ms = i % 2 ? 100 : 0);
        r = good(&s);
        CHECK(r.states[TB_HOLDOVER] == 0 && r.rejected > 590u * (unsigned)noise[i] && r.rejected < 610u * (unsigned)noise[i]);
    }
    /* The crystal leaves its 50 ppm while the board is locked. */
    s = SCENARIO(10.0, .name = "crystal runs away", .clock.kelvin = run_away);
    r = run(&s);
    CHECK(r.lock_at > 0 && r.freq_max > 45.0 && r.freq_max < 50.0 && r.crystal_bad && r.states[TB_LOCKED] < 220u && r.states[TB_FREE_RUN] + r.states[TB_ACQUIRING] > 200u);

    /* loss and return of GNSS: the receiver coasts for 60 s and then stops its PPS */
#define LOSS .loss_start = 300, .loss_end = 455, .coast_ppb = 20
    s = SCENARIO(10.0, .name = "loss, ramp starts with it", LOSS, .clock.kelvin = ramp_at_loss);
    r = good(&s);
    CHECK(r.holdover_err_155 < 52500.0 && r.return_step_max < 10200.0 && r.relock_at > 0 && r.relock_at < 455 + 22);
    CHECK(r.cable_gap_min > 0.99998 && r.cable_gap_max < 1.00002);
    s = SCENARIO(-10.0, .name = "loss, ramp goes on", LOSS, .clock.kelvin = ramp);
    r = good(&s);
    CHECK(r.holdover_err_155 < 32000.0 && r.return_step_max < 10200.0 && r.cable_gap_min > 0.99998 && r.cable_gap_max < 1.00002);
    s = SCENARIO(10.0, .name = "loss, ramp turns with it", LOSS, .clock.kelvin = ramp_turns);
    r = good(&s);
    CHECK(r.return_step_max < 10200.0 && r.cable_gap_min > 0.99998 && r.cable_gap_max < 1.00002);
    s = SCENARIO(10.0, .name = "receiver stops at once", .loss_start = 300, .loss_end = 400, .dies = true);
    r = good(&s);
    CHECK(r.cable_gap_max > 1.9 && r.cable_gap_max < 2.1 && r.cable_gap_min > 0.99998); /* the pulse that nobody could know about */
    s = SCENARIO(10.0, .name = "loss for longer than the limit", .loss_start = 200, .loss_end = 400, .clock.kelvin = ramp_at_loss);
    r = run(&s);
    CHECK(r.states[TB_FREE_RUN] > 30 && r.relock_at > 0 && r.cable_gap_min > 0.99998 && r.cable_gap_max < 1.00002 && r.short_gaps == 0);

    /* outside of the specification, to know what happens */
    s = SCENARIO(10.0, .name = "3 K per minute, back and forth", .clock.kelvin = swing);
    (void)run(&s);
    s = SCENARIO(10.0, .name = "warm-up while locked", .clock.kelvin = warm_up);
    (void)run(&s);

    /* many crystals */
    double worst = 0, worst_pps = 0;
    unsigned long pairs = 0, over = 0;
    for (int i = 0; i < 20; i++) {
        s = SCENARIO(uniform() * 40.0 - 20.0, LOSS, .clock.kelvin = i % 2 ? ramp : ramp_turns);
        s.seconds = 520;
        r = good(&s);
        worst = fmax(worst, r.first_edge_max);
        worst_pps = fmax(worst_pps, r.pps_to_edge_max);
        pairs += r.pairs;
        over += r.pairs_over;
        CHECK(r.cable_gap_min > 0.99998 && r.cable_gap_max < 1.00002 && r.return_step_max < 10200.0);
    }
    printf("20 random crystals: first edge at most %.1f ns from the true second, %.1f ns from the PPS edge, that has 20 ns of noise itself.\n"
           "%lu of %lu seconds are more than 100 ns away from this edge\n", worst, worst_pps, over, pairs);
    CHECK(pairs > 5000u && over * 1000u < pairs);
    holdover_table();
    printf("PASS test_time, %lu checks\n", checks);
    return 0;
}
