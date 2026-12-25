/* SPDX-License-Identifier: Apache-2.0 */
#include "timebase.h"

#include <math.h>
#include <string.h>

/* Noise of the model in ticks. The PPS noise is the 20 ns of analysis/timing.py. The three rates of the crystal are a choice from simulations:
   larger ones follow a sudden change of the temperature better, smaller ones give a better frequency for the holdover. */
#define R_PPS 12.0f     /* with xPPSOffset */
#define R_PPS_RAW 25.0f /* block lost */
#define Q_PHASE 0.02f
#define Q_FREQ 0.002f
#define Q_DRIFT 0.0002f
#define GATE_FLOOR 17.0f
#define BIAS_LIMIT 3.0f /* three sigma of the mean over 8 pulses */

enum { PP, PF, PD, FF, FD, DD };

static float clampf(float x, float limit) { return x > limit ? limit : x < -limit ? -limit : x; }

/* Moves full ticks from frac to edge. */
static void normalise(uint64_t *edge, float *frac)
{
    const float whole = roundf(*frac);
    *edge += (uint64_t)(int64_t)whole;
    *frac -= whole;
}

static void restart_filter(timebase_t *t, float phase_var, float freq_var, float drift_var)
{
    memset(t->p, 0, sizeof t->p);
    t->p[PP] = phase_var;
    t->p[FF] = freq_var;
    t->p[DD] = drift_var;
    t->outliers = 0;
    t->good = 0;
    t->jitter = R_PPS;
    t->bias = 0;
}

void tb_init(timebase_t *t, uint64_t now, uint32_t limit_s)
{
    memset(t, 0, sizeof *t);
    t->line.edge = t->m_edge = now;
    t->limit_s = limit_s;
}

void tb_capture(timebase_t *t, uint64_t tick)
{
    const uint32_t h = t->head;
    if (h - t->tail >= TB_CAPTURES) {
        t->overrun++;
        return;
    }
    t->capture[h % TB_CAPTURES] = tick;
    __atomic_store_n(&t->head, h + 1u, __ATOMIC_RELEASE);
}

void tb_info(timebase_t *t, const tb_info_t *info, uint64_t now)
{
    t->info = *info;
    t->info_tick = now;
    t->info_new = true;
}

static void predict(timebase_t *t)
{
    float *p = t->p;

    if (!t->tracking)
        t->drift *= 1.0f - 1.0f / TB_DRIFT_TAU;
    t->m_edge += TB_HZ;
    t->m_frac += t->freq + 0.5f * t->drift;
    normalise(&t->m_edge, &t->m_frac);
    t->freq += t->drift;
    /* P = F P F' + Q with F = [1 1 1/2; 0 1 1; 0 0 1] */
    const float pf = p[PF] + p[PD] + p[FF] + 1.5f * p[FD] + 0.5f * p[DD];
    const float pd = p[PD] + p[FD] + 0.5f * p[DD];
    /* An error that stays on one side means that the temperature changes faster than the filter expects. */
    const float faster = fabsf(t->bias) > BIAS_LIMIT ? 30.0f : 1.0f;
    p[PP] += 2.0f * p[PF] + p[PD] + p[FF] + p[FD] + 0.25f * p[DD] + Q_PHASE;
    p[PF] = pf;
    p[PD] = pd;
    p[FF] += 2.0f * p[FD] + p[DD] + Q_FREQ * faster;
    p[FD] += p[DD];
    p[DD] += Q_DRIFT * faster;
}

static void correct(timebase_t *t, float e, float r)
{
    float *p = t->p;
    const float s = p[PP] + r, k0 = p[PP] / s, k1 = p[PF] / s, k2 = p[PD] / s;

    t->m_frac += k0 * e;
    normalise(&t->m_edge, &t->m_frac);
    t->freq += k1 * e;
    t->drift += k2 * e;
    p[DD] -= k2 * p[PD];
    p[FD] -= k1 * p[PD];
    p[FF] -= k1 * p[PF];
    p[PD] *= 1.0f - k0;
    p[PF] *= 1.0f - k0;
    p[PP] *= 1.0f - k0;
}

static uint32_t reject(timebase_t *t)
{
    t->rejected++;
    return TB_EV_REJECTED;
}

static float pulse_correction(const timebase_t *t, bool with_block)
{
    float ns = -(float)t->delay_ns;
    if (with_block && fabsf(t->info.offset_ns) < 1000.0f)
        ns -= t->info.offset_ns;
    return ns * 0.17f;
}

static bool info_good(const timebase_t *t) { return t->info.usable && t->info.sync_age <= TB_MAX_SYNC_AGE; }

static uint32_t set_state(timebase_t *t, tb_state_t s)
{
    if (t->line.state == (uint8_t)s)
        return 0;
    t->line.state = (uint8_t)s;
    t->line.tai = s == TB_LOCKED || s == TB_HOLDOVER;
    return TB_EV_STATE;
}

/* The model takes over the phase of the last pulse. The output stays where it is, tb_poll finds the difference. */
static void start_tracking(timebase_t *t, float corr)
{
    const uint32_t n = t->chain - 1u;

    /* Measured again after holdover too, the crystal may be far from its old frequency. */
    t->freq = (float)((int64_t)(t->last - t->first) - (int64_t)n * (int64_t)TB_HZ) / (float)n;
    t->freq_known = true;
    restart_filter(t, 2.0f * R_PPS, 2.0f * R_PPS, 1.0f);
    t->m_edge = t->last;
    t->m_frac = corr;
    normalise(&t->m_edge, &t->m_frac);
    /* The model second must be the one closest to the output second. */
    if ((int64_t)(t->m_edge - t->line.edge) > (int64_t)(TB_HZ / 2u))
        t->m_edge -= TB_HZ + (uint64_t)(int64_t)t->freq;
    else if ((int64_t)(t->line.edge - t->m_edge) > (int64_t)(TB_HZ / 2u))
        t->m_edge += TB_HZ + (uint64_t)(int64_t)t->freq;
    t->tracking = true;
    t->missed = 0;
    t->chain = 0;
}

/* No PPS is followed. Looks at every pulse with the block that came after it. Three in a row with the right distance start the filter. */
static uint32_t search(timebase_t *t, uint64_t now)
{
    uint32_t ev = 0;
    const int64_t gate = (int64_t)(TB_US * TB_GATE_PPM);

    while (!t->tracking && t->tail != __atomic_load_n(&t->head, __ATOMIC_ACQUIRE)) {
        const uint64_t c = t->capture[t->tail % TB_CAPTURES];
        const bool block = t->info_new && (int64_t)(t->info_tick - c) >= 0;
        if (!block && (int64_t)(now - c) < (int64_t)TB_WAIT)
            break;
        t->tail++;
        if (!block || !info_good(t) || t->info_tick - c > TB_HZ / 2u)
            continue; /* no pulse, or one that is not GNSS time */
        const int64_t d = (int64_t)(c - t->last) - (int64_t)TB_HZ - (t->freq_known ? (int64_t)t->freq : 0);
        if (t->chain != 0u && d < -gate) {
            ev |= reject(t);
            continue;
        }
        if (d > gate)
            t->chain = 0;
        if (t->chain == 0u)
            t->first = c;
        t->last = c;
        t->chain++;
        t->info_new = false;
        if (t->line.state == TB_FREE_RUN)
            ev |= set_state(t, TB_ACQUIRING);
        /* In holdover the pulse must also be where the crystal can have gone. Ten pulses in a row are believed anyway. */
        const int64_t off = (int64_t)(c - t->line.edge) - (c - t->line.edge > TB_HZ / 2u ? (int64_t)TB_HZ : 0);
        const int64_t reach = gate * ((int64_t)t->holdover_s + 1);
        const bool near = t->line.state != TB_HOLDOVER || (off < reach && off > -reach);
        if (t->chain >= (near ? 3u : 10u))
            start_tracking(t, pulse_correction(t, true));
    }
    if (!t->tracking && t->chain != 0u && now - t->last > (uint64_t)TB_HZ * 3u / 2u + TB_WAIT) {
        t->chain = 0;
        if (t->line.state == TB_ACQUIRING)
            ev |= set_state(t, TB_FREE_RUN);
    }
    return ev;
}

/* Takes the pulse of the second that has just been predicted. Returns true if there was a good one. */
static bool follow(timebase_t *t, uint32_t *ev, bool *with_block)
{
    const int64_t gate = (int64_t)(TB_US * TB_GATE_PPM);
    const bool block = t->info_new && (int64_t)(t->info_tick - t->m_edge) > -(int64_t)TB_MS;
    /* A few lost blocks do not matter: without GNSS the receiver keeps its PPS from its own clock. */
    const bool usable = block ? info_good(t) : t->last_age < TB_LOST_BLOCKS;
    const float corr = pulse_correction(t, block), r = block ? R_PPS : R_PPS_RAW;
    const uint32_t h = __atomic_load_n(&t->head, __ATOMIC_ACQUIRE);
    bool found = false;
    float e = 0;

    *with_block = block;
    t->info_new = false;
    t->last_age = block ? t->info.sync_age : (uint8_t)(t->last_age < 255u ? t->last_age + 1u : 255u);
    for (; t->tail != h; t->tail++) {
        const int64_t d = (int64_t)(t->capture[t->tail % TB_CAPTURES] - t->m_edge);
        if (d < -gate || d > gate) {
            *ev |= reject(t);
            continue;
        }
        const float x = (float)d + corr - t->m_frac;
        if (found)
            *ev |= reject(t); /* two pulses, the closer one counts */
        if (!found || fabsf(x) < fabsf(e))
            e = x;
        found = true;
    }
    if (!found || !usable)
        return false;
    if (fabsf(e) > 6.0f * sqrtf(t->p[PP] + r) + GATE_FLOOR) {
        if (++t->outliers < 3u) {
            *ev |= reject(t);
            return false;
        }
        /* Three in a row are no single wrong pulses: the crystal or the receiver has moved. */
        t->p[PP] += e * e;
        t->p[FF] += e * e;
        t->p[DD] += 1.0f;
        t->good = 0;
        *ev |= TB_EV_JITTER;
    }
    t->outliers = 0;
    t->pps_error_ns = e * (100.0f / 17.0f);
    t->bias += (e - t->bias) * 0.125f;
    t->jitter += (e * e - t->jitter) * (1.0f / 16.0f);
    correct(t, e, r);
    t->pps_count++;
    return true;
}

/* The output time jumps to the model. */
static uint32_t step(timebase_t *t)
{
    t->step_ns = t->labelled ? (int64_t)(int32_t)(t->info.tai_second - t->line.second) * 1000000000 - (int64_t)(t->slew * (100.0f / 17.0f)) : 0;
    t->line.edge = t->m_edge;
    t->line.frac = t->m_frac;
    t->line.second = t->info.tai_second;
    t->labelled = true;
    t->slew = 0;
    return TB_EV_STEP;
}

static uint32_t next_state(timebase_t *t, bool used, bool label)
{
    const bool converged = t->tracking && t->good >= TB_GOOD && tb_sigma_ns(t) < 35.0f;

    switch ((tb_state_t)t->line.state) {
    case TB_ACQUIRING:
        if (converged && label) {
            uint32_t ev = 0;
            const bool same = t->labelled && t->info.tai_second == t->line.second && fabsf(t->slew) < (float)TB_STEP_LIMIT;
            if (!same && t->hold_step)
                return 0;
            if (!same)
                ev = step(t);
            t->holdover_s = 0;
            t->expired = false;
            return ev | set_state(t, same && fabsf(t->slew) >= TB_LOCK_PHASE ? TB_HOLDOVER : TB_LOCKED);
        }
        return 0;
    case TB_LOCKED:
        if (used)
            return 0;
        t->holdover_s = 1;
        return set_state(t, TB_HOLDOVER);
    case TB_HOLDOVER:
        t->holdover_s++;
        if (converged && label) {
            uint32_t ev = 0;
            if (fabsf(t->slew) >= (float)TB_STEP_LIMIT && !t->hold_step)
                ev = step(t);
            if (fabsf(t->slew) < TB_LOCK_PHASE) {
                t->holdover_s = 0;
                ev |= set_state(t, TB_LOCKED);
            }
            return ev;
        }
        if (!t->tracking && t->holdover_s > t->limit_s) {
            t->expired = true;
            return set_state(t, TB_FREE_RUN);
        }
        return 0;
    case TB_FREE_RUN:
    default:
        return 0;
    }
}

uint32_t tb_poll(timebase_t *t, uint64_t now, void (*publish)(void *ctx, const tb_line_t *line, bool step), void *ctx)
{
    uint32_t ev = t->tracking ? 0u : search(t, now);
    const uint8_t state = t->line.state;
    uint64_t out = t->line.edge + TB_HZ;
    float out_frac = t->line.frac + t->line.dev;
    bool used = false, block = false;

    normalise(&out, &out_frac);
    uint64_t due = out;
    if (t->tracking) {
        const uint64_t model = t->m_edge + TB_HZ + (uint64_t)(int64_t)t->freq;
        if ((int64_t)(model - out) > 0)
            due = model;
        if (!(t->info_new && (int64_t)(t->info_tick - model) > -(int64_t)TB_MS) && (int64_t)(now - model) < (int64_t)TB_WAIT)
            return ev;
    }
    if ((int64_t)(now - due) < (int64_t)TB_MS)
        return ev;

    /* ---- the second is over */
    predict(t);
    if (t->tracking) {
        used = follow(t, &ev, &block);
        t->good = used ? (uint8_t)(t->good < 255u ? t->good + 1u : 255u) : 0u;
        t->missed = used ? 0u : (uint8_t)(t->missed + 1u);
        if (t->missed >= TB_MISSED || (block && !info_good(t)))
            t->tracking = false;
    }
    t->line.edge = out;
    t->line.frac = out_frac;
    t->line.second++;
    if (!t->tracking && state != TB_HOLDOVER && state != TB_LOCKED) { /* a free clock is its own model */
        t->m_edge = out;
        t->m_frac = out_frac;
    }
    t->slew = (float)(int64_t)(out - t->m_edge) + out_frac - t->m_frac;

    const bool label = used && block && t->info.tai_second != 0u;
    if (label && t->line.tai && t->info.tai_second != t->line.second) {
        if (++t->wrong_label >= 2u && !t->hold_step) {
            tb_relabel(t, (int32_t)(t->info.tai_second - t->line.second));
            ev |= TB_EV_STEP;
        }
    } else {
        t->wrong_label = 0;
    }
    ev |= next_state(t, used, label);

    /* Before the first lock the output has no reason to move towards the model. */
    const float back = t->line.state == TB_ACQUIRING ? 0.0f : clampf(t->slew, TB_SLEW);
    t->line.dev = t->freq + 0.5f * t->drift - back;
    t->line.dev_after = t->freq + 1.5f * t->drift - (t->line.state == TB_ACQUIRING ? 0.0f : clampf(t->slew - back, TB_SLEW));
    publish(ctx, &t->line, (ev & TB_EV_STEP) != 0u);
    return ev | TB_EV_SECOND;
}

void tb_relabel(timebase_t *t, int32_t n)
{
    t->line.second += (uint32_t)n;
    t->wrong_label = 0;
    t->step_ns = (int64_t)n * 1000000000;
}

float tb_sigma_ns(const timebase_t *t) { return sqrtf(t->p[PP]) * (100.0f / 17.0f); }

bool tb_aligned(const timebase_t *t, float limit_ns) { return t->tracking && fabsf(t->slew) * (100.0f / 17.0f) < limit_ns; }

uint64_t tb_edge(const tb_line_t *l, uint32_t second, uint32_t k, uint32_t rate, int32_t phase_ns)
{
    const int32_t ds = (int32_t)(second - l->second);
    const uint64_t n = (uint64_t)k * TB_HZ;
    const int64_t phase = (int64_t)phase_ns * 17;
    const uint64_t whole = l->edge + (uint64_t)((int64_t)ds * (int64_t)TB_HZ) + n / rate + (uint64_t)(phase / 100);
    const float part = (float)ds + (float)k / (float)rate + (float)phase_ns * 1e-9f;
    const float dev = part > 1.0f ? l->dev + l->dev_after * (part - 1.0f) : l->dev * part;
    const float rest = l->frac + dev + (float)(uint32_t)(n % rate) / (float)rate + (float)(int32_t)(phase % 100) * 0.01f;
    return whole + (uint64_t)(int64_t)roundf(rest);
}

int64_t tb_ns(const tb_line_t *l, uint64_t tick)
{
    const int64_t d = (int64_t)(tick - l->edge);
    const int64_t length = (int64_t)TB_HZ + (int64_t)l->dev;
    float extra = l->frac; /* ticks too much at the nominal rate */
    if (d > length)
        extra += l->dev + (float)(d - length) * (l->dev_after / ((float)TB_HZ + l->dev_after));
    else
        extra += (float)d * (l->dev / ((float)TB_HZ + l->dev));
    const int64_t whole = d >= 0 ? d * 100 / 17 : -((-d * 100 + 16) / 17);
    return whole - (int64_t)roundf(extra * (100.0f / 17.0f));
}

uint64_t tb_tai_ns(const tb_line_t *l, uint64_t tick) { return (uint64_t)l->second * 1000000000u + (uint64_t)tb_ns(l, tick); }
