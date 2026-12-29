/* SPDX-License-Identifier: Apache-2.0 */
#include "pwr.h"

#include <string.h>

/* ---- limits in mV, mA, degrees and ms */
#define IGN_ON 6000
#define IGN_OFF 4000
#define IGN_ON_MS 50u
#define IGN_OFF_MS 1000u
#define START_MIN 12000 /* battery before a start */
#define START_MAX 16500
#define START_COOL 90
#define START_MS 3000u
#define SWITCH_MS 300u /* until the main switch has closed */
#define CONVERTER_MS 5000u
#define V24_GOOD 22800
#define V24_LOST 20000
#define OVER 18000
#define OVER_MS 20u
#define CURRENT 40000 /* the hardware cuts at 45 to 55 A */
#define CURRENT_MS 500u
#define LOST_MS 100u
#define COOK 120
#define HOT 105
#define LOW 11000
#define LOW_MS 60000u
#define VERY_LOW 9500
#define VERY_LOW_MS 3000u
#define STOP_MS 180000u  /* longest time for the computer to shut down */
#define SILENT_MS 10000u /* after its last message */
#define PAUSE_MS 10000u
#define STARTS 3u
#define CALM_MS 600000u /* good running that forgives old faults */
#define UNLOCK_MS 2000u

static bool held(pwr_t *p, unsigned which, bool cond, uint32_t now, uint32_t ms)
{
    pwr_hold_t *const h = &p->hold[which];
    if (!cond || !h->on)
        h->since = now;
    h->on = cond;
    return cond && now - h->since >= ms;
}

static void go(pwr_t *p, pwr_state_t s, uint32_t now)
{
    p->state = s;
    p->since = now;
    for (unsigned i = H_START; i < PWR_HOLDS; i++)
        p->hold[i].on = false;
}

static void cut(pwr_t *p, pwr_why_t why, uint32_t now)
{
    p->why = why;
    if (why != WHY_OVERVOLTAGE && p->starts < STARTS)
        p->starts++;
    go(p, PWR_PAUSE, now);
}

static void stop(pwr_t *p, pwr_why_t why, uint32_t now)
{
    p->why = why;
    go(p, PWR_STOP, now);
}

void pwr_init(pwr_t *p, bool resume, uint32_t now)
{
    memset(p, 0, sizeof *p);
    p->ignition = resume;
    go(p, resume ? PWR_RUN : PWR_OFF, now);
}

/* Faults that end the supply at once, while the output is on. */
static bool broken(pwr_t *p, const pwr_in_t *in, uint32_t now)
{
    if (held(p, H_OVER, in->v_bat > OVER, now, OVER_MS))
        cut(p, WHY_OVERVOLTAGE, now);
    else if (held(p, H_CURRENT, in->i_bat > CURRENT, now, CURRENT_MS))
        cut(p, WHY_CURRENT, now);
    else if (held(p, H_COOK, in->t_fe > COOK, now, 1000))
        cut(p, WHY_HOT, now);
    else if (held(p, H_SWITCH, !in->good || in->fault, now, p->state == PWR_START ? SWITCH_MS : LOST_MS))
        cut(p, WHY_SWITCH, now);
    else if (p->state != PWR_START && held(p, H_CONVERTER, in->v_24 < V24_LOST, now, LOST_MS))
        cut(p, WHY_CONVERTER, now);
    else
        return false;
    return true;
}

bool pwr_tick(pwr_t *p, const pwr_in_t *in, uint32_t now)
{
    if (held(p, H_IGN_ON, in->v_ign > IGN_ON, now, IGN_ON_MS))
        p->ignition = true;
    if (held(p, H_IGN_OFF, in->v_ign < IGN_OFF, now, IGN_OFF_MS))
        p->ignition = false;

    const uint32_t t = now - p->since;
    switch (p->state) {
    case PWR_OFF:
        p->starts = 0;
        if (p->ignition)
            go(p, PWR_WAIT, now);
        break;
    case PWR_WAIT:
        if (!p->ignition) {
            go(p, PWR_OFF, now);
        } else if (held(p, H_START, in->v_bat >= START_MIN && in->v_bat <= START_MAX && in->t_fe < START_COOL, now, START_MS)) {
            p->host_seen = false;
            p->host = HOST_NONE;
            go(p, PWR_START, now);
        }
        break;
    case PWR_START:
        if (broken(p, in, now))
            break;
        if (held(p, H_GOOD, in->v_24 > V24_GOOD, now, 200)) {
            p->why = WHY_NONE;
            go(p, PWR_RUN, now);
        } else if (t >= CONVERTER_MS) {
            cut(p, WHY_CONVERTER, now);
        }
        break;
    case PWR_RUN:
        if (broken(p, in, now))
            break;
        if (t >= CALM_MS)
            p->starts = 0;
        if (!p->ignition)
            stop(p, WHY_IGNITION, now);
        else if (held(p, H_VERY_LOW, in->v_bat < VERY_LOW, now, VERY_LOW_MS) || held(p, H_LOW, in->v_bat < LOW, now, LOW_MS))
            stop(p, WHY_BATTERY, now);
        else if (held(p, H_HOT, in->t_fe > HOT, now, 5000))
            stop(p, WHY_HOT, now);
        break;
    case PWR_STOP:
        if (broken(p, in, now))
            break;
        if (p->why == WHY_IGNITION && p->host != HOST_GOES_DOWN && held(p, H_BACK, p->ignition, now, 1000)) {
            p->why = WHY_NONE; /* only a short stop, the computer has not begun to go down */
            go(p, PWR_RUN, now);
        } else if (t >= STOP_MS || (p->host_seen && t >= SILENT_MS && now - p->host_at >= SILENT_MS)) {
            go(p, p->why == WHY_COMPUTER ? PWR_LOCK : PWR_PAUSE, now);
        }
        break;
    case PWR_PAUSE:
        if (t >= PAUSE_MS)
            go(p, !p->ignition ? PWR_OFF : p->starts >= STARTS ? PWR_LOCK : PWR_WAIT, now);
        break;
    case PWR_LOCK:
    default:
        if (!p->ignition && t >= UNLOCK_MS)
            go(p, PWR_OFF, now);
        break;
    }
    return p->state == PWR_START || p->state == PWR_RUN || p->state == PWR_STOP;
}

bool pwr_idle(const pwr_t *p, uint32_t now)
{
    return p->state == PWR_OFF && !p->hold[H_IGN_ON].on && now - p->since >= 2000u;
}

uint32_t pwr_left(const pwr_t *p, uint32_t now)
{
    const uint32_t t = now - p->since;
    return p->state != PWR_STOP || t >= STOP_MS ? 0 : (STOP_MS - t + 999u) / 1000u;
}

void pwr_host(pwr_t *p, const uint8_t *data, uint8_t len, uint32_t now)
{
    if (len < 1u || (data[0] != HOST_RUNS && data[0] != HOST_GOES_DOWN))
        return;
    p->host = data[0];
    p->host_at = now;
    p->host_seen = true;
    if (p->state == PWR_RUN && len >= 2u && data[1] == HOST_OFF_KEY)
        stop(p, WHY_COMPUTER, now);
}

static void put(uint8_t *out, int32_t value, int32_t unit)
{
    const int32_t v = value < 0 ? 0 : value / unit > 65535 ? 65535 : value / unit;
    out[0] = (uint8_t)(v & 255);
    out[1] = (uint8_t)(v >> 8);
}

void pwr_status(const pwr_t *p, const pwr_in_t *in, uint8_t out[8])
{
    const bool on = p->state == PWR_START || p->state == PWR_RUN || p->state == PWR_STOP;
    out[0] = (uint8_t)p->state;
    out[1] = (uint8_t)p->why;
    out[2] = (uint8_t)((p->ignition ? FLAG_IGNITION : 0) | (on ? FLAG_ON : 0) | (in->good ? FLAG_GOOD : 0) | (in->fault ? FLAG_FAULT : 0) | (p->host_seen ? FLAG_HOST : 0) |
                       (p->state == PWR_STOP ? FLAG_STOP : 0));
    out[3] = p->starts;
    put(&out[4], in->v_bat, 10);
    put(&out[6], in->i_bat, 10);
}

void pwr_values(const pwr_t *p, const pwr_in_t *in, uint8_t version, uint32_t now, uint8_t out[8])
{
    put(&out[0], in->v_out, 10);
    put(&out[2], in->v_24, 10);
    out[4] = (uint8_t)pwr_left(p, now);
    out[5] = (uint8_t)(int8_t)(in->t_fe > 127 ? 127 : in->t_fe < -128 ? -128 : in->t_fe);
    out[6] = version;
    out[7] = 0;
}
