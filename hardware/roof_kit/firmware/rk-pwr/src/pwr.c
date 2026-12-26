/* SPDX-License-Identifier: Apache-2.0 */
#include "pwr.h"

#include <string.h>

/* ------------------------------------------------------------------ helpers */
static bool hold(pwr_hold_t *h, bool condition, uint32_t now, uint32_t ms)
{
    if (!condition) {
        h->state = 0;
        return false;
    }
    if (h->state == 0u) {
        h->state = 1;
        h->since = now;
    }
    if (h->state == 1u && now - h->since >= ms)
        h->state = 2;
    return h->state == 2u;
}

/* The same for a condition on measured values. A missing result stops the clock of the condition and changes nothing else.
   part: the state of the kit in which the condition counts at all. */
static bool hold_measured(const pwr_t *p, const pwr_in_t *in, pwr_hold_t *h, bool part, bool condition, uint32_t ms)
{
    if (!part || in->adc_ok)
        return hold(h, part && condition, p->now, ms);
    h->since += p->dt;
    return h->state == 2u;
}

static bool reached(uint32_t now, uint32_t at) { return now - at < 0x80000000u; }

static void event(pwr_t *p, uint16_t code, uint8_t source, uint8_t severity, int32_t value)
{
    const uint8_t next = (uint8_t)((p->ev_in + 1u) % PWR_EVENTS);

    if (next == p->ev_out)
        return; /* the main loop is far behind. The fault bits still show the state */
    p->events[p->ev_in] = (pwr_event_t){.code = code, .source = source, .severity = severity, .value = value};
    p->ev_in = next;
}

bool pwr_event_get(pwr_t *p, pwr_event_t *e)
{
    if (p->ev_in == p->ev_out)
        return false;
    *e = p->events[p->ev_out];
    p->ev_out = (uint8_t)((p->ev_out + 1u) % PWR_EVENTS);
    return true;
}

/* ------------------------------------------------------------------ service hold */
/* k.hold_ms counts down. With the kit off it is the time that a request waits for the start, from ST_BUS on it is the rest of the hold. */
#define HOLD_ENDS 0 /* values of the event SERVICE_HOLD */
#define HOLD_ASKED 1
#define HOLD_BEGINS 2

bool pwr_held(const pwr_t *p) { return p->k.hold_ms != 0u && p->k.step >= ST_BUS && p->k.step <= ST_CAR_OFF; }

static void hold_set(pwr_t *p, uint32_t ms, int32_t what)
{
    if (ms != 0u || p->k.hold_ms != 0u)
        event(p, RKP_EVENT_SERVICE_HOLD, 255, RKP_LEVEL_WARN, what);
    p->k.hold_ms = ms;
}

static void go(pwr_t *p, pwr_step_t step)
{
    p->k.step = (uint8_t)step;
    p->step_at = p->now;
    if (step >= ST_BUS_OFF)
        hold_set(p, 0, HOLD_ENDS); /* every stop ends it */
    if (step == ST_IDLE || step == ST_LOCKED)
        p->awake_at = p->now;
}

static void car_go(pwr_t *p, car_state_t s)
{
    p->k.carrier = (uint8_t)s;
    p->car_at = p->now;
    if (s == CAR_OFF)
        p->k.carrier_ms = 0;
}

bool pwr_carrier_on(const pwr_t *p) { return p->k.carrier != CAR_OFF; }
static bool car_rested(const pwr_t *p) { return !pwr_carrier_on(p) && p->k.carrier_ms >= T_CAR_OFF; } /* off long enough */
/* The time goes into the record, so a restart of the processor does not lose it. */
static void car_time(pwr_t *p)
{
    const uint32_t limit = pwr_carrier_on(p) ? UINT32_MAX : T_CAR_OFF;

    p->k.carrier_ms = p->k.carrier_ms >= limit || limit - p->k.carrier_ms <= p->dt ? limit : p->k.carrier_ms + p->dt;
}
static bool car_wanted(const pwr_t *p) { return (p->cfg.channels >> RKP_CHANNEL_CARRIER & 1u) != 0u; } /* off for bench work without a computer */
static bool step_in(const pwr_t *p, pwr_step_t from, pwr_step_t to) { return p->k.step >= from && p->k.step <= to; }
bool pwr_carrier_planned(const pwr_t *p) { return pwr_carrier_on(p) || (car_wanted(p) && step_in(p, ST_BUS, ST_CAR_OFF)); }

/* ------------------------------------------------------------------ ways to stop */
/* Module first. Without a running carrier there is nobody to ask. */
static void stop_orderly(pwr_t *p, uint8_t reason, uint32_t timeout)
{
    p->k.reason = reason;
    p->host_confirmed = false;
    p->ask_until = p->ask_end = p->now + timeout;
    go(p, p->k.carrier == CAR_OFF || p->k.carrier == CAR_RISE || p->k.carrier == CAR_CAM_OFF ? ST_CAM_OFF : ST_ASK);
}

/* In order, but without asking. */
static void stop_now(pwr_t *p, uint8_t reason)
{
    p->k.reason = reason;
    p->fault_stop = true;
    go(p, ST_CAM_OFF);
}

/* The bus is lost or must go at once. */
static void drop_bus(pwr_t *p, uint8_t reason)
{
    p->k.reason = reason;
    p->fault_stop = true;
    p->k.bus_on = 0;
    p->bus_off_at = p->now;
    go(p, ST_BUS_OFF);
}

static void count_retry(pwr_t *p, bool sag)
{
    if (sag)
        p->k.sags++;
    else
        p->k.retries++;
}

static bool locked(const pwr_t *p) { return p->after == ST_LOCKED || p->k.ovp >= OVP_EVENTS || p->k.retries >= BUS_RETRIES || p->k.sags >= SAG_RETRIES; }

static void unlock(keep_t *k)
{
    k->retries = k->sags = k->carrier_restarts = 0;
    if (k->step == ST_LOCKED && k->ovp < OVP_EVENTS)
        k->step = ST_IDLE;
}

/* The sensors stay off until somebody switches them on by hand. */
static void hold_begin(pwr_t *p)
{
    hold_set(p, p->cfg.service_hold, HOLD_BEGINS);
    p->k.reason = RKP_POWER_REASON_SERVICE_HOLD;
    p->k.want = 0;
}

static void hold_stop(pwr_t *p) { stop_orderly(p, RKP_POWER_REASON_SERVICE_HOLD, p->cfg.shutdown_timeout); }

static void hold_time(pwr_t *p)
{
    keep_t *k = &p->k;

    if (k->hold_ms == 0u || k->step > ST_ASK)
        return;
    if (pwr_held(p) && k->hold_ms > p->cfg.service_hold)
        k->hold_ms = p->cfg.service_hold; /* a shorter limit counts at once, a longer one with the next hold */
    if (k->hold_ms > p->dt)
        k->hold_ms -= p->dt;
    else if (k->step == ST_IDLE)
        hold_set(p, 0, HOLD_ENDS);
    else if (k->step == ST_ASK)
        k->hold_ms = 1; /* the stop goes on. If CANCEL of the module leads back, the time is over at once */
    else
        hold_stop(p);
}

/* ------------------------------------------------------------------ who wants the kit to run */
static bool wants(const pwr_t *p) { return p->pwr_on && (p->k.ignition_seen ? p->ign_on : !p->k.flat); }

static void wishes(pwr_t *p, const pwr_in_t *in)
{
    const pwr_config_t *c = &p->cfg;
    keep_t *k = &p->k;

    if (hold(&p->h_pwr_low, !in->pwr_en, p->now, T_PWR_EN_LOW))
        p->pwr_on = false;
    else if (in->pwr_en)
        p->pwr_on = true;
    if (in->adc_ok) {
        if (hold(&p->h_ign_high, in->v_ign > c->ignition_threshold, p->now, T_START))
            k->ignition_seen = p->ign_on = true;
        if (hold(&p->h_ign_low, in->v_ign < c->ignition_threshold - 1000, p->now, T_START))
            p->ign_on = false;
        if (hold(&p->h_flat, in->v_bat < c->battery_stop, p->now, c->battery_stop_delay))
            k->flat = true;
        if (hold(&p->h_full, in->v_bat > c->battery_start, p->now, 1000))
            k->flat = false;
        p->bat_bad = in->v_bat < V_START_MIN + 300 || in->v_bat > V_START_MAX;
        if (p->bat_bad)
            p->bat_bad_at = p->now;
    }
    /* A stop by the host and a lock end when the wish to run goes away once: switch or ignition off and on again. */
    if (hold(&p->h_wish, !(p->pwr_on && (!k->ignition_seen || p->ign_on)), p->now, T_START)) {
        k->block = false;
        unlock(k);
    }
}

static uint8_t start_reason(const pwr_t *p)
{
    if (p->k.ignition_seen)
        return RKP_POWER_REASON_IGNITION_ON;
    return p->first ? RKP_POWER_REASON_BATTERY_CONNECTED : RKP_POWER_REASON_PWR_EN_HIGH;
}

/* ------------------------------------------------------------------ carrier */
static void car_restart(pwr_t *p, uint8_t reason)
{
    keep_t *k = &p->k;

    if (step_in(p, ST_ASK, ST_OS_DOWN)) { /* it is going off anyway */
        go(p, ST_CAM_OFF);
        return;
    }
    if (k->carrier_restarts >= p->cfg.host_restarts) {
        p->after = ST_LOCKED;
        stop_now(p, reason);
        return;
    }
    k->carrier_restarts++;
    k->reason = reason;
    event(p, RKP_EVENT_CARRIER_RESTART, RKP_CHANNEL_CARRIER, RKP_LEVEL_WARN, k->carrier_restarts);
    car_go(p, CAR_CAM_OFF);
}

static void carrier(pwr_t *p, const pwr_in_t *in)
{
    keep_t *k = &p->k;
    const bool pg = (in->flags & RK_INEXP_CAR_PG) != 0u;
    const bool settled = k->carrier == CAR_SUPPLY || k->carrier == CAR_BOOT || k->carrier == CAR_UP || k->carrier == CAR_WAIT_DOWN;
    const bool normal = step_in(p, ST_CARRIER, ST_RUN);
    const bool watched = normal && !pwr_held(p); /* in a service hold a module may be silent and draw little current */

    if (!step_in(p, ST_CARRIER, ST_OS_DOWN))
        return;
    if (hold_measured(p, in, &p->h_over, pwr_carrier_on(p), in->i_carrier > p->cfg.carrier_limit, T_CAR_OVER) && k->carrier != CAR_CAM_OFF) {
        p->carrier_over = true;
        car_restart(p, RKP_POWER_REASON_CARRIER_FAULT);
        return;
    }
    if (hold(&p->h_carpg, settled && in->exp_ok && !pg, p->now, T_BUS_LOW)) {
        p->carrier_pg_fault = true;
        car_restart(p, RKP_POWER_REASON_CARRIER_FAULT);
        return;
    }
    if (hold_measured(p, in, &p->h_no_load, watched && (k->carrier == CAR_BOOT || k->carrier == CAR_UP), in->i_carrier < I_CAR_LOW, T_NO_LOAD)) {
        if (p->host_stopping) {
            car_go(p, CAR_WAIT_DOWN); /* the operating system has stopped by itself */
        } else {
            p->no_load = true;
            car_restart(p, RKP_POWER_REASON_CARRIER_FAULT);
            return;
        }
    }
    if (in->host_alive && settled) {
        k->host_seen = true;
        p->host_stopping = in->host_state == RKP_HOST_STATE_STOPPING;
        if (in->host_state == RKP_HOST_STATE_READY || in->host_state == RKP_HOST_STATE_RECORDING)
            k->host_ready = true;
        else
            k->host_ready = false; /* it starts or stops: the camera boards wait */
    }
    switch (k->carrier) {
    case CAR_OFF:
        if (normal && car_wanted(p) && car_rested(p)) {
            k->carrier_ms = 0;
            k->host_ready = k->host_seen = p->host_stopping = false;
            car_go(p, CAR_RISE);
        }
        break;
    case CAR_RISE:
        if (pg) {
            car_go(p, CAR_SUPPLY);
        } else if (p->now - p->car_at >= T_CAR_PG) {
            p->carrier_pg_fault = true;
            car_restart(p, RKP_POWER_REASON_CARRIER_FAULT);
        }
        break;
    case CAR_SUPPLY:
        if (p->now - p->car_at >= T_CAR_SUPPLY)
            car_go(p, CAR_BOOT);
        break;
    case CAR_BOOT:
        if (in->host_alive) {
            car_go(p, CAR_UP);
        } else if (watched && k->carrier_ms >= p->cfg.host_start_limit) {
            p->start_silent = true;
            car_restart(p, RKP_POWER_REASON_HOST_SILENT);
        }
        break;
    case CAR_UP:
        p->carrier_pg_fault = p->carrier_over = p->no_load = p->start_silent = false;
        break;
    case CAR_CAM_OFF:
        if (p->now - p->car_at >= T_GAP)
            car_go(p, CAR_OFF);
        break;
    case CAR_WAIT_DOWN:
        if (p->now - p->car_at >= T_OS_DOWN)
            car_restart(p, RKP_POWER_REASON_HOST_REQUEST);
        break;
    default:
        car_go(p, CAR_CAM_OFF);
        break;
    }
    if (hold(&p->h_host_ok, k->carrier == CAR_UP && in->host_alive, p->now, T_ROW))
        k->carrier_restarts = 0;
}

/* ------------------------------------------------------------------ sensors */
bool pwr_fans_allowed(const pwr_t *p) { return step_in(p, ST_CARRIER, ST_CAR_OFF) || (p->k.step == ST_BUS_OFF && p->now - p->step_at < 1500u); }

static bool cameras_allowed(const pwr_t *p, const pwr_in_t *in)
{
    return step_in(p, ST_CHANNELS, ST_ASK) && p->k.carrier == CAR_UP && p->k.host_ready && !p->host_confirmed && (!in->exp_ok || (in->flags & RK_INEXP_CAR_PG) != 0u);
}

static void channels(pwr_t *p, const pwr_in_t *in)
{
    const bool sensors = step_in(p, ST_CHANNELS, ST_CAM_OFF), cameras = cameras_allowed(p, in);

    for (unsigned i = 0; i < PWR_SWITCHES; i++) {
        pwr_channel_t *c = &p->ch[i];
        const bool camera = (PWR_CAMERAS >> i & 1u) != 0u;
        const bool allowed = ((uint32_t)p->k.want >> i & 1u) != 0u && (camera ? cameras : sensors);

        if (!allowed) {
            if (c->status != RKP_CHANNEL_STATUS_LOCKED_OFF)
                c->status = RKP_CHANNEL_STATUS_OFF;
            (void)hold(&c->fault, false, p->now, 0);
            continue;
        }
        if (c->status == RKP_CHANNEL_STATUS_RETRY && p->now - c->since >= 2000u)
            c->status = RKP_CHANNEL_STATUS_OFF;
        if (c->status == RKP_CHANNEL_STATUS_OFF && reached(p->now, p->next_channel)) {
            c->status = RKP_CHANNEL_STATUS_ON;
            c->since = p->now;
            p->next_channel = p->now + T_CHANNEL;
        }
        if (c->status != RKP_CHANNEL_STATUS_ON)
            continue;
        /* With JP3 closed an open stop loop turns these switches off. Their fault lines may then go low, that is no trip. */
        if (p->stop_pressed)
            c->since = p->now;
        const bool fault = in->exp_ok && ((uint32_t)in->flags >> i & 1u) == 0u && p->now - c->since >= 100u;
        if (hold(&c->fault, fault, p->now, T_BUS_LOW)) {
            c->trips++;
            c->status = c->trips > 3u ? RKP_CHANNEL_STATUS_LOCKED_OFF : RKP_CHANNEL_STATUS_RETRY;
            c->since = p->now;
            (void)hold(&c->fault, false, p->now, 0);
            event(p, RKP_EVENT_CHANNEL_TRIP, (uint8_t)i, RKP_LEVEL_ERROR, c->trips);
        } else if (p->now - c->since >= T_ROW) {
            c->trips = 0;
        }
    }
}

static bool channels_done(const pwr_t *p)
{
    for (unsigned i = 0; i < PWR_SWITCHES; i++) {
        if (((uint32_t)p->k.want >> i & 1u) != 0u && (PWR_CAMERAS >> i & 1u) == 0u && p->ch[i].status == RKP_CHANNEL_STATUS_OFF)
            return false;
    }
    return true;
}

uint8_t pwr_channel_set(pwr_t *p, uint8_t channel, uint8_t action)
{
    if (channel >= PWR_SWITCHES || (PWR_FITTED >> channel & 1u) == 0u || action > RKP_CHANNEL_ACTION_CLEAR_TRIP)
        return RKP_RESULT_BAD_VALUE;
    const uint16_t bit = (uint16_t)(1u << channel);
    pwr_channel_t *c = &p->ch[channel];

    if (action == RKP_CHANNEL_ACTION_OFF)
        p->k.want &= (uint16_t)~bit;
    if (action == RKP_CHANNEL_ACTION_ON)
        p->k.want |= bit;
    if (action != RKP_CHANNEL_ACTION_OFF) {
        c->trips = 0;
        if (c->status == RKP_CHANNEL_STATUS_LOCKED_OFF || c->status == RKP_CHANNEL_STATUS_RETRY)
            c->status = RKP_CHANNEL_STATUS_OFF;
    }
    event(p, RKP_EVENT_CHANNEL_SET, channel, RKP_LEVEL_INFO, action);
    return RKP_RESULT_OK;
}

/* ------------------------------------------------------------------ stop loop */
static void stop_loop(pwr_t *p, const pwr_in_t *in)
{
    const bool drive = step_in(p, ST_RUN, ST_OS_DOWN);

    if (drive != p->loop_driven) {
        p->loop_driven = drive;
        p->loop_at = p->now;
    }
    const bool valid = drive && in->exp_ok && p->now - p->loop_at >= 50u;
    if (hold_measured(p, in, &p->h_loop_closed, valid, in->v_loop > p->cfg.loop_threshold, 20)) {
        p->loop_closed = p->k.loop_seen = true;
        if (p->stop_pressed) {
            p->stop_pressed = false;
            event(p, RKP_EVENT_STOP_RELEASED, 255, RKP_LEVEL_INFO, in->v_loop);
        }
    }
    if (hold_measured(p, in, &p->h_loop_open, valid, in->v_loop <= p->cfg.loop_threshold, 5)) {
        p->loop_closed = false;
        if (p->k.loop_seen && !p->stop_pressed) {
            p->stop_pressed = true;
            event(p, RKP_EVENT_STOP_PRESSED, 255, RKP_LEVEL_WARN, in->v_loop);
        }
    }
    if (!drive)
        p->loop_closed = p->stop_pressed = false;
}

/* ------------------------------------------------------------------ sequence */
static void supervise_bus(pwr_t *p, const pwr_in_t *in)
{
    keep_t *k = &p->k;
    const bool on = step_in(p, ST_CARRIER, ST_CAR_OFF);

    if (in->ovp_events != p->ovp_events) {
        p->ovp_events = in->ovp_events;
        if (k->bus_on != 0u) {
            k->ovp++;
            drop_bus(p, RKP_POWER_REASON_OVER_VOLTAGE);
            return;
        }
    }
    if (hold_measured(p, in, &p->h_bus_low, on, in->v_bus < V_BUS_FAIL, T_BUS_LOW)) {
        count_retry(p, p->now - p->bat_bad_at < 1000u);
        drop_bus(p, RKP_POWER_REASON_BUS_FAULT);
        return;
    }
    if (step_in(p, ST_CARRIER, ST_OS_DOWN) && in->heat_off) {
        count_retry(p, false);
        p->off_time = T_COOL;
        stop_now(p, RKP_POWER_REASON_OVER_TEMPERATURE);
        return;
    }
    if (hold(&p->h_blind, step_in(p, ST_CARRIER, ST_RUN) && (p->adc_bad || !in->exp_ok), p->now, T_BLIND)) {
        count_retry(p, false);
        p->fault_stop = true;
        stop_orderly(p, RKP_POWER_REASON_BUS_FAULT, p->cfg.shutdown_timeout);
        return;
    }
    if (step_in(p, ST_CARRIER, ST_RUN) && in->fans_off_stop) {
        count_retry(p, false);
        p->fault_stop = true;
        p->off_time = T_COOL;
        stop_orderly(p, RKP_POWER_REASON_FANS_STOPPED, p->cfg.shutdown_timeout);
        return;
    }
    const bool good = k->step == ST_RUN && k->carrier == CAR_UP;
    if (hold(&p->h_good_run, good, p->now, T_RETRY_ROW))
        k->retries = k->sags = 0;
    if (hold(&p->h_no_ovp, good, p->now, T_OVP_ROW))
        k->ovp = 0;
}

static void check_stop(pwr_t *p)
{
    const bool ignition_gone = hold(&p->h_ign_delay, p->k.ignition_seen && !p->ign_on, p->now, p->cfg.ignition_off_delay);

    if (!step_in(p, ST_BUS, ST_RUN))
        return;
    if (!p->pwr_on)
        stop_orderly(p, RKP_POWER_REASON_PWR_EN_LOW, p->cfg.shutdown_timeout);
    else if (ignition_gone)
        stop_orderly(p, RKP_POWER_REASON_IGNITION_OFF, p->cfg.shutdown_timeout);
    else if (!p->k.ignition_seen && p->k.flat)
        stop_orderly(p, RKP_POWER_REASON_BATTERY_LOW, p->cfg.shutdown_timeout);
}

static void sequence(pwr_t *p, const pwr_in_t *in)
{
    keep_t *k = &p->k;
    const uint32_t t = p->now - p->step_at;

    switch (k->step) {
    case ST_IDLE: {
        const bool ready = wants(p) && (!k->block || k->hold_ms != 0u) && k->ovp < OVP_EVENTS && in->adc_ok && in->exp_ok && !in->update_pending && in->v_bat > V_START_MIN && in->v_bat < V_START_MAX &&
                           (in->v_bus < V_BUS_EMPTY || p->now - p->bus_off_at >= T_DISCHARGE);
        if (hold(&p->h_start, ready, p->now, T_START)) {
            (void)hold(&p->h_start, false, p->now, 0);
            k->reason = start_reason(p);
            k->bus_on = 1;
            k->want = (uint16_t)(p->cfg.channels & PWR_FITTED);
            if (k->hold_ms != 0u) {
                hold_begin(p);
                k->block = false; /* the start behind the hold is a normal one */
            }
            memset(p->ch, 0, sizeof p->ch);
            p->first = p->fault_stop = p->sequence_fault = p->host_confirmed = false; /* else the camera boards of this start would stay off */
            p->off_time = 0;
            p->after = ST_IDLE;
            go(p, ST_BUS);
        }
        break;
    }
    case ST_BUS:
        if (in->adc_ok && in->exp_ok && in->v_bus > V_BUS_GOOD && (in->sys & RK_SYSEXP_PG_A) != 0u && (in->sys & RK_SYSEXP_PG_B) != 0u && (in->flags & RK_INEXP_PG_12V) != 0u) {
            go(p, ST_CARRIER);
        } else if (t >= T_BUS_RISE) {
            p->sequence_fault = true;
            count_retry(p, p->now - p->bat_bad_at < 1000u);
            drop_bus(p, RKP_POWER_REASON_SEQUENCE_TIMEOUT);
        }
        break;
    case ST_CARRIER:
        if (k->carrier == CAR_BOOT || k->carrier == CAR_UP || !car_wanted(p)) {
            p->next_channel = p->now;
            go(p, ST_CHANNELS);
        }
        break;
    case ST_CHANNELS:
        if (channels_done(p))
            go(p, ST_RUN);
        break;
    case ST_RUN:
        break;
    case ST_ASK:
        if (p->host_stopping || in->host_age > T_LOW_CURRENT)
            p->host_confirmed = true; /* the camera boards go off before the module drops the rails of the carrier */
        if (hold_measured(p, in, &p->h_low, in->host_age > T_LOW_CURRENT, in->i_carrier < I_CAR_LOW, T_LOW_CURRENT))
            go(p, ST_OS_DOWN);
        else if (reached(p->now, p->ask_until))
            go(p, ST_CAM_OFF);
        break;
    case ST_OS_DOWN:
        if (t >= T_OS_DOWN)
            go(p, ST_CAM_OFF);
        break;
    case ST_CAM_OFF:
        if (t >= T_GAP) {
            car_go(p, CAR_OFF);
            go(p, ST_CAR_OFF);
        }
        break;
    case ST_CAR_OFF:
        if (t >= T_GAP) {
            k->bus_on = 0;
            p->bus_off_at = p->now;
            go(p, ST_BUS_OFF);
        }
        break;
    case ST_BUS_OFF: {
        if (k->carrier != CAR_OFF) { /* the bus was dropped at once. The camera boards still go first */
            /* After a loss of the bus there is nothing to wait for: EN_HOLD lets the bus come back for a moment, and the carrier must not see that. */
            if (t >= T_GAP || k->reason == RKP_POWER_REASON_BUS_FAULT)
                car_go(p, CAR_OFF);
            break;
        }
        const uint32_t off = p->now - p->bus_off_at;
        const bool empty = (in->adc_ok && in->v_bus < V_BUS_EMPTY) || off >= T_DISCHARGE;
        if (empty && car_rested(p) && off >= p->off_time)
            go(p, locked(p) ? ST_LOCKED : ST_IDLE);
        break;
    }
    case ST_LOCKED:
        break;
    default:
        go(p, ST_CAM_OFF);
        break;
    }
    if (k->step != ST_ASK)
        (void)hold(&p->h_low, false, p->now, 0);
    if (k->step != ST_IDLE)
        (void)hold(&p->h_start, false, p->now, 0);
}

uint8_t pwr_service_hold(pwr_t *p, uint8_t action, bool console)
{
    keep_t *k = &p->k;

    if (action == RKP_HOLD_ACTION_END) {
        if (k->hold_ms == 0u)
            return RKP_RESULT_NOT_NOW;
        if (k->step == ST_IDLE)
            hold_set(p, 0, HOLD_ENDS);
        else if (step_in(p, ST_BUS, ST_RUN))
            hold_stop(p);
        else if (k->reason == RKP_POWER_REASON_HOST_REQUEST)
            k->reason = RKP_POWER_REASON_SERVICE_HOLD; /* the module stops already. From here on it cannot take that back */
        return RKP_RESULT_OK;
    }
    if (action != RKP_HOLD_ACTION_START)
        return RKP_RESULT_BAD_VALUE;
    if (!car_wanted(p) || k->ovp >= OVP_EVENTS || pwr_held(p))
        return RKP_RESULT_NOT_NOW;
    if (k->step == ST_IDLE || k->step == ST_LOCKED) {
        if (k->step == ST_LOCKED) {
            unlock(k);
            k->block = true; /* a request that ends without a start does not switch the kit on */
            p->fault_stop = p->sequence_fault = false;
        }
        hold_set(p, T_HOLD_ASK, HOLD_ASKED);
        return RKP_RESULT_OK;
    }
    /* Somebody has the UART in the place of the module: only in the first seconds of a carrier whose module has not sent HOST_STATE yet. */
    if (!console || !step_in(p, ST_CARRIER, ST_RUN) || (k->carrier != CAR_SUPPLY && k->carrier != CAR_BOOT) || k->host_seen)
        return RKP_RESULT_NOT_NOW;
    hold_begin(p);
    p->start_silent = p->no_load = false;
    return RKP_RESULT_OK;
}

uint8_t pwr_shutdown(pwr_t *p, uint8_t action, uint16_t timeout_s)
{
    if (action < RKP_SHUTDOWN_ACTION_POWER_OFF || action > RKP_SHUTDOWN_ACTION_CANCEL)
        return RKP_RESULT_BAD_VALUE;
    if (action == RKP_SHUTDOWN_ACTION_CANCEL) {
        if (p->k.step != ST_ASK || p->k.reason != RKP_POWER_REASON_HOST_REQUEST)
            return RKP_RESULT_NOT_NOW;
        p->k.block = p->host_confirmed = p->host_stopping = false;
        if (pwr_held(p))
            p->k.reason = RKP_POWER_REASON_SERVICE_HOLD;
        go(p, ST_RUN);
        return RKP_RESULT_OK;
    }
    if (timeout_s < 5u || timeout_s > 300u)
        return RKP_RESULT_BAD_VALUE;
    if (!step_in(p, ST_CARRIER, ST_ASK))
        return RKP_RESULT_NOT_NOW;
    event(p, RKP_EVENT_SHUTDOWN_REQUEST, action, RKP_LEVEL_INFO, timeout_s);
    if (p->k.step != ST_ASK) /* else it is the answer to our own request */
        stop_orderly(p, RKP_POWER_REASON_HOST_REQUEST, ASK_LIMIT);
    if (p->k.reason == RKP_POWER_REASON_HOST_REQUEST)
        p->k.block = action == RKP_SHUTDOWN_ACTION_POWER_OFF;
    /* Not behind the end that was fixed with the first request, else a host that repeats it would hold the power for ever. */
    p->ask_until = p->now + timeout_s * 1000u;
    if (reached(p->ask_until, p->ask_end))
        p->ask_until = p->ask_end;
    p->host_confirmed = true;
    return RKP_RESULT_OK;
}

void pwr_fault_clear(pwr_t *p, uint32_t mask, bool service)
{
    p->latched &= ~mask;
    if (service && (mask & RKP_POWER_FAULTS_BUS_HIGH) != 0u)
        p->k.ovp = 0;
    if ((mask & (RKP_POWER_FAULTS_CARRIER_LOCKED | RKP_POWER_FAULTS_HOST_SILENT)) != 0u)
        p->k.carrier_restarts = 0;
    if (mask == UINT32_MAX || service) {
        for (unsigned i = 0; i < PWR_SWITCHES; i++) {
            if (p->ch[i].status == RKP_CHANNEL_STATUS_LOCKED_OFF)
                p->ch[i] = (pwr_channel_t){0};
        }
    }
    if (p->k.step == ST_LOCKED && (mask & (RKP_POWER_FAULTS_CARRIER_LOCKED | RKP_POWER_FAULTS_BUS_HIGH | RKP_POWER_FAULTS_SEQUENCE)) != 0u) {
        unlock(&p->k);
        if (p->k.step == ST_IDLE)
            p->fault_stop = p->sequence_fault = false;
    }
}

/* ------------------------------------------------------------------ faults */
static uint32_t fault(pwr_t *p, uint32_t bit, bool condition, uint32_t ms)
{
    return hold(&p->h_fault[__builtin_ctz(bit)], condition, p->now, ms) ? bit : 0u;
}
static uint32_t fault_measured(pwr_t *p, const pwr_in_t *in, uint32_t bit, bool part, bool condition, uint32_t ms)
{
    return hold_measured(p, in, &p->h_fault[__builtin_ctz(bit)], part, condition, ms) ? bit : 0u;
}

/* The share of missing results counts, not only a long gap. */
static void count_gaps(pwr_t *p, bool good)
{
    if (!good)
        p->adc_gap = p->adc_gap + ADC_GAP > ADC_GAP_FAULT ? ADC_GAP_FAULT : p->adc_gap + ADC_GAP;
    else if (p->adc_gap > 0u)
        p->adc_gap--;
    if (p->adc_gap == ADC_GAP_FAULT)
        p->adc_bad = true;
    else if (p->adc_gap == 0u)
        p->adc_bad = false;
}

static void find_faults(pwr_t *p, const pwr_in_t *in)
{
    const keep_t *k = &p->k;
    const bool bus = step_in(p, ST_CARRIER, ST_CAM_OFF) && k->bus_on != 0u, ex = in->exp_ok;
    const int32_t diff = in->i_a > in->i_b ? in->i_a - in->i_b : in->i_b - in->i_a;
    uint32_t f = in->faults;
    bool trip = false;

    for (unsigned i = 0; i < PWR_SWITCHES; i++)
        trip = trip || p->ch[i].status == RKP_CHANNEL_STATUS_RETRY || p->ch[i].status == RKP_CHANNEL_STATUS_LOCKED_OFF;
    f |= fault_measured(p, in, RKP_POWER_FAULTS_BATTERY_LOW, true, in->v_bat < p->cfg.battery_stop, 1000);
    f |= fault_measured(p, in, RKP_POWER_FAULTS_BATTERY_HIGH, true, in->v_bat > V_START_MAX, 0);
    f |= fault_measured(p, in, RKP_POWER_FAULTS_BATTERY_CURRENT, bus, in->i_bat > 40000, 1000);
    f |= fault(p, RKP_POWER_FAULTS_FRONT_END, in->fe_fault || (bus && ex && (in->sys & RK_SYSEXP_FE_PG) == 0u), 20);
    f |= fault_measured(p, in, RKP_POWER_FAULTS_BUS_LOW, bus, in->v_bus < 22000, 5);
    f |= fault(p, RKP_POWER_FAULTS_BUS_HIGH, in->ovp || in->v_bus > 24500 || k->ovp >= OVP_EVENTS, 0);
    f |= fault_measured(p, in, RKP_POWER_FAULTS_PHASE_SHARING, bus, diff > 4000, 500);
    f |= fault(p, RKP_POWER_FAULTS_PHASE_A, bus && ex && (in->sys & RK_SYSEXP_PG_A) == 0u, 20);
    f |= fault(p, RKP_POWER_FAULTS_PHASE_B, bus && ex && (in->sys & RK_SYSEXP_PG_B) == 0u, 20);
    f |= fault_measured(p, in, RKP_POWER_FAULTS_CAMERA_BUS, bus, (ex && (in->flags & RK_INEXP_PG_12V) == 0u) || in->v_cam < 10800 || in->v_cam > 13200, 20);
    f |= p->carrier_over ? RKP_POWER_FAULTS_CARRIER_CURRENT : 0u;
    f |= p->carrier_pg_fault ? RKP_POWER_FAULTS_CARRIER_PG : 0u;
    f |= p->no_load ? RKP_POWER_FAULTS_CARRIER_NO_LOAD : 0u;
    f |= p->start_silent || (k->carrier == CAR_UP && !in->host_alive && step_in(p, ST_CARRIER, ST_RUN) && !pwr_held(p)) ? RKP_POWER_FAULTS_HOST_SILENT : 0u;
    f |= k->step == ST_LOCKED ? RKP_POWER_FAULTS_CARRIER_LOCKED : 0u;
    f |= trip ? RKP_POWER_FAULTS_CHANNEL_TRIP : 0u;
    f |= p->vst_off ? RKP_POWER_FAULTS_STANDBY_5V : 0u;
    f |= fault(p, RKP_POWER_FAULTS_EXPANDER, !ex, 50);
    f |= p->adc_bad ? RKP_POWER_FAULTS_ADC : 0u;
    f |= p->sequence_fault ? RKP_POWER_FAULTS_SEQUENCE : 0u;
    /* More than the loop supply can give, or a voltage while the loop is not fed: a wrong wire at J11. */
    f |= fault_measured(p, in, RKP_POWER_FAULTS_LOOP, true, in->v_loop > 5600 || (!p->loop_driven && in->v_loop > p->cfg.loop_threshold), 200);

    const uint32_t changed = f ^ p->faults;
    for (unsigned n = 0; n < 32u; n++) {
        if ((changed >> n & 1u) == 0u)
            continue;
        const bool set = (f >> n & 1u) != 0u;
        event(p, (uint16_t)((set ? RKP_EVENT_FAULT_SET : RKP_EVENT_FAULT_CLEARED) + n), 255, set ? RKP_LEVEL_ERROR : RKP_LEVEL_INFO, set ? in->v_bat : 0);
    }
    p->faults = f;
    p->latched |= f;
}

/* ------------------------------------------------------------------ outputs */
static void outputs(pwr_t *p, const pwr_in_t *in, pwr_out_t *out)
{
    keep_t *k = &p->k;
    const uint32_t t = p->now - p->step_at;
    const bool bus = k->bus_on != 0u, blink = (p->now >> 9 & 1u) != 0u;
    const bool host_wants = in->host_age <= T_MOTION && (in->host_state == RKP_HOST_STATE_READY || in->host_state == RKP_HOST_STATE_RECORDING) &&
                            (in->host_flags & RKP_HOST_FLAGS_PERMIT_MOTION) != 0u && (in->host_flags & RKP_HOST_FLAGS_HOST_FAULT) == 0u;
    uint32_t locked_off = 0;
    uint16_t o = 0;
    uint8_t s = 0;

    out->sync = bus;
    out->en_main = bus && (k->step != ST_BUS || t >= 1u); /* the clock comes first */
    out->uart = k->carrier == CAR_SUPPLY || k->carrier == CAR_BOOT || k->carrier == CAR_UP || k->carrier == CAR_WAIT_DOWN;
    /* "Any fault" is meant literally. An open loop opens the contact in hardware as well. */
    out->sup_ok = k->step == ST_RUN && k->hold_ms == 0u && k->carrier == CAR_UP && p->loop_driven && p->now - p->loop_at >= 100u && host_wants && p->faults == 0u && !in->update_pending &&
                  (!k->loop_seen || p->loop_closed);

    for (unsigned i = 0; i < PWR_SWITCHES; i++) {
        if (p->ch[i].status == RKP_CHANNEL_STATUS_ON)
            o |= (uint16_t)(1u << i);
        if (p->ch[i].status == RKP_CHANNEL_STATUS_LOCKED_OFF)
            locked_off |= 1u << i;
    }
    k->locked = locked_off;
    if (pwr_fans_allowed(p))
        o |= (uint16_t)((uint32_t)(in->fans_on & 3u) << 10);
    if (!pwr_carrier_on(p))
        o |= RK_OUTEXP_CAR_OFF;
    /* Service hold: both lamps in turn, or both together when there is a fault as well. */
    const bool service = k->hold_ms != 0u && k->step <= ST_RUN;
    if (!(service ? blink : k->step == ST_RUN || (step_in(p, ST_BUS, ST_BUS_OFF) && blink)))
        o |= RK_OUTEXP_LED_RUN;
    if (service ? blink == (p->faults == 0u) : p->faults == 0u)
        o |= RK_OUTEXP_LED_ERR;

    if (hold(&p->h_vst, !p->vst_off && step_in(p, ST_CHANNELS, ST_OS_DOWN) && in->exp_ok && (in->flags & RK_INEXP_VST_FLT) == 0u, p->now, 100)) {
        p->vst_off = true;
        p->vst_at = p->now;
    } else if (p->vst_off && p->now - p->vst_at >= T_CAR_OFF) {
        p->vst_off = false;
    }
    if (step_in(p, ST_CARRIER, ST_OS_DOWN) && !p->vst_off)
        s |= RK_SYSEXP_VST_EN;
    if (p->loop_driven)
        s |= RK_SYSEXP_LOOP_DRV;
    if (!bus)
        s |= RK_SYSEXP_OFF_12V;
    k->outexp = o;
    k->sysexp = s;
    out->outexp = o;
    out->sysexp = s; /* CAN_STB low: the transceiver works while the processor is awake */
    if (in->service_active)
        p->awake_at = p->now;
    out->sleep = (k->step == ST_IDLE || k->step == ST_LOCKED) && k->hold_ms == 0u && p->h_start.state == 0u && !in->update_pending && p->now - p->awake_at >= T_AWAKE;
}

static uint8_t state_of(const pwr_t *p)
{
    if (p->k.hold_ms != 0u && p->k.step <= ST_RUN)
        return RKP_POWER_STATE_SERVICE_HOLD;
    switch (p->k.step) {
    case ST_IDLE:
        return RKP_POWER_STATE_STANDBY;
    case ST_BUS:
    case ST_CARRIER:
    case ST_CHANNELS:
        return RKP_POWER_STATE_STARTING;
    case ST_RUN:
        return RKP_POWER_STATE_RUNNING;
    case ST_LOCKED:
        return RKP_POWER_STATE_FAULT;
    case ST_BUS_OFF:
        return p->fault_stop ? RKP_POWER_STATE_FAULT : RKP_POWER_STATE_STANDBY;
    default:
        return RKP_POWER_STATE_STOPPING;
    }
}

/* ------------------------------------------------------------------ public */
void pwr_init(pwr_t *p, const pwr_config_t *cfg, const keep_t *k, uint32_t now)
{
    memset(p, 0, sizeof *p);
    p->cfg = *cfg;
    p->now = p->step_at = p->car_at = p->bus_off_at = p->next_channel = p->awake_at = p->loop_at = p->vst_at = now;
    p->bat_bad_at = now - 1000000u;
    p->after = ST_IDLE;
    if (k == NULL) {
        p->first = true;
        p->k.want = (uint16_t)(cfg->channels & PWR_FITTED);
        p->shown_state = 0xff;
        return; /* the carrier stays off for its 10 s, nobody knows how long the power was away */
    }
    p->k = *k;
    p->shown_state = 0xff;
    if (!keep_hold(k))
        hold_set(p, 0, HOLD_ENDS); /* the hold goes on only while the bus is on. A request does not survive a restart */
    if (keep_hold(k)) {
        if (step_in(p, ST_CARRIER, ST_OS_DOWN)) {
            for (unsigned i = 0; i < PWR_SWITCHES; i++) {
                if (((uint32_t)k->outexp >> i & 1u) != 0u)
                    p->ch[i] = (pwr_channel_t){.status = RKP_CHANNEL_STATUS_ON, .since = now};
                if ((k->locked >> i & 1u) != 0u) /* no new tries into the same short */
                    p->ch[i].status = RKP_CHANNEL_STATUS_LOCKED_OFF;
            }
            p->car_at = now - k->carrier_ms;
            p->ask_until = p->ask_end = now + cfg->shutdown_timeout;
            p->pwr_on = true;
            p->ign_on = k->ignition_seen;
            p->host_confirmed = k->step == ST_OS_DOWN;
        } else {
            go(p, ST_CAM_OFF); /* it was about to go on or off. Off is safe from everywhere */
        }
        return;
    }
    if (pwr_carrier_on(p))
        car_go(p, CAR_OFF);
    if (k->bus_on != 0u || k->step == ST_BUS_OFF) { /* EN_MAIN has fallen, the bus fades out */
        p->k.bus_on = 0;
        p->fault_stop = k->bus_on != 0u;
        go(p, ST_BUS_OFF);
        return;
    }
    if (k->step != ST_LOCKED)
        p->k.step = ST_IDLE;
    p->k.want = (uint16_t)(cfg->channels & PWR_FITTED);
}

void pwr_tick(pwr_t *p, const pwr_in_t *in, pwr_out_t *out)
{
    p->dt = in->now - p->now;
    p->now = in->now;
    car_time(p);
    count_gaps(p, in->adc_ok);
    wishes(p, in);
    hold_time(p);
    check_stop(p);
    supervise_bus(p, in);
    sequence(p, in);
    carrier(p, in);
    channels(p, in);
    stop_loop(p, in);
    find_faults(p, in);
    outputs(p, in, out);
    if (p->k.step == ST_IDLE && p->k.starts != 0u)
        p->k.starts = 0;
    p->state = state_of(p);
    if (p->state != p->shown_state || p->k.reason != p->shown_reason) {
        p->shown_state = p->state;
        p->shown_reason = p->k.reason;
        event(p, RKP_EVENT_STATE, 255, p->state == RKP_POWER_STATE_FAULT ? RKP_LEVEL_ERROR : RKP_LEVEL_INFO, (int32_t)(p->state | (uint32_t)p->k.reason << 8));
    }
}

uint16_t pwr_inputs(const pwr_t *p, const pwr_in_t *in, const pwr_out_t *out)
{
    uint32_t v = 0;

    v |= p->pwr_on ? RKP_POWER_INPUTS_PWR_EN : 0u;
    v |= p->ign_on ? RKP_POWER_INPUTS_IGNITION : 0u;
    v |= p->loop_closed ? RKP_POWER_INPUTS_LOOP_CLOSED : 0u;
    /* What the contact at J14 does: it closes only with both (DESIGN.md 3.9). SUP_OK alone is high without a stop switch, too. */
    v |= out->sup_ok && p->loop_closed ? RKP_POWER_INPUTS_MOTION_PERMITTED : 0u;
    v |= in->host_alive ? RKP_POWER_INPUTS_HOST_ALIVE : 0u;
    v |= p->k.loop_seen ? RKP_POWER_INPUTS_LOOP_SEEN : 0u;
    v |= p->k.ignition_seen ? RKP_POWER_INPUTS_IGNITION_SEEN : 0u;
    v |= (in->sys & RK_SYSEXP_FE_PG) != 0u ? RKP_POWER_INPUTS_FE_PG : 0u;
    v |= (in->sys & RK_SYSEXP_PG_A) != 0u ? RKP_POWER_INPUTS_PG_A : 0u;
    v |= (in->sys & RK_SYSEXP_PG_B) != 0u ? RKP_POWER_INPUTS_PG_B : 0u;
    v |= (in->flags & RK_INEXP_PG_12V) != 0u ? RKP_POWER_INPUTS_PG_12V : 0u;
    v |= (in->flags & RK_INEXP_CAR_PG) != 0u ? RKP_POWER_INPUTS_CAR_PG : 0u;
    v |= in->ovp ? RKP_POWER_INPUTS_OVP : 0u;
    v |= in->fe_fault ? RKP_POWER_INPUTS_FRONT_END_FAULT : 0u;
    return (uint16_t)v;
}

static uint32_t left(uint32_t now, uint32_t until) { return reached(now, until) ? 0u : until - now; }

uint16_t pwr_timer(const pwr_t *p)
{
    uint32_t ms;

    if (p->k.step == ST_ASK)
        ms = left(p->now, p->ask_until);
    else if (p->k.step == ST_OS_DOWN)
        ms = left(p->now, p->step_at + T_OS_DOWN);
    else if (step_in(p, ST_CAM_OFF, ST_CAR_OFF))
        ms = 0;
    else if (step_in(p, ST_BUS, ST_RUN) && p->h_ign_delay.state == 1u)
        ms = left(p->now, p->h_ign_delay.since + p->cfg.ignition_off_delay) + p->cfg.shutdown_timeout;
    else
        ms = UINT32_MAX;
    if (p->k.step <= ST_RUN && p->k.hold_ms != 0u && p->k.hold_ms < ms)
        ms = p->k.hold_ms;
    if (ms == UINT32_MAX)
        return 0xffff;
    return (uint16_t)((ms + 999u) / 1000u > 0xfffeu ? 0xfffeu : (ms + 999u) / 1000u);
}

uint8_t pwr_channel_status(const pwr_t *p, uint8_t channel)
{
    if (channel == RKP_CHANNEL_CARRIER) {
        if (p->k.step == ST_LOCKED)
            return RKP_CHANNEL_STATUS_LOCKED_OFF;
        if (p->k.carrier == CAR_OFF && step_in(p, ST_CARRIER, ST_RUN))
            return RKP_CHANNEL_STATUS_RETRY;
        return p->k.carrier == CAR_OFF ? RKP_CHANNEL_STATUS_OFF : RKP_CHANNEL_STATUS_ON;
    }
    if (channel >= PWR_SWITCHES)
        return RKP_CHANNEL_STATUS_OFF;
    return (PWR_FITTED >> channel & 1u) == 0u ? RKP_CHANNEL_STATUS_NOT_FITTED : p->ch[channel].status;
}

bool pwr_off_check(keep_t *k, const pwr_config_t *c, bool pwr_en, int32_t v_bat, int32_t v_ign)
{
    if (v_ign > c->ignition_threshold)
        k->ignition_seen = true;
    if (v_bat > c->battery_start)
        k->flat = false;
    if (!pwr_en || (k->ignition_seen && v_ign <= c->ignition_threshold)) {
        k->block = false;
        unlock(k);
        return false;
    }
    if (k->block || k->step == ST_LOCKED || k->ovp >= OVP_EVENTS || (!k->ignition_seen && k->flat))
        return false;
    return v_bat > V_START_MIN && v_bat < V_START_MAX;
}
