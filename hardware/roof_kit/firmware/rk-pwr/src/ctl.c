/* SPDX-License-Identifier: Apache-2.0 */
#include "ctl.h"

#include <string.h>

#include "handover.h"

#define SETTLE 20u /* ms after an output went off until its monitor shows the zero */

void ctl_config(ctl_t *c, const ctl_config_t *cfg)
{
    c->cfg = *cfg;
    c->pwr.cfg = cfg->pwr;
    memcpy(c->meas.gain, cfg->gain, sizeof c->meas.gain);
}

void ctl_init(ctl_t *c, const ctl_config_t *cfg, const meas_factory_t *f, volatile keep_store_t *store, bool powered, uint32_t now)
{
    keep_t k;
    const bool known = !powered && keep_load(store, &k);

    memset(c, 0, sizeof *c);
    c->store = store;
    c->now = c->started = c->saved_at = c->main_seen = now;
    c->host_age = UINT32_MAX;
    if (!known)
        keep_erase(store);
    meas_init(&c->meas, f);
    expand_init(&c->expand, hw_i2c, hw_i2c_recover, now);
    fans_init(&c->fans, now);
    limits_init(&c->limits, now);
    pwr_init(&c->pwr, &cfg->pwr, known ? &k : NULL, now);
    ctl_config(c, cfg);
    for (unsigned i = 0; i < MEAS_MONITORS; i++)
        c->off_since[i] = now;
    if (known && pwr_bus_on(&c->pwr)) {
        /* What runs goes on: these are the first levels that the expanders get. */
        fans_adopt(&c->fans, k.outexp >> 10 & 3u, now);
        c->host_was_alive = k.host_seen;
        c->out = (pwr_out_t){.en_main = true, .sync = true, .outexp = k.outexp, .sysexp = k.sysexp};
        hw_en_main(true);
        hw_sync(true);
    } else {
        c->out = (pwr_out_t){.outexp = RK_OUTEXP_ALL_OFF, .sysexp = RK_SYSEXP_OFF_12V};
        hw_en_main(false);
        hw_sync(false);
    }
    c->saved = c->pwr.k;
    hw_sup_ok(false);
    hw_uart_on(false);
    hw_adc_mux(0);
}

void ctl_host(ctl_t *c, const rkp_host_state_t *m)
{
    c->host = *m;
    c->host_age = 0;
    c->host_was_alive = true;
}

bool ctl_host_alive(const ctl_t *c) { return c->host_age <= c->cfg.host_timeout; }

/* Bit per monitor whose output has been off long enough. The two converters, and the battery, are never without load while there is power. */
static uint32_t monitors_off(ctl_t *c)
{
    const uint32_t outputs = X_IMON_CAR + 1u;
    uint32_t off = 0;

    for (unsigned i = 0; i < outputs; i++) {
        const bool on = i == X_IMON_CAR ? (c->out.outexp & RK_OUTEXP_CAR_OFF) == 0u : ((uint32_t)c->out.outexp >> i & 1u) != 0u;
        if (on)
            c->off_since[i] = c->now;
        else if (c->now - c->off_since[i] >= SETTLE)
            off |= UINT32_C(1) << i;
    }
    return off;
}

static void measure(ctl_t *c)
{
    static const meas_raw_t empty;
    meas_raw_t r = empty;

    c->meas.cabin = c->cabin;
    c->adc_ok = hw_adc_read(&r);
    if (!c->adc_ok)
        return;
    meas_update(&c->meas, &r, monitors_off(c), c->in.v_bus > V_BUS_FAIL);
    c->adc_ok = c->meas.ok;
}

static int32_t warmest(const meas_t *m)
{
    const int32_t t[4] = {m->t_a, m->t_b, m->t_fe, m->t_chip};
    int32_t hottest = INT32_MIN;

    for (unsigned i = 0; i < 4u; i++) {
        if (t[i] != TEMP_UNKNOWN && t[i] > hottest)
            hottest = t[i];
    }
    return hottest == INT32_MIN ? TEMP_UNKNOWN : hottest;
}

static uint32_t cooling(ctl_t *c)
{
    const bool alive = ctl_host_alive(c), power = pwr_fans_allowed(&c->pwr);
    const uint16_t fault_lines = c->expand.ok ? c->expand.in : 0xffffu;
    fans_in_t f = {.now = c->now, .power = power, .t_host = TEMP_UNKNOWN, .t_own = warmest(&c->meas), .host_alive = alive, .host_was_alive = c->host_was_alive || pwr_held(&c->pwr), .request = 255};
    uint32_t faults = 0;

    if (alive) {
        f.request = c->host.fan_request;
        if (c->host.module_temperature != INT16_MAX)
            f.t_host = c->host.module_temperature;
    }
    for (unsigned i = 0; i < 2u; i++) {
        c->rpm[i] = hw_fan_rpm(i);
        f.rpm[i] = c->rpm[i];
        f.trip[i] = c->fans.on[i] && ((uint32_t)fault_lines >> (10u + i) & 1u) == 0u;
    }
    fans_tick(&c->fans, &f);
    for (unsigned i = 0; i < 2u; i++)
        hw_fan_duty(i, power ? c->fans.duty[i] : 0u);

    limits_in_t l = {.now = c->now, .power = power && c->in.v_bus > V_BUS_FAIL, .t_a = c->meas.t_a, .t_b = c->meas.t_b, .t_fe = c->meas.t_fe, .t_chip = c->meas.t_chip,
                     .t_reduce = c->cfg.t_reduce, .t_off = c->cfg.t_off, .one_fan = {c->cfg.one_fan[0], c->cfg.one_fan[1]},
                     .stopped = {c->fans.stopped[0], c->fans.stopped[1]}, .cold = c->fans.cold, .module_type = c->host.module_type,
                     .speed = alive ? c->host.vehicle_speed : 0xffffu};
    limits_tick(&c->limits, &l);
    if (c->fans.stopped[0] && power)
        faults |= RKP_POWER_FAULTS_FAN_0;
    if (c->fans.stopped[1] && power)
        faults |= RKP_POWER_FAULTS_FAN_1;
    if (c->limits.hot)
        faults |= RKP_POWER_FAULTS_HOT;
    if (c->limits.too_hot)
        faults |= RKP_POWER_FAULTS_TOO_HOT;
    if (c->limits.sensor_bad)
        faults |= RKP_POWER_FAULTS_THERMISTOR;
    return faults;
}

static void remember(ctl_t *c)
{
    keep_t *k = &c->pwr.k;

    if (k->starts != 0u && c->now - c->started >= KEEP_GOOD_MS) {
        k->starts = 0;
        c->started = c->now;
    }
    k->sequence = c->saved.sequence;
    k->crc = c->saved.crc;
    /* These two change with every tick, so they do not count here. The begin and the end of a hold do. */
    const uint32_t ms = c->saved.carrier_ms, hold = c->saved.hold_ms;
    c->saved.carrier_ms = k->carrier_ms;
    if (hold != 0u && k->hold_ms != 0u)
        c->saved.hold_ms = k->hold_ms;
    const bool same = memcmp(k, &c->saved, sizeof *k) == 0;
    c->saved.carrier_ms = ms;
    c->saved.hold_ms = hold;
    if (same && ((k->carrier_ms == ms && k->hold_ms == hold) || c->now - c->saved_at < 100u))
        return;
    keep_save(c->store, k);
    c->saved = *k;
    c->saved_at = c->now;
}

void ctl_tick(ctl_t *c, uint32_t now)
{
    const uint32_t dt = now - c->now;
    pwr_in_t *in = &c->in;
    hw_pins_t pins;

    c->now = now;
    c->host_age = c->host_age > UINT32_MAX - dt ? UINT32_MAX : c->host_age + dt;
    if (now - c->main_seen < CTL_MAIN_LIMIT)
        hw_wdt_kick();

    measure(c);
    hw_pins_read(&pins);
    in->now = now;
    in->adc_ok = c->adc_ok;
    in->exp_ok = c->expand.ok;
    if (c->adc_ok) {
        in->v_bat = c->meas.v_bat;
        in->v_bus = c->meas.v_bus;
        in->v_cam = c->meas.v_cam;
        in->v_ign = c->meas.v_ign;
        in->v_loop = c->meas.v_loop;
        in->i_carrier = c->meas.i[X_IMON_CAR];
        in->i_a = c->meas.i[X_IMON_A];
        in->i_b = c->meas.i[X_IMON_B];
        in->i_bat = c->meas.i[X_IMON_BAT];
        c->energy_nj += (uint64_t)(uint32_t)(in->v_bat > 0 ? in->v_bat : 0) * (uint32_t)in->i_bat * dt; /* mV x mA x ms */
    }
    in->pwr_en = pins.pwr_en;
    in->fe_fault = pins.fe_fault;
    in->ovp = pins.ovp;
    in->ovp_events = pins.ovp_events;
    in->flags = c->expand.in;
    in->sys = c->expand.sys;
    in->host_alive = ctl_host_alive(c);
    in->host_age = c->host_age;
    in->host_state = c->host.state;
    in->host_flags = c->host.flags;
    in->service_active = c->service_active;
    in->update_pending = c->update_pending;
    in->faults = cooling(c) | c->main_faults;
    in->fans_on = (uint8_t)((c->fans.on[0] ? 1u : 0u) | (c->fans.on[1] ? 2u : 0u));
    in->heat_off = c->limits.too_hot;
    in->fans_off_stop = c->limits.fans_stop;
    pwr_tick(&c->pwr, in, &c->out);

    remember(c); /* before the outputs change: after a reset between the two the program finds the newer plan */
    hw_sync(c->out.sync);
    hw_en_main(c->out.en_main);
    hw_sup_ok(c->out.sup_ok);
    hw_uart_on(c->out.uart);
    expand_tick(&c->expand, c->out.outexp, c->out.sysexp, now);
    c->mux = (uint8_t)((c->mux + 1u) % 8u);
    hw_adc_mux(c->mux);
}

/* ------------------------------------------------------------------ off state */
bool ctl_off_enter(ctl_t *c)
{
    hw_sup_ok(false);
    hw_en_main(false);
    hw_sync(false);
    hw_uart_on(false);
    hw_fan_duty(0, 0);
    hw_fan_duty(1, 0);
    c->out = (pwr_out_t){.outexp = RK_OUTEXP_ALL_OFF, .sysexp = RK_SYSEXP_CAN_STB | RK_SYSEXP_OFF_12V};
    for (unsigned i = 0; i < 10u; i++) {
        expand_tick(&c->expand, c->out.outexp, c->out.sysexp, ++c->now);
        if (c->expand.ok && c->expand.set_up && c->expand.out_sent == c->out.outexp && c->expand.sys_sent == c->out.sysexp)
            return true;
    }
    return false;
}

bool ctl_off_poll(ctl_t *c, bool can)
{
    keep_t *k = &c->pwr.k;
    const keep_t before = *k;
    meas_raw_t r = {0};
    hw_pins_t pins;
    bool good = false, start;

    for (unsigned i = 0; i < 4u && !good; i++) { /* the first reads only start the converters */
        hw_adc_mux(0);
        good = hw_adc_read(&r) && i >= 2u;
    }
    if (good) {
        meas_update(&c->meas, &r, 0, false);
        good = c->meas.ok;
    }
    hw_pins_read(&pins);
    if (good)
        start = pwr_off_check(k, &c->cfg.pwr, pins.pwr_en, c->meas.v_bat, c->meas.v_ign);
    else
        start = pins.pwr_en; /* cannot measure: the full program finds out what is wrong. It does not switch on without the converters */
    if (can && !start)
        k->go = GO_BUS;
    if (memcmp(&before, k, sizeof before) != 0)
        keep_save(c->store, k);
    return start || can;
}
