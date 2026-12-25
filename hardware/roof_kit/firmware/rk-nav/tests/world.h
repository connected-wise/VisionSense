/* SPDX-License-Identifier: Apache-2.0 */
/* A simulated RK-NAV around nav.c: crystal, timer, supply, IMU on SPI, receiver on two UARTs, the link with its real speed, and a main loop
   that can be blocked. Interrupts come at any time, also while the main loop is blocked. */
#ifndef WORLD_H
#define WORLD_H
#include "flash_model.h"
#include "nav.h"
#include "receiver.h"
#include "sim.h"

#define LINK_TX_RING 4096u /* as in rk_uart1.c */
#define COM1_RING 8192u    /* as in hw_uart.c */
#define COM2_RING 8192u
#define UART_BYTES_PER_MS 92.16
#define SAMPLES 4096u
#define NONE (-1e18) /* ns, no edge is planned */

typedef struct {
    double due, t;
    unsigned source;
} pending_t;

typedef struct {
    unsigned long frames, bytes;
} count_t;

static struct {
    sim_clock_t c;
    double t; /* ns, the present moment */
    nav_hw_t hw;
    nav_t nav;
    rk_store_t store;
    rk_params_t params;
    uint32_t values[RKP_NAV_PARAM_COUNT];
    rk_evlog_t events;
    bootlog_t boot;
    uint8_t restarted;
    /* supply */
    bool supply, rail_broken, outputs;
    double supply_at;
    unsigned long driven_without_supply;
    /* timer */
    pulse_order_t order[NAV_CHANNELS];
    bool level[NAV_CHANNELS], pps_level, pps_capture, pps_sel, cable;
    double rise[NAV_CHANNELS], cable_rise, cable_min, cable_max;
    double trigger_error;
    unsigned long trigger_edges;
    double edge_time[256]; /* true time of the trigger edge with this frame number */
    /* IMU */
    uint8_t reg[128];
    bool imu_edges, imu_dead, imu_stuck, imu_shock, burst_on;
    double next_sample, sample_period, burst_end;
    uint8_t burst[14];
    uint32_t sample;
    double sample_time[SAMPLES];
    bool spi_dead;
    uint8_t who;
    unsigned long bursts;
    /* receiver */
    rcv_t rcv;
    double pps_rise, pps_fall, block_at;
    int64_t pps_second;
    bool pps_dead, pps_from_receiver;
    double pps_late;     /* ns, constant part of xPPSOffset */
    double pps_shift;    /* ns, the pulse comes this much too late, and the receiver does not know it */
    double noise_per_s;  /* extra edges on the PPS line */
    bool storm_armed, storm_fired; /* more edges than allowed, all of them between poll_time and poll_health of the same pass */
    bool time_polled;              /* poll_time has asked for the levels in this pass */
    pending_t pending[64];
    unsigned pending_count;
    double epoch_at;
    uint8_t rx[2][COM2_RING];
    size_t rx_head[2], rx_tail[2];
    unsigned long rx_lost[2];
    double rx_credit[2];
    uint8_t tx[2][2048];
    size_t tx_head[2], tx_tail[2];
    double tx_credit[2];
    /* link */
    uint8_t up[LINK_TX_RING];
    size_t up_head, up_tail;
    double up_credit;
    unsigned long up_refused, up_bytes;
    rkp_rx_t host_rx;
    uint8_t down[4096];
    size_t down_len;
    double down_at;
    uint16_t host_seq;
    count_t count[256];
    /* main loop */
    unsigned block_ms, block_every_ms;
    double host_state_every, host_state_at;
    uint8_t host_state;
    unsigned long ms;
    bool sync_led, fault_led;
} w;

/* What the test wants to see. t is the true time of arrival at the module. */
static void on_frame(const rkp_frame_t *f, double t);

static uint64_t w_tick(void *ctx)
{
    (void)ctx;
    return (uint64_t)sim_ticks_at(&w.c, w.t);
}
static uint32_t w_lock(void *ctx)
{
    (void)ctx;
    return 0;
}
static void w_unlock(void *ctx, uint32_t s)
{
    (void)ctx;
    (void)s;
}
static void w_compare(void *ctx, unsigned ch, pulse_order_t o)
{
    (void)ctx;
    /* Planning and writing takes up to 800 instructions on the chip (tests/test_image.py), taken here as 2000 cycles. An edge that comes
       earlier is lost until the counter has gone round. An order that is in the registers already may be as close as it likes. */
    const bool same = w.order[ch].arm && w.order[ch].tick == o.tick && w.order[ch].level == o.level;
    if (!o.arm)
        CHECK(!w.level[ch]); /* hw_timer.c forces the pin low now. tests/test_image.py looks at the registers */
    if (o.arm && !same)
        CHECK((int64_t)(o.tick - (uint64_t)sim_ticks_at(&w.c, w.t)) > 2000);
    w.order[ch] = o;
}
static void w_pps_capture(void *ctx, bool on)
{
    (void)ctx;
    w.pps_capture = on;
}
static void w_supply(void *ctx, bool on)
{
    (void)ctx;
    w.supply = on;
    w.supply_at = w.t;
}
static bool rail(void) { return w.supply && !w.rail_broken && w.t - w.supply_at > 61e6; }
static void w_outputs(void *ctx, bool on)
{
    (void)ctx;
    w.outputs = on;
}
static bool w_power_good(void *ctx)
{
    (void)ctx;
    return rail();
}
static void w_pps_levels(void *ctx, bool *gnss, bool *own)
{
    (void)ctx;
    w.time_polled = true;
    *gnss = w.pps_level;
    *own = w.level[NAV_OWN_PPS];
}
static void cable(void)
{
    const bool level = w.pps_sel ? w.level[NAV_OWN_PPS] : w.pps_level;
    if (level && !w.cable) {
        const double gap = (w.t - w.cable_rise) * 1e-9;
        if (w.cable_rise > 0) {
            w.cable_min = fmin(w.cable_min, gap);
            w.cable_max = fmax(w.cable_max, gap);
        }
        w.cable_rise = w.t;
    }
    w.cable = level;
}
static void w_pps_select(void *ctx, bool own)
{
    (void)ctx;
    CHECK(!w.pps_level && !w.level[NAV_OWN_PPS]); /* else the cable sees a broken pulse or two edges */
    w.pps_sel = own;
    cable();
}
static void w_leds(void *ctx, bool sync, bool fault)
{
    (void)ctx;
    w.sync_led = sync;
    w.fault_led = fault;
}
static bool w_link_send(void *ctx, const uint8_t *d, size_t len)
{
    (void)ctx;
    if (w.storm_armed && w.time_polled && (int32_t)(w.nav.now - w.nav.next_fault) >= 0 && w.nav.now % 1000u < 100u) {
        w.storm_armed = false;
        w.storm_fired = true;
        for (unsigned i = 0; i < 25u; i++)
            nav_isr_pps(&w.nav, w_tick(NULL));
    }
    if (w.up_head - w.up_tail + len > LINK_TX_RING) {
        w.up_refused++;
        return false;
    }
    for (size_t i = 0; i < len; i++)
        w.up[w.up_head++ % LINK_TX_RING] = d[i];
    return true;
}
static uint64_t w_uptime(void *ctx) /* SysTick: 1 us steps are enough here */
{
    (void)ctx;
    return tb_uptime_ns(w_tick(NULL)) + 777u; /* another zero than the timer */
}
static bool w_gnss_send(void *ctx, unsigned port, const uint8_t *d, size_t len)
{
    (void)ctx;
    if (!w.outputs || !rail())
        w.driven_without_supply++;
    if (w.tx_head[port] - w.tx_tail[port] + len > sizeof w.tx[port])
        return false;
    for (size_t i = 0; i < len; i++)
        w.tx[port][w.tx_head[port]++ % sizeof w.tx[port]] = d[i];
    return true;
}
static void w_gnss_baud(void *ctx, unsigned port, uint32_t baud)
{
    (void)ctx;
    w.rcv.host_baud[port] = baud;
}
static void w_gnss_reset(void *ctx, bool low)
{
    (void)ctx;
    if (w.rcv.reset_pin && !low)
        rcv_boot(&w.rcv, w.t);
    w.rcv.reset_pin = low;
}
static size_t w_gnss_read(void *ctx, unsigned port, uint8_t *d, size_t cap)
{
    size_t n = 0;
    (void)ctx;
    while (n < cap && w.rx_tail[port] != w.rx_head[port])
        d[n++] = w.rx[port][w.rx_tail[port]++ % sizeof w.rx[port]];
    return n;
}
static void w_restart(void *ctx, uint8_t mode)
{
    (void)ctx;
    w.restarted = mode;
    w.nav.reset_at = 0;
}
static void w_load(void *ctx, uint8_t *cpu, uint16_t *stack)
{
    (void)ctx;
    *cpu = 12;
    *stack = 4321;
}

/* ------------------------------------------------------------------ IMU */
static bool w_transfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len)
{
    (void)ctx;
    CHECK(len == 2u && !w.burst_on);
    if (!w.outputs || !rail())
        w.driven_without_supply++;
    memset(rx, 0xff, len);
    if (w.spi_dead)
        return true; /* the line reads high */
    const uint8_t a = tx[0] & 0x7fu;
    if ((tx[0] & 0x80u) != 0u) {
        rx[1] = a == 0x75u ? w.who : w.reg[a];
        return true;
    }
    w.reg[a] = tx[1];
    if (a == 0x11u && (tx[1] & 1u) != 0u) {
        memset(w.reg, 0, sizeof w.reg);
        w.reg[0x64] = 0x10;
        w.reg[0x2d] = 0x10;
        w.next_sample = -1;
    }
    if (a == 0x4eu && tx[1] == 0x0fu) {
        static const double period[] = {[7] = 5e6, [8] = 10e6, [9] = 20e6};
        CHECK((w.reg[0x4f] & 15u) >= 7u && (w.reg[0x4f] & 15u) <= 9u && w.reg[0x4f] >> 5 == 2u && w.reg[0x50] >> 5 == 1u);
        CHECK(w.reg[0x14] == 3u && w.reg[0x65] == 8u && w.reg[0x64] == 0u);
        w.sample_period = period[w.reg[0x4f] & 15u] * 1.004; /* the sensor has its own clock, a few parts in thousand away */
        w.next_sample = w.t + 30e6;
    }
    return true;
}
static bool w_burst(void *ctx, uint8_t reg)
{
    (void)ctx;
    if (w.burst_on)
        return false;
    CHECK(reg == (0x1du | 0x80u));
    w.burst_on = true;
    w.bursts++;
    w.burst_end = w.t + 13000.0; /* 15 bytes with 10 MHz and the interrupt */
    const int16_t v[7] = {(int16_t)((41.0 - 25.0) * 132.48), (int16_t)below(9), (int16_t)(-3 + (int)below(7)), 4096, (int16_t)(w.sample % SAMPLES), -1000, w.imu_shock ? INT16_MIN : 2000};
    for (unsigned i = 0; i < 7u && !w.imu_stuck; i++) {
        w.burst[2u * i] = (uint8_t)((uint16_t)v[i] >> 8);
        w.burst[2u * i + 1u] = (uint8_t)v[i];
    }
    return true;
}
static void w_edges(void *ctx, bool on)
{
    (void)ctx;
    w.imu_edges = on;
}

/* ------------------------------------------------------------------ the module */
static void host_send(uint8_t type, const uint8_t *payload, size_t len)
{
    rkp_frame_t f = {.type = type, .len = (uint8_t)len, .seq = w.host_seq++, .time_ns = 0};
    memcpy(f.payload, payload, len);
    const int n = rkp_frame_encode(&f, &w.down[w.down_len], sizeof w.down - w.down_len);
    CHECK(n > 0);
    w.down_len += (size_t)n;
    w.down_at = w.t;
}
#define HOST_SEND(NAME, name, ...) \
    do { \
        const rkp_##name##_t m_ = __VA_ARGS__; \
        uint8_t p_[RKP_PAYLOAD_MAX]; \
        const int n_ = rkp_##name##_encode(&m_, p_, sizeof p_); \
        CHECK(n_ >= 0); \
        host_send(RKP_ID_##NAME, p_, (size_t)n_); \
    } while (0)

static void event_at(double t, unsigned source)
{
    CHECK(w.pending_count < 64u);
    w.pending[w.pending_count++] = (pending_t){.due = t + 3e6 + uniform() * 9e6, .t = t, .source = source};
}

/* ------------------------------------------------------------------ one ms */
static void receiver_ms(double t0, double t1)
{
    const int64_t s = (int64_t)floor((t0 + 5e5) * 1e-9 + 0.5);
    const bool runs = rcv_runs(&w.rcv, t0);

    if (w.pps_second < s && (double)s * 1e9 - t0 < 1.5e6) { /* the pulse can come 100 us early */
        w.pps_second = s;
        if (runs && w.rcv.current.pps && !w.pps_dead && (w.rcv.fix || w.rcv.sync_age < 60u)) {
            w.rcv.offset_ns = w.pps_late + (uniform() * 2.0 - 1.0) * 5.0;
            w.rcv.sync_age = w.rcv.fix ? 0u : (uint8_t)(w.rcv.sync_age + 1u);
            w.pps_rise = fmax((double)s * 1e9 + w.rcv.offset_ns + w.pps_shift + gauss() * 10.0, t0);
            w.pps_fall = w.pps_rise + 1e8;
        }
        w.block_at = (double)s * 1e9 + 4e6 + uniform() * 4e6;
    }
    if (w.block_at >= 0 && w.block_at < t1) {
        w.block_at = -1;
        if (runs)
            rcv_second(&w.rcv, (double)w.pps_second * 1e9);
    }
    if (w.epoch_at < t1) {
        if (runs)
            rcv_epoch(&w.rcv, w.epoch_at - 12e6);
        w.epoch_at += 5e7;
    }
    for (unsigned i = 0; i < w.pending_count;) {
        if (w.pending[i].due < t1) {
            if (runs)
                rcv_event(&w.rcv, w.pending[i].source, w.pending[i].t);
            w.pending[i] = w.pending[--w.pending_count];
        } else {
            i++;
        }
    }
    for (unsigned p = 0; p < 2u; p++) { /* bytes on both UARTs */
        const uint32_t ring = p == 0u ? COM1_RING : COM2_RING;
        w.rx_credit[p] = fmin(w.rx_credit[p], 1.0) + w.rcv.host_baud[p] / 1e4;
        while (w.rx_credit[p] >= 1.0 && w.rcv.port[p].tail != w.rcv.port[p].head) {
            uint8_t b = w.rcv.port[p].data[w.rcv.port[p].tail++ % RCV_QUEUE];
            w.rx_credit[p] -= 1.0;
            if (w.rcv.host_baud[p] != w.rcv.current.baud[p])
                b = (uint8_t)below(256);
            if (w.rx_head[p] - w.rx_tail[p] >= ring)
                w.rx_lost[p]++;
            else
                w.rx[p][w.rx_head[p]++ % sizeof w.rx[p]] = b;
        }
        w.tx_credit[p] = fmin(w.tx_credit[p], 1.0) + w.rcv.host_baud[p] / 1e4;
        while (w.tx_credit[p] >= 1.0 && w.tx_head[p] != w.tx_tail[p]) {
            w.tx_credit[p] -= 1.0;
            rcv_byte(&w.rcv, p, w.tx[p][w.tx_tail[p]++ % sizeof w.tx[p]], t0);
        }
    }
}

static void interrupts_ms(double t0, double t1)
{
    double noise = w.noise_per_s > 0 && uniform() < w.noise_per_s * 1e-3 ? t0 + uniform() * SIM_MS : t1;

    for (;;) {
        double t = t1;
        int what = -1;
        const double at[8] = {w.pps_rise,
                              w.pps_fall,
                              w.order[0].arm ? sim_time_of(&w.c, (double)w.order[0].tick) : t1,
                              w.order[1].arm ? sim_time_of(&w.c, (double)w.order[1].tick) : t1,
                              w.next_sample < 0 || w.imu_dead ? t1 : w.next_sample,
                              w.burst_on ? w.burst_end : t1,
                              /* open PPS pins of a receiver that starts */
                              w.pps_capture && w.rcv.power && w.rcv.boot_at - t0 > 5e9 ? t0 + uniform() * 1e5 : t1,
                              noise};
        for (int i = 0; i < 8; i++) {
            if (at[i] < t && at[i] >= t0 - 1000.0) {
                t = at[i];
                what = i;
            }
        }
        if (what < 0)
            return;
        w.t = fmax(w.t, t);
        const uint64_t captured = (uint64_t)ceil(sim_ticks_at(&w.c, t));
        const double latency = 300.0 + uniform() * 5000.0;
        switch (what) {
        case 0:
            w.pps_level = true;
            w.pps_rise = NONE;
            cable();
            w.t += latency;
            if (w.pps_capture)
                nav_isr_pps(&w.nav, captured);
            break;
        case 1:
            w.pps_level = false;
            w.pps_fall = NONE;
            cable();
            break;
        case 2:
        case 3: {
            const unsigned ch = (unsigned)what - 2u;
            const bool rise = w.order[ch].level && !w.level[ch];
            w.level[ch] = w.order[ch].level;
            cable();
            if (rise) {
                w.rise[ch] = t;
                event_at(t, ch + 1u);
                if (ch == 0u) {
                    w.edge_time[w.nav.pulse[0].frame % 256u] = t;
                    w.trigger_edges++;
                    if (w.nav.line.state == TB_LOCKED && w.nav.pulse[0].k == 0u)
                        w.trigger_error = fmax(w.trigger_error, fabs(t - round(t * 1e-9) * 1e9));
                }
            }
            w.t += latency;
            w.order[ch].arm = false;
            nav_isr_compare(&w.nav, ch);
            break;
        }
        case 4:
            w.sample++;
            w.sample_time[w.sample % SAMPLES] = t;
            w.next_sample += w.sample_period + gauss() * 2000.0;
            w.t += latency;
            if (w.imu_edges)
                nav_isr_imu(&w.nav, captured, 0);
            break;
        case 5:
            w.burst_on = false;
            imu_burst_done(&w.nav.imu, w.burst, true);
            break;
        default:
            w.t += 200.0;
            if (what == 7)
                noise = t1;
            if (w.pps_capture)
                nav_isr_pps(&w.nav, captured);
            break;
        }
    }
}

static void link_ms(double t1)
{
    w.up_credit = fmin(w.up_credit, 1.0) + UART_BYTES_PER_MS;
    while (w.up_credit >= 1.0 && w.up_tail != w.up_head) {
        static rkp_frame_t f;
        const uint8_t b = w.up[w.up_tail++ % LINK_TX_RING];
        w.up_credit -= 1.0;
        w.up_bytes++;
        const int r = rkp_rx_byte(&w.host_rx, b, &f);
        CHECK(r >= 0);
        if (r == 1) {
            w.count[f.type].frames++;
            w.count[f.type].bytes += (unsigned long)f.len + 18u;
            on_frame(&f, t1);
        }
    }
}

static void run(double seconds)
{
    const unsigned long end = w.ms + (unsigned long)(seconds * 1000.0);
    for (; w.ms < end; w.ms++) {
        const double t0 = (double)w.c.t, t1 = t0 + SIM_MS;
        w.t = fmax(w.t, t0);
        w.rcv.power = rail();
        if (!w.rcv.power)
            w.rcv.boot_at = t0 + 6e9;
        receiver_ms(t0, t1);
        interrupts_ms(t0, t1);
        link_ms(t1);
        sim_step(&w.c);
        w.t = fmax(w.t, t1);
        if (w.host_state_every > 0 && t1 >= w.host_state_at) {
            w.host_state_at = t1 + w.host_state_every;
            HOST_SEND(HOST_STATE, host_state, {.state = w.host_state, .module_type = 1, .module_temperature = 0x7fff, .module_power = 0xffff, .vehicle_speed = 0xffff});
        }
        if (w.block_every_ms != 0u && w.ms % w.block_every_ms < w.block_ms)
            continue;
        if (w.down_len != 0u) {
            const uint64_t rx = w_uptime(NULL) - (uint64_t)(w.t - w.down_at);
            nav_link_rx(&w.nav, w.down, w.down_len, rx, (uint32_t)w.ms);
            w.down_len = 0;
        }
        w.time_polled = false;
        nav_poll(&w.nav, (uint32_t)w.ms);
    }
}

/* Power on. The flash keeps its content. */
static const rk_param_def_t param_defs[] = {RKP_NAV_PARAM_TABLE(RK_PARAM_DEF)};

static void power_on(double offset_ppm, bool receiver_known, uint8_t slot)
{
    const rcv_config_t stored = w.rcv.boot;
    memset(&w, 0, sizeof w);
    w.c = (sim_clock_t){.offset_ppm = offset_ppm, .ppm_per_k = 0.5, .walk_ppb = 0.2};
    sim_start(&w.c, 0);
    rcv_defaults(&w.rcv.boot);
    if (receiver_known)
        w.rcv.boot = stored;
    w.rcv.current = w.rcv.boot;
    w.rcv.current.dual_active = w.rcv.boot.dual;
    w.rcv.fix = true;
    w.rcv.bias_ns = 123456.7;
    w.pps_late = 250;
    w.rcv.meas_satellites = 40;
    w.who = 0x6f;
    w.supply = true;
    w.pps_rise = w.pps_fall = NONE;
    w.block_at = w.next_sample = -1;
    w.pps_second = 0;
    w.epoch_at = 62e6;
    w.cable_min = 1e9;
    w.host_state_every = 1e9;
    w.host_state = RKP_HOST_STATE_READY;
    w.hw = (nav_hw_t){.tick = w_tick, .lock = w_lock, .unlock = w_unlock, .compare = w_compare, .pps_capture = w_pps_capture, .supply = w_supply, .outputs = w_outputs,
                      .power_good = w_power_good, .pps_levels = w_pps_levels, .pps_select = w_pps_select, .leds = w_leds, .link_send = w_link_send,
                      .link_uptime_ns = w_uptime, .gnss_send = w_gnss_send, .gnss_baud = w_gnss_baud, .gnss_reset = w_gnss_reset, .gnss_read = w_gnss_read,
                      .restart = w_restart, .load = w_load, .imu = {.transfer = w_transfer, .burst = w_burst, .edges = w_edges}};
    w.rcv.host_baud[1] = GNSS_BAUD;
    rkp_rx_init(&w.host_rx);
    rk_store_init(&w.store, &fl_flash, 0x08078000u, 0x08078800u);
    (void)rk_params_init(&w.params, param_defs, w.values, RKP_NAV_PARAM_COUNT, &w.store);
    rk_evlog_init(&w.events, &fl_flash, 0x08079000u, 8);
    bootlog_open(&w.boot, &fl_flash, 0x0807d000u);
    const nav_start_t start = {.cause = RKP_RESET_CAUSE_POWER, .slot = slot, .minor = 1};
    nav_init(&w.nav, &w.hw, &start, &w.params, &w.events, slot == RKP_SLOT_NO_LOADER ? NULL : &w.boot, 0);
    nav_measured(&w.nav, 11600, 4150, 5500);
}
#endif
