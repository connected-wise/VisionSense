/* SPDX-License-Identifier: Apache-2.0 */
#include "nav.h"

#include "rk_log.h"
#include "rk_nav_pins.h"

#include <math.h>
#include <string.h>

#define UART RK_LINK_UART
#define RAIL_DEBOUNCE_MS 20u
#define RAIL_LIMIT_MS 1000u /* the soft start takes 61 ms (DESIGN.md) */
#define EVENT_WAIT_MS 25u   /* the stamp of a trigger edge comes later than its message must go out */
#define EVENT_NEAR_NS 1000000
#define PPS_STORM 20u       /* edges in 0.1 s */
#define ACQUIRE_LIMIT_MS 15000u /* pulses come, but never three in a row that fit */
#define IMU_STORM 60u
#define HOST_LIMIT_MS 5000u
#define CONFIRM_MS 30000u /* a new image must work this long */
#define CONFIRM_ANYWAY_MS 120000u
#define RAW_PERIOD_MS 5u /* 240 bytes each: the raw data never takes more than 55 % of the link */

#define BIT(name) RKP_NAV_FAULTS_##name

static const fault_rule_t rules[] = {
    /* bit, severity, delay to set and to clear in 0.1 s */
    {0, RKP_LEVEL_WARN, 10, 50},   /* INPUT_VOLTAGE */
    {1, RKP_LEVEL_ERROR, 2, 10},   /* RAIL_3V3A */
    {2, RKP_LEVEL_ERROR, 300, 10}, /* GNSS_SILENT, the start takes a while */
    {3, RKP_LEVEL_ERROR, 0, 0},    /* GNSS_CONFIG */
    {4, RKP_LEVEL_WARN, 20, 100},  /* GNSS_ERROR */
    {5, RKP_LEVEL_WARN, 50, 20},   /* PPS_MISSING */
    {6, RKP_LEVEL_WARN, 50, 100},  /* PPS_JITTER */
    {7, RKP_LEVEL_WARN, 0, 0},     /* HOLDOVER_EXPIRED */
    {8, RKP_LEVEL_ERROR, 30, 10},  /* IMU_SILENT */
    {9, RKP_LEVEL_WARN, 0, 0},     /* IMU_ID */
    {10, RKP_LEVEL_WARN, 0, 50},   /* IMU_RANGE */
    {11, RKP_LEVEL_WARN, 50, 300}, /* HOT */
    {12, RKP_LEVEL_WARN, 50, 50},  /* TEMP_SENSOR */
    {13, RKP_LEVEL_ERROR, 100, 50},  /* ANTENNA_MAIN */
    {14, RKP_LEVEL_WARN, 300, 50},   /* ANTENNA_HEADING */
    {15, RKP_LEVEL_WARN, 20, 100},   /* INTERFERENCE */
    {16, RKP_LEVEL_WARN, 20, 100},   /* SPOOFING */
    {17, RKP_LEVEL_WARN, 600, 0},    /* HOST_SILENT, the module needs time to start */
    {18, RKP_LEVEL_WARN, 0, 50},     /* TRIGGER_LATE */
    {19, RKP_LEVEL_WARN, 0, 100},    /* PPS_NOISE */
    {24, RKP_LEVEL_WARN, 0, 0},      /* CLOCK */
    {25, RKP_LEVEL_WARN, 0, 0},      /* SETTINGS */
    {26, RKP_LEVEL_WARN, 0, 50},     /* EVENT_LOG */
    {30, RKP_LEVEL_ERROR, 0, 0},     /* FLASH */
};

/* ------------------------------------------------------------------ time */
static uint64_t clock_now(const nav_t *n) { return n->hw->tick(n->hw->ctx); }

uint64_t nav_stamp(const nav_t *n, uint64_t tick, uint8_t *flags)
{
    const tb_line_t *l = &n->line;
    *flags = 0;
    if (!l->tai || (l->state != TB_LOCKED && l->state != TB_HOLDOVER))
        return tb_uptime_ns(tick);
    *flags = l->state == TB_LOCKED ? RKP_FLAG_TIME_LOCKED : RKP_FLAG_TIME_HOLDOVER;
    return tb_tai_ns(l, tick);
}

static void event(nav_t *n, uint16_t code, uint8_t severity, int32_t value) { rk_node_event(&n->node, code, 255, severity, value); }

static void replan(nav_t *n)
{
    for (unsigned c = 0; c < NAV_CHANNELS; c++)
        n->hw->compare(n->hw->ctx, c, pulse_replan(&n->pulse[c], &n->line, clock_now(n)));
}

static void publish(void *ctx, const tb_line_t *line, bool step)
{
    nav_t *n = ctx;
    const uint32_t m = n->hw->lock(n->hw->ctx);
    n->line = *line;
    if (step)
        replan(n);
    n->hw->unlock(n->hw->ctx, m);
}

void nav_isr_pps(nav_t *n, uint64_t tick)
{
    if (++n->pps_edges > PPS_STORM) {
        n->pps_storm = true;
        n->hw->pps_capture(n->hw->ctx, false);
        return;
    }
    tb_capture(&n->time, tick);
}

void nav_isr_imu(nav_t *n, uint64_t tick, uint32_t missed)
{
    if (++n->imu_edges > IMU_STORM) {
        n->hw->imu.edges(n->hw->imu.ctx, false);
        return;
    }
    imu_edge(&n->imu, tick, missed);
}

void nav_isr_compare(nav_t *n, unsigned channel)
{
    n->hw->compare(n->hw->ctx, channel, pulse_next(&n->pulse[channel], &n->line, clock_now(n)));
}

static void send_time_status(nav_t *n)
{
    const timebase_t *t = &n->time;
    uint8_t flags;
    const uint64_t at = nav_stamp(n, n->line.edge, &flags);
    rkp_time_status_t m = {.state = n->line.state,
                           .pps_count = t->pps_count,
                           .pps_error = t->tracking ? t->pps_error_ns : NAN,
                           .oscillator_offset = t->freq_known ? t->freq / 0.17f : NAN,
                           .holdover_s = n->line.state == TB_HOLDOVER ? t->holdover_s : 0u,
                           .phase_error = n->phase_error};
    if (n->mux.own)
        m.flags |= RKP_TIME_FLAGS_OWN_PPS_ON_CABLE;
    if (n->gnss.leap_known) {
        m.flags |= RKP_TIME_FLAGS_LEAP_KNOWN;
        m.tai_minus_utc = n->gnss.tai_minus_utc;
        m.leap_pending = gnss_leap_pending(&n->gnss, n->line.second);
    }
    if (n->phase_at != 0u && n->now - n->phase_at < 2500u)
        m.flags |= RKP_TIME_FLAGS_EVENT_CHECK_VALID;
    uint8_t p[RKP_TIME_STATUS_SIZE];
    if (rkp_time_status_encode(&m, p, sizeof p) > 0)
        (void)rk_node_send_at(&n->node, UART, RKP_ID_TIME_STATUS, p, sizeof p, at, flags);
}

static void poll_time(nav_t *n)
{
    n->time.hold_step = rk_node_host_alive(&n->node, HOST_LIMIT_MS) && n->time.hold_step;
    const uint32_t ev = tb_poll(&n->time, clock_now(n), publish, n);

    if ((ev & TB_EV_REJECTED) != 0u && (n->rejected_event == 0u || n->now - n->rejected_event > 10000u)) {
        n->rejected_event = n->now | 1u;
        event(n, RKP_EVENT_PPS_REJECTED, RKP_LEVEL_WARN, (int32_t)n->time.rejected);
    }
    if ((ev & TB_EV_STEP) != 0u) {
        const int64_t us = n->time.step_ns / 1000;
        event(n, RKP_EVENT_TIME_STEP, RKP_LEVEL_WARN, us > INT32_MAX ? INT32_MAX : us < INT32_MIN ? INT32_MIN : (int32_t)us);
    }
    if ((ev & TB_EV_STATE) != 0u) {
        event(n, RKP_EVENT_TIME_STATE, n->line.state == TB_LOCKED ? RKP_LEVEL_INFO : RKP_LEVEL_WARN, n->line.state);
        if (n->line.state == TB_LOCKED) {
            char s[64];
            const size_t len = rk_format(s, sizeof s, "xPPSOffset comes up to %u ms after the PPS", (unsigned)(n->time.block_delay / TB_MS));
            (void)rk_node_log_sink(&n->node, RK_LOG_INFO, s, len);
        }
    }
    if (n->time.tracking || n->line.state != TB_ACQUIRING)
        n->acquire_since = n->now;
    if ((ev & TB_EV_SECOND) != 0u)
        send_time_status(n);

    bool gnss, own;
    const uint32_t m = n->hw->lock(n->hw->ctx);
    n->hw->pps_levels(n->hw->ctx, &gnss, &own);
    if (mux_poll(&n->mux, &n->line, tb_aligned(&n->time, 100.0f), clock_now(n), gnss, own))
        n->hw->pps_select(n->hw->ctx, n->mux.own);
    n->hw->unlock(n->hw->ctx, m);

    /* While the receiver starts, its PPS pins are open. */
    const bool want = n->rail == RAIL_GOOD && n->gnss.state >= GNSS_PROBE && n->gnss.state != GNSS_STORE && !n->pps_storm;
    if (want != n->pps_on) {
        n->pps_on = want;
        n->hw->pps_capture(n->hw->ctx, want);
    }
}

/* ------------------------------------------------------------------ trigger */
static uint64_t planned(const pulse_edge_t *e) { return (uint64_t)e->second * 1000000000u + e->in_second_ns; }

static void send_trigger(nav_t *n, const pulse_edge_t *e, uint64_t stamp)
{
    rkp_cam_trig_t m = {.frame = e->frame, .event_time = stamp, .width = (uint16_t)e->width_us};
    uint8_t p[RKP_CAM_TRIG_SIZE], flags = 0;
    uint64_t at = tb_uptime_ns(e->tick);

    if (e->tai && (e->state == TB_LOCKED || e->state == TB_HOLDOVER)) {
        at = planned(e);
        flags = e->state == TB_LOCKED ? RKP_FLAG_TIME_LOCKED : RKP_FLAG_TIME_HOLDOVER;
    }
    if (stamp != 0u)
        m.flags |= RKP_TRIG_FLAGS_EVENT_TIME_VALID;
    if (e->state == TB_HOLDOVER)
        m.flags |= RKP_TRIG_FLAGS_HOLDOVER;
    if (e->skipped)
        m.flags |= RKP_TRIG_FLAGS_EDGE_SKIPPED;
    if (n->pulse[NAV_TRIGGER].late != n->late_seen) {
        n->late_seen = n->pulse[NAV_TRIGGER].late;
        n->late_at = n->now | 1u;
        m.flags |= RKP_TRIG_FLAGS_LATE;
    }
    if (rkp_cam_trig_encode(&m, p, sizeof p) > 0)
        (void)rk_node_send_at(&n->node, UART, RKP_ID_CAM_TRIG, p, sizeof p, at, flags);
}

static void send_first_trigger(nav_t *n)
{
    send_trigger(n, &n->waiting[0].edge, n->waiting[0].stamp);
    n->waiting_count--;
    memmove(&n->waiting[0], &n->waiting[1], n->waiting_count * sizeof n->waiting[0]);
}

static void take_edges(nav_t *n)
{
    pulse_edge_t e;
    while (pulse_take(&n->pulse[NAV_TRIGGER], &e)) {
        if (n->waiting_count == NAV_WAITING)
            send_first_trigger(n);
        n->waiting[n->waiting_count].edge = e;
        n->waiting[n->waiting_count].stamp = 0;
        n->waiting[n->waiting_count].at = n->now;
        n->waiting_count++;
    }
    while (pulse_take(&n->pulse[NAV_OWN_PPS], &e)) {
        n->own_edge = e;
        n->own_edge_valid = e.tai;
    }
}

static void send_triggers(nav_t *n)
{
    while (n->waiting_count != 0u) {
        const pulse_edge_t *e = &n->waiting[0].edge;
        const bool can_match = e->tai && n->gnss.state == GNSS_RUN;
        if (n->waiting[0].stamp == 0u && can_match && n->now - n->waiting[0].at < EVENT_WAIT_MS)
            break;
        send_first_trigger(n);
    }
}

static void set_trigger(nav_t *n, bool on, uint32_t rate, uint32_t width_us, int32_t phase_ns)
{
    const uint32_t m = n->hw->lock(n->hw->ctx);
    pulse_t *p = &n->pulse[NAV_TRIGGER];
    if (on && rate != 0u && !p->set.on)
        p->frame = 0; /* the frame number counts from the start of the trigger */
    p->set = (pulse_set_t){.on = on && rate != 0u, .rate = (uint8_t)rate, .width_us = width_us, .phase_ns = phase_ns};
    n->hw->compare(n->hw->ctx, NAV_TRIGGER, pulse_replan(p, &n->line, clock_now(n)));
    n->hw->unlock(n->hw->ctx, m);
}

/* ------------------------------------------------------------------ receiver */
static bool g_send(void *ctx, unsigned port, const uint8_t *d, size_t len)
{
    const nav_hw_t *h = ((nav_t *)ctx)->hw;
    return h->gnss_send(h->ctx, port, d, len);
}
static void g_baud(void *ctx, unsigned port, uint32_t baud)
{
    const nav_hw_t *h = ((nav_t *)ctx)->hw;
    h->gnss_baud(h->ctx, port, baud);
}
static void g_reset(void *ctx, bool low)
{
    const nav_hw_t *h = ((nav_t *)ctx)->hw;
    h->gnss_reset(h->ctx, low);
}

static void g_pps(void *ctx, uint32_t second, float offset_ns, uint8_t sync_age, bool usable)
{
    nav_t *n = ctx;
    const tb_info_t i = {.tai_second = second == 0u ? 0u : second + (uint32_t)n->label_offset, .offset_ns = offset_ns, .sync_age = sync_age, .usable = usable};
    n->pps_seen = n->now | 1u;
    tb_info(&n->time, &i, clock_now(n));
}

static void g_event(void *ctx, uint8_t source, uint64_t tai_ns)
{
    nav_t *n = ctx;

    if (source == 1u) {
        for (unsigned i = 0; i < n->waiting_count; i++) {
            const int64_t d = (int64_t)(tai_ns - planned(&n->waiting[i].edge));
            if (n->waiting[i].edge.tai && d > -EVENT_NEAR_NS && d < EVENT_NEAR_NS)
                n->waiting[i].stamp = tai_ns;
        }
        return;
    }
    if (source != 2u || !n->own_edge_valid)
        return;
    const int64_t d = (int64_t)(tai_ns - planned(&n->own_edge));
    const int64_t s = (d >= 0 ? d + 500000000 : d - 500000000) / 1000000000, rest = d - s * 1000000000;
    if (rest <= -EVENT_NEAR_NS || rest >= EVENT_NEAR_NS || s > 30 || s < -30) /* not from this pulse */
        return;
    n->phase_error = (int32_t)rest;
    n->phase_at = n->now | 1u;
    /* The event has the full time of the receiver, so it also finds a second that has the wrong number. Two votes, then it is corrected. */
    n->phase_votes = s != 0 && s == n->phase_seconds ? (int8_t)(n->phase_votes + 1) : 0;
    n->phase_seconds = (int32_t)s;
    if (n->phase_votes >= 1 && !n->time.hold_step) {
        n->phase_votes = 0;
        n->phase_seconds = 0;
        n->own_edge_valid = false;
        n->label_offset += (int32_t)s;
        tb_relabel(&n->time, (int32_t)s);
        publish(n, &n->time.line, true);
        event(n, RKP_EVENT_TIME_STEP, RKP_LEVEL_ERROR, (int32_t)s * 1000000);
    }
}

static void g_pvt(void *ctx, const rkp_gnss_pvt_t *pvt, uint64_t tai_ns, bool has_time, uint32_t latency_us)
{
    nav_t *n = ctx;
    rkp_gnss_pvt_t m = *pvt;
    uint8_t p[RKP_GNSS_PVT_SIZE], flags;
    const uint64_t now = nav_stamp(n, clock_now(n), &flags);
    const int64_t age_ms = flags != 0u && has_time ? (int64_t)(now - tai_ns) / 1000000 : (int64_t)(latency_us / 1000u);

    m.latency = age_ms < 0 || age_ms > 65534 ? 0xffffu : (uint16_t)age_ms;
    if (rkp_gnss_pvt_encode(&m, p, sizeof p) > 0)
        (void)rk_node_send_at(&n->node, UART, RKP_ID_GNSS_PVT, p, sizeof p, has_time ? tai_ns : now, has_time ? RKP_FLAG_TIME_LOCKED : flags);
}

static void g_heading(void *ctx, const rkp_gnss_heading_t *m, uint64_t tai_ns, bool has_time)
{
    nav_t *n = ctx;
    uint8_t p[RKP_GNSS_HEADING_SIZE], flags;
    const uint64_t now = nav_stamp(n, clock_now(n), &flags);

    if (rkp_gnss_heading_encode(m, p, sizeof p) > 0)
        (void)rk_node_send_at(&n->node, UART, RKP_ID_GNSS_HEADING, p, sizeof p, has_time ? tai_ns : now, has_time ? RKP_FLAG_TIME_LOCKED : flags);
}

static void g_text(void *ctx, bool warn, const char *text, size_t len)
{
    nav_t *n = ctx;
    (void)rk_node_log_sink(&n->node, warn ? RK_LOG_WARN : RK_LOG_INFO, text, len);
}

static void poll_gnss(nav_t *n)
{
    uint8_t buf[512];
    size_t got;

    while ((got = n->hw->gnss_read(n->hw->ctx, 0, buf, sizeof buf)) != 0u)
        gnss_rx(&n->gnss, buf, got, n->now);
    gnss_poll(&n->gnss, n->now);
    if (n->gnss.resets != n->gnss_resets_seen) {
        n->gnss_resets_seen = n->gnss.resets;
        event(n, RKP_EVENT_GNSS_RESET, RKP_LEVEL_WARN, n->gnss.resets);
    }

    if (!n->gnss.raw_on) {
        while (n->hw->gnss_read(n->hw->ctx, 1, buf, sizeof buf) != 0u) {
        }
        n->raw_len = 0;
        return;
    }
    n->raw_len += n->hw->gnss_read(n->hw->ctx, 1, &n->raw[n->raw_len], sizeof n->raw - n->raw_len);
    if (n->raw_len != 0u && (n->raw_len == sizeof n->raw || n->now - n->raw_at > 50u) && n->now - n->raw_at >= RAW_PERIOD_MS) {
        rkp_gnss_raw_t m = {.data_len = (uint16_t)n->raw_len};
        memcpy(m.data, n->raw, n->raw_len);
        RK_NODE_SEND(&n->node, UART, GNSS_RAW, gnss_raw, &m);
        n->raw_len = 0;
        n->raw_at = n->now;
    }
}

/* ------------------------------------------------------------------ IMU */
static void poll_imu(nav_t *n)
{
    imu_sample_t s;

    imu_poll(&n->imu, n->now);
    while (imu_take(&n->imu, &s, n->now)) {
        rkp_imu_t m = {.temperature = s.temperature, .sample = s.sample};
        uint8_t p[RKP_IMU_SIZE], flags;
        const uint64_t at = nav_stamp(n, s.tick, &flags);
        memcpy(m.gyro, s.gyro, sizeof m.gyro);
        memcpy(m.accel, s.accel, sizeof m.accel);
        m.status = (uint16_t)((s.lost ? RKP_IMU_STATUS_SAMPLE_LOST : 0u) | (s.range_accel ? RKP_IMU_STATUS_RANGE_ACCEL : 0u) |
                              (s.range_gyro ? RKP_IMU_STATUS_RANGE_GYRO : 0u) | (s.bias ? RKP_IMU_STATUS_BIAS_APPLIED : 0u));
        if (s.range_accel || s.range_gyro)
            n->imu_range_at = n->now | 1u;
        if (rkp_imu_encode(&m, p, sizeof p) > 0)
            (void)rk_node_send_at(&n->node, UART, RKP_ID_IMU, p, sizeof p, at, flags);
    }
}

/* ------------------------------------------------------------------ supply */
static void rail_off(nav_t *n)
{
    n->hw->outputs(n->hw->ctx, false);
    n->hw->pps_capture(n->hw->ctx, false);
    n->pps_on = false;
    gnss_power(&n->gnss, false, n->now);
    imu_power(&n->imu, false, n->now);
}

static void poll_rail(nav_t *n)
{
    const bool good = n->hw->power_good(n->hw->ctx);

    switch (n->rail) {
    case RAIL_WAIT:
        if (!good)
            n->rail_good_since = n->now;
        if (good && n->now - n->rail_good_since >= RAIL_DEBOUNCE_MS) {
            n->rail = RAIL_GOOD;
            n->hw->outputs(n->hw->ctx, true);
            gnss_power(&n->gnss, true, n->now);
            imu_power(&n->imu, true, n->now);
        } else if (!good && n->now - n->rail_since > RAIL_LIMIT_MS) {
            n->hw->supply(n->hw->ctx, false);
            n->rail = RAIL_OFF;
            n->rail_since = n->now;
        }
        break;
    case RAIL_GOOD:
        if (good)
            break;
        /* The receiver has no supply now, so nothing may drive its inputs. */
        rail_off(n);
        n->rail_drops++;
        n->rail = RAIL_WAIT;
        n->rail_since = n->rail_good_since = n->now;
        break;
    case RAIL_OFF:
        if (n->now - n->rail_since > RAIL_LIMIT_MS) {
            n->hw->supply(n->hw->ctx, true);
            n->rail = RAIL_WAIT;
            n->rail_since = n->rail_good_since = n->now;
        }
        break;
    }
}

/* ------------------------------------------------------------------ health */
void nav_measured(nav_t *n, uint16_t input_mv, int16_t board, int16_t chip)
{
    n->input_mv = input_mv;
    n->temp_sensor_lost = board == HEALTH_UNKNOWN;
    n->board_temperature = board;
    n->chip_temperature = chip;
}

static uint32_t find_causes(nav_t *n)
{
    const gnss_t *g = &n->gnss;
    const bool rail = n->rail == RAIL_GOOD, run = rail && g->state == GNSS_RUN, status = run && g->status_at != 0u && n->now - g->status_at < 5000u;
    uint32_t c = n->start_faults;

    if (n->input_mv < INPUT_LOW_MV || n->input_mv > INPUT_HIGH_MV)
        c |= BIT(INPUT_VOLTAGE);
    if (!rail)
        c |= BIT(RAIL_3V3A);
    if (rail && gnss_silent(g, 3000))
        c |= BIT(GNSS_SILENT);
    if (g->failed)
        c |= BIT(GNSS_CONFIG);
    if (status && (g->rx_error & (UINT32_C(1) << 3 | UINT32_C(1) << 4 | UINT32_C(1) << 6 | UINT32_C(1) << 9 | UINT32_C(1) << 10)) != 0u) /* software, watchdog, congestion, load, configuration */
        c |= BIT(GNSS_ERROR);
    if (run && g->fine_time && (n->time.tracking ? n->time.missed != 0u : n->line.state != TB_ACQUIRING || n->now - n->acquire_since > ACQUIRE_LIMIT_MS))
        c |= BIT(PPS_MISSING);
    if (n->time.crystal_bad || (n->time.tracking && n->time.jitter > 17.0f * 17.0f)) /* 100 ns, the normal value is 20 ns */
        c |= BIT(PPS_JITTER);
    if (n->time.expired)
        c |= BIT(HOLDOVER_EXPIRED);
    if (rail && !imu_running(&n->imu))
        c |= BIT(IMU_SILENT);
    if (n->imu.who_wrong)
        c |= BIT(IMU_ID);
    if (n->imu_range_at != 0u && n->now - n->imu_range_at < 1000u)
        c |= BIT(IMU_RANGE);
    if ((n->board_temperature != HEALTH_UNKNOWN && n->board_temperature > BOARD_HOT) || (n->chip_temperature != HEALTH_UNKNOWN && n->chip_temperature > CHIP_HOT))
        c |= BIT(HOT);
    if (n->temp_sensor_lost)
        c |= BIT(TEMP_SENSOR);
    /* Bit 5 of RxError: too much current. Bit 1 of RxState: an antenna draws current. */
    if (status && ((g->rx_error & UINT32_C(1) << 5) != 0u || (g->rx_state & UINT32_C(1) << 1) == 0u))
        c |= BIT(ANTENNA_MAIN);
    if (status && g->cn0[0] != 0xffu && g->cn0[0] >= 30u && g->cn0[1] == 0xffu) /* the main antenna sees the sky, the other one nothing */
        c |= BIT(ANTENNA_HEADING);
    if (run && (g->rf_flags & 1u) != 0u)
        c |= BIT(INTERFERENCE);
    if (run && (g->rf_flags & 2u) != 0u)
        c |= BIT(SPOOFING);
    if (!rk_node_host_alive(&n->node, HOST_LIMIT_MS))
        c |= BIT(HOST_SILENT);
    if (n->late_at != 0u && n->now - n->late_at < 1000u)
        c |= BIT(TRIGGER_LATE);
    if (n->pps_noise)
        c |= BIT(PPS_NOISE);
    if (n->events->lost != 0u)
        c |= BIT(EVENT_LOG);
    return c;
}

static void fault_changed(void *ctx, uint8_t bit, uint8_t severity, bool on)
{
    event(ctx, (uint16_t)((on ? RKP_EVENT_FAULT_SET : RKP_EVENT_FAULT_CLEARED) + bit), on ? severity : RKP_LEVEL_INFO, 0);
}

static uint16_t status_bits(const nav_t *n)
{
    return (uint16_t)((n->rail == RAIL_GOOD ? RKP_NAV_STATUS_RAIL_3V3A_GOOD : 0u) | (n->gnss.state == GNSS_RUN && !n->gnss.failed ? RKP_NAV_STATUS_GNSS_CONFIGURED : 0u) |
                      (imu_running(&n->imu) ? RKP_NAV_STATUS_IMU_RUNNING : 0u) | (n->pulse[NAV_TRIGGER].set.on ? RKP_NAV_STATUS_TRIGGER_ON : 0u) |
                      (n->corrections_at != 0u && n->now - n->corrections_at < 10000u ? RKP_NAV_STATUS_CORRECTIONS_FLOWING : 0u) |
                      (n->gnss.raw_on ? RKP_NAV_STATUS_RAW_ON : 0u) | (rk_node_service(&n->node, UART) ? RKP_NAV_STATUS_SERVICE_MODE : 0u));
}

static uint16_t u16_of(uint32_t v) { return v > 0xffffu ? 0xffffu : (uint16_t)v; }

static void send_health(nav_t *n)
{
    const gnss_t *g = &n->gnss;
    const rkp_nav_health_t m = {.input = n->input_mv,
                                .board_temperature = n->board_temperature,
                                .imu_temperature = n->imu.temperature,
                                .chip_temperature = n->chip_temperature,
                                .cn0_main = g->cn0[0],
                                .cn0_heading = g->cn0[1],
                                .rf_flags = g->rf_flags,
                                .status = status_bits(n),
                                .gnss_crc_errors = g->sbf.crc_errors,
                                .pps_rejected = u16_of(n->time.rejected),
                                .gnss_resets = g->resets,
                                .receiver_cpu = g->cpu,
                                .receiver_error = (uint8_t)(g->rx_error >> 3), /* bits 3 to 10 of RxError */
                                .receiver_temperature = g->temperature};
    RK_NODE_SEND(&n->node, UART, NAV_HEALTH, nav_health, &m);
}

static void poll_health(nav_t *n)
{
    if ((int32_t)(n->now - n->next_fault) >= 0) {
        n->next_fault = n->now + 100u;
        n->pps_edges = 0;
        n->imu_edges = 0;
        n->pps_noise = n->pps_storm;
        /* Tries again once per second. The interrupt can come between poll_time and here: poll_time must see it first, else it would never
           switch the capture on again. */
        if (n->pps_storm && !n->pps_on && n->now % 1000u < 100u)
            n->pps_storm = false;
        n->cause = find_causes(n);
        faults_run(&n->faults, n->cause, fault_changed, n);
    }
    if ((int32_t)(n->now - n->next_health) >= 0) {
        n->next_health = n->now + 1000u;
        send_health(n);
    }
    bool error = false;
    for (size_t i = 0; i < sizeof rules / sizeof rules[0]; i++)
        error = error || (rules[i].severity >= RKP_LEVEL_ERROR && (n->faults.active & UINT32_C(1) << rules[i].bit) != 0u);
    n->hw->leds(n->hw->ctx, led_sync(n->line.state, n->now), led_fault(error, n->faults.active != 0u, n->now));
}

/* ------------------------------------------------------------------ link */
static bool c_send(void *ctx, const uint8_t *d, size_t len)
{
    const nav_hw_t *h = ((nav_t *)ctx)->hw;
    return h->link_send(h->ctx, d, len);
}

static uint64_t c_now(void *ctx, uint8_t *flags) { return nav_stamp(ctx, clock_now(ctx), flags); }

static void apply(nav_t *n)
{
    const rk_params_t *p = n->params;
    static const uint16_t gyro[3] = {RKP_PARAM_GYRO_BIAS_X, RKP_PARAM_GYRO_BIAS_Y, RKP_PARAM_GYRO_BIAS_Z};
    static const uint16_t accel[3] = {RKP_PARAM_ACCEL_BIAS_X, RKP_PARAM_ACCEL_BIAS_Y, RKP_PARAM_ACCEL_BIAS_Z};

    imu_set_rate(&n->imu, rk_param_u32(p, RKP_PARAM_IMU_RATE));
    for (unsigned i = 0; i < 3u; i++) {
        n->imu.gyro_bias[i] = rk_param_f32(p, gyro[i]);
        n->imu.accel_bias[i] = rk_param_f32(p, accel[i]);
    }
    n->time.delay_ns = rk_param_i32(p, RKP_PARAM_PPS_DELAY);
    n->time.limit_s = rk_param_u32(p, RKP_PARAM_HOLDOVER_LIMIT);
    gnss_raw(&n->gnss, rk_param_u32(p, RKP_PARAM_RAW_OUTPUT) != 0u);
}

static bool good_rate(uint32_t hz) { return hz == 10u || hz == 15u || hz == 20u || hz == 30u; }

static void trigger_from_params(nav_t *n)
{
    const rk_params_t *p = n->params;
    const uint32_t rate = rk_param_u32(p, RKP_PARAM_TRIGGER_RATE);
    set_trigger(n, good_rate(rate), rate, rk_param_u32(p, RKP_PARAM_TRIGGER_WIDTH), rk_param_i32(p, RKP_PARAM_TRIGGER_PHASE));
}

static void c_param(void *ctx, uint16_t id)
{
    apply(ctx);
    if (id == RKP_PARAM_TRIGGER_RATE || id == RKP_PARAM_TRIGGER_WIDTH || id == RKP_PARAM_TRIGGER_PHASE)
        trigger_from_params(ctx);
}

static void restart_soon(nav_t *n, uint8_t mode)
{
    n->reset_mode = mode;
    n->reset_at = (n->now + 100u) | 1u; /* the ACK goes out first */
}

static uint8_t c_command(void *ctx, unsigned link, const rkp_frame_t *f)
{
    nav_t *n = ctx;

    switch (f->type) {
    case RKP_ID_RTCM: {
        rkp_rtcm_t m;
        if (rkp_rtcm_decode(&m, f->payload, f->len) != RKP_OK || m.data_len == 0u)
            return RK_NO_ACK;
        if (n->rail == RAIL_GOOD && n->hw->gnss_send(n->hw->ctx, 1, m.data, m.data_len))
            n->corrections_at = n->now | 1u;
        else
            n->corrections_lost++;
        return RK_NO_ACK;
    }
    case RKP_ID_HOST_STATE: {
        rkp_host_state_t m;
        if (rkp_host_state_decode(&m, f->payload, f->len) == RKP_OK)
            n->time.hold_step = m.state == RKP_HOST_STATE_RECORDING;
        return RK_NO_ACK;
    }
    case RKP_ID_TRIG_SET: {
        rkp_trig_set_t m;
        if (rkp_trig_set_decode(&m, f->payload, f->len) != RKP_OK || m.enable > 1u || !good_rate(m.rate) || m.width < 100u || m.width > 5000u || m.phase < 0 ||
            m.phase > 100000000)
            return RKP_RESULT_BAD_VALUE;
        set_trigger(n, m.enable != 0u, m.rate, m.width, m.phase);
        return RKP_RESULT_OK;
    }
    case RKP_ID_GNSS_TEXT: {
        rkp_gnss_text_t m;
        if (!rk_node_service(&n->node, link))
            return RKP_RESULT_NOT_ALLOWED;
        if (rkp_gnss_text_decode(&m, f->payload, f->len) != RKP_OK || m.text_len == 0u)
            return RKP_RESULT_BAD_VALUE;
        return gnss_command(&n->gnss, (const uint8_t *)m.text, m.text_len) ? RKP_RESULT_OK : RKP_RESULT_BUSY;
    }
    case RKP_ID_FW_BEGIN:
    case RKP_ID_FW_DATA:
    case RKP_ID_FW_END:
        /* Not while a recording runs, and not before the running image is confirmed: the old one would be lost. */
        if (n->boot == NULL || (f->type == RKP_ID_FW_BEGIN && (n->unconfirmed || n->time.hold_step)))
            return RKP_RESULT_NOT_NOW;
        return update_command(&n->update, f->type, f->payload, f->len, rk_node_service(&n->node, link), n->now);
    case RKP_ID_RESET: {
        rkp_reset_t m;
        if (rkp_reset_decode(&m, f->payload, f->len) != RKP_OK || m.mode < RKP_RESET_MODE_NORMAL || m.mode > RKP_RESET_MODE_FACTORY_PARAMETERS)
            return RKP_RESULT_BAD_VALUE;
        if (m.mode == RKP_RESET_MODE_BOOT_LOADER && n->boot == NULL)
            return RKP_RESULT_NOT_NOW;
        if (m.mode == RKP_RESET_MODE_FACTORY_PARAMETERS) {
            rk_params_defaults(n->params);
            if (rk_params_save(n->params) != RK_PARAM_OK)
                return RKP_RESULT_FAILED;
        }
        restart_soon(n, m.mode);
        return RKP_RESULT_OK;
    }
    default:
        return RKP_RESULT_UNKNOWN;
    }
}

static void send_fw_status(nav_t *n)
{
    rkp_fw_status_t m;
    update_status(&n->update, &m);
    RK_NODE_SEND(&n->node, UART, FW_STATUS, fw_status, &m);
}

static bool c_get(void *ctx, unsigned link, uint8_t type)
{
    nav_t *n = ctx;
    (void)link;
    if (type == RKP_ID_TIME_STATUS)
        send_time_status(n);
    else if (type == RKP_ID_NAV_HEALTH)
        send_health(n);
    else if (type == RKP_ID_FW_STATUS && n->boot != NULL)
        send_fw_status(n);
    else
        return false;
    return true;
}

static void c_heartbeat(void *ctx, rkp_heartbeat_t *h)
{
    const nav_t *n = ctx;
    h->faults = n->faults.active;
    n->hw->load(n->hw->ctx, &h->cpu_load, &h->stack_free);
}

static bool c_service(void *ctx, unsigned link)
{
    (void)ctx;
    (void)link;
    return true;
}

void nav_link_rx(nav_t *n, const uint8_t *data, size_t len, uint64_t rx_uptime_ns, uint32_t now_ms)
{
    uint8_t flags;
    const uint64_t age_ns = n->hw->link_uptime_ns(n->hw->ctx) - rx_uptime_ns;
    n->now = now_ms;
    rk_node_uart_rx(&n->node, data, len, nav_stamp(n, clock_now(n) - age_ns * 17u / 100u, &flags), now_ms);
}

/* ------------------------------------------------------------------ update */
static void poll_update(nav_t *n)
{
    if (n->boot == NULL)
        return;
    update_poll(&n->update, n->now);
    if (n->update.changed) {
        n->update.changed = false;
        if (n->update.state == RKP_FW_STATE_READY || n->update.state == RKP_FW_STATE_FAILED)
            event(n, RKP_EVENT_UPDATE, n->update.state == RKP_FW_STATE_READY ? RKP_LEVEL_INFO : RKP_LEVEL_WARN, n->update.state << 8 | n->update.error);
        send_fw_status(n);
    }
    /* A new image is good when it talks to the module and to its chips. A broken chip must not block every update, so after two minutes the
       module alone is enough. */
    const uint32_t up = n->now - n->start_ms;
    const bool chips = imu_running(&n->imu) && n->gnss.state == GNSS_RUN;
    if (n->unconfirmed && rk_node_host_alive(&n->node, HOST_LIMIT_MS) && (up > CONFIRM_ANYWAY_MS || (up > CONFIRM_MS && chips))) {
        if (bootlog_add(n->boot, BL_CONFIRMED, 0)) {
            n->unconfirmed = false;
            n->node.slot = RKP_SLOT_SLOT_RUN;
            event(n, RKP_EVENT_UPDATE, RKP_LEVEL_INFO, 0);
        }
    }
}

/* ------------------------------------------------------------------ */
void nav_init(nav_t *n, const nav_hw_t *hw, const nav_start_t *start, rk_params_t *params, rk_evlog_t *events, bootlog_t *boot, uint32_t now_ms)
{
    memset(n, 0, sizeof *n);
    n->hw = hw;
    n->params = params;
    n->events = events;
    n->boot = boot;
    n->start_faults = start->faults;
    n->now = n->start_ms = n->rail_since = n->rail_good_since = n->next_fault = now_ms;
    n->next_health = now_ms + 500u;
    n->board_temperature = n->chip_temperature = HEALTH_UNKNOWN;
    n->input_mv = 12000; /* until the first measurement */
    n->unconfirmed = start->slot == RKP_SLOT_SLOT_TRIAL;

    n->node_config = (rk_node_config_t){.ctx = n, .board = RK_BOARD_ID, .hw_rev = RK_HW_REV, .fw_major = start->major, .fw_minor = start->minor, .fw_patch = start->patch,
                                        .build_id = start->build_id, .uart_send = c_send, .now_ns = c_now, .command = c_command, .get = c_get,
                                        .heartbeat = c_heartbeat, .service_allowed = c_service, .param_changed = c_param};
    n->gnss_hw = (gnss_hw_t){.ctx = n, .send = g_send, .baud = g_baud, .reset = g_reset, .pps = g_pps, .event = g_event, .pvt = g_pvt, .heading = g_heading, .text = g_text};
    faults_init(&n->faults, rules, sizeof rules / sizeof rules[0]);
    mux_init(&n->mux);
    tb_init(&n->time, clock_now(n), rk_param_u32(params, RKP_PARAM_HOLDOVER_LIMIT));
    n->line = n->time.line;
    gnss_init(&n->gnss, &n->gnss_hw);
    imu_init(&n->imu, &hw->imu);
    if (boot != NULL)
        update_init(&n->update, boot, 0x08040000u, 224u * 1024u, 0x08008000u, 1);
    rk_node_init(&n->node, &n->node_config, params, events, start->cause, start->slot, start->uid, now_ms);

    hw->pps_select(hw->ctx, false);
    apply(n);
    pulse_init(&n->pulse[NAV_TRIGGER], &(pulse_set_t){0});
    pulse_init(&n->pulse[NAV_OWN_PPS], &(pulse_set_t){.on = true, .rate = 1, .width_us = 100000});
    const uint32_t m = hw->lock(hw->ctx);
    hw->compare(hw->ctx, NAV_OWN_PPS, pulse_next(&n->pulse[NAV_OWN_PPS], &n->line, clock_now(n)));
    hw->unlock(hw->ctx, m);
    trigger_from_params(n);
}

void nav_poll(nav_t *n, uint32_t now_ms)
{
    n->now = now_ms;
    poll_rail(n);
    take_edges(n); /* before the receiver is read, so its stamps find their edges */
    poll_imu(n);
    poll_gnss(n);
    poll_time(n);
    send_triggers(n);
    rk_node_tick(&n->node, now_ms);
    poll_update(n);
    poll_health(n);
    if (n->reset_at != 0u && (int32_t)(now_ms - n->reset_at) >= 0)
        n->hw->restart(n->hw->ctx, n->reset_mode);
}
