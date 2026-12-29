/* SPDX-License-Identifier: Apache-2.0 */
#include "app.h"

#include <string.h>

#include "rk_log.h"

#define ALL (RK_LINK_UART | RK_LINK_CAN)
#define TRIAL_GOOD 30000u   /* a new program is kept after the module has talked to it for this long */
#define TRIAL_LIMIT 120000u /* without the module for this long the board starts again, and after three tries the old program comes back */
#define EVENT_UPDATE_TRIAL 4
#define EVENT_UPDATE_INSTALL 5

static const rk_param_def_t param_defs[] = {RKP_PWR_PARAM_TABLE(RK_PARAM_DEF)};
_Static_assert(sizeof param_defs / sizeof param_defs[0] == RKP_PWR_PARAM_COUNT, "parameter table");

static bool reached(uint32_t now, uint32_t at) { return now - at < 0x80000000u; }

static ctl_config_t read_config(const rk_params_t *p)
{
    /* Monitors in the order of the multiplexers, parameters in the order of the channels. */
    static const uint16_t gain[MEAS_MONITORS] = {RKP_PARAM_GAIN_LIDAR_A, RKP_PARAM_GAIN_LIDAR_B, RKP_PARAM_GAIN_LIDAR_C, RKP_PARAM_GAIN_RADAR_0, RKP_PARAM_GAIN_RADAR_1, RKP_PARAM_GAIN_RADAR_2,
                                                 RKP_PARAM_GAIN_RADAR_3, RKP_PARAM_GAIN_RADAR_4, RKP_PARAM_GAIN_CAMERA_A, RKP_PARAM_GAIN_CAMERA_B, RKP_PARAM_GAIN_FAN_0, RKP_PARAM_GAIN_FAN_1,
                                                 RKP_PARAM_GAIN_CARRIER, RKP_PARAM_GAIN_PHASE_A, RKP_PARAM_GAIN_PHASE_B, RKP_PARAM_GAIN_BATTERY};
    ctl_config_t c;

    c.pwr = (pwr_config_t){.ignition_off_delay = rk_param_u32(p, RKP_PARAM_IGNITION_OFF_DELAY) * 1000u,
                           .battery_stop_delay = rk_param_u32(p, RKP_PARAM_BATTERY_STOP_DELAY) * 1000u,
                           .host_start_limit = rk_param_u32(p, RKP_PARAM_HOST_START_LIMIT) * 1000u,
                           .host_restarts = rk_param_u32(p, RKP_PARAM_HOST_RESTARTS),
                           .shutdown_timeout = rk_param_u32(p, RKP_PARAM_SHUTDOWN_TIMEOUT) * 1000u,
                           .service_hold = rk_param_u32(p, RKP_PARAM_SERVICE_HOLD_LIMIT) * 1000u,
                           .battery_stop = (int32_t)rk_param_u32(p, RKP_PARAM_BATTERY_STOP),
                           .battery_start = (int32_t)rk_param_u32(p, RKP_PARAM_BATTERY_START),
                           .ignition_threshold = (int32_t)rk_param_u32(p, RKP_PARAM_IGNITION_THRESHOLD),
                           .carrier_limit = (int32_t)rk_param_u32(p, RKP_PARAM_CARRIER_CURRENT_LIMIT),
                           .loop_threshold = (int32_t)rk_param_u32(p, RKP_PARAM_STOP_LOOP_THRESHOLD),
                           .channels = rk_param_u32(p, RKP_PARAM_CHANNELS_AT_START)};
    c.host_timeout = rk_param_u32(p, RKP_PARAM_HOST_TIMEOUT) * 1000u;
    c.t_reduce = rk_param_i32(p, RKP_PARAM_TEMPERATURE_REDUCE);
    c.t_off = rk_param_i32(p, RKP_PARAM_TEMPERATURE_OFF);
    c.one_fan[0] = rk_param_u32(p, RKP_PARAM_LIMIT_T4000);
    c.one_fan[1] = rk_param_u32(p, RKP_PARAM_LIMIT_T5000);
    for (size_t i = 0; i < MEAS_MONITORS; i++)
        c.gain[i] = rk_param_f32(p, gain[i]);
    /* The battery must not count as full below the point where it counts as empty. */
    if (c.pwr.battery_start < c.pwr.battery_stop + 200)
        c.pwr.battery_start = c.pwr.battery_stop + 200;
    return c;
}

/* ------------------------------------------------------------------ messages up */
static uint16_t u16(int64_t v) { return v < 0 ? 0u : v > 65535 ? 65535u : (uint16_t)v; }
static int16_t centi(int32_t t) { return t == TEMP_UNKNOWN || t > 32766 ? INT16_MAX : t < -32768 ? INT16_MIN : (int16_t)t; }

static rkp_pwr_state_t get_state(const app_t *a)
{
    const uint32_t m = hw_lock();
    const pwr_t *p = &a->ctl.pwr;
    uint32_t inputs = pwr_inputs(p, &a->ctl.in, &a->ctl.out);
    const rkp_pwr_state_t s = {.state = p->state, .reason = p->k.reason, .faults = p->faults, .faults_latched = p->latched, .timer = pwr_timer(p), .step = p->k.step,
                               .carrier_restarts = p->k.carrier_restarts};
    hw_unlock(m);
    inputs |= a->ctl.cabin ? RKP_POWER_INPUTS_CABIN_UNIT : 0u;
    inputs |= rk_node_service(&a->node, ALL) ? RKP_POWER_INPUTS_SERVICE_MODE : 0u;
    rkp_pwr_state_t r = s;
    r.inputs = (uint16_t)inputs;
    return r;
}

static rkp_pwr_limit_t get_limit(const app_t *a)
{
    const uint32_t m = hw_lock();
    const rkp_pwr_limit_t l = {.request = a->ctl.limits.request, .reason = a->ctl.limits.reason, .module_power = a->ctl.limits.module_power};
    hw_unlock(m);
    return l;
}

static void send_state(app_t *a, unsigned links)
{
    const rkp_pwr_state_t s = get_state(a);
    RK_NODE_SEND(&a->node, links, PWR_STATE, pwr_state, &s);
}

static void send_limit(app_t *a, unsigned links)
{
    const rkp_pwr_limit_t l = get_limit(a);
    RK_NODE_SEND(&a->node, links, PWR_LIMIT, pwr_limit, &l);
}

static void send_rails(app_t *a, unsigned links)
{
    const uint32_t m = hw_lock();
    const meas_t v = a->ctl.meas;
    const uint64_t energy = a->ctl.energy_nj;
    hw_unlock(m);
    const rkp_pwr_rails_t r = {.battery = u16(v.v_bat / 10), .battery_current = u16(v.i[X_IMON_BAT]), .input = u16(v.v_prot / 10), .bus = u16(v.v_bus),
                               .phase_a = u16(v.i[X_IMON_A]), .phase_b = u16(v.i[X_IMON_B]), .camera_bus = u16(v.v_cam), .ignition = u16(v.v_ign / 10),
                               .stop_loop = u16(v.v_loop), .vdda = u16(v.vdda), .energy = (float)(energy / 1000000u) / 3.6e6f};
    RK_NODE_SEND(&a->node, links, PWR_RAILS, pwr_rails, &r);
}

static uint8_t fan_status(const ctl_t *c, unsigned i)
{
    if (c->fans.stopped[i])
        return c->fans.on[i] ? RKP_CHANNEL_STATUS_RETRY : RKP_CHANNEL_STATUS_TRIPPED;
    return ((uint32_t)c->out.outexp >> (10u + i) & 1u) != 0u ? RKP_CHANNEL_STATUS_ON : RKP_CHANNEL_STATUS_OFF;
}

static void send_channels(app_t *a, unsigned links)
{
    rkp_pwr_channels_t r;
    const uint32_t m = hw_lock();
    const ctl_t *c = &a->ctl;

    for (uint8_t i = 0; i < PWR_CHANNELS; i++) {
        /* Monitors: channels 0 to 9, both fans, carrier. Channels of the protocol: 0 to 9, carrier, both fans. */
        const size_t monitor = i < PWR_SWITCHES ? i : i == RKP_CHANNEL_CARRIER ? (size_t)X_IMON_CAR : (size_t)(X_IMON_FAN0 + (i - RKP_CHANNEL_FAN_0));
        r.channel[i].current = u16(c->meas.i[monitor]);
        r.channel[i].status = i > RKP_CHANNEL_CARRIER ? fan_status(c, i - RKP_CHANNEL_FAN_0) : pwr_channel_status(&c->pwr, i);
    }
    r.standby_5v = c->pwr.vst_off ? RKP_CHANNEL_STATUS_RETRY : (c->out.sysexp & RK_SYSEXP_VST_EN) != 0u ? RKP_CHANNEL_STATUS_ON : RKP_CHANNEL_STATUS_OFF;
    hw_unlock(m);
    RK_NODE_SEND(&a->node, links, PWR_CHANNELS, pwr_channels, &r);
}

static void send_thermal(app_t *a, unsigned links)
{
    const uint32_t m = hw_lock();
    const ctl_t *c = &a->ctl;
    const bool power = pwr_bus_on(&c->pwr);
    uint32_t f = 0;

    f |= power && c->meas.t_a == TEMP_UNKNOWN ? RKP_THERMAL_FLAGS_SENSOR_A_BAD : 0u;
    f |= power && c->meas.t_b == TEMP_UNKNOWN ? RKP_THERMAL_FLAGS_SENSOR_B_BAD : 0u;
    f |= power && c->meas.t_fe == TEMP_UNKNOWN ? RKP_THERMAL_FLAGS_SENSOR_FE_BAD : 0u;
    f |= c->fans.stopped[0] ? RKP_THERMAL_FLAGS_FAN_0_STOPPED : 0u;
    f |= c->fans.stopped[1] ? RKP_THERMAL_FLAGS_FAN_1_STOPPED : 0u;
    f |= c->fans.full ? RKP_THERMAL_FLAGS_FANS_FULL : 0u;
    f |= c->fans.host_temp ? RKP_THERMAL_FLAGS_HOST_TEMPERATURE_USED : 0u;
    const rkp_pwr_thermal_t t = {.phase_a = centi(c->meas.t_a), .phase_b = centi(c->meas.t_b), .front_end = centi(c->meas.t_fe), .chip = centi(c->meas.t_chip),
                                 .fan_speed = {c->rpm[0], c->rpm[1]}, .fan_duty = {c->fans.duty[0], c->fans.duty[1]}, .flags = (uint16_t)f};
    hw_unlock(m);
    RK_NODE_SEND(&a->node, links, PWR_THERMAL, pwr_thermal, &t);
}

static void send_fw(app_t *a, unsigned links)
{
    const rkp_fw_status_t s = update_status(&a->update);
    RK_NODE_SEND(&a->node, links, FW_STATUS, fw_status, &s);
}

/* ------------------------------------------------------------------ commands */
static uint8_t start_again(app_t *a, app_next_t how)
{
    a->next = how;
    a->restart = true;
    a->restart_at = hw_millis() + 200u; /* the ACK goes out, "motion permitted" goes off */
    a->ctl.update_pending = true;
    return RKP_RESULT_OK;
}

static uint8_t reset(app_t *a, uint8_t mode)
{
    const uint32_t m = hw_lock();
    const bool carrier = pwr_carrier_on(&a->ctl.pwr), held = pwr_held(&a->ctl.pwr);
    const uint8_t step = a->ctl.pwr.k.step;
    hw_unlock(m);

    if (a->restart)
        return RKP_RESULT_BUSY;
    if (held)
        return RKP_RESULT_NOT_NOW; /* somebody writes into the module. The new program can wait until the hold is over */
    if (mode == RKP_RESET_MODE_NORMAL && a->update.state == RKP_FW_STATE_READY) {
        if (step != ST_RUN && step != ST_IDLE && step != ST_LOCKED)
            return RKP_RESULT_NOT_NOW; /* no restart while something switches */
        if (!update_install(&a->update))
            return RKP_RESULT_FAILED;
        rk_node_event(&a->node, RKP_EVENT_UPDATE, 255, RKP_LEVEL_INFO, EVENT_UPDATE_INSTALL);
        while (rk_evlog_flush(&a->log)) {
        }
        return start_again(a, APP_UPDATE);
    }
    if (mode != RKP_RESET_MODE_NORMAL && mode != RKP_RESET_MODE_BOOT_LOADER && mode != RKP_RESET_MODE_FACTORY_PARAMETERS)
        return RKP_RESULT_BAD_VALUE;
    if (carrier)
        return RKP_RESULT_NOT_NOW;
    if (mode == RKP_RESET_MODE_FACTORY_PARAMETERS) {
        rk_params_defaults(&a->params);
        if (rk_params_save(&a->params) != RK_PARAM_OK)
            return RKP_RESULT_FAILED;
    }
    return start_again(a, mode == RKP_RESET_MODE_BOOT_LOADER ? APP_BOOT_LOADER : APP_RESTART);
}

static uint8_t command(void *ctx, unsigned link, const rkp_frame_t *f)
{
    app_t *a = ctx;
    const uint8_t *p = f->payload;
    uint8_t r = RKP_RESULT_BAD_VALUE;

    switch (f->type) {
    case RKP_ID_HOST_STATE: {
        rkp_host_state_t m;
        if (link == RK_LINK_UART && rkp_host_state_decode(&m, p, f->len) == RKP_OK) {
            const uint32_t s = hw_lock();
            ctl_host(&a->ctl, &m);
            hw_unlock(s);
        }
        return RK_NO_ACK;
    }
    case RKP_ID_CHANNEL_SET: {
        rkp_channel_set_t m;
        if (rkp_channel_set_decode(&m, p, f->len) == RKP_OK) {
            const bool service = rk_node_service(&a->node, link);
            const uint32_t s = hw_lock();
            /* In a service hold a sensor goes on only by hand, not because a program on the module wants it. */
            r = pwr_held(&a->ctl.pwr) && !service ? (uint8_t)RKP_RESULT_NOT_ALLOWED : pwr_channel_set(&a->ctl.pwr, m.channel, m.action);
            hw_unlock(s);
        }
        return r;
    }
    case RKP_ID_SHUTDOWN: {
        rkp_shutdown_t m;
        if (rkp_shutdown_decode(&m, p, f->len) == RKP_OK) {
            const uint32_t s = hw_lock();
            r = pwr_shutdown(&a->ctl.pwr, m.action, m.timeout);
            hw_unlock(s);
        }
        return r;
    }
    case RKP_ID_SERVICE_HOLD: {
        rkp_service_hold_t m;
        if (rkp_service_hold_decode(&m, p, f->len) != RKP_OK)
            return r;
        if (!rk_node_service(&a->node, link))
            return RKP_RESULT_NOT_ALLOWED; /* the module needs it as well */
        if (a->restart)
            return RKP_RESULT_BUSY;
        const uint32_t s = hw_lock();
        r = pwr_service_hold(&a->ctl.pwr, m.action, link == RK_LINK_UART);
        hw_unlock(s);
        return r;
    }
    case RKP_ID_FAULT_CLEAR: {
        rkp_fault_clear_t m;
        if (rkp_fault_clear_decode(&m, p, f->len) != RKP_OK)
            return r;
        const uint32_t s = hw_lock();
        pwr_fault_clear(&a->ctl.pwr, m.mask, link == RK_LINK_CAN); /* the node lets it through on the service bus only in service mode */
        hw_unlock(s);
        return RKP_RESULT_OK;
    }
    case RKP_ID_FW_BEGIN: {
        rkp_fw_begin_t m;
        return rkp_fw_begin_decode(&m, p, f->len) == RKP_OK ? update_begin(&a->update, &m, rk_node_service(&a->node, link), hw_millis()) : r;
    }
    case RKP_ID_FW_DATA: {
        rkp_fw_data_t m;
        return rkp_fw_data_decode(&m, p, f->len) == RKP_OK ? update_data(&a->update, &m, hw_millis()) : r;
    }
    case RKP_ID_FW_END: {
        rkp_fw_end_t m;
        return rkp_fw_end_decode(&m, p, f->len) == RKP_OK ? update_end(&a->update, &m, hw_millis()) : r;
    }
    case RKP_ID_RESET: {
        rkp_reset_t m;
        return rkp_reset_decode(&m, p, f->len) == RKP_OK ? reset(a, m.mode) : r;
    }
    default:
        return RKP_RESULT_UNKNOWN;
    }
}

static bool get(void *ctx, unsigned link, uint8_t type)
{
    app_t *a = ctx;

    switch (type) {
    case RKP_ID_PWR_STATE:
        send_state(a, link);
        return true;
    case RKP_ID_PWR_RAILS:
        send_rails(a, link);
        return true;
    case RKP_ID_PWR_CHANNELS:
        send_channels(a, link);
        return true;
    case RKP_ID_PWR_THERMAL:
        send_thermal(a, link);
        return true;
    case RKP_ID_PWR_LIMIT:
        send_limit(a, link);
        return true;
    case RKP_ID_FW_STATUS:
        send_fw(a, link);
        return true;
    default:
        return false;
    }
}

static void heartbeat(void *ctx, rkp_heartbeat_t *h)
{
    app_t *a = ctx;
    const uint32_t m = hw_lock();
    h->faults = a->ctl.pwr.faults;
    hw_unlock(m);
    if (a->start.heartbeat != NULL)
        a->start.heartbeat(h);
}

/* The service bus leaves the pod, so anybody can plug something in there. While the module runs, only the module opens a service mode, and that
   is its own. In a service hold nothing runs that could be disturbed, and the person at the bus must be able to end it. */
static bool service_allowed(void *ctx, unsigned link)
{
    const app_t *a = ctx;

    if (link != RK_LINK_CAN)
        return true;
    const uint32_t m = hw_lock();
    const bool busy = pwr_carrier_planned(&a->ctl.pwr) && !pwr_held(&a->ctl.pwr);
    hw_unlock(m);
    return !busy;
}

static void param_changed(void *ctx, uint16_t id)
{
    app_t *a = ctx;
    const ctl_config_t c = read_config(&a->params);

    (void)id;
    const uint32_t m = hw_lock();
    ctl_config(&a->ctl, &c);
    hw_unlock(m);
}

static bool uart_send(void *ctx, const uint8_t *data, size_t len)
{
    /* The UART pins are off while the module is off. The frame counts as sent, nobody could hear it. */
    const app_t *a = ctx;
    return !a->ctl.out.uart || hw_uart_send(data, len);
}
static bool can_send(void *ctx, uint32_t id, const uint8_t *data, size_t len)
{
    (void)ctx;
    return hw_can_send(id, data, len);
}
static size_t can_free(void *ctx)
{
    (void)ctx;
    return hw_can_free();
}
static uint64_t now_ns(void *ctx, uint8_t *flags)
{
    (void)ctx;
    *flags = 0; /* time since the start */
    return hw_time_ns();
}

/* ------------------------------------------------------------------ start */
void app_init(app_t *a, const app_start_t *s)
{
    const uint32_t now = hw_millis();
    boot_record_t boot;
    rk_store_t boot_store;

    memset(a, 0, sizeof *a);
    a->start = *s;
    rk_store_init(&a->store, s->flash, s->param_a, s->param_b);
    if (rk_params_init(&a->params, param_defs, a->values, RKP_PWR_PARAM_COUNT, &a->store) < 0)
        a->main_faults |= RKP_POWER_FAULTS_SETTINGS;
    if (s->clock_fallback)
        a->main_faults |= RKP_POWER_FAULTS_CLOCK;
    if (s->self_test_failed)
        a->main_faults |= RKP_POWER_FAULTS_SELF_TEST;
    const ctl_config_t c = read_config(&a->params);
    ctl_init(&a->ctl, &c, &s->factory, s->store, s->reset_cause == RKP_RESET_CAUSE_POWER || s->reset_cause == RKP_RESET_CAUSE_BROWN_OUT, now);
    a->ctl.main_faults = a->main_faults;
    rk_evlog_init(&a->log, s->flash, s->log_base, s->log_pages);

    a->config = (rk_node_config_t){.ctx = a, .board = RK_BOARD_ID, .hw_rev = RK_HW_REV, .has_can = true, .fw_major = s->fw_major, .fw_minor = s->fw_minor, .fw_patch = s->fw_patch,
                                   .build_id = s->build_id, .uart_send = uart_send, .can_send = can_send, .can_free = can_free, .now_ns = now_ns, .command = command, .get = get,
                                   .heartbeat = heartbeat, .service_allowed = service_allowed, .param_changed = param_changed};
    rk_node_init(&a->node, &a->config, &a->params, &a->log, s->reset_cause, s->slot, s->uid, now);
    rk_log_init(rk_node_log_sink, &a->node, RK_LOG_INFO);
    for (uint32_t i = 0; i < 5u; i++)
        a->due[i] = now + 20u * i;
    a->trial_since = a->host_since = now;
    a->shown_state = 0xff;

    const slots_t slots = {.flash = s->flash, .board = RK_BOARD_ID, .public_key = s->public_key, .alive = hw_wdt_kick, .fast = hw_wdt_kick};
    update_init(&a->update, &slots, true);
    rk_node_event(&a->node, RKP_EVENT_START, a->ctl.pwr.k.starts, RKP_LEVEL_INFO, s->reset_cause);
    if (s->clock_fallback)
        rk_node_event(&a->node, RKP_EVENT_CLOCK_FALLBACK, 255, RKP_LEVEL_WARN, 0);
    boot_record_load(s->flash, &boot_store, &boot);
    if (s->slot == RKP_SLOT_SLOT_TRIAL) {
        a->trial = true;
        rk_node_event(&a->node, RKP_EVENT_UPDATE, boot.tries, RKP_LEVEL_INFO, EVENT_UPDATE_TRIAL);
    } else if (boot.result == BOOT_REVERTED || boot.result == BOOT_REFUSED || boot.result == BOOT_NO_WAY_BACK) {
        rk_node_event(&a->node, RKP_EVENT_UPDATE, 255, RKP_LEVEL_ERROR, boot.result);
        boot.result = BOOT_NOTHING; /* reported once */
        (void)boot_record_save(&boot_store, &boot);
    }
}

/* ------------------------------------------------------------------ main loop */
static void receive(app_t *a, uint32_t now)
{
    uint8_t buf[128];
    uint64_t t;
    size_t n;
    hw_can_frame_t f;

    for (unsigned i = 0; i < 40u && (n = hw_uart_read(buf, sizeof buf, &t)) != 0u; i++)
        rk_node_uart_rx(&a->node, buf, n, t, now);
    for (unsigned i = 0; i < 16u && hw_can_read(&f); i++) {
        if (f.id >> 24 != 0x15u)
            continue;
        const uint32_t board = f.id >> 20 & 15u;
        if (board == RKP_BOARD_CAB && (f.id & 1u << 19) == 0u) {
            a->cab_seen = true;
            a->last_cab = now;
        }
        a->can_seen = true; /* any frame of the kit counts: somebody uses the bus */
        a->last_can = now;
        rk_node_can_rx(&a->node, f.id, f.data, f.len, f.time_ns, now);
    }
    if (a->can_seen && now - a->last_can > 10000u)
        a->can_seen = false;
    if (a->cab_seen && now - a->last_cab > 5000u)
        a->cab_seen = false;
}

static void send_all(app_t *a, uint32_t now)
{
    static const struct {
        void (*send)(app_t *, unsigned);
        uint16_t uart_ms, can_every;
    } plan[5] = {{send_state, 500, 2}, {send_rails, 200, 5}, {send_channels, 500, 2}, {send_thermal, 1000, 1}, {send_limit, 1000, 1}};
    const rkp_pwr_state_t s = get_state(a);
    const rkp_pwr_limit_t l = get_limit(a);

    /* At once when something has changed. RKP_POWER_INPUTS holds the stop loop and "motion permitted". */
    if (s.state != a->shown_state || s.reason != a->shown_reason || s.faults != a->shown_faults || s.inputs != a->shown_inputs) {
        a->shown_state = s.state;
        a->shown_reason = s.reason;
        a->shown_faults = s.faults;
        a->shown_inputs = s.inputs;
        RK_NODE_SEND(&a->node, ALL, PWR_STATE, pwr_state, &s);
    }
    if (l.request != a->shown_limit.request || l.module_power != a->shown_limit.module_power || l.reason != a->shown_limit.reason) {
        a->shown_limit = l;
        RK_NODE_SEND(&a->node, ALL, PWR_LIMIT, pwr_limit, &l);
    }
    for (size_t i = 0; i < 5u; i++) {
        if (!reached(now, a->due[i]))
            continue;
        const uint32_t period = plan[i].uart_ms;
        a->due[i] = now - a->due[i] > period ? now + period : a->due[i] + period;
        plan[i].send(a, (a->due[i] / period) % plan[i].can_every == 0u ? ALL : RK_LINK_UART);
    }
}

static void do_update(app_t *a, uint32_t now)
{
    update_poll(&a->update, now);
    if (update_changed(&a->update))
        send_fw(a, RK_LINK_UART);
    if (!a->trial)
        return;
    const uint32_t m = hw_lock();
    const bool alive = ctl_host_alive(&a->ctl), healthy = a->ctl.adc_ok && a->ctl.expand.ok, module_on = a->ctl.pwr.k.step == ST_RUN && a->ctl.pwr.k.carrier == CAR_UP && !pwr_held(&a->ctl.pwr);
    hw_unlock(m);
    if (!alive || !healthy)
        a->host_since = now;
    if (!module_on || alive)
        a->trial_since = now;
    if (now - a->host_since >= TRIAL_GOOD) {
        if (boot_confirm(a->start.flash)) {
            a->trial = false;
            rk_node_event(&a->node, RKP_EVENT_UPDATE, 255, RKP_LEVEL_INFO, BOOT_CONFIRMED);
        } else {
            a->host_since = now; /* flash error, once more */
        }
    } else if (now - a->trial_since >= TRIAL_LIMIT && !a->restart) {
        (void)start_again(a, APP_RESTART);
    }
}

app_next_t app_poll(app_t *a)
{
    const uint32_t now = hw_millis();
    pwr_event_t e;

    if (!service_allowed(a, RK_LINK_CAN))
        rk_node_service_end(&a->node, RK_LINK_CAN); /* the kit starts */
    receive(a, now);
    rk_node_tick(&a->node, now);
    for (unsigned i = 0; i < 8u; i++) {
        const uint32_t m = hw_lock();
        const bool some = pwr_event_get(&a->ctl.pwr, &e);
        hw_unlock(m);
        if (!some)
            break;
        rk_node_event(&a->node, e.code, e.source, e.severity, e.value);
    }
    send_all(a, now);
    do_update(a, now);

    a->can_off = !hw_can_poll();
    uint32_t faults = a->main_faults;
    if (a->log.lost != 0u)
        faults |= RKP_POWER_FAULTS_EVENT_LOG;
    if (a->can_off)
        faults |= RKP_POWER_FAULTS_CAN_BUS;
    if (a->update.state == RKP_FW_STATE_FAILED && a->update.error == RKP_FW_ERROR_FLASH)
        faults |= RKP_POWER_FAULTS_FLASH;
    const uint32_t m = hw_lock();
    a->ctl.main_faults = faults;
    a->ctl.service_active = a->can_seen || rk_node_service(&a->node, ALL) || (a->update.state != RKP_FW_STATE_IDLE && a->update.state != RKP_FW_STATE_FAILED);
    a->ctl.cabin = a->cab_seen;
    a->ctl.main_seen = now;
    const bool sleep = a->ctl.out.sleep;
    hw_unlock(m);

    if (a->restart)
        return reached(now, a->restart_at) ? a->next : APP_RUN;
    return sleep && a->log.used == 0u ? APP_SLEEP : APP_RUN;
}
