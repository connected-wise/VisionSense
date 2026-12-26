/* SPDX-License-Identifier: Apache-2.0 */
#include "recover.h"

#include <string.h>

#include "hw.h"
#include "pwr.h"
#include "rk_pwr_pins.h"

#define FAULTS (RKP_POWER_FAULTS_FLASH)

static uint8_t command(void *ctx, unsigned link, const rkp_frame_t *f)
{
    recover_t *r = ctx;
    const uint32_t now = hw_millis();

    switch (f->type) {
    case RKP_ID_HOST_STATE:
        return RK_NO_ACK;
    case RKP_ID_FW_BEGIN: {
        rkp_fw_begin_t m;
        r->last = now;
        return rkp_fw_begin_decode(&m, f->payload, f->len) == RKP_OK ? update_begin(&r->update, &m, rk_node_service(&r->node, link), now) : RKP_RESULT_BAD_VALUE;
    }
    case RKP_ID_FW_DATA: {
        rkp_fw_data_t m;
        r->last = now;
        return rkp_fw_data_decode(&m, f->payload, f->len) == RKP_OK ? update_data(&r->update, &m, now) : RKP_RESULT_BAD_VALUE;
    }
    case RKP_ID_FW_END: {
        rkp_fw_end_t m;
        r->last = now;
        return rkp_fw_end_decode(&m, f->payload, f->len) == RKP_OK ? update_end(&r->update, &m, now) : RKP_RESULT_BAD_VALUE;
    }
    case RKP_ID_RESET: {
        rkp_reset_t m;
        if (rkp_reset_decode(&m, f->payload, f->len) != RKP_OK || m.mode != RKP_RESET_MODE_NORMAL)
            return RKP_RESULT_BAD_VALUE;
        if (r->update.state == RKP_FW_STATE_READY && !update_install(&r->update))
            return RKP_RESULT_FAILED;
        r->restart = true;
        r->restart_at = now + 50u; /* time for the answer */
        return RKP_RESULT_OK;
    }
    default:
        return RKP_RESULT_NOT_NOW;
    }
}

static void send_status(recover_t *r, unsigned links)
{
    const rkp_fw_status_t m = update_status(&r->update);
    RK_NODE_SEND(&r->node, links, FW_STATUS, fw_status, &m);
}

static bool get(void *ctx, unsigned link, uint8_t type)
{
    if (type != RKP_ID_FW_STATUS)
        return false;
    send_status(ctx, link);
    return true;
}

static void heartbeat(void *ctx, rkp_heartbeat_t *h)
{
    (void)ctx;
    h->faults = FAULTS;
}

static bool uart_send(void *ctx, const uint8_t *data, size_t len)
{
    const recover_t *r = ctx;
    return !r->uart || hw_uart_send(data, len);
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
    *flags = 0;
    return hw_time_ns();
}
static bool service_allowed(void *ctx, unsigned link)
{
    (void)ctx;
    (void)link;
    return true;
}

void recover_init(recover_t *r, const recover_start_t *s, const keep_t *k)
{
    static const rk_param_def_t none[1];
    static uint32_t no_value[1];
    const uint32_t now = hw_millis();

    memset(r, 0, sizeof *r);
    r->start = *s;
    r->k = *k;
    r->last = r->tick = now;
    r->uart = keep_hold(k) && k->carrier != CAR_OFF && k->carrier != CAR_RISE && k->carrier != CAR_CAM_OFF;
    hw_uart_on(r->uart);
    expand_init(&r->expand, hw_i2c, hw_i2c_recover, now);
    rk_store_init(&r->store, s->flash, BOOT_RECORD_A, BOOT_RECORD_B);
    (void)rk_params_init(&r->params, none, no_value, 0, &r->store);
    rk_evlog_init(&r->log, s->flash, s->log_base, s->log_pages);
    r->config = (rk_node_config_t){.ctx = r, .board = RK_BOARD_ID, .hw_rev = RK_HW_REV, .has_can = true, .fw_major = s->fw_major, .fw_minor = s->fw_minor, .fw_patch = s->fw_patch,
                                   .build_id = s->build_id, .uart_send = uart_send, .can_send = can_send, .can_free = can_free, .now_ns = now_ns, .command = command, .get = get,
                                   .heartbeat = heartbeat, .service_allowed = service_allowed};
    rk_node_init(&r->node, &r->config, &r->params, &r->log, s->reset_cause, RKP_SLOT_NO_LOADER, s->uid, now);
    rkp_join_init(&r->join, RK_BOARD_ID, true);
    const slots_t slots = {.flash = s->flash, .board = RK_BOARD_ID, .public_key = s->public_key, .alive = hw_wdt_kick, .fast = hw_wdt_kick};
    update_init(&r->update, &slots, false);
}

static bool update_message(uint8_t type) { return type == RKP_ID_FW_BEGIN || type == RKP_ID_FW_DATA || type == RKP_ID_FW_END; }

/* The node refuses these on the service bus, so they are answered here. */
static void can_update(recover_t *r, const hw_can_frame_t *c, uint32_t now)
{
    rkp_frame_t f;
    uint8_t result;

    if (rkp_join(&r->join, c->id, c->data, c->len, &f) != 1 || !update_message(f.type))
        return;
    if (!rkp_repeat_find(&r->repeat, f.type, f.seq, now, &result)) {
        result = command(r, RK_LINK_CAN, &f);
        rkp_repeat_store(&r->repeat, f.type, f.seq, now, result);
    }
    const rkp_ack_t a = {.acked_type = f.type, .result = result, .acked_seq = f.seq};
    RK_NODE_SEND(&r->node, RK_LINK_CAN, ACK, ack, &a);
}

recover_next_t recover_poll(recover_t *r)
{
    const uint32_t now = hw_millis();
    uint8_t buf[128];
    uint64_t t;
    size_t n;
    hw_can_frame_t c;

    hw_wdt_kick();
    if (now != r->tick) {
        /* The outputs stay as the last program has left them. Only the CAN transceiver is switched to normal mode. */
        const bool on = keep_hold(&r->k);
        r->tick = now;
        expand_tick(&r->expand, on ? r->k.outexp : RK_OUTEXP_ALL_OFF, on ? (uint8_t)(r->k.sysexp & ~(unsigned)RK_SYSEXP_CAN_STB) : (uint8_t)RK_SYSEXP_OFF_12V, now);
    }
    for (unsigned i = 0; i < 40u && (n = hw_uart_read(buf, sizeof buf, &t)) != 0u; i++)
        rk_node_uart_rx(&r->node, buf, n, t, now);
    for (unsigned i = 0; i < 16u && hw_can_read(&c); i++) {
        if (c.id >> 24 == 0x15u && update_message((uint8_t)(c.id >> 8)))
            can_update(r, &c, now);
        else
            rk_node_can_rx(&r->node, c.id, c.data, c.len, c.time_ns, now);
    }
    (void)hw_can_poll();
    update_poll(&r->update, now);
    if (update_changed(&r->update))
        send_status(r, RK_LINK_UART | RK_LINK_CAN);
    rk_node_tick(&r->node, now);
    if (r->restart && (int32_t)(now - r->restart_at) >= 0)
        return RECOVER_RESTART;
    if (now - r->last > (r->start.asked ? RECOVER_ASKED : RECOVER_LIMIT))
        return r->start.asked ? RECOVER_RESTART : RECOVER_SLEEP;
    return RECOVER_WAIT;
}
