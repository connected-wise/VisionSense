/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_node.h"

#include <string.h>

#define INFO_PERIOD_MS 10000u
#define HEARTBEAT_PERIOD_MS 1000u
#define REPLAY_PERIOD_MS 20u /* 50 events per second */

static bool reached(uint32_t now, uint32_t at) { return now - at < 0x80000000u; }
static unsigned link_index(unsigned link) { return link == RK_LINK_CAN ? 1u : 0u; }

static bool send_uart(rk_node_t *n, const rkp_frame_t *f)
{
    uint8_t wire[RKP_WIRE_MAX];
    const int len = rkp_frame_encode(f, wire, sizeof wire);
    return len > 0 && n->cfg->uart_send(n->cfg->ctx, wire, (size_t)len);
}

static bool send_can(rk_node_t *n, const rkp_frame_t *f)
{
    uint8_t body[RKP_RAW_MAX], data[64];
    const int len = rkp_body_encode(f, body, sizeof body);
    uint32_t id;
    size_t size;

    if (len < 0 || n->cfg->can_free(n->cfg->ctx) < ((size_t)len + 61u) / 62u)
        return false;
    for (unsigned i = 0; (size = rkp_can_piece(body, (size_t)len, n->cfg->board, false, i, &id, data)) != 0u; i++) {
        if (!n->cfg->can_send(n->cfg->ctx, id, data, size))
            return false;
    }
    return true;
}

bool rk_node_send_at(rk_node_t *n, unsigned links, uint8_t type, const uint8_t *payload, size_t len, uint64_t time_ns, uint8_t flags)
{
    rkp_frame_t f;
    bool good = true;

    if (len > RKP_PAYLOAD_MAX)
        return false;
    f.type = type;
    f.flags = flags;
    f.version = RKP_VERSION;
    f.time_ns = time_ns;
    f.len = (uint8_t)len;
    if (len > 0u)
        memcpy(f.payload, payload, len);
    if ((links & RK_LINK_UART) != 0u) {
        f.seq = n->seq[0]++;
        good = send_uart(n, &f);
    }
    if ((links & RK_LINK_CAN) != 0u && n->cfg->has_can) {
        f.seq = n->seq[1]++;
        good = send_can(n, &f) && good;
    }
    if (!good)
        n->tx_dropped++;
    return good;
}

bool rk_node_send(rk_node_t *n, unsigned links, uint8_t type, const uint8_t *payload, size_t len)
{
    uint8_t flags = 0;
    const uint64_t t = n->cfg->now_ns(n->cfg->ctx, &flags);
    return rk_node_send_at(n, links, type, payload, len, t, flags);
}

static void send_info(rk_node_t *n, unsigned links)
{
    rkp_info_t m = {.board = n->cfg->board, .hw_rev = n->cfg->hw_rev, .reset_cause = n->reset_cause, .slot = n->slot, .fw_major = n->cfg->fw_major,
                    .fw_minor = n->cfg->fw_minor, .fw_patch = n->cfg->fw_patch, .build_id = n->cfg->build_id, .uptime_s = n->now_ms / 1000u, .schema = RKP_SCHEMA};
    memcpy(m.uid, n->uid, sizeof m.uid);
    RK_NODE_SEND(n, links, INFO, info, &m);
}

static void send_heartbeat(rk_node_t *n, unsigned links)
{
    rkp_heartbeat_t m = {.uptime_ms = n->now_ms, .rx_frames = n->rx.good, .rx_damaged = n->rx.damaged + n->join.damaged, .tx_dropped = n->tx_dropped,
                         .rx_lost = n->rx.lost, .rx_version = n->rx.version};
    n->cfg->heartbeat(n->cfg->ctx, &m);
    RK_NODE_SEND(n, links, HEARTBEAT, heartbeat, &m);
}

static void send_log_info(rk_node_t *n, unsigned links)
{
    rk_event_t e;
    rkp_event_log_info_t m = {.oldest = n->log->next_index, .next = n->log->next_index, .starts = n->log->start, .capacity = (uint16_t)n->log->slots};
    if (rk_evlog_read(n->log, 0, &e))
        m.oldest = e.index;
    RK_NODE_SEND(n, links, EVENT_LOG_INFO, event_log_info, &m);
}

static bool send_param(rk_node_t *n, unsigned links, uint16_t id)
{
    rkp_param_value_t m = {.param_id = id};
    if (!rk_params_get(n->params, id, &m.value_type, &m.value))
        return false;
    m.stored = rk_params_is_stored(n->params, id) ? 1u : 0u;
    RK_NODE_SEND(n, links, PARAM_VALUE, param_value, &m);
    return true;
}

static void send_event(rk_node_t *n, unsigned links, const rk_event_t *e, uint8_t extra)
{
    const rkp_event_t m = {.index = e->index, .start = e->start, .code = e->code, .source = e->source, .severity = e->severity,
                           .flags = (uint8_t)(e->flags | extra), .value = e->value, .uptime_ms = e->uptime_ms};
    uint8_t p[RKP_EVENT_SIZE];
    const uint8_t locked = (e->flags & RKP_EVENT_FLAGS_TIME_IS_TAI) != 0u ? RKP_FLAG_TIME_LOCKED : 0u;
    if (rkp_event_encode(&m, p, sizeof p) > 0)
        (void)rk_node_send_at(n, links, RKP_ID_EVENT, p, sizeof p, e->time_ns, locked);
}

void rk_node_event(rk_node_t *n, uint16_t code, uint8_t source, uint8_t severity, int32_t value)
{
    uint8_t flags = 0;
    rk_event_t e = {.code = code, .source = source, .severity = severity, .value = value, .uptime_ms = n->now_ms, .start = n->log->start};
    e.time_ns = n->cfg->now_ns(n->cfg->ctx, &flags);
    if (flags != 0u)
        e.flags = RKP_EVENT_FLAGS_TIME_IS_TAI;
    e.index = rk_evlog_add(n->log, &e);
    send_event(n, RK_LINK_UART | RK_LINK_CAN, &e, 0);
}

static bool answer_get(rk_node_t *n, unsigned link, const rkp_get_t *g)
{
    switch (g->type) {
    case RKP_ID_INFO:
        send_info(n, link);
        return true;
    case RKP_ID_HEARTBEAT:
        send_heartbeat(n, link);
        return true;
    case RKP_ID_PARAM_VALUE:
        return send_param(n, link, g->param_id);
    case RKP_ID_EVENT_LOG_INFO:
        send_log_info(n, link);
        return true;
    default:
        return n->cfg->get(n->cfg->ctx, link, g->type);
    }
}

static uint8_t set_param(rk_node_t *n, const rkp_param_set_t *m)
{
    if (m->store == 1u && n->stores == 0u)
        return RKP_RESULT_BUSY; /* every write erases a page. The value stays as it was, too */
    uint8_t r = (uint8_t)rk_params_set(n->params, m->param_id, m->value_type, m->value);
    if (r != RKP_RESULT_OK)
        return r;
    if (n->cfg->param_changed != NULL)
        n->cfg->param_changed(n->cfg->ctx, m->param_id);
    if (m->store == 1u) {
        n->stores--;
        r = (uint8_t)rk_params_save(n->params);
        rk_node_event(n, RKP_EVENT_PARAMETER_STORED, 255, r == RKP_RESULT_OK ? RKP_LEVEL_INFO : RKP_LEVEL_ERROR, m->param_id);
    }
    return r;
}

static uint8_t log_request(rk_node_t *n, unsigned link, const rkp_event_log_req_t *m)
{
    if (m->action == RKP_LOG_ACTION_READ) {
        n->replay_from = m->first;
        n->replay_left = m->count == 0u ? UINT16_MAX : m->count;
        n->replay_link = (uint8_t)link;
        n->next_replay = n->now_ms;
        return RKP_RESULT_OK;
    }
    if (m->action != RKP_LOG_ACTION_CLEAR)
        return RKP_RESULT_BAD_VALUE;
    if (link == RK_LINK_CAN && !rk_node_service(n, link))
        return RKP_RESULT_NOT_ALLOWED;
    const bool good = rk_evlog_clear(n->log);
    /* This event also keeps the counter of the index over the next start. */
    rk_node_event(n, RKP_EVENT_LOG_CLEARED, 255, RKP_LEVEL_INFO, 0);
    return good ? RKP_RESULT_OK : RKP_RESULT_FAILED;
}

static uint8_t set_service(rk_node_t *n, unsigned link, const rkp_service_t *m)
{
    if (m->mode > 1u || (m->mode == 1u && (m->key != RK_SERVICE_KEY || m->timeout_s == 0u || m->timeout_s > 3600u)))
        return RKP_RESULT_BAD_VALUE;
    if (m->mode == 1u && !n->cfg->service_allowed(n->cfg->ctx, link))
        return RKP_RESULT_NOT_NOW;
    if (m->mode == 0u) {
        rk_node_service_end(n, link);
        return RKP_RESULT_OK;
    }
    if (!rk_node_service(n, link))
        rk_node_event(n, RKP_EVENT_SERVICE_MODE, (uint8_t)link, RKP_LEVEL_INFO, 1);
    n->service[link_index(link)].on = true;
    n->service[link_index(link)].until = n->now_ms + m->timeout_s * 1000u;
    return RKP_RESULT_OK;
}

bool rk_node_service(const rk_node_t *n, unsigned links) { return ((links & RK_LINK_UART) != 0u && n->service[0].on) || ((links & RK_LINK_CAN) != 0u && n->service[1].on); }

void rk_node_service_end(rk_node_t *n, unsigned link)
{
    if (!rk_node_service(n, link))
        return;
    n->service[link_index(link)].on = false;
    rk_node_event(n, RKP_EVENT_SERVICE_MODE, (uint8_t)link, RKP_LEVEL_INFO, 0);
}

static uint8_t run(rk_node_t *n, unsigned link, const rkp_frame_t *f)
{
    switch (f->type) {
    case RKP_ID_PARAM_SET: {
        rkp_param_set_t m;
        return rkp_param_set_decode(&m, f->payload, f->len) == RKP_OK ? set_param(n, &m) : RKP_RESULT_BAD_VALUE;
    }
    case RKP_ID_EVENT_LOG_REQ: {
        rkp_event_log_req_t m;
        return rkp_event_log_req_decode(&m, f->payload, f->len) == RKP_OK ? log_request(n, link, &m) : RKP_RESULT_BAD_VALUE;
    }
    case RKP_ID_SERVICE: {
        rkp_service_t m;
        return rkp_service_decode(&m, f->payload, f->len) == RKP_OK ? set_service(n, link, &m) : RKP_RESULT_BAD_VALUE;
    }
    default:
        return n->cfg->command(n->cfg->ctx, link, f);
    }
}

static void send_ack(rk_node_t *n, unsigned link, const rkp_frame_t *f, uint8_t result)
{
    const rkp_ack_t a = {.acked_type = f->type, .result = result, .acked_seq = f->seq};
    RK_NODE_SEND(n, link, ACK, ack, &a);
}

static void handle(rk_node_t *n, unsigned link, const rkp_frame_t *f, uint64_t rx_ns)
{
    rkp_msg_info_t info;
    uint8_t result;
    rkp_repeat_t *repeat = &n->repeat[link_index(link)];

    if (!rkp_msg_info(f->type, &info) || !info.down || (info.boards & (1u << n->cfg->board)) == 0u)
        return; /* unknown messages are ignored, also those for the other board */
    if (f->type == RKP_ID_ACK)
        return;
    if (link == RK_LINK_CAN && (info.can == 0u || (info.can == 1u && !rk_node_service(n, link)))) {
        send_ack(n, link, f, RKP_RESULT_NOT_ALLOWED);
        return;
    }
    if (f->type == RKP_ID_TIME_REQ) {
        rkp_time_req_t q;
        if (rkp_time_req_decode(&q, f->payload, f->len) == RKP_OK) {
            uint8_t flags = 0;
            const rkp_time_resp_t r = {.t1 = q.t1, .t2 = rx_ns, .t3 = n->cfg->now_ns(n->cfg->ctx, &flags)};
            RK_NODE_SEND(n, link, TIME_RESP, time_resp, &r);
        }
        return;
    }
    if (f->type == RKP_ID_GET) {
        rkp_get_t g;
        if (rkp_get_decode(&g, f->payload, f->len) == RKP_OK && !answer_get(n, link, &g))
            send_ack(n, link, f, RKP_RESULT_UNKNOWN);
        return;
    }
    if (f->type == RKP_ID_HOST_STATE && link == RK_LINK_UART) {
        n->host_seen = true;
        n->last_host = n->now_ms;
    }
    if (!info.ack) {
        (void)run(n, link, f);
        return;
    }
    if (!rkp_repeat_find(repeat, f->type, f->seq, n->now_ms, &result)) {
        result = run(n, link, f);
        rkp_repeat_store(repeat, f->type, f->seq, n->now_ms, result);
    }
    send_ack(n, link, f, result);
}

static void result_of_rx(rk_node_t *n, unsigned link, int r, const rkp_frame_t *f, uint64_t rx_ns)
{
    if (r == 1)
        handle(n, link, f, rx_ns);
    else if (r == RKP_ERR_VERSION && (!n->mismatch_sent || n->now_ms - n->last_mismatch >= 1000u)) {
        n->mismatch_sent = true;
        n->last_mismatch = n->now_ms;
        send_info(n, link);
    }
}

void rk_node_uart_rx(rk_node_t *n, const uint8_t *data, size_t len, uint64_t rx_ns, uint32_t now_ms)
{
    rkp_frame_t f;

    n->now_ms = now_ms;
    for (size_t i = 0; i < len; i++)
        result_of_rx(n, RK_LINK_UART, rkp_rx_byte(&n->rx, data[i], &f), &f, rx_ns);
}

void rk_node_can_rx(rk_node_t *n, uint32_t id, const uint8_t *data, size_t len, uint64_t rx_ns, uint32_t now_ms)
{
    rkp_frame_t f;

    n->now_ms = now_ms;
    result_of_rx(n, RK_LINK_CAN, rkp_join(&n->join, id, data, len, &f), &f, rx_ns);
}

void rk_node_init(rk_node_t *n, const rk_node_config_t *cfg, rk_params_t *params, rk_evlog_t *log, uint8_t reset_cause, uint8_t slot, const uint8_t uid[12], uint32_t now_ms)
{
    memset(n, 0, sizeof *n);
    n->cfg = cfg;
    n->params = params;
    n->log = log;
    n->reset_cause = reset_cause;
    n->slot = slot;
    memcpy(n->uid, uid, sizeof n->uid);
    n->now_ms = n->next_heartbeat = n->next_info = n->store_at = now_ms;
    n->stores = RK_STORE_BURST;
    rkp_rx_init(&n->rx);
    rkp_join_init(&n->join, cfg->board, true);
}

void rk_node_tick(rk_node_t *n, uint32_t now_ms)
{
    n->now_ms = now_ms;
    if (reached(now_ms, n->next_info)) {
        n->next_info = now_ms + INFO_PERIOD_MS;
        send_info(n, RK_LINK_UART | RK_LINK_CAN);
    }
    if (reached(now_ms, n->next_heartbeat)) {
        n->next_heartbeat = now_ms + HEARTBEAT_PERIOD_MS;
        send_heartbeat(n, RK_LINK_UART | RK_LINK_CAN);
    }
    for (unsigned link = RK_LINK_UART; link <= RK_LINK_CAN; link++) {
        if (rk_node_service(n, link) && reached(now_ms, n->service[link_index(link)].until))
            rk_node_service_end(n, link);
    }
    if (n->stores >= RK_STORE_BURST) {
        n->store_at = now_ms;
    } else if (now_ms - n->store_at >= RK_STORE_PERIOD_MS) {
        n->store_at = now_ms;
        n->stores++;
    }
    (void)rk_evlog_flush(n->log);
    if (n->replay_left != 0u && reached(now_ms, n->next_replay)) {
        rk_event_t e;
        n->next_replay = now_ms + REPLAY_PERIOD_MS;
        if (n->replay_from < n->log->next_index && rk_evlog_read(n->log, n->replay_from, &e)) {
            send_event(n, n->replay_link, &e, RKP_EVENT_FLAGS_REPLAY);
            n->replay_from = e.index + 1u;
            n->replay_left--;
        } else {
            n->replay_left = 0;
        }
        if (n->replay_left == 0u)
            send_log_info(n, n->replay_link);
    }
}

bool rk_node_host_alive(const rk_node_t *n, uint32_t timeout_ms) { return n->host_seen && n->now_ms - n->last_host <= timeout_ms; }

bool rk_node_log_sink(void *node, rk_log_level_t level, const char *text, size_t len)
{
    rkp_log_t m = {.level = (uint8_t)level};
    uint8_t p[RKP_PAYLOAD_MAX];

    m.text_len = (uint16_t)(len > sizeof m.text ? sizeof m.text : len);
    memcpy(m.text, text, m.text_len);
    const int size = rkp_log_encode(&m, p, sizeof p);
    return size > 0 && rk_node_send(node, RK_LINK_UART, RKP_ID_LOG, p, (size_t)size);
}
