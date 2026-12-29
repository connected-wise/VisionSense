/* SPDX-License-Identifier: Apache-2.0 */
/* The part of the protocol that is the same on both boards: INFO, HEARTBEAT, LOG, TIME, GET, parameters, event log, service mode, ACK with
   repeat handling, and the rules for commands from the service CAN bus. The board gives callbacks for everything else. */
#ifndef RK_NODE_H
#define RK_NODE_H
#include "rk_evlog.h"
#include "rk_link.h"
#include "rk_log.h"
#include "rk_params.h"

#define RK_LINK_UART 1u /* also bits for the links argument of the send functions */
#define RK_LINK_CAN 2u
#define RK_SERVICE_KEY 0x4b523153u
#define RK_NO_ACK 0xffu /* result of the command callback for a message without ACK */
/* Limit for PARAM_SET with store: so many writes at once, then one more per period. The flash stands 10000 erases per page (memory). */
#define RK_STORE_BURST 8u
#define RK_STORE_PERIOD_MS 60000u

typedef struct {
    void *ctx;
    uint8_t board, hw_rev;
    bool has_can;
    uint8_t fw_major, fw_minor;
    uint16_t fw_patch;
    uint32_t build_id;
    /* Must take the whole frame or nothing. False: no room, the frame is lost and counted. */
    bool (*uart_send)(void *ctx, const uint8_t *data, size_t len);
    bool (*can_send)(void *ctx, uint32_t id, const uint8_t *data, size_t len); /* NULL without CAN */
    size_t (*can_free)(void *ctx);                                             /* free CAN FD frames in the transmit queue */
    uint64_t (*now_ns)(void *ctx, uint8_t *flags);                             /* header time and RKP_FLAG_x */
    /* Messages the node does not know itself: board commands, HOST_STATE, RTCM, FW_x, RESET. Returns an rkp_result, or RK_NO_ACK. */
    uint8_t (*command)(void *ctx, unsigned link, const rkp_frame_t *f);
    bool (*get)(void *ctx, unsigned link, uint8_t type); /* send a board message once. False: not known */
    void (*heartbeat)(void *ctx, rkp_heartbeat_t *h);    /* adds faults, cpu_load and stack_free */
    bool (*service_allowed)(void *ctx, unsigned link); /* may the service mode be opened from this link now? */
    void (*param_changed)(void *ctx, uint16_t id);
} rk_node_config_t;

typedef struct {
    const rk_node_config_t *cfg;
    rk_params_t *params;
    rk_evlog_t *log;
    rkp_rx_t rx;
    rkp_join_t join;
    rkp_repeat_t repeat[2];
    uint16_t seq[2];
    uint32_t now_ms;
    uint32_t next_heartbeat, next_info, next_replay;
    uint32_t last_mismatch;
    uint32_t last_host;
    uint32_t tx_dropped;
    uint32_t replay_from;
    uint16_t replay_left;
    uint8_t replay_link;
    uint8_t reset_cause, slot;
    uint8_t uid[12];
    uint8_t stores;       /* writes of the settings that are allowed now */
    uint32_t store_at;
    bool host_seen, mismatch_sent;
    struct {
        bool on;
        uint32_t until;
    } service[2]; /* UART, CAN. What one link opens gives no right to the other one */
} rk_node_t;

void rk_node_init(rk_node_t *n, const rk_node_config_t *cfg, rk_params_t *params, rk_evlog_t *log, uint8_t reset_cause, uint8_t slot, const uint8_t uid[12], uint32_t now_ms);
/* rx_ns is the board time when the data arrived, used for TIME_RESP. */
void rk_node_uart_rx(rk_node_t *n, const uint8_t *data, size_t len, uint64_t rx_ns, uint32_t now_ms);
void rk_node_can_rx(rk_node_t *n, uint32_t id, const uint8_t *data, size_t len, uint64_t rx_ns, uint32_t now_ms);
/* Heartbeat, INFO, event log. Call it every 1 to 20 ms. */
void rk_node_tick(rk_node_t *n, uint32_t now_ms);
/* Sends on every link in links. The header time is now, or the given time. */
bool rk_node_send(rk_node_t *n, unsigned links, uint8_t type, const uint8_t *payload, size_t len);
bool rk_node_send_at(rk_node_t *n, unsigned links, uint8_t type, const uint8_t *payload, size_t len, uint64_t time_ns, uint8_t flags);
/* True if the service mode of one of these links is open. For a right, ask with the link that the command came from. */
bool rk_node_service(const rk_node_t *n, unsigned links);
/* Ends the service mode of one link before its time. */
void rk_node_service_end(rk_node_t *n, unsigned link);
/* Stores an event and sends it on all links. */
void rk_node_event(rk_node_t *n, uint16_t code, uint8_t source, uint8_t severity, int32_t value);
/* True if HOST_STATE came on the UART within the last timeout_ms. */
bool rk_node_host_alive(const rk_node_t *n, uint32_t timeout_ms);
/* Sink for rk_log_init with the node as ctx. */
bool rk_node_log_sink(void *node, rk_log_level_t level, const char *text, size_t len);

/* RK_NODE_SEND(node, links, IMU, imu, &msg): encodes and sends one message. */
#define RK_NODE_SEND(node, links, NAME, name, msg) \
    do { \
        uint8_t payload_[RKP_PAYLOAD_MAX]; \
        const int len_ = rkp_##name##_encode((msg), payload_, sizeof payload_); \
        if (len_ >= 0) \
            (void)rk_node_send((node), (links), RKP_ID_##NAME, payload_, (size_t)len_); \
    } while (0)
#endif
