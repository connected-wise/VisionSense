/* SPDX-License-Identifier: Apache-2.0 */
/* The boot loader has no program to start, or was asked to wait for one. It answers on the module UART and on the service bus with INFO,
   HEARTBEAT and the update messages. Nothing gets switched on here, and SUP_OK stays low. If the bus was on, it stays on for a while, so
   the module can send the new program itself.
   protocol.yaml forbids FW_x on the service bus. This mode takes them there too, because without a program and without a running module it
   is the only way left except the SWD connector. The signature is checked in the same way. */
#ifndef RECOVER_H
#define RECOVER_H
#include "expand.h"
#include "keep.h"
#include "rk_node.h"
#include "update.h"

#define RECOVER_LIMIT 600000u /* ms without an update message, then the bus goes off and the board sleeps. Proposed */
#define RECOVER_ASKED 60000u  /* the same when a good program is there */

typedef enum { RECOVER_WAIT = 0, RECOVER_RESTART, RECOVER_SLEEP } recover_next_t;

typedef struct {
    const rk_flash_t *flash;
    const uint8_t *public_key;
    uint32_t log_base, log_pages, build_id;
    uint8_t uid[12], reset_cause;
    uint8_t fw_major, fw_minor;
    uint16_t fw_patch;
    bool asked; /* a program is there, the module or the service tool wanted the boot loader */
} recover_start_t;

typedef struct {
    recover_start_t start;
    keep_t k;
    expand_t expand;
    rk_params_t params;
    rk_store_t store;
    rk_evlog_t log;
    rk_node_config_t config;
    rk_node_t node;
    update_t update;
    rkp_join_t join;
    rkp_repeat_t repeat;
    uint32_t last, restart_at, tick;
    bool uart, restart;
} recover_t;

void recover_init(recover_t *r, const recover_start_t *s, const keep_t *k);
recover_next_t recover_poll(recover_t *r);
#endif
