/* SPDX-License-Identifier: Apache-2.0 */
/* The main loop: messages on the UART and on the service bus, commands, settings, event log, update. No register access in here. */
#ifndef APP_H
#define APP_H
#include "ctl.h"
#include "rk_node.h"
#include "update.h"

typedef enum {
    APP_RUN = 0,
    APP_SLEEP,        /* the kit is off and nobody talks: Stop mode */
    APP_RESTART,      /* start again now */
    APP_UPDATE,       /* same, the boot loader installs the new program. The outputs stay as they are */
    APP_BOOT_LOADER   /* same, and the boot loader waits for a program */
} app_next_t;

typedef struct {
    const rk_flash_t *flash;
    const uint8_t *public_key;
    meas_factory_t factory;
    volatile keep_store_t *store;
    uint32_t param_a, param_b, log_base, log_pages; /* flash addresses */
    uint8_t uid[12];
    uint8_t reset_cause, slot; /* enum rkp_reset_cause, enum rkp_slot */
    uint8_t fw_major, fw_minor;
    uint16_t fw_patch;
    uint32_t build_id;
    bool clock_fallback, self_test_failed;
    void (*heartbeat)(rkp_heartbeat_t *h); /* adds the processor load and the free stack */
} app_start_t;

typedef struct {
    ctl_t ctl;
    rk_params_t params;
    rk_store_t store;
    rk_evlog_t log;
    rk_node_t node;
    update_t update;
    /* internal */
    app_start_t start;
    rk_node_config_t config;
    uint32_t values[RKP_PWR_PARAM_COUNT];
    uint32_t due[5], last_can, last_cab, restart_at, trial_since, host_since, main_faults;
    app_next_t next;
    uint32_t shown_faults;
    uint16_t shown_inputs;
    uint8_t shown_state, shown_reason;
    rkp_pwr_limit_t shown_limit;
    bool restart, trial, can_seen, cab_seen, can_off;
} app_t;

/* Reads the settings and the event log, then takes over the state of the last run. The control tick must not run yet. */
void app_init(app_t *a, const app_start_t *s);
/* Call it as often as possible. */
app_next_t app_poll(app_t *a);
#endif
