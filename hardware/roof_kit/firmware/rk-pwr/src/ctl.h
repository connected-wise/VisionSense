/* SPDX-License-Identifier: Apache-2.0 */
/* The control tick: measure, decide, switch, remember. Runs every millisecond from a timer interrupt, so a busy main loop does not delay
   the protection of the board. The main loop calls the other functions here with the tick locked out. */
#ifndef CTL_H
#define CTL_H
#include "expand.h"
#include "fans.h"
#include "hw.h"
#include "limits.h"
#include "meas.h"
#include "pwr.h"

typedef struct {
    pwr_config_t pwr;
    uint32_t host_timeout;    /* ms */
    int32_t t_reduce, t_off;  /* 0.01 C */
    uint32_t one_fan[2];      /* 0.1 W */
    float gain[MEAS_MONITORS];
} ctl_config_t;

typedef struct {
    /* results, for the messages */
    pwr_t pwr;
    pwr_in_t in;
    pwr_out_t out;
    meas_t meas;
    expand_t expand;
    fans_t fans;
    limits_t limits;
    uint16_t rpm[2];
    bool adc_ok;
    uint64_t energy_nj; /* from the battery since the start. 3.6e12 is 1 Wh */
    /* set by the main loop */
    uint32_t main_faults;  /* clock, settings, event log, CAN bus, flash, self test */
    bool update_pending, service_active, cabin;
    uint32_t main_seen;    /* time of the last sign of life of the main loop */
    /* internal */
    ctl_config_t cfg;
    volatile keep_store_t *store;
    keep_t saved;
    uint32_t now, host_age, started, saved_at, off_since[MEAS_MONITORS];
    rkp_host_state_t host;
    bool host_was_alive, was_hot, was_too_hot;
    uint8_t mux;
} ctl_t;

#define CTL_MAIN_LIMIT 2000u /* the main loop may be busy for this long, then the watchdog bites */

/* store: the memory that survives a reset. powered: the chip had no power before, so nothing can be true that is in it. */
void ctl_init(ctl_t *c, const ctl_config_t *cfg, const meas_factory_t *f, volatile keep_store_t *store, bool powered, uint32_t now);
void ctl_config(ctl_t *c, const ctl_config_t *cfg);
void ctl_tick(ctl_t *c, uint32_t now);
void ctl_host(ctl_t *c, const rkp_host_state_t *m);
/* The module link counts as alive again only with a new HOST_STATE. */
bool ctl_host_alive(const ctl_t *c);

/* Off state. ctl_off_enter: every output off, the CAN transceiver to standby. False if the expanders do not answer.
   ctl_off_poll: once a second and after every wake-up. can: a frame on the service bus was the reason. True if the board shall start. When only
   the bus wants that, the record says so (GO_BUS). */
bool ctl_off_enter(ctl_t *c);
bool ctl_off_poll(ctl_t *c, bool can);
#endif
