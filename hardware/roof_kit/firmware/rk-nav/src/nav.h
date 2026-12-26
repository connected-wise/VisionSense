/* SPDX-License-Identifier: Apache-2.0 */
/* The whole firmware above the registers: supply sequence, time base, trigger, IMU, receiver, health, link and update work together here.
   main.c gives the hardware functions, tests/test_nav.c gives a simulated board. */
#ifndef NAV_H
#define NAV_H
#include "bootlog.h"
#include "gnss.h"
#include "health.h"
#include "imu.h"
#include "mux.h"
#include "pulse.h"
#include "rk_node.h"
#include "timebase.h"
#include "update.h"

enum { NAV_TRIGGER, NAV_OWN_PPS, NAV_CHANNELS };
#define NAV_WAITING 8u /* trigger edges that wait for their stamp from the receiver */

typedef struct {
    void *ctx;
    uint64_t (*tick)(void *ctx); /* the 170 MHz timer, 64 bits, 0 at the start of the board. Also from interrupts */
    uint32_t (*lock)(void *ctx); /* interrupts off */
    void (*unlock)(void *ctx, uint32_t state);
    void (*compare)(void *ctx, unsigned channel, pulse_order_t order); /* sets the next edge of a compare channel. Interrupts are off */
    void (*pps_capture)(void *ctx, bool on);
    void (*supply)(void *ctx, bool on);  /* 3V3A_EN */
    void (*outputs)(void *ctx, bool on); /* pins towards receiver and IMU: run mode or inputs */
    bool (*power_good)(void *ctx);
    void (*pps_levels)(void *ctx, bool *gnss, bool *own);
    void (*pps_select)(void *ctx, bool own);
    void (*leds)(void *ctx, bool sync, bool fault);
    bool (*link_send)(void *ctx, const uint8_t *data, size_t len);
    uint64_t (*link_uptime_ns)(void *ctx); /* clock of the receive time stamps of the link */
    bool (*gnss_send)(void *ctx, unsigned port, const uint8_t *data, size_t len);
    void (*gnss_baud)(void *ctx, unsigned port, uint32_t baud);
    void (*gnss_reset)(void *ctx, bool low);
    size_t (*gnss_read)(void *ctx, unsigned port, uint8_t *data, size_t cap);
    void (*restart)(void *ctx, uint8_t mode); /* enum rkp_reset_mode, after the ACK has left */
    void (*load)(void *ctx, uint8_t *cpu, uint16_t *stack_free);
    imu_hw_t imu;
} nav_hw_t;

typedef struct {
    uint8_t cause, slot, major, minor;
    uint16_t patch;
    uint32_t build_id;
    uint8_t uid[12];
    uint32_t faults; /* bits CLOCK, SETTINGS and FLASH found by main.c */
} nav_start_t;

typedef struct {
    const nav_hw_t *hw;
    rk_node_config_t node_config;
    rk_node_t node;
    rk_params_t *params;
    rk_evlog_t *events;
    uint32_t start_faults;
    uint32_t now; /* ms */
    /* supply */
    enum { RAIL_WAIT, RAIL_GOOD, RAIL_OFF } rail;
    uint32_t rail_since, rail_good_since, rail_drops;
    /* time */
    timebase_t time;
    tb_line_t line; /* used by the interrupts */
    pulse_t pulse[NAV_CHANNELS];
    mux_t mux;
    volatile uint32_t pps_edges; /* since the last check */
    volatile bool pps_storm; /* too many edges, the capture is off */
    bool pps_noise;          /* the same at the last look for faults */
    bool pps_on;
    uint32_t pps_seen; /* ms */
    pulse_edge_t own_edge;
    bool own_edge_valid;
    int32_t phase_error;
    uint32_t phase_at; /* ms, 0: never */
    int8_t phase_votes;
    int32_t phase_seconds, label_offset; /* s */
    uint32_t rejected_event;
    uint32_t acquire_since; /* ms */
    /* trigger */
    struct {
        pulse_edge_t edge;
        uint64_t stamp; /* TAI ns from the receiver, 0: not yet */
        uint32_t at;    /* ms */
    } waiting[NAV_WAITING];
    uint8_t waiting_count;
    uint32_t late_seen, late_at;
    /* IMU */
    imu_t imu;
    volatile uint32_t imu_edges;
    uint32_t imu_range_at;
    /* receiver */
    gnss_t gnss;
    gnss_hw_t gnss_hw;
    uint16_t gnss_resets_seen;
    uint32_t corrections_at, corrections_lost;
    uint8_t raw[240];
    size_t raw_len;
    uint32_t raw_at;
    /* health */
    uint16_t input_mv;
    int16_t board_temperature, chip_temperature;
    bool temp_sensor_lost;
    faults_t faults;
    uint32_t cause;
    uint32_t next_fault, next_health;
    /* update */
    bootlog_t *boot; /* NULL without a boot loader */
    update_t update;
    bool unconfirmed;
    uint32_t reset_at, start_ms;
    uint8_t reset_mode;
} nav_t;

void nav_init(nav_t *n, const nav_hw_t *hw, const nav_start_t *start, rk_params_t *params, rk_evlog_t *events, bootlog_t *boot, uint32_t now_ms);
/* Main loop, every 1 to 2 ms. */
void nav_poll(nav_t *n, uint32_t now_ms);
void nav_link_rx(nav_t *n, const uint8_t *data, size_t len, uint64_t rx_uptime_ns, uint32_t now_ms);
/* New measured values. HEALTH_UNKNOWN for a temperature that is not there. */
void nav_measured(nav_t *n, uint16_t input_mv, int16_t board, int16_t chip);

/* Interrupts, all on the same priority. */
void nav_isr_pps(nav_t *n, uint64_t tick);
void nav_isr_imu(nav_t *n, uint64_t tick, uint32_t missed);
void nav_isr_compare(nav_t *n, unsigned channel);

/* Header time of a tick and its RKP_FLAG_x. */
uint64_t nav_stamp(const nav_t *n, uint64_t tick, uint8_t *flags);
#endif
