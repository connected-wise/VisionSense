/* SPDX-License-Identifier: Apache-2.0 */
/* Power logic of RK-PWR without any hardware access: when the kit runs, the order of switching, the carrier rules, the switched outputs,
   the stop loop and the faults. Source: section 12 of electronics/rk-pwr/DESIGN.md. Call pwr_tick every millisecond.
   Units: mV, mA, ms. All times may wrap. */
#ifndef PWR_H
#define PWR_H
#include <stddef.h>

#include "keep.h"
#include "rk_proto.h"
#include "rk_pwr_pins.h"

#define PWR_SWITCHES 10u  /* channels 0 to 9: lidar, radar, camera */
#define PWR_CHANNELS 13u  /* enum rkp_channel */
#define PWR_FITTED 0x3f9u /* lidar B and C are not fitted in the compact pod */
#define PWR_CAMERAS 0x300u

/* Fixed limits. "proposed" ones have no source in a document. */
#define T_START 50u               /* start condition true for this long */
#define T_PWR_EN_LOW 1000u
#define T_BUS_RISE 200u
#define T_CAR_PG 400u
#define T_CAR_SUPPLY 6000u
#define T_CAR_OFF 10000u
#define T_OS_DOWN 5000u           /* output stays on after the operating system has stopped */
#define T_CHANNEL 50u             /* between two channels */
#define T_BUS_LOW 20u
#define T_CAR_OVER 100u
#define T_LOW_CURRENT 3000u       /* docs/software-integration.md, section 3 */
#define T_NO_LOAD 5000u           /* proposed */
#define T_GAP 10u                 /* cameras off, then carrier off, then converters off. Proposed */
#define T_DISCHARGE 60000u        /* longest wait for an empty bus. Proposed */
#define T_ROW 60000u              /* a restart later than this does not count as "in a row". Proposed */
#define T_MOTION 3500u            /* no motion after three missed heartbeats. The restart rules wait for HOST_TIMEOUT */
#define T_RETRY_ROW 600000u       /* same for restarts of the bus. Proposed */
#define T_OVP_ROW 3600000u        /* same for over-voltage events. Proposed */
#define T_COOL 300000u            /* after a cut because of heat. Proposed */
#define T_BLIND 10000u            /* no measurements or no expander: orderly stop after this. Proposed */
#define T_AWAKE 10000u            /* awake with the kit off, then Stop mode. Proposed */
#define V_START_MIN 9000
#define V_START_MAX 30000         /* the surge stopper does not restart above 30.2 V */
#define V_BUS_GOOD 23000
#define V_BUS_FAIL 18000
#define V_BUS_EMPTY 15000         /* a restart into a charged bus may lift the input node, see README.md */
#define I_CAR_LOW 300             /* carrier without a running module. Proposed, measure it */
#define BUS_RETRIES 3u
#define SAG_RETRIES 10u           /* bus lost while the battery was too low or too high. Proposed */
#define OVP_EVENTS 3u
#define ADC_GAP 19u               /* a missing result counts 19, a good one takes 1 back: more than 5 % missing add up. Proposed */
#define ADC_GAP_FAULT 950u        /* 50 missing results in a row */
#define ASK_LIMIT 300000u         /* longest time that SHUTDOWN can ask for */
#define T_HOLD_ASK 600000u        /* a service hold that was asked for waits this long for the start of the kit. Proposed */

typedef enum {
    ST_IDLE = 0,
    ST_BUS = 1,      /* wait for the bus */
    ST_CARRIER = 2,  /* carrier on, wait for its power good and its supply */
    ST_CHANNELS = 3, /* sensors on, one after the other */
    ST_RUN = 4,
    ST_ASK = 5,      /* the module was asked to shut down */
    ST_OS_DOWN = 6,
    ST_CAM_OFF = 7,
    ST_CAR_OFF = 8,
    ST_BUS_OFF = 9,  /* converters off, wait for the 10 s of the carrier and an empty bus */
    ST_LOCKED = 10
} pwr_step_t;

typedef enum { CAR_OFF, CAR_RISE, CAR_SUPPLY, CAR_BOOT, CAR_UP, CAR_CAM_OFF, CAR_WAIT_DOWN } car_state_t;

typedef struct {
    uint32_t ignition_off_delay, battery_stop_delay, host_start_limit, host_restarts, shutdown_timeout, service_hold; /* ms, except the count */
    int32_t battery_stop, battery_start, ignition_threshold, carrier_limit, loop_threshold;
    uint32_t channels; /* bits of enum rkp_channel */
} pwr_config_t;

typedef struct {
    uint32_t now;
    bool adc_ok, exp_ok;
    int32_t v_bat, v_bus, v_cam, v_ign, v_loop, i_carrier, i_a, i_b, i_bat;
    bool pwr_en, fe_fault, ovp;
    uint8_t ovp_events; /* counts the rising edges of OVP, wraps */
    uint16_t flags;     /* RK_INEXP_x as read from U29 */
    uint8_t sys;        /* RK_SYSEXP_x as read from U30 */
    bool host_alive;    /* HOST_STATE within HOST_TIMEOUT */
    uint32_t host_age;  /* ms since the last HOST_STATE */
    uint8_t host_state, host_flags;
    bool service_active; /* somebody talks on the service bus */
    bool update_pending; /* a restart into a new program is close */
    uint8_t fans_on;     /* bits, from the fan control */
    uint32_t faults;     /* faults found elsewhere: fans, temperature, clock, flash */
    bool heat_off, fans_off_stop; /* bus off because of heat, orderly stop because both fans stand still */
} pwr_in_t;

typedef struct {
    bool en_main, sync, sup_ok, uart;
    uint16_t outexp; /* levels for U28 */
    uint8_t sysexp;  /* levels for the outputs of U30 */
    bool sleep;      /* Stop mode is allowed */
} pwr_out_t;

typedef struct {
    uint16_t code; /* enum rkp_event */
    uint8_t source, severity;
    int32_t value;
} pwr_event_t;
#define PWR_EVENTS 32u

typedef struct {
    uint32_t since;
    uint8_t state; /* 0 condition false, 1 waiting, 2 time over. The last one keeps the result when the clock wraps */
} pwr_hold_t;

typedef struct {
    uint8_t status; /* enum rkp_channel_status */
    uint8_t trips;
    uint32_t since;
    pwr_hold_t fault;
} pwr_channel_t;

typedef struct {
    keep_t k; /* the part that survives a restart */
    pwr_config_t cfg;
    uint32_t now, dt, step_at, car_at, bus_off_at, off_time, next_channel, ask_until, ask_end, awake_at, loop_at, vst_at;
    uint32_t faults, latched, adc_gap;
    uint8_t state, ovp_events, after; /* after: step that follows ST_BUS_OFF */
    bool first, pwr_on, ign_on, loop_closed, stop_pressed, loop_driven;
    bool host_confirmed, host_stopping, fault_stop, vst_off;
    bool sequence_fault, carrier_over, carrier_pg_fault, no_load, start_silent, bat_bad, adc_bad;
    uint32_t bat_bad_at;
    pwr_hold_t h_start, h_pwr_low, h_ign_high, h_ign_low, h_ign_delay, h_flat, h_full, h_wish, h_bus_low, h_over, h_low, h_no_load, h_carpg, h_loop_open, h_loop_closed, h_blind,
        h_host_ok, h_good_run, h_no_ovp, h_vst, h_fault[32];
    pwr_channel_t ch[PWR_SWITCHES];
    pwr_event_t events[PWR_EVENTS]; /* written by pwr_tick, read by the main loop */
    volatile uint8_t ev_in, ev_out;
    uint8_t shown_state, shown_reason;
} pwr_t;

/* k: what the last run left, NULL after a power cut. With the bus on it goes on with the outputs as they are. */
void pwr_init(pwr_t *p, const pwr_config_t *cfg, const keep_t *k, uint32_t now);
void pwr_tick(pwr_t *p, const pwr_in_t *in, pwr_out_t *out);
/* Commands of the host. The results are enum rkp_result. */
uint8_t pwr_channel_set(pwr_t *p, uint8_t channel, uint8_t action);
uint8_t pwr_shutdown(pwr_t *p, uint8_t action, uint16_t timeout_s);
/* The service hold: the carrier stays on without a host, nothing moves, the sensors stay off. console: the command came over the module UART.
   Only from there the hold can begin with the carrier on. The caller has checked the service mode. The rules are in README.md. */
uint8_t pwr_service_hold(pwr_t *p, uint8_t action, bool console);
bool pwr_held(const pwr_t *p); /* the hold is on, not only asked for */
/* service: from the service bus in service mode. Only then the lock after three over-voltage events opens. */
void pwr_fault_clear(pwr_t *p, uint32_t mask, bool service);
bool pwr_event_get(pwr_t *p, pwr_event_t *e);
/* For the messages. */
uint16_t pwr_inputs(const pwr_t *p, const pwr_in_t *in, const pwr_out_t *out);
uint16_t pwr_timer(const pwr_t *p); /* s until the power goes off, 0xffff if no stop is planned */
uint8_t pwr_channel_status(const pwr_t *p, uint8_t channel);
bool pwr_carrier_on(const pwr_t *p);
bool pwr_carrier_planned(const pwr_t *p); /* it is on, or the kit is on its way to switch it on */
bool pwr_fans_allowed(const pwr_t *p); /* the bus is up, or it shall empty itself through the fans */
static inline bool pwr_bus_on(const pwr_t *p) { return p->k.bus_on != 0u; }
/* In Stop mode, once a second or when PWR_EN changes: true if the board shall wake up. Forgets the block when the wish to run is gone. */
bool pwr_off_check(keep_t *k, const pwr_config_t *c, bool pwr_en, int32_t v_bat, int32_t v_ign);
#endif
