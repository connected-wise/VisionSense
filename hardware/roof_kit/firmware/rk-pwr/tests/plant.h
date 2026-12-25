/* SPDX-License-Identifier: Apache-2.0 */
/* The board, the vehicle and the module as a simulation with steps of 1 ms. It implements src/hw.h, so the whole program above the
   registers runs in it: control tick, protocol, settings, event log. The numbers come from electronics/rk-pwr/DESIGN.md where it has them. */
#ifndef PLANT_H
#define PLANT_H
#include "app.h"
#include "handover.h"

typedef struct {
    /* ---- vehicle, set by the test */
    float battery;        /* V, without load */
    bool pwr_en;          /* level at PB9 */
    float ignition;       /* V at J11 pin 8 */
    bool loop_wired, loop_closed;
    float ambient_noise;
    /* ---- faults, set by the test */
    bool pg_a_low, pg_b_low, pg_12_low, pg_a_high; /* stuck */
    bool phase_dead;      /* the converters do not deliver */
    bool bus_short;
    unsigned shorted;     /* bit per output 0 to 9, 10 and 11 fans */
    bool car_short, car_no_pg;
    float car_extra;      /* A */
    float quiet;          /* A, what is left of the load on the bus when everything is off */
    bool vst_short;
    unsigned mon_open;    /* bit per monitor: reads 0 */
    bool i2c_stuck, i2c_free_after_pulses, adc_dead;
    unsigned adc_every;   /* every n-th result is missing, 0 none */
    unsigned i2c_errors;  /* so many transfers fail */
    int ntc[3];           /* 0.01 C, NTC_OPEN, NTC_SHORT */
    int chip;             /* 0.01 C */
    bool fan_stuck[2];
    float ovp_kick;       /* V, one time */
    bool ovp_cut_dead;
    /* ---- module, set by the test */
    unsigned boot_ms, down_ms; /* time to boot, time to stop */
    bool module_dead, module_hung, module_ignores; /* never boots, stops talking now but draws current, does not react to a shutdown request */
    bool permit, host_fault;
    int module_temp;      /* 0.01 C */
    uint16_t speed;
    uint8_t module_type, fan_request;
    /* ---- state */
    uint64_t ms;          /* since the start of the simulation */
    float bus, cam, prot, en_hold;
    bool en, fe_on, cut, ovp, converter;
    uint32_t en_low_ms, ovp_ms, conv_ms, fe_ms;
    bool car_on, car_pg;
    uint32_t car_on_ms, car_off_ms, cam_off_ms;
    enum { MOD_OFF, MOD_BOOT, MOD_READY, MOD_STOPPING, MOD_HALTED } module;
    uint32_t module_ms, module_said;
    float i_car, i_bat, i_ch[12];
    bool ch_on[12], ch_flt[12];
    uint32_t ch_ms[12];
    float rpm[2];
    /* chip */
    bool alive, asleep, reset_now;
    uint32_t boot_left, mcu_ms, start_ms, start_time, sleep_ms, wdt_ms;
    unsigned resets, sleeps, restarts_update;
    bool held;   /* EN_MAIN is high from the first microseconds of the boot loader */
    bool woke;   /* the first code after the reset has run */
    bool loader; /* a boot loader decides about the program first */
    uint8_t cause;
    /* pins */
    bool pin_en, pin_sup_ok, pin_sync, pin_uart;
    uint8_t duty[2], mux, ovp_events;
    bool pwm_reset;
    bool scan_started;
    unsigned scans;
    meas_raw_t scan;
    /* expanders */
    struct {
        uint16_t out, dir, pull_en, pull_sel;
    } exp[3];
    unsigned i2c_transfers;
    /* counters for the checks */
    unsigned car_starts, en_starts, cam_before_ready, car_early, events[1024], faults_seen;
    uint32_t faults, latched, min_car_off;
    rkp_pwr_state_t state;
    rkp_pwr_limit_t limit;
    rkp_pwr_channels_t channels;
    rkp_pwr_thermal_t thermal;
    rkp_pwr_rails_t rails;
    rkp_fw_status_t fw;
    rkp_info_t info;
    rkp_ack_t ack;
    unsigned acks, infos;
    uint32_t car_i_ms;
    uint32_t not_ready_ms; /* the module is not ready or does not permit motion */
    const char *broken; /* the first rule that did not hold */
    uint64_t broken_at;
    bool quiet_rules;
} plant_t;

#define NTC_OPEN 99999
#define NTC_SHORT 99998

extern plant_t P;
extern app_t A;
extern keep_store_t K;
extern early_t E; /* what the code before the program has found */
extern uint8_t F[512 * 1024]; /* flash */

/* Battery at 12.6 V, no ignition wire, no stop switch, kit off, chip without power. */
void plant_new(void);
void plant_power(void);     /* battery connected: the chip starts */
void plant_run(uint32_t ms);
/* Until the step is reached, false after limit ms. */
bool plant_until(uint8_t step, uint32_t limit);
void plant_reset(uint8_t cause); /* enum rkp_reset_cause */
/* The chip and the expanders lose their supply for so long. The SRAM loses its contents, or keeps them after a short dip. */
void plant_brown_out(uint32_t ms, bool sram_lost);
/* Messages of the module. */
void plant_say(uint8_t type, const uint8_t *payload, size_t len);
void plant_can(uint8_t type, const uint8_t *payload, size_t len);
void plant_cabin(void); /* one frame of RK-CAB on the bus */
unsigned plant_event(uint16_t code); /* how often the module or the bus has seen it */
bool plant_output(unsigned n);       /* level of the enable, after the expander */
bool plant_contact(void);            /* the contact at J14, "motion permitted" for the vehicle */
/* flash model */
extern long flash_steps_left; /* power cut after so many 8 byte words or page erases, -1 never */
extern long flash_erases;     /* pages erased since the start of the test */
extern const rk_flash_t flash_model;
void flash_erase_all(void);

#define SAY(NAME, name, ...) \
    do { \
        const rkp_##name##_t m_ = __VA_ARGS__; \
        uint8_t p_[RKP_PAYLOAD_MAX]; \
        const int n_ = rkp_##name##_encode(&m_, p_, sizeof p_); \
        plant_say(RKP_ID_##NAME, p_, (size_t)n_); \
    } while (0)
#define SAY_CAN(NAME, name, ...) \
    do { \
        const rkp_##name##_t m_ = __VA_ARGS__; \
        uint8_t p_[RKP_PAYLOAD_MAX]; \
        const int n_ = rkp_##name##_encode(&m_, p_, sizeof p_); \
        plant_can(RKP_ID_##NAME, p_, (size_t)n_); \
    } while (0)
#endif
