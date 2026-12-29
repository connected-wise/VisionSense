/* SPDX-License-Identifier: Apache-2.0 */
/* When RF-PWR switches the converter on and off. No register is used here, so tests/test_pwr.c runs the same code on a computer. */
#ifndef PWR_H
#define PWR_H
#include <stdbool.h>
#include <stdint.h>

typedef enum { PWR_OFF, PWR_WAIT, PWR_START, PWR_RUN, PWR_STOP, PWR_PAUSE, PWR_LOCK } pwr_state_t;
typedef enum {
    WHY_NONE,
    WHY_IGNITION,  /* ignition off */
    WHY_COMPUTER,  /* the computer asked for it */
    WHY_BATTERY,   /* battery low */
    WHY_HOT,
    WHY_OVERVOLTAGE,
    WHY_CURRENT,
    WHY_SWITCH,    /* the main switch does not close, or has opened */
    WHY_CONVERTER, /* no 24 V */
} pwr_why_t;

typedef struct {
    int32_t v_bat, v_out, v_24, v_ign; /* mV */
    int32_t i_bat;                     /* mA */
    int32_t t_fe;                      /* degrees at the transistors */
    bool good, fault;                  /* FE_PG and FE_FLT of the LTC4364 */
} pwr_in_t;

/* A condition and how long it has been true. */
typedef struct {
    bool on;
    uint32_t since;
} pwr_hold_t;

enum { H_IGN_ON, H_IGN_OFF, H_START, H_GOOD, H_OVER, H_CURRENT, H_SWITCH, H_CONVERTER, H_COOK, H_HOT, H_LOW, H_VERY_LOW, H_BACK, PWR_HOLDS };

typedef struct {
    pwr_state_t state;
    pwr_why_t why;
    uint32_t since;   /* begin of the state */
    uint8_t starts;   /* starts in a row that ended with a fault */
    bool ignition;
    bool host_seen;   /* since the output is on */
    uint8_t host;     /* last word of the computer, HOST_ */
    uint32_t host_at;
    pwr_hold_t hold[PWR_HOLDS];
} pwr_t;

/* resume: the controller was reset while the output was on. */
void pwr_init(pwr_t *p, bool resume, uint32_t now);
/* Once per millisecond. The result is the state of the main switch. */
bool pwr_tick(pwr_t *p, const pwr_in_t *in, uint32_t now);
/* True when nothing is going on, so the controller may sleep. */
bool pwr_idle(const pwr_t *p, uint32_t now);
/* Seconds until the supply goes at the latest, 0 when no stop is running. */
uint32_t pwr_left(const pwr_t *p, uint32_t now);

/* ---- CAN, classic frames of 8 bytes, 500 kbit/s, little endian */
#define CAN_STATUS 0x6f0u /* 10 per second: state, why, flags, starts, battery in 10 mV, battery current in 10 mA */
#define CAN_VALUES 0x6f1u /* 1 per second: converter input in 10 mV, 24 V in 10 mV, seconds left, degrees, version */
#define CAN_HOST 0x6f2u   /* from the computer, 1 per second: HOST_ word, then HOST_OFF_KEY if it wants to be switched off */
enum { HOST_NONE, HOST_RUNS, HOST_GOES_DOWN };
#define HOST_OFF_KEY 0xa5u
enum { FLAG_IGNITION = 1, FLAG_ON = 2, FLAG_GOOD = 4, FLAG_FAULT = 8, FLAG_HOST = 16, FLAG_STOP = 32 };

void pwr_host(pwr_t *p, const uint8_t *data, uint8_t len, uint32_t now);
void pwr_status(const pwr_t *p, const pwr_in_t *in, uint8_t out[8]);
void pwr_values(const pwr_t *p, const pwr_in_t *in, uint8_t version, uint32_t now, uint8_t out[8]);
#endif
