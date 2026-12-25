/* SPDX-License-Identifier: Apache-2.0 */
/* Conversions of the measured values, fault bits with delays, and the two LEDs. No hardware access. */
#ifndef HEALTH_H
#define HEALTH_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HEALTH_UNKNOWN 0x7fff

/* Proposals, no part of the documents gives fault limits. The converter stops near 7.6 V and the board gets 12 V less one diode (DESIGN.md). */
#define INPUT_LOW_MV 10000u
#define INPUT_HIGH_MV 13500u
#define BOARD_HOT 8500 /* 0.01 C, receiver and microcontroller are made for 85 C around them */
#define CHIP_HOT 10000

/* VDDA is found from the internal reference, so a wrong 3.3 V does not change the result. raw and raw_ref have 12 bits. */
uint16_t health_input_mv(uint32_t raw, uint32_t raw_ref, uint32_t ref_cal, float ratio);
/* Internal sensor: calibration values at 30 C and 130 C, all at 3.0 V. */
int16_t health_chip_temperature(uint32_t raw, uint32_t raw_ref, uint32_t ref_cal, uint32_t cal30, uint32_t cal130);
/* TMP102: two bytes of the temperature register, 12 bits with 0.0625 C. */
int16_t health_tmp102(const uint8_t reg[2]);

typedef struct {
    uint8_t bit;      /* in the fault word */
    uint8_t severity; /* enum rkp_level */
    uint16_t set_ds, clear_ds; /* how long the cause must be there or gone, 0.1 s */
} fault_rule_t;
typedef struct {
    const fault_rule_t *rule;
    size_t count;
    uint32_t active; /* fault word */
    uint16_t time[32];
} faults_t;
void faults_init(faults_t *f, const fault_rule_t *rule, size_t count);
/* Every 100 ms. cause has the same bits as the fault word. changed is called once for every bit that has changed. */
void faults_run(faults_t *f, uint32_t cause, void (*changed)(void *ctx, uint8_t bit, uint8_t severity, bool on), void *ctx);

/* SYNC: on when locked, 1 Hz blink in holdover, 4 Hz blink while acquiring, a short flash every 2 s in free run.
   FAULT: on for an error, 1 Hz blink for a warning. */
bool led_sync(uint8_t time_state, uint32_t ms);
bool led_fault(bool error, bool warning, uint32_t ms);
#endif
