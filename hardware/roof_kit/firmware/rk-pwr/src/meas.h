/* SPDX-License-Identifier: Apache-2.0 */
/* From ADC counts to mV, mA and 0.01 C, with the calibration: VDDA from the internal reference, zero of the current monitors while their
   output is off, gain of each monitor from the end of line test (parameters GAIN_x). */
#ifndef MEAS_H
#define MEAS_H
#include <stdbool.h>
#include <stdint.h>

#include "rk_pwr_pins.h"

#define MEAS_MONITORS 16u
#define ADC_FULL 4095
enum { X_IMON_LID0, X_IMON_LID1, X_IMON_LID2, X_IMON_RAD0, X_IMON_RAD1, X_IMON_RAD2, X_IMON_RAD3, X_IMON_RAD4, X_IMON_CAM0, X_IMON_CAM1, X_IMON_FAN0, X_IMON_FAN1,
       X_IMON_CAR, X_IMON_A, X_IMON_B, X_IMON_BAT }; /* order of RK_PWR_MUX_TABLE: multiplexer A, then B */

/* One scan of both converters, 12 bit. */
typedef struct {
    uint16_t v_bat, v_prot, v_bus, v_cam, t_a, t_b, t_fe, stop, ign, vref, temp, mux[2];
    uint8_t channel; /* of both multiplexers */
} meas_raw_t;

/* Values that the maker of the chip has stored. */
typedef struct {
    uint16_t vref;         /* counts at 3.0 V */
    uint16_t temp30, temp130;
} meas_factory_t;

typedef struct {
    int32_t vdda, v_bat, v_prot, v_bus, v_cam, v_ign, v_loop; /* mV at the source */
    int32_t i[MEAS_MONITORS]; /* mA */
    int32_t t_a, t_b, t_fe, t_chip; /* 0.01 C, INT32_MAX if unknown */
    bool ok; /* VDDA is plausible */
    /* internal */
    meas_factory_t f;
    float zero[MEAS_MONITORS]; /* mV at the pin */
    float mean[MEAS_MONITORS];
    float gain[MEAS_MONITORS];
    uint32_t seen; /* monitors that have a value */
    bool cabin; /* RK-CAB sends 0.2 V per volt of ignition */
} meas_t;

void meas_init(meas_t *m, const meas_factory_t *f);
/* off: bit per monitor whose output is off while the monitors have power. Then its value is the zero.
   powered: +3V3S is up. Without it the monitors and thermistors give nothing. */
void meas_update(meas_t *m, const meas_raw_t *r, uint32_t off, bool powered);
/* 0.01 C of an NTC against ground with a pull-up, from counts. INT32_MAX: open or shorted. */
int32_t meas_ntc(uint16_t counts);
#endif
