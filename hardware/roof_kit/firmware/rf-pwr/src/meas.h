/* SPDX-License-Identifier: Apache-2.0 */
/* From converter steps to millivolts, milliamperes and degrees. Dividers and shunt as in electronics/rf-pwr/rf_pwr.py. */
#ifndef MEAS_H
#define MEAS_H
#include "pwr.h"

typedef struct {
    uint16_t vref, v_bat, v_out, v_24, v_ign, i_bat, t_fe;
} meas_raw_t;
#define MEAS_BROKEN 110 /* degrees shown for a broken thermistor, between the limits HOT and COOK of pwr.c */
/* cal_vref: factory value of the internal reference at 3.0 V. */
void meas(const meas_raw_t *r, uint16_t cal_vref, pwr_in_t *out);
#endif
