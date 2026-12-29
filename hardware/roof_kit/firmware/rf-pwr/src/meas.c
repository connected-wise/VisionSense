/* SPDX-License-Identifier: Apache-2.0 */
#include "meas.h"

#include <math.h>

#define RATIO_BAT 31.0f /* 300k and 10k */
#define RATIO_OUT 16.0f /* 150k and 10k */
#define RATIO_IGN 4.0f  /* 300k and 100k */
#define MA_PER_MV 20.0f /* 1 mOhm, gain 50 */

void meas(const meas_raw_t *r, uint16_t cal_vref, pwr_in_t *out)
{
    /* The supply of the converter in mV. Without a sensible reference the nominal value. */
    float vdda = r->vref > 0u ? 3000.0f * (float)cal_vref / (float)r->vref : 3300.0f;
    if (!(vdda > 2900.0f && vdda < 3700.0f))
        vdda = 3300.0f;
    const float mv = vdda / 4095.0f;

    out->v_bat = (int32_t)((float)r->v_bat * mv * RATIO_BAT);
    out->v_out = (int32_t)((float)r->v_out * mv * RATIO_OUT);
    out->v_24 = (int32_t)((float)r->v_24 * mv * RATIO_OUT);
    out->v_ign = (int32_t)((float)r->v_ign * mv * RATIO_IGN);
    out->i_bat = (int32_t)((float)r->i_bat * mv * MA_PER_MV);
    /* 10k thermistor with B 3435 below 10k. A broken or shorted one reads as hot: no start, and an orderly stop when it breaks on the road. */
    if (r->t_fe < 20u || r->t_fe > 4075u) {
        out->t_fe = MEAS_BROKEN;
        return;
    }
    const float ratio = (float)r->t_fe / (4095.0f - (float)r->t_fe);
    out->t_fe = (int32_t)(1.0f / (1.0f / 298.15f + logf(ratio) / 3435.0f) - 273.15f);
}
