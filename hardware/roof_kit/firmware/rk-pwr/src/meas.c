/* SPDX-License-Identifier: Apache-2.0 */
#include "meas.h"

#include <math.h>
#include <string.h>

#define MONITOR(name, mux, channel, scale) [(mux) * 8 + (channel)] = (scale),
static const float scale[MEAS_MONITORS] = {RK_PWR_MUX_TABLE(MONITOR)}; /* uV per mA */
#define ZERO_MAX 30.0f /* mV. More than this is no offset but a fault, and stays visible */

void meas_init(meas_t *m, const meas_factory_t *f)
{
    memset(m, 0, sizeof *m);
    m->f = *f;
    m->t_a = m->t_b = m->t_fe = m->t_chip = INT32_MAX;
    for (unsigned i = 0; i < MEAS_MONITORS; i++)
        m->gain[i] = 1.0f;
}

int32_t meas_ntc(uint16_t counts)
{
    if (counts < 40u || counts > 4030u) /* above 175 C or below -47 C: shorted or open */
        return INT32_MAX;
    const float r = RK_NTC_PULLUP * (float)counts / (float)(ADC_FULL - counts);
    const float t = 1.0f / (1.0f / 298.15f + logf(r / RK_NTC_R25) / RK_NTC_B) - 273.15f;
    return (int32_t)(t * 100.0f);
}

static int32_t chip_temperature(const meas_t *m, uint16_t counts)
{
    if (m->f.temp110 <= m->f.temp30 || counts == 0u)
        return INT32_MAX;
    /* The factory values belong to 3.0 V. */
    const float at3v = (float)counts * (float)m->vdda / 3000.0f;
    const float t = 30.0f + 80.0f * (at3v - (float)m->f.temp30) / (float)(m->f.temp110 - m->f.temp30);
    return t > -60.0f && t < 160.0f ? (int32_t)(t * 100.0f) : INT32_MAX;
}

static void monitor(meas_t *m, unsigned n, uint16_t counts, float mv, uint32_t off, bool powered)
{
    const float pin = (float)counts * mv;

    if (!powered) {
        m->i[n] = 0;
        m->seen &= ~(UINT32_C(1) << n);
        return;
    }
    if ((off >> n & 1u) != 0u && pin < ZERO_MAX)
        m->zero[n] += (pin - m->zero[n]) * 0.05f;
    const float x = (pin - m->zero[n]) * 1000.0f / scale[n] * m->gain[n];
    /* Two samples: takes out single peaks and still follows within 16 ms. */
    m->mean[n] = (m->seen >> n & 1u) != 0u ? m->mean[n] + (x - m->mean[n]) * 0.5f : x;
    m->seen |= UINT32_C(1) << n;
    m->i[n] = m->mean[n] > 0.0f ? (int32_t)(m->mean[n] + 0.5f) : 0;
}

void meas_update(meas_t *m, const meas_raw_t *r, uint32_t off, bool powered)
{
    m->vdda = r->vref != 0u ? (int32_t)(3000uL * m->f.vref / r->vref) : 0;
    m->ok = m->vdda > 3000 && m->vdda < 3600;
    if (!m->ok)
        return; /* the old values stay, the caller looks at ok */
    const float mv = (float)m->vdda / (float)ADC_FULL; /* mV per count at the pin */

    m->v_bat = (int32_t)((float)r->v_bat * mv * RK_V_BAT_RATIO);
    m->v_prot = (int32_t)((float)r->v_prot * mv * RK_V_PROT_RATIO);
    m->v_bus = (int32_t)((float)r->v_bus * mv * RK_V_23_RATIO);
    m->v_cam = (int32_t)((float)r->v_cam * mv * RK_V_12_RATIO);
    m->v_loop = (int32_t)((float)r->stop * mv * RK_STOP_STATE_RATIO);
    m->v_ign = (int32_t)((float)r->ign * mv * RK_IGN_ADC_RATIO * (m->cabin ? 5.0f : 1.0f));
    m->t_chip = chip_temperature(m, r->temp);
    m->t_a = powered ? meas_ntc(r->t_a) : INT32_MAX;
    m->t_b = powered ? meas_ntc(r->t_b) : INT32_MAX;
    m->t_fe = powered ? meas_ntc(r->t_fe) : INT32_MAX;
    monitor(m, r->channel, r->mux[0], mv, off, powered);
    monitor(m, 8u + r->channel, r->mux[1], mv, off, powered);
}
