/* SPDX-License-Identifier: Apache-2.0 */
#include "health.h"

#include <math.h>
#include <string.h>

uint16_t health_input_mv(uint32_t raw, uint32_t raw_ref, uint32_t ref_cal, float ratio)
{
    if (raw_ref == 0u)
        return 0;
    /* pin = raw / 4095 x VDDA, VDDA = 3000 mV x ref_cal / raw_ref */
    const float mv = (float)raw / 4095.0f * 3000.0f * (float)ref_cal / (float)raw_ref * ratio;
    return mv > 65535.0f ? 65535u : (uint16_t)(mv + 0.5f);
}

int16_t health_chip_temperature(uint32_t raw, uint32_t raw_ref, uint32_t ref_cal, uint32_t cal30, uint32_t cal130)
{
    if (raw_ref == 0u || cal130 <= cal30)
        return HEALTH_UNKNOWN;
    const float at_3v0 = (float)raw * (float)ref_cal / (float)raw_ref;
    const float t = 3000.0f + 10000.0f * (at_3v0 - (float)cal30) / (float)(cal130 - cal30);
    return t < -8000.0f || t > 20000.0f ? HEALTH_UNKNOWN : (int16_t)lrintf(t);
}

int16_t health_tmp102(const uint8_t reg[2])
{
    const int32_t steps = (int16_t)(uint16_t)(reg[0] << 8 | reg[1]) / 16;
    return (int16_t)(steps * 625 / 100);
}

void faults_init(faults_t *f, const fault_rule_t *rule, size_t count)
{
    memset(f, 0, sizeof *f);
    f->rule = rule;
    f->count = count;
}

void faults_run(faults_t *f, uint32_t cause, void (*changed)(void *ctx, uint8_t bit, uint8_t severity, bool on), void *ctx)
{
    for (size_t i = 0; i < f->count; i++) {
        const fault_rule_t *r = &f->rule[i];
        const uint32_t mask = UINT32_C(1) << r->bit;
        const bool on = (f->active & mask) != 0u, want = (cause & mask) != 0u;
        if (on == want) {
            f->time[i] = 0;
            continue;
        }
        if (++f->time[i] <= (want ? r->set_ds : r->clear_ds))
            continue;
        f->time[i] = 0;
        f->active ^= mask;
        changed(ctx, r->bit, r->severity, want);
    }
}

bool led_sync(uint8_t time_state, uint32_t ms)
{
    switch (time_state) {
    case 2: /* locked */
        return true;
    case 3: /* holdover */
        return ms % 1000u < 500u;
    case 1: /* acquiring */
        return ms % 250u < 125u;
    default:
        return ms % 2000u < 50u;
    }
}

bool led_fault(bool error, bool warning, uint32_t ms) { return error || (warning && ms % 1000u < 500u); }
