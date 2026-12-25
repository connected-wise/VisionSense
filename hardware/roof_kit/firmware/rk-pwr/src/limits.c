/* SPDX-License-Identifier: Apache-2.0 */
#include "limits.h"

#include <string.h>

#include "rk_proto.h"

void limits_init(limits_t *l, uint32_t now)
{
    memset(l, 0, sizeof *l);
    l->step_at = l->cool_at = l->no_fans_at = l->air_at = now;
    l->module_power = POWER_NONE;
}

static uint32_t lowest(uint32_t a, uint32_t b) { return a < b ? a : b; }

/* No sensor sees the ambient air. The chip sensor gives the air at the board, which is 23 to 26 K above the ambient air at full load. */
static uint32_t air_limit(limits_t *l, const limits_in_t *in, uint32_t full)
{
    if (in->t_chip == TEMP_UNKNOWN)
        return full;
    const int32_t air = in->t_chip - CHIP_RISE;
    if (!l->air_valid) {
        l->air_valid = true;
        l->air = air;
        l->air_at = in->now;
    } else if (in->now - l->air_at >= 1000u) {
        l->air_at = in->now;
        const int32_t step = air - l->air;
        l->air += step > -16 && step < 16 ? (step > 0) - (step < 0) : step / 16; /* 16 s, the air changes slowly */
    }
    if (l->air <= AIR_START)
        return full;
    const uint32_t less = (uint32_t)(l->air - AIR_START) * AIR_SLOPE / 100u;
    /* Steps of 1 W, so that the request does not change every second. */
    return less + POWER_NO_FANS >= full ? POWER_NO_FANS : (full - less) / 10u * 10u;
}

static void thermistors(limits_t *l, const limits_in_t *in, uint32_t full)
{
    const int32_t t[3] = {in->t_a, in->t_b, in->t_fe};
    int32_t hottest = INT32_MIN;
    bool bad = false;

    for (unsigned i = 0; i < 3u; i++) {
        if (t[i] == TEMP_UNKNOWN)
            bad = true;
        else if (t[i] > hottest)
            hottest = t[i];
    }
    l->bad_count = bad ? (uint8_t)(l->bad_count + (l->bad_count < 200u ? 1u : 0u)) : 0u;
    l->sensor_bad = l->bad_count >= 200u;
    l->too_hot_count = hottest > in->t_off ? (uint8_t)(l->too_hot_count + (l->too_hot_count < 100u ? 1u : 0u)) : 0u;
    l->too_hot = l->too_hot_count >= 100u;

    if (hottest > in->t_reduce) {
        l->cool_at = in->now;
        if (!l->hot) {
            l->hot = true;
            l->hot_limit = full > 100u + POWER_NO_FANS ? full - 100u : POWER_NO_FANS;
            l->step_at = in->now;
        } else if (in->now - l->step_at >= 30000u) {
            l->step_at = in->now;
            l->hot_limit = l->hot_limit > 100u + POWER_NO_FANS ? l->hot_limit - 100u : POWER_NO_FANS;
        }
    } else if (hottest > in->t_reduce - 500) {
        l->cool_at = in->now;
    } else if (l->hot && in->now - l->cool_at >= 60000u) {
        l->cool_at = in->now;
        l->hot_limit += 50u;
        if (l->hot_limit >= full)
            l->hot = false;
    }
}

void limits_tick(limits_t *l, const limits_in_t *in)
{
    const bool t5000 = in->module_type == RKP_MODULE_TYPE_T5000;
    const uint32_t full = t5000 ? POWER_T5000 : POWER_T4000; /* an unknown module counts as the small one */
    const unsigned stopped = (in->stopped[0] ? 1u : 0u) + (in->stopped[1] ? 1u : 0u);
    uint32_t power = full;
    uint8_t reason = RKP_POWER_REASON_NONE;

    if (!in->power) {
        limits_init(l, in->now);
        return;
    }
    thermistors(l, in, full);
    const uint32_t air = air_limit(l, in, full);
    if (air < power) {
        power = air;
        reason = RKP_POWER_REASON_OVER_TEMPERATURE;
    }
    if (l->hot && l->hot_limit < power) {
        power = l->hot_limit;
        reason = RKP_POWER_REASON_OVER_TEMPERATURE;
    }
    const uint32_t one = lowest(in->one_fan[t5000 ? 1 : 0], full);
    if ((stopped == 1u || l->sensor_bad) && one < power) { /* a broken sensor could hide a hot converter: same limit */
        power = one;
        reason = stopped == 1u ? RKP_POWER_REASON_FANS_STOPPED : RKP_POWER_REASON_OVER_TEMPERATURE;
    }
    if (in->cold && POWER_COLD < power) {
        power = POWER_COLD;
        reason = RKP_POWER_REASON_FANS_STOPPED;
    }
    l->request = reason != RKP_POWER_REASON_NONE ? RKP_LIMIT_REQUEST_REDUCE : RKP_LIMIT_REQUEST_NORMAL;

    const bool standing = in->speed == 0xffffu || in->speed < SPEED_STANDING;
    if (stopped == 2u) {
        power = lowest(power, in->speed != 0xffffu && in->speed >= SPEED_FAST ? (t5000 ? 800u : 600u) : POWER_NO_FANS);
        reason = RKP_POWER_REASON_FANS_STOPPED;
        l->request = standing ? RKP_LIMIT_REQUEST_SHUT_DOWN : RKP_LIMIT_REQUEST_REDUCE;
    }
    if (stopped != 2u || !standing) {
        l->no_fans = false;
    } else if (!l->no_fans) {
        l->no_fans = true;
        l->no_fans_at = in->now;
    }
    l->fans_stop = l->no_fans && (l->fans_stop || in->now - l->no_fans_at >= FANS_GRACE);
    l->reason = reason;
    /* The standing limit of T5000 goes out with request NORMAL. */
    l->module_power = reason == RKP_POWER_REASON_NONE && !t5000 ? POWER_NONE : (uint16_t)power;
}
