/* SPDX-License-Identifier: Apache-2.0 */
#include "fans.h"

#include <string.h>

/* Straight line from (t0, 30 %) to (t1, 100 %). The points are proposals, they need the first thermal test. */
static uint32_t curve(int32_t t, int32_t t0, int32_t t1)
{
    if (t == TEMP_UNKNOWN || t <= t0)
        return FAN_MIN_DUTY;
    if (t >= t1)
        return 100;
    return FAN_MIN_DUTY + (uint32_t)((100 - (int32_t)FAN_MIN_DUTY) * (t - t0) / (t1 - t0));
}

void fans_init(fans_t *f, uint32_t now)
{
    memset(f, 0, sizeof *f);
    f->since[0] = f->since[1] = f->good_at[0] = f->good_at[1] = now;
}

void fans_adopt(fans_t *f, unsigned on, uint32_t now)
{
    fans_init(f, now);
    f->warm = on != 0u;
    f->on[0] = f->powered[0] = (on & 1u) != 0u;
    f->on[1] = f->powered[1] = (on & 2u) != 0u;
}

void fans_tick(fans_t *f, const fans_in_t *in)
{
    const int32_t t = in->t_host != TEMP_UNKNOWN ? in->t_host : in->t_own;

    f->host_temp = in->t_host != TEMP_UNKNOWN;
    if (!in->power) {
        const bool stopped[2] = {f->stopped[0], f->stopped[1]};
        fans_init(f, in->now);
        f->stopped[0] = stopped[0]; /* a broken fan stays known until it turns again */
        f->stopped[1] = stopped[1];
        return;
    }
    if (t == TEMP_UNKNOWN || t > FAN_WARM)
        f->warm = true; /* without any sensor the fans run: heat is the greater danger */
    else if (t < FAN_COLD)
        f->warm = false;
    f->cold = !f->warm;

    uint32_t duty = curve(in->t_host, 4500, 7000);
    const uint32_t own = curve(in->t_own, 6000, 9000);
    if (own > duty)
        duty = own;
    if (in->request <= 100u && in->request > duty)
        duty = in->request;
    f->full = f->stopped[0] || f->stopped[1] || (in->host_was_alive && !in->host_alive) || (in->t_host == TEMP_UNKNOWN && in->t_own == TEMP_UNKNOWN);
    if (f->full)
        duty = 100;

    for (unsigned i = 0; i < 2u; i++) {
        const bool turns = in->rpm[i] >= FAN_MIN_RPM && !in->trip[i];
        f->duty[i] = f->warm ? (uint8_t)duty : 0u;
        if (!f->warm) {
            f->on[i] = f->powered[i] = false;
            f->since[i] = in->now;
            continue;
        }
        if (!f->powered[i]) { /* first start, or the pause after a stop is over */
            if (!f->stopped[i] || in->now - f->since[i] >= FAN_RETRY || f->since[i] == f->good_at[i]) {
                f->on[i] = f->powered[i] = true;
                f->since[i] = f->good_at[i] = in->now;
            }
            continue;
        }
        if (turns) {
            f->good_at[i] = in->now;
            if (in->now - f->since[i] >= 1000u)
                f->stopped[i] = false;
        } else if (in->now - f->since[i] >= FAN_SPIN_UP && in->now - f->good_at[i] >= FAN_LOST) {
            f->stopped[i] = true;
            f->on[i] = f->powered[i] = false; /* blocked by ice or broken: current off, next try after the pause */
            f->since[i] = in->now;
            f->good_at[i] = in->now - 1u;
        }
    }
}
