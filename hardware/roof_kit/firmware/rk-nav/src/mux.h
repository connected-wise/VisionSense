/* SPDX-License-Identifier: Apache-2.0 */
/* PPS_SEL: which PPS goes to the cable. The switch only moves while both pulses are low and none is near, so the cable sees neither a short
   nor a double pulse. Locked: the pulse of the receiver. Else the own pulse. */
#ifndef MUX_H
#define MUX_H
#include "timebase.h"

typedef struct {
    bool own; /* the level for PPS_SEL */
} mux_t;

static inline void mux_init(mux_t *m) { m->own = false; }

/* Call it with interrupts off, right after both pins were read. True: write m->own to the pin now. aligned: both pulses mean the same second. */
static inline bool mux_poll(mux_t *m, const tb_line_t *l, bool aligned, uint64_t now, bool gnss_level, bool own_level)
{
    const bool want_own = !(l->state == TB_LOCKED && aligned);
    const int64_t in = (int64_t)(now - l->edge); /* both pulses are 100 ms wide */

    if (want_own == m->own || gnss_level || own_level || in < (int64_t)(150u * TB_MS) || in > (int64_t)(900u * TB_MS))
        return false;
    m->own = want_own;
    return true;
}
#endif
