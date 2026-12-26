/* SPDX-License-Identifier: Apache-2.0 */
#include "handover.h"

#include "rk_proto.h"

void handover_read(early_t *e, volatile keep_store_t *s, bool loader, bool power)
{
    keep_t *k = &e->k;

    /* Before anything else uses it: keep_save writes only one copy, so an old one with a higher number would win later. */
    if (power)
        keep_erase(s);
    e->known = keep_load(s, k);
    if (!e->known)
        *k = (keep_t){.reset_cause = CAUSE_NOT_SET};
    e->same = loader ? k->go == GO_START || k->go == GO_STAY : k->loader != 0u;
    if (!e->same && k->bus_on != 0u && k->starts < UINT8_MAX)
        k->starts++;
}

void handover_take(early_t *e, volatile keep_store_t *s, bool loader, uint8_t cause)
{
    keep_t *k = &e->k;

    e->cause = e->same && k->reset_cause != CAUSE_NOT_SET ? k->reset_cause : cause;
    e->slot = e->same ? k->slot : (uint8_t)RKP_SLOT_NO_LOADER;
    e->go = loader ? k->go : 0u;
    k->loader = 0;
    k->go = 0;
    k->slot = RKP_SLOT_NO_LOADER;
    k->reset_cause = CAUSE_NOT_SET;
    if (e->known) /* without power before, the program has nothing to remember yet */
        keep_save(s, k);
}

void handover_give(early_t *e, volatile keep_store_t *s, uint8_t slot, uint8_t go)
{
    e->k.slot = slot;
    e->k.reset_cause = e->cause;
    e->k.go = go;
    e->k.loader = go == 0u ? 1u : 0u;
    keep_save(s, &e->k);
}
