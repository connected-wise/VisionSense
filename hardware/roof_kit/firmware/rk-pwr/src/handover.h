/* SPDX-License-Identifier: Apache-2.0 */
/* What the first code after a reset learns from the record in keep.h, and what the boot loader writes into it for the program. No register
   access, so the host tests run the same steps as the chip. Order: handover_read, then EN_MAIN and the other pins, then handover_take.
   The boot loader ends with handover_give. */
#ifndef HANDOVER_H
#define HANDOVER_H
#include "keep.h"

#define CAUSE_NOT_SET 0xffu
#define GO_START 1u /* keep.go: start the program without another check */
#define GO_STAY 2u  /* stay in the boot loader and wait for a program */
#define GO_BUS 3u   /* from the program: only a frame on the service bus has ended the sleep, the kit stays off. No try of a new program */

typedef struct {
    keep_t k;
    bool known;          /* the record was good and the chip kept its supply */
    bool same;           /* no new restart: the boot loader has reset the chip itself, or has just started the program */
    uint8_t cause, slot; /* enum rkp_reset_cause, enum rkp_slot */
    uint8_t go;          /* for the boot loader: what the record asked for */
} early_t;

/* power: the reset came from the supply. Converters and expanders had none either, so the record is erased, also when the SRAM has kept it. */
void handover_read(early_t *e, volatile keep_store_t *s, bool loader, bool power);
void handover_take(early_t *e, volatile keep_store_t *s, bool loader, uint8_t cause);
/* Tells the program where it comes from and why the chip was reset. go: 0 the program starts now, GO_START the chip is reset once more. */
void handover_give(early_t *e, volatile keep_store_t *s, uint8_t slot, uint8_t go);
#endif
