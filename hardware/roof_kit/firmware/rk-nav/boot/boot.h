/* SPDX-License-Identifier: Apache-2.0 */
/* The decision of the boot loader: check a new image, exchange the two slots page by page, start it on trial, go back if it does not
   confirm itself. Every step may be cut by a loss of power. No hardware access here, tests/test_boot.c runs it on a model of the flash. */
#ifndef BOOT_H
#define BOOT_H
#include "bootlog.h"

typedef struct {
    const rk_flash_t *flash; /* must reach both slots */
    uint32_t run, download, slot_bytes, log;
    uint8_t board;
    const uint8_t *key; /* public key, 32 bytes */
    void (*alive)(void *ctx); /* serves the watchdog, called at least every 100 ms */
    void *ctx;
} boot_t;

typedef enum { BOOT_NOTHING = -1, BOOT_RUN = 1, BOOT_TRIAL = 2, BOOT_PREVIOUS = 3 } boot_result_t; /* same numbers as enum rkp_slot */

/* Does all waiting work and says what to start. BOOT_NOTHING: there is no good image, stay in the loader. */
boot_result_t boot_decide(const boot_t *b);
/* True if the slot holds an image for this board that is linked for the run slot. size may be NULL. */
bool boot_image_ok(const boot_t *b, uint32_t slot, uint32_t *size);
#endif
