/* SPDX-License-Identifier: Apache-2.0 */
/* What firmware and boot loader tell each other: one record per update in the free 12 KB of the flash. A record begins with the data of
   FW_BEGIN, then every step adds one word. Two records take turns, so the last one stays until the next is complete.
   The file does not depend on the board. RK-PWR has the same flash map and can use it. */
#ifndef BOOTLOG_H
#define BOOTLOG_H
#include "rk_flash.h"

#define BL_PAGES 3u /* per record: header and 751 words. A swap of 111 pages and back needs 672 */
#define BL_TRIALS 3u

typedef enum {
    BL_NEW = 0,       /* only the header: the download slot holds an image that the loader has not looked at */
    BL_REJECTED = 1,  /* arg: rkp_fw_error */
    BL_SWAP = 2,      /* checked, the slots are being exchanged. arg: pages */
    BL_STEP = 3,      /* arg: number of the page copy that is done */
    BL_TRIAL = 4,     /* the new image is about to start. arg: 1, 2, 3 */
    BL_CONFIRMED = 5, /* the new image works */
    BL_REVERT = 6,    /* the slots are being exchanged back. arg: pages */
    BL_REVERTED = 7   /* the old image runs again */
} bl_kind_t;

typedef struct {
    uint32_t magic, sequence, image_size;
    uint32_t older_ok; /* 1: service mode was on, the image may have a lower version than the running one */
    uint8_t sha256[32], signature[64];
    uint32_t crc, reserved2; /* in the last word that is written */
} bl_header_t;
_Static_assert(sizeof(bl_header_t) == 120u, "a multiple of the flash word");

typedef struct {
    const rk_flash_t *flash;
    uint32_t base;
    int8_t area; /* 0 or 1, -1: no record */
    bl_header_t header;
    bl_kind_t phase; /* never BL_STEP */
    uint16_t arg;
    uint16_t steps; /* page copies done since BL_SWAP or BL_REVERT */
    uint32_t next;  /* place of the next word */
} bootlog_t;

/* Finds the newest record. */
void bootlog_open(bootlog_t *b, const rk_flash_t *flash, uint32_t base);
/* Starts a new record in the other area. Erases three pages, about 70 ms. */
bool bootlog_begin(bootlog_t *b, uint32_t image_size, const uint8_t sha256[32], const uint8_t signature[64], bool older_ok);
bool bootlog_add(bootlog_t *b, bl_kind_t kind, uint16_t arg);
#endif
