/* SPDX-License-Identifier: Apache-2.0 */
/* The three program slots and the decision which program starts. Used by the boot loader and, for the download, by the program.

   RUN  0x08008000  112 KB  the program that runs
   NEW  0x08040000  112 KB  download
   OLD  0x0805c000  112 KB  copy of the last good program
   Every slot has the image from its start and a trailer in its last page. NEW and OLD lie together in the download slot of the common
   flash map, so an image can have 110 KB here instead of 224 KB.

   No step destroys the only good copy: RUN is written only while NEW and OLD are complete, or while OLD is complete. Every copy can be
   repeated from its start. The state in the boot record changes after the copy, never before. */
#ifndef SLOTS_H
#define SLOTS_H
#include "rk_store.h"

#define SLOT_RUN_ADDR 0x08008000u
#define SLOT_NEW_ADDR 0x08040000u
#define SLOT_OLD_ADDR 0x0805c000u
#define SLOT_SIZE (112u * 1024u)
#define SLOT_PAGE 2048u
#define SLOT_IMAGE_MAX (SLOT_SIZE - SLOT_PAGE)
#define BOOT_RECORD_A 0x0807d000u
#define BOOT_RECORD_B 0x0807d800u
#define BOOT_TRIES 3u

typedef struct {
    uint32_t magic, board, size, crc32; /* crc32 over the image */
    uint8_t sha256[32], signature[64];
    uint32_t reserved, crc; /* crc over this block */
} slot_trailer_t;
_Static_assert(sizeof(slot_trailer_t) == 120u, "multiple of 8");

enum { BOOT_IDLE = 0, BOOT_INSTALL = 1, BOOT_TRIAL = 2, BOOT_REVERT = 3 };
/* Result of the last update, also the value of the event UPDATE. The program adds 4 (on trial) and 5 (restart into the boot loader). */
enum { BOOT_NOTHING = 0, BOOT_CONFIRMED = 1, BOOT_REVERTED = 2, BOOT_REFUSED = 3, BOOT_NO_WAY_BACK = 6 };
typedef struct {
    uint8_t state, tries, result;
    uint8_t older_ok; /* with BOOT_INSTALL: service mode was on, the new program may have a lower version than the running one */
    uint32_t updates; /* counts the installed programs */
} boot_record_t;

typedef enum { BOOT_GO_RUN, BOOT_GO_TRIAL, BOOT_GO_PREVIOUS, BOOT_GO_BARE, BOOT_GO_RECOVERY } boot_go_t;

typedef struct {
    const rk_flash_t *flash;
    uint8_t board;
    const uint8_t *public_key; /* 32 bytes */
    void (*alive)(void);       /* serves the watchdog, called at least once per page */
    void (*fast)(void);        /* called once before long work: raise the clock */
    bool no_try;               /* the kit is off and stays off: this start says nothing about a program on trial */
    bool worked;               /* set when something was copied or checked with the signature */
} slots_t;

void slot_trailer_fill(slot_trailer_t *t, uint8_t board, uint32_t size, uint32_t crc32, const uint8_t sha256[32], const uint8_t signature[64]);
/* Reads the trailer. False if there is none. */
bool slot_trailer(const slots_t *s, uint32_t slot, slot_trailer_t *t);
/* Trailer and check sum of the image. */
bool slot_good(const slots_t *s, uint32_t slot, slot_trailer_t *t);
/* Also the hash, and the signature over the hash. */
bool slot_signed(slots_t *s, uint32_t slot, slot_trailer_t *t);
/* Copies one slot over another. Pages that are equal already are left alone, the trailer goes first and comes last. */
bool slot_copy(slots_t *s, uint32_t from, uint32_t to);
/* One page of the same copy, for a program that has other work to do: 0 finished, 1 call again, -1 error. page starts with 0. */
int slot_copy_step(slots_t *s, uint32_t from, uint32_t to, uint32_t *page);

void boot_record_load(const rk_flash_t *f, rk_store_t *store, boot_record_t *r);
bool boot_record_save(rk_store_t *store, const boot_record_t *r);
/* Finishes an interrupted update, goes back to the old program after BOOT_TRIES tries without boot_confirm, repairs a damaged RUN slot. */
boot_go_t boot_decide(slots_t *s);
/* From the program: it works, keep it. Called with the kit running. */
bool boot_confirm(const rk_flash_t *f);
#endif
