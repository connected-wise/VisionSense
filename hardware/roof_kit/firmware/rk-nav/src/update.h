/* SPDX-License-Identifier: Apache-2.0 */
/* Takes a new image over the link: FW_BEGIN, FW_DATA, FW_END. Writes it to the download slot, checks its hash, its information block and
   that it is not older than the running one, and leaves a record for the boot loader, which checks the signature. The running image is not touched here. Used by firmware and loader. */
#ifndef UPDATE_H
#define UPDATE_H
#include "bootlog.h"
#include "rk_proto.h"
#include "sha256.h"

#define UPDATE_TIMEOUT_MS 120000u
#define UPDATE_HASH_STEP 2048u /* bytes per call of update_poll, about 0.3 ms */

typedef struct {
    const rk_flash_t *flash;
    uint32_t slot, slot_bytes, app_start; /* app_start is the run slot */
    uint8_t board;
    uint8_t state, error; /* enum rkp_fw_state, rkp_fw_error */
    uint32_t next_offset, image_size;
    uint8_t sha256[32], signature[64];
    uint32_t at; /* erased or hashed so far */
    sha256_t hash;
    uint32_t last_ms;
    bool changed;  /* FW_STATUS must be sent */
    bool older_ok; /* service mode was on with the last FW_BEGIN */
    bootlog_t *log;
} update_t;

/* The last page of a slot stays free, the loader needs it for the exchange. */
void update_init(update_t *u, bootlog_t *log, uint32_t slot, uint32_t slot_bytes, uint32_t app_start, uint8_t board);
/* FW_BEGIN, FW_DATA and FW_END. Returns an rkp_result. older_ok: service mode is on for the link of this command. Only FW_BEGIN looks at it:
   the image may then have a lower version than the running one. */
uint8_t update_command(update_t *u, uint8_t type, const uint8_t *payload, size_t len, bool older_ok, uint32_t now_ms);
/* One page erase or one part of the hash per call. */
void update_poll(update_t *u, uint32_t now_ms);
void update_status(const update_t *u, rkp_fw_status_t *m);
#endif
