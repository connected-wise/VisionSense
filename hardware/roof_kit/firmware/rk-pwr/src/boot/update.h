/* SPDX-License-Identifier: Apache-2.0 */
/* Receives a new program into the NEW slot: FW_BEGIN, FW_DATA, FW_END. Checks the hash and the signature, keeps the running program in the
   OLD slot, then waits for the restart. Nothing here touches the RUN slot. Used by the program and by the recovery mode of the boot loader. */
#ifndef UPDATE_H
#define UPDATE_H
#include "rk_proto.h"
#include "sha2.h"
#include "slots.h"

#define UPDATE_TIMEOUT 60000u /* ms without data, then the update has failed */

typedef struct {
    slots_t slots;
    sha256_t sha;
    rkp_fw_begin_t want;
    uint32_t next, page, last, crc;
    uint8_t state, error; /* enum rkp_fw_state, enum rkp_fw_error */
    bool backup, copying, changed, older_ok;
} update_t;

/* backup: keep the running program in the OLD slot. The boot loader has none that is worth it. */
void update_init(update_t *u, const slots_t *slots, bool backup);
/* The results are enum rkp_result. older_ok: service mode is on for the link of this message, so the version may be lower than the running one. */
uint8_t update_begin(update_t *u, const rkp_fw_begin_t *m, bool older_ok, uint32_t now);
uint8_t update_data(update_t *u, const rkp_fw_data_t *m, uint32_t now);
uint8_t update_end(update_t *u, const rkp_fw_end_t *m, uint32_t now);
/* The slow work in pieces of one page, about 25 ms. The check of the signature is one piece too. */
void update_poll(update_t *u, uint32_t now);
/* True once after every change of state. Then send update_status. */
bool update_changed(update_t *u);
rkp_fw_status_t update_status(const update_t *u);
/* After READY: tells the boot loader to install it with the next start. */
bool update_install(update_t *u);
#endif
