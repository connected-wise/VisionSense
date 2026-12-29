/* SPDX-License-Identifier: Apache-2.0 */
#include "update.h"

#include <string.h>

#include "rk_fw_info.h"
#include "rk_version.h"

static void set_state(update_t *u, uint8_t state, uint8_t error)
{
    u->state = state;
    u->error = error;
    u->changed = true;
}

void update_init(update_t *u, bootlog_t *log, uint32_t slot, uint32_t slot_bytes, uint32_t app_start, uint8_t board)
{
    memset(u, 0, sizeof *u);
    u->flash = log->flash;
    u->log = log;
    u->slot = slot;
    u->slot_bytes = slot_bytes;
    u->app_start = app_start;
    u->board = board;
    if (log->area >= 0) { /* how the last update ended */
        u->image_size = log->header.image_size;
        if (log->phase == BL_REJECTED)
            set_state(u, RKP_FW_STATE_FAILED, (uint8_t)log->arg);
        else if (log->phase == BL_NEW)
            set_state(u, RKP_FW_STATE_READY, RKP_FW_ERROR_NONE);
    }
}

static uint8_t begin(update_t *u, const uint8_t *payload, size_t len, bool older_ok, uint32_t now_ms)
{
    rkp_fw_begin_t m;

    if (rkp_fw_begin_decode(&m, payload, len) != RKP_OK)
        return RKP_RESULT_BAD_VALUE;
    if (u->state == RKP_FW_STATE_VERIFYING)
        return RKP_RESULT_BUSY;
    if (m.target != u->board) {
        set_state(u, RKP_FW_STATE_FAILED, RKP_FW_ERROR_WRONG_TARGET);
        return RKP_RESULT_BAD_VALUE;
    }
    if (m.image_size < 1024u || m.image_size > u->slot_bytes - u->flash->page_size) {
        set_state(u, RKP_FW_STATE_FAILED, RKP_FW_ERROR_TOO_LARGE);
        return RKP_RESULT_BAD_VALUE;
    }
    u->last_ms = now_ms;
    u->older_ok = older_ok;
    if ((u->state == RKP_FW_STATE_RECEIVING || u->state == RKP_FW_STATE_ERASING) && u->image_size == m.image_size &&
        memcmp(u->sha256, m.sha256, sizeof u->sha256) == 0) { /* the same image again: go on after a break of the link */
        memcpy(u->signature, m.signature, sizeof u->signature);
        u->changed = true;
        return RKP_RESULT_OK;
    }
    u->image_size = m.image_size;
    memcpy(u->sha256, m.sha256, sizeof u->sha256);
    memcpy(u->signature, m.signature, sizeof u->signature);
    u->next_offset = 0;
    u->at = 0;
    set_state(u, RKP_FW_STATE_ERASING, RKP_FW_ERROR_NONE);
    return RKP_RESULT_OK;
}

static uint8_t data(update_t *u, const uint8_t *payload, size_t len, uint32_t now_ms)
{
    rkp_fw_data_t m;
    uint8_t buf[232 + 8];

    if (rkp_fw_data_decode(&m, payload, len) != RKP_OK || m.data_len == 0u)
        return RKP_RESULT_BAD_VALUE;
    if (u->state != RKP_FW_STATE_RECEIVING)
        return u->state == RKP_FW_STATE_ERASING ? RKP_RESULT_BUSY : RKP_RESULT_NOT_NOW;
    u->last_ms = now_ms;
    if (m.offset + m.data_len <= u->next_offset && m.offset % 8u == 0u) /* its ACK was lost */
        return RKP_RESULT_OK;
    const bool last = m.offset + m.data_len == u->image_size;
    if (m.offset != u->next_offset || m.data_len > u->image_size - m.offset || (m.data_len % 8u != 0u && !last)) {
        u->error = RKP_FW_ERROR_OFFSET; /* the transfer stays alive, FW_STATUS names the right place */
        u->changed = true;
        return RKP_RESULT_BAD_VALUE;
    }
    const size_t whole = (m.data_len + 7u) / 8u * 8u;
    memset(buf, 0xff, sizeof buf);
    memcpy(buf, m.data, m.data_len);
    if (u->flash->program(u->flash->ctx, u->slot + m.offset, buf, whole) != 0) {
        set_state(u, RKP_FW_STATE_FAILED, RKP_FW_ERROR_FLASH);
        return RKP_RESULT_FAILED;
    }
    u->error = RKP_FW_ERROR_NONE;
    u->next_offset = last ? u->image_size : m.offset + (uint32_t)whole;
    return RKP_RESULT_OK;
}

static uint8_t end(update_t *u, const uint8_t *payload, size_t len, uint32_t now_ms)
{
    rkp_fw_end_t m;

    if (rkp_fw_end_decode(&m, payload, len) != RKP_OK || m.action > RKP_FW_ACTION_VERIFY_AND_USE)
        return RKP_RESULT_BAD_VALUE;
    if (m.action == RKP_FW_ACTION_ABORT) {
        if (u->state == RKP_FW_STATE_READY || u->state == RKP_FW_STATE_VERIFYING)
            return RKP_RESULT_NOT_NOW; /* the record for the loader is written, or about to be */
        set_state(u, RKP_FW_STATE_IDLE, RKP_FW_ERROR_NONE);
        return RKP_RESULT_OK;
    }
    if (u->state != RKP_FW_STATE_RECEIVING || u->next_offset != u->image_size)
        return RKP_RESULT_NOT_NOW;
    sha256_init(&u->hash);
    u->at = 0;
    u->last_ms = now_ms;
    set_state(u, RKP_FW_STATE_VERIFYING, RKP_FW_ERROR_NONE);
    return RKP_RESULT_OK;
}

uint8_t update_command(update_t *u, uint8_t type, const uint8_t *payload, size_t len, bool older_ok, uint32_t now_ms)
{
    switch (type) {
    case RKP_ID_FW_BEGIN:
        return begin(u, payload, len, older_ok, now_ms);
    case RKP_ID_FW_DATA:
        return data(u, payload, len, now_ms);
    case RKP_ID_FW_END:
        return end(u, payload, len, now_ms);
    default:
        return RKP_RESULT_UNKNOWN;
    }
}

/* rk_fw_info_t has pointers, so the words are read one by one. */
static uint8_t check_info(const update_t *u)
{
    uint32_t w[8];
    if (u->flash->read(u->flash->ctx, u->slot + RK_FW_INFO_OFFSET, w, sizeof w) != 0)
        return RKP_FW_ERROR_FLASH;
    if (w[0] != RK_FW_MAGIC || (w[1] & 0xffu) != u->board || w[6] != u->app_start)
        return RKP_FW_ERROR_WRONG_TARGET;
    return w[5] == u->image_size ? RKP_FW_ERROR_NONE : RKP_FW_ERROR_HASH;
}

void update_poll(update_t *u, uint32_t now_ms)
{
    const uint32_t page = u->flash->page_size;

    if (u->state == RKP_FW_STATE_ERASING) {
        if (u->flash->erase(u->flash->ctx, u->slot + u->at) != 0) {
            set_state(u, RKP_FW_STATE_FAILED, RKP_FW_ERROR_FLASH);
            return;
        }
        u->at += page;
        if (u->at >= u->image_size) {
            u->last_ms = now_ms;
            set_state(u, RKP_FW_STATE_RECEIVING, RKP_FW_ERROR_NONE);
        }
    } else if (u->state == RKP_FW_STATE_VERIFYING) {
        uint8_t buf[256], got[32];
        uint32_t left = UPDATE_HASH_STEP;
        while (left != 0u && u->at < u->image_size) {
            const uint32_t n = u->image_size - u->at < sizeof buf ? u->image_size - u->at : (uint32_t)sizeof buf;
            if (u->flash->read(u->flash->ctx, u->slot + u->at, buf, n) != 0) {
                set_state(u, RKP_FW_STATE_FAILED, RKP_FW_ERROR_FLASH);
                return;
            }
            sha256_add(&u->hash, buf, n);
            u->at += n;
            left -= (uint32_t)sizeof buf;
        }
        if (u->at < u->image_size)
            return;
        sha256_end(&u->hash, got);
        uint8_t e = memcmp(got, u->sha256, sizeof got) != 0 ? (uint8_t)RKP_FW_ERROR_HASH : check_info(u);
        if (e == RKP_FW_ERROR_NONE && !u->older_ok && rk_version_older(u->flash, u->slot, u->app_start))
            e = RKP_FW_ERROR_OLDER;
        if (e == RKP_FW_ERROR_NONE && !bootlog_begin(u->log, u->image_size, u->sha256, u->signature, u->older_ok))
            e = RKP_FW_ERROR_FLASH;
        set_state(u, e == RKP_FW_ERROR_NONE ? RKP_FW_STATE_READY : RKP_FW_STATE_FAILED, e);
    } else if (u->state == RKP_FW_STATE_RECEIVING && now_ms - u->last_ms > UPDATE_TIMEOUT_MS) {
        set_state(u, RKP_FW_STATE_FAILED, RKP_FW_ERROR_TIMEOUT);
    }
}

void update_status(const update_t *u, rkp_fw_status_t *m)
{
    *m = (rkp_fw_status_t){.state = u->state, .error = u->error, .next_offset = u->next_offset, .image_size = u->image_size};
}
