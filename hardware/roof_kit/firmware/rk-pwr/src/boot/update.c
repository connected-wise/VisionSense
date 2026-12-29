/* SPDX-License-Identifier: Apache-2.0 */
#include "update.h"

#include <string.h>

#include "ed25519.h"
#include "rk_crc32.h"
#include "rk_fw_info.h"
#include "rk_version.h"

static void enter(update_t *u, uint8_t state, uint8_t error)
{
    u->state = state;
    u->error = error;
    u->changed = true;
}

static uint8_t fail(update_t *u, uint8_t error)
{
    enter(u, RKP_FW_STATE_FAILED, error);
    return RKP_RESULT_FAILED;
}

void update_init(update_t *u, const slots_t *slots, bool backup)
{
    memset(u, 0, sizeof *u);
    u->slots = *slots;
    u->backup = backup;
}

bool update_changed(update_t *u)
{
    const bool c = u->changed;
    u->changed = false;
    return c;
}

rkp_fw_status_t update_status(const update_t *u)
{
    return (rkp_fw_status_t){.state = u->state, .error = u->error, .next_offset = u->next, .image_size = u->want.image_size};
}

uint8_t update_begin(update_t *u, const rkp_fw_begin_t *m, bool older_ok, uint32_t now)
{
    rk_store_t store;
    boot_record_t r;

    if (u->state == RKP_FW_STATE_VERIFYING)
        return RKP_RESULT_BUSY;
    /* The host asks for the same image again after a break of the link: go on where it stopped. */
    if ((u->state == RKP_FW_STATE_RECEIVING || u->state == RKP_FW_STATE_ERASING) && memcmp(m, &u->want, sizeof *m) == 0) {
        u->older_ok = older_ok;
        u->last = now;
        u->changed = true;
        return RKP_RESULT_OK;
    }
    boot_record_load(u->slots.flash, &store, &r);
    if (r.state != BOOT_IDLE && u->backup)
        return RKP_RESULT_NOT_NOW; /* the running program is on trial itself. The OLD slot is still needed */
    u->want = *m;
    u->older_ok = older_ok;
    u->next = 0;
    if (m->target != u->slots.board) {
        (void)fail(u, RKP_FW_ERROR_WRONG_TARGET);
        return RKP_RESULT_BAD_VALUE;
    }
    if (m->image_size > SLOT_IMAGE_MAX || m->image_size < RK_FW_INFO_OFFSET + sizeof(rk_fw_info_t)) {
        (void)fail(u, RKP_FW_ERROR_TOO_LARGE);
        return RKP_RESULT_BAD_VALUE;
    }
    u->page = 0;
    u->crc = 0;
    u->last = now;
    u->copying = false;
    sha256_init(&u->sha);
    enter(u, RKP_FW_STATE_ERASING, RKP_FW_ERROR_NONE);
    return RKP_RESULT_OK;
}

uint8_t update_data(update_t *u, const rkp_fw_data_t *m, uint32_t now)
{
    uint8_t buf[sizeof m->data];

    if (u->state == RKP_FW_STATE_ERASING)
        return RKP_RESULT_BUSY;
    if (u->state != RKP_FW_STATE_RECEIVING)
        return RKP_RESULT_NOT_NOW;
    if (m->offset != u->next) {
        u->changed = true; /* FW_STATUS tells the host where to go on */
        return RKP_RESULT_BAD_VALUE;
    }
    const uint32_t left = u->want.image_size - u->next;
    if (m->data_len == 0u || m->data_len > left || m->data_len > sizeof buf || (m->data_len % RK_FLASH_WORD != 0u && m->data_len != left))
        return RKP_RESULT_BAD_VALUE;
    const size_t whole = ((size_t)m->data_len + RK_FLASH_WORD - 1u) / RK_FLASH_WORD * RK_FLASH_WORD;
    memset(buf, 0xff, sizeof buf);
    memcpy(buf, m->data, m->data_len);
    if (u->slots.flash->program(u->slots.flash->ctx, SLOT_NEW_ADDR + u->next, buf, whole) != 0)
        return fail(u, RKP_FW_ERROR_FLASH);
    sha256_add(&u->sha, m->data, m->data_len);
    u->crc = rk_crc32(u->crc, m->data, m->data_len);
    u->next += m->data_len;
    u->last = now;
    return RKP_RESULT_OK;
}

uint8_t update_end(update_t *u, const rkp_fw_end_t *m, uint32_t now)
{
    if (m->action == RKP_FW_ACTION_ABORT) {
        if (u->state == RKP_FW_STATE_VERIFYING)
            return RKP_RESULT_BUSY;
        u->next = 0;
        u->want.image_size = 0;
        enter(u, RKP_FW_STATE_IDLE, RKP_FW_ERROR_NONE);
        return RKP_RESULT_OK;
    }
    if (m->action != RKP_FW_ACTION_VERIFY_AND_USE)
        return RKP_RESULT_BAD_VALUE;
    if (u->state != RKP_FW_STATE_RECEIVING || u->next != u->want.image_size)
        return RKP_RESULT_NOT_NOW;
    u->last = now;
    enter(u, RKP_FW_STATE_VERIFYING, RKP_FW_ERROR_NONE);
    return RKP_RESULT_OK;
}

/* Enough of rk_fw_info_t to see that the image belongs to this board and to the RUN slot. */
static bool fits(const update_t *u)
{
    uint32_t w[7];
    uint8_t board;

    return u->slots.flash->read(u->slots.flash->ctx, SLOT_NEW_ADDR + RK_FW_INFO_OFFSET, w, sizeof w) == 0 &&
           u->slots.flash->read(u->slots.flash->ctx, SLOT_NEW_ADDR + RK_FW_INFO_OFFSET + 4u, &board, 1) == 0 && w[0] == RK_FW_MAGIC && board == u->slots.board &&
           w[5] == u->want.image_size && w[6] == SLOT_RUN_ADDR;
}

static void verify(update_t *u)
{
    uint8_t hash[32];
    slot_trailer_t t;

    sha256_end(&u->sha, hash);
    if (memcmp(hash, u->want.sha256, sizeof hash) != 0) {
        (void)fail(u, RKP_FW_ERROR_HASH);
        return;
    }
    if (!fits(u)) {
        (void)fail(u, RKP_FW_ERROR_WRONG_TARGET);
        return;
    }
    u->slots.alive();
    if (!ed25519_verify(u->slots.public_key, hash, sizeof hash, u->want.signature)) {
        (void)fail(u, RKP_FW_ERROR_SIGNATURE);
        return;
    }
    if (!u->older_ok && rk_version_older(u->slots.flash, SLOT_NEW_ADDR, SLOT_RUN_ADDR)) {
        (void)fail(u, RKP_FW_ERROR_OLDER); /* without the trailer the slot does not count as a program */
        return;
    }
    slot_trailer_fill(&t, u->slots.board, u->want.image_size, u->crc, hash, u->want.signature);
    if (u->slots.flash->program(u->slots.flash->ctx, SLOT_NEW_ADDR + SLOT_IMAGE_MAX, &t, sizeof t) != 0 || !slot_good(&u->slots, SLOT_NEW_ADDR, &t)) {
        (void)fail(u, RKP_FW_ERROR_FLASH);
        return;
    }
    u->page = 0;
    u->copying = true;
}

static void keep_old(update_t *u)
{
    slot_trailer_t t;
    int r = 0;

    if (u->backup && (u->page != 0u || slot_good(&u->slots, SLOT_RUN_ADDR, &t)))
        r = slot_copy_step(&u->slots, SLOT_RUN_ADDR, SLOT_OLD_ADDR, &u->page);
    if (r < 0)
        (void)fail(u, RKP_FW_ERROR_FLASH);
    else if (r == 0)
        enter(u, RKP_FW_STATE_READY, RKP_FW_ERROR_NONE);
}

void update_poll(update_t *u, uint32_t now)
{
    switch (u->state) {
    case RKP_FW_STATE_ERASING: {
        /* The trailer goes first: from now on the slot does not count as a program. */
        const uint32_t addr = u->page == 0u ? SLOT_NEW_ADDR + SLOT_IMAGE_MAX : SLOT_NEW_ADDR + (u->page - 1u) * SLOT_PAGE;
        if (!rk_flash_blank(u->slots.flash, addr, SLOT_PAGE) && u->slots.flash->erase(u->slots.flash->ctx, addr) != 0) {
            (void)fail(u, RKP_FW_ERROR_FLASH);
            break;
        }
        u->page++;
        u->last = now;
        if ((u->page - 1u) * SLOT_PAGE >= u->want.image_size)
            enter(u, RKP_FW_STATE_RECEIVING, RKP_FW_ERROR_NONE);
        break;
    }
    case RKP_FW_STATE_RECEIVING:
        if (now - u->last > UPDATE_TIMEOUT)
            (void)fail(u, RKP_FW_ERROR_TIMEOUT);
        break;
    case RKP_FW_STATE_VERIFYING:
        if (u->copying)
            keep_old(u);
        else
            verify(u);
        break;
    default:
        break;
    }
}

bool update_install(update_t *u)
{
    rk_store_t store;
    boot_record_t r;
    slot_trailer_t t;

    if (u->state != RKP_FW_STATE_READY || !slot_good(&u->slots, SLOT_NEW_ADDR, &t))
        return false;
    boot_record_load(u->slots.flash, &store, &r);
    r.state = BOOT_INSTALL;
    r.tries = 0;
    r.result = BOOT_NOTHING;
    r.older_ok = u->older_ok ? 1u : 0u;
    return boot_record_save(&store, &r);
}
