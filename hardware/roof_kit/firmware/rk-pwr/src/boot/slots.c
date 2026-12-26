/* SPDX-License-Identifier: Apache-2.0 */
#include "slots.h"

#include <string.h>

#include "ed25519.h"
#include "rk_crc32.h"
#include "rk_fw_info.h"
#include "rk_version.h"
#include "sha2.h"

#define TRAILER_MAGIC 0x54464b52u /* the bytes R K F T */
#define TRAILER_AT SLOT_IMAGE_MAX

void slot_trailer_fill(slot_trailer_t *t, uint8_t board, uint32_t size, uint32_t crc32, const uint8_t sha256[32], const uint8_t signature[64])
{
    *t = (slot_trailer_t){.magic = TRAILER_MAGIC, .board = board, .size = size, .crc32 = crc32};
    memcpy(t->sha256, sha256, sizeof t->sha256);
    memcpy(t->signature, signature, sizeof t->signature);
    t->crc = rk_crc32(0, t, offsetof(slot_trailer_t, crc));
}

bool slot_trailer(const slots_t *s, uint32_t slot, slot_trailer_t *t)
{
    return s->flash->read(s->flash->ctx, slot + TRAILER_AT, t, sizeof *t) == 0 && t->magic == TRAILER_MAGIC && t->crc == rk_crc32(0, t, offsetof(slot_trailer_t, crc)) &&
           t->board == s->board && t->size >= RK_FW_INFO_OFFSET + sizeof(uint32_t) && t->size <= SLOT_IMAGE_MAX;
}

static bool walk(const slots_t *s, uint32_t slot, uint32_t size, uint32_t *crc, sha256_t *sha)
{
    uint8_t buf[256];

    *crc = 0;
    for (uint32_t at = 0; at < size; at += (uint32_t)sizeof buf) {
        const size_t n = size - at < sizeof buf ? size - at : sizeof buf;
        if (at % SLOT_PAGE == 0u)
            s->alive();
        if (s->flash->read(s->flash->ctx, slot + at, buf, n) != 0)
            return false;
        *crc = rk_crc32(*crc, buf, n);
        if (sha != NULL)
            sha256_add(sha, buf, n);
    }
    return true;
}

bool slot_good(const slots_t *s, uint32_t slot, slot_trailer_t *t)
{
    uint32_t crc;
    return slot_trailer(s, slot, t) && walk(s, slot, t->size, &crc, NULL) && crc == t->crc32;
}

bool slot_signed(slots_t *s, uint32_t slot, slot_trailer_t *t)
{
    sha256_t sha;
    uint8_t hash[32];
    uint32_t crc;

    if (!slot_trailer(s, slot, t))
        return false;
    s->fast();
    s->worked = true;
    sha256_init(&sha);
    if (!walk(s, slot, t->size, &crc, &sha) || crc != t->crc32)
        return false;
    sha256_end(&sha, hash);
    s->alive();
    const bool good = memcmp(hash, t->sha256, sizeof hash) == 0 && ed25519_verify(s->public_key, hash, sizeof hash, t->signature);
    s->alive();
    return good;
}

/* True if the page of the target has the content of the source already. */
static bool same_page(const slots_t *s, uint32_t from, uint32_t to)
{
    uint8_t a[128], b[128];

    for (uint32_t at = 0; at < SLOT_PAGE; at += (uint32_t)sizeof a) {
        if (s->flash->read(s->flash->ctx, from + at, a, sizeof a) != 0 || s->flash->read(s->flash->ctx, to + at, b, sizeof b) != 0 || memcmp(a, b, sizeof a) != 0)
            return false;
    }
    return true;
}

static bool copy_page(const slots_t *s, uint32_t from, uint32_t to)
{
    uint8_t buf[128];

    s->alive();
    if (same_page(s, from, to))
        return true;
    if (s->flash->erase(s->flash->ctx, to) != 0)
        return false;
    for (uint32_t at = 0; at < SLOT_PAGE; at += (uint32_t)sizeof buf) {
        if (s->flash->read(s->flash->ctx, from + at, buf, sizeof buf) != 0 || s->flash->program(s->flash->ctx, to + at, buf, sizeof buf) != 0)
            return false;
    }
    return same_page(s, from, to);
}

int slot_copy_step(slots_t *s, uint32_t from, uint32_t to, uint32_t *page)
{
    slot_trailer_t t;

    if (!slot_trailer(s, from, &t))
        return -1;
    const uint32_t pages = (t.size + SLOT_PAGE - 1u) / SLOT_PAGE;
    if (*page == 0u) {
        s->alive();
        if (same_page(s, from + TRAILER_AT, to + TRAILER_AT) && slot_good(s, to, &t))
            return 0; /* all there */
        if (s->flash->erase(s->flash->ctx, to + TRAILER_AT) != 0) /* from here on the target does not count as a program */
            return -1;
    }
    if (*page < pages) {
        if (!copy_page(s, from + *page * SLOT_PAGE, to + *page * SLOT_PAGE))
            return -1;
        (*page)++;
        return 1;
    }
    return copy_page(s, from + TRAILER_AT, to + TRAILER_AT) && slot_good(s, to, &t) ? 0 : -1;
}

bool slot_copy(slots_t *s, uint32_t from, uint32_t to)
{
    uint32_t page = 0;
    int r;

    s->fast();
    s->worked = true;
    while ((r = slot_copy_step(s, from, to, &page)) == 1) {
    }
    return r == 0;
}

/* ------------------------------------------------------------------ boot record */
void boot_record_load(const rk_flash_t *f, rk_store_t *store, boot_record_t *r)
{
    size_t len;

    rk_store_init(store, f, BOOT_RECORD_A, BOOT_RECORD_B);
    if (rk_store_load(store, r, sizeof *r, &len) < 0 || len != sizeof *r || r->state > BOOT_REVERT)
        *r = (boot_record_t){0};
}

bool boot_record_save(rk_store_t *store, const boot_record_t *r) { return rk_store_save(store, r, sizeof *r) == RK_STORE_OK; }

bool boot_confirm(const rk_flash_t *f)
{
    rk_store_t store;
    boot_record_t r;

    boot_record_load(f, &store, &r);
    if (r.state != BOOT_TRIAL)
        return true;
    r.state = BOOT_IDLE;
    r.result = BOOT_CONFIRMED;
    r.updates++;
    return boot_record_save(&store, &r);
}

/* A program without trailer, written over SWD: vector table and information block must fit. */
static bool bare(const slots_t *s)
{
    uint32_t v[2];
    struct {
        uint32_t magic;
        uint8_t board;
    } info;

    return s->flash->read(s->flash->ctx, SLOT_RUN_ADDR, v, sizeof v) == 0 && s->flash->read(s->flash->ctx, SLOT_RUN_ADDR + RK_FW_INFO_OFFSET, &info, sizeof info) == 0 &&
           info.magic == RK_FW_MAGIC && info.board == s->board && v[0] > 0x20000000u && v[0] <= 0x20018000u && (v[1] & 1u) != 0u && v[1] >= SLOT_RUN_ADDR &&
           v[1] < SLOT_RUN_ADDR + SLOT_IMAGE_MAX && rk_flash_blank(s->flash, SLOT_RUN_ADDR + TRAILER_AT, sizeof(slot_trailer_t));
}

/* RUN goes to OLD if it is a good program that OLD does not have, and if it is not the new one already. */
static bool backup(slots_t *s, const slot_trailer_t *new_one)
{
    slot_trailer_t run, old;

    if (!slot_good(s, SLOT_RUN_ADDR, &run) || memcmp(run.sha256, new_one->sha256, sizeof run.sha256) == 0)
        return true;
    if (slot_good(s, SLOT_OLD_ADDR, &old) && memcmp(run.sha256, old.sha256, sizeof run.sha256) == 0)
        return true;
    return slot_copy(s, SLOT_RUN_ADDR, SLOT_OLD_ADDR);
}

static bool revert(slots_t *s, rk_store_t *store, boot_record_t *r)
{
    slot_trailer_t t;

    /* Without a copy of the old program there is no way back, for example when it came over SWD without a trailer. The new one stays then,
       and the update is over. Else FW_BEGIN would be refused for ever. */
    if (r->state != BOOT_IDLE && !slot_good(s, SLOT_OLD_ADDR, &t) && slot_good(s, SLOT_RUN_ADDR, &t)) {
        r->state = BOOT_IDLE;
        r->tries = 0;
        r->result = BOOT_NO_WAY_BACK;
        (void)boot_record_save(store, r);
        return false;
    }
    r->state = BOOT_REVERT;
    (void)boot_record_save(store, r);
    if (!slot_good(s, SLOT_OLD_ADDR, &t) || !slot_copy(s, SLOT_OLD_ADDR, SLOT_RUN_ADDR))
        return false;
    r->state = BOOT_IDLE;
    r->tries = 0;
    r->result = BOOT_REVERTED;
    (void)boot_record_save(store, r);
    return true;
}

static bool install(slots_t *s, rk_store_t *store, boot_record_t *r)
{
    slot_trailer_t t;
    /* Only for an update. When RUN is damaged, any good program is better than none. */
    const bool refused = r->state == BOOT_INSTALL && r->older_ok == 0u && rk_version_older(s->flash, SLOT_NEW_ADDR, SLOT_RUN_ADDR);

    if (refused || !slot_signed(s, SLOT_NEW_ADDR, &t) || !backup(s, &t)) {
        r->state = BOOT_IDLE;
        r->result = BOOT_REFUSED;
        (void)boot_record_save(store, r);
        return false;
    }
    if (!slot_copy(s, SLOT_NEW_ADDR, SLOT_RUN_ADDR))
        return false; /* the state stays: the next start tries again */
    r->state = BOOT_TRIAL;
    r->tries = 0;
    return boot_record_save(store, r);
}

boot_go_t boot_decide(slots_t *s)
{
    rk_store_t store;
    boot_record_t r;
    slot_trailer_t t;

    s->worked = false;
    boot_record_load(s->flash, &store, &r);
    if (r.state == BOOT_INSTALL)
        (void)install(s, &store, &r);
    if (r.state == BOOT_REVERT && revert(s, &store, &r))
        return BOOT_GO_PREVIOUS;
    const bool good = slot_good(s, SLOT_RUN_ADDR, &t);
    if (r.state == BOOT_TRIAL) {
        if (good && r.tries < BOOT_TRIES) {
            if (s->no_try)
                return BOOT_GO_TRIAL;
            r.tries++;
            /* Without this count a program that crashes would start for ever. */
            if (boot_record_save(&store, &r))
                return BOOT_GO_TRIAL;
        }
        if (revert(s, &store, &r))
            return BOOT_GO_PREVIOUS;
    }
    if (good)
        return BOOT_GO_RUN;
    /* RUN is damaged. The old program first, because it has worked before. */
    if (revert(s, &store, &r))
        return BOOT_GO_PREVIOUS;
    if (install(s, &store, &r))
        return BOOT_GO_TRIAL;
    if (bare(s))
        return BOOT_GO_BARE;
    return BOOT_GO_RECOVERY;
}
