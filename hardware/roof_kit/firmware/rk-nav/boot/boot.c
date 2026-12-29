/* SPDX-License-Identifier: Apache-2.0 */
#include "boot.h"

#include <string.h>

#include "ed25519.h"
#include "rk_fw_info.h"
#include "rk_proto.h"
#include "rk_version.h"
#include "sha256.h"

#define TRIES 3u

bool boot_image_ok(const boot_t *b, uint32_t slot, uint32_t *size)
{
    uint32_t v[2], w[8];

    if (b->flash->read(b->flash->ctx, slot, v, sizeof v) != 0 || b->flash->read(b->flash->ctx, slot + RK_FW_INFO_OFFSET, w, sizeof w) != 0)
        return false;
    if (w[0] != RK_FW_MAGIC || (w[1] & 0xffu) != b->board || w[6] != b->run || w[5] < 1024u || w[5] > b->slot_bytes - b->flash->page_size)
        return false;
    if (size != NULL)
        *size = w[5];
    /* Stack in the SRAM, start address inside of the image and in Thumb mode. */
    return v[0] > 0x20000000u && v[0] <= 0x20018000u && v[0] % 8u == 0u && (v[1] & 1u) != 0u && v[1] >= b->run && v[1] < b->run + w[5];
}

static bool hash_ok(const boot_t *b, uint32_t slot, const bl_header_t *h)
{
    sha256_t s;
    uint8_t buf[256], got[32];

    sha256_init(&s);
    for (uint32_t at = 0; at < h->image_size;) {
        const uint32_t n = h->image_size - at < sizeof buf ? h->image_size - at : (uint32_t)sizeof buf;
        if (b->flash->read(b->flash->ctx, slot + at, buf, n) != 0)
            return false;
        sha256_add(&s, buf, n);
        at += n;
        if (at % 4096u == 0u)
            b->alive(b->ctx);
    }
    sha256_end(&s, got);
    return memcmp(got, h->sha256, sizeof got) == 0;
}

static uint8_t examine(const boot_t *b, const bl_header_t *h)
{
    uint32_t size = 0;

    if (h->image_size > b->slot_bytes - b->flash->page_size)
        return RKP_FW_ERROR_TOO_LARGE;
    if (!hash_ok(b, b->download, h))
        return RKP_FW_ERROR_HASH;
    if (!boot_image_ok(b, b->download, &size) || size != h->image_size)
        return RKP_FW_ERROR_WRONG_TARGET;
    b->alive(b->ctx);
    if (!ed25519_verify(b->key, h->sha256, sizeof h->sha256, h->signature))
        return RKP_FW_ERROR_SIGNATURE;
    /* When the run slot holds no image that can start, any good one is better than none. */
    return h->older_ok == 0u && boot_image_ok(b, b->run, NULL) && rk_version_older(b->flash, b->download, b->run) ? RKP_FW_ERROR_OLDER : RKP_FW_ERROR_NONE;
}

/* Copies one page and compares it. */
static bool copy(const boot_t *b, uint32_t from, uint32_t to)
{
    const rk_flash_t *f = b->flash;
    uint32_t a[64], c[64];

    for (unsigned t = 0; t < TRIES; t++) {
        bool ok = f->erase(f->ctx, to) == 0;
        for (uint32_t at = 0; ok && at < f->page_size; at += (uint32_t)sizeof a) {
            /* An unreadable word can only lie outside of an image, behind a power cut. It is copied as it reads. */
            (void)f->read(f->ctx, from + at, a, sizeof a);
            ok = f->program(f->ctx, to + at, a, sizeof a) == 0 && f->read(f->ctx, to + at, c, sizeof c) == 0 && memcmp(a, c, sizeof a) == 0;
        }
        b->alive(b->ctx);
        if (ok)
            return true;
    }
    return false;
}

/* Exchanges the first n pages of the slots without a third place: the run slot moves up by one page, then page by page the new image goes
   down and the old one goes over. 3 n page copies. A copy that was cut can be repeated, because its source is still there. */
static bool exchange(const boot_t *b, bootlog_t *l)
{
    const uint32_t page = b->flash->page_size;
    const uint32_t n = l->arg;

    if (n == 0u || (n + 1u) * page > b->slot_bytes)
        return false;
    for (uint32_t s = l->steps; s < 3u * n; s++) {
        bool ok;
        if (s < n) {
            const uint32_t i = n - 1u - s;
            ok = copy(b, b->run + i * page, b->run + (i + 1u) * page);
        } else {
            const uint32_t i = (s - n) / 2u;
            ok = (s - n) % 2u == 0u ? copy(b, b->download + i * page, b->run + i * page) : copy(b, b->run + (i + 1u) * page, b->download + i * page);
        }
        if (!ok || !bootlog_add(l, BL_STEP, (uint16_t)s))
            return false;
    }
    return true;
}

boot_result_t boot_decide(const boot_t *b)
{
    bootlog_t l;

    bootlog_open(&l, b->flash, b->log);
    for (;;) {
        if (l.area < 0)
            return boot_image_ok(b, b->run, NULL) ? BOOT_RUN : BOOT_NOTHING;
        switch (l.phase) {
        case BL_NEW: {
            uint32_t old = 0;
            const uint8_t error = examine(b, &l.header);
            if (error != RKP_FW_ERROR_NONE) {
                (void)bootlog_add(&l, BL_REJECTED, error);
                return boot_image_ok(b, b->run, NULL) ? BOOT_RUN : BOOT_NOTHING;
            }
            (void)boot_image_ok(b, b->run, &old);
            const uint32_t size = l.header.image_size > old ? l.header.image_size : old;
            if (!bootlog_add(&l, BL_SWAP, (uint16_t)((size + b->flash->page_size - 1u) / b->flash->page_size)))
                return boot_image_ok(b, b->run, NULL) ? BOOT_RUN : BOOT_NOTHING;
            break;
        }
        case BL_SWAP:
            if (!exchange(b, &l))
                return BOOT_NOTHING; /* the flash is broken. The loader still takes a new image */
            if (!hash_ok(b, b->run, &l.header)) {
                if (!bootlog_add(&l, BL_REVERT, l.arg))
                    return BOOT_NOTHING;
                break;
            }
            if (!bootlog_add(&l, BL_TRIAL, 1))
                return BOOT_NOTHING;
            return BOOT_TRIAL;
        case BL_TRIAL:
            if (l.arg < BL_TRIALS) {
                if (!bootlog_add(&l, BL_TRIAL, (uint16_t)(l.arg + 1u)))
                    return BOOT_NOTHING;
                return BOOT_TRIAL;
            } else {
                uint32_t old = 0;
                /* Without a good old image there is nothing to go back to. Then the new one gets as many trials as it needs. */
                if (!boot_image_ok(b, b->download, &old))
                    return BOOT_TRIAL;
                const uint32_t size = l.header.image_size > old ? l.header.image_size : old;
                if (!bootlog_add(&l, BL_REVERT, (uint16_t)((size + b->flash->page_size - 1u) / b->flash->page_size)))
                    return BOOT_NOTHING;
            }
            break;
        case BL_REVERT:
            if (!exchange(b, &l) || !bootlog_add(&l, BL_REVERTED, 0))
                return BOOT_NOTHING;
            break;
        case BL_REVERTED:
            return boot_image_ok(b, b->run, NULL) ? BOOT_PREVIOUS : BOOT_NOTHING;
        case BL_REJECTED:
        case BL_CONFIRMED:
        case BL_STEP:
        default:
            return boot_image_ok(b, b->run, NULL) ? BOOT_RUN : BOOT_NOTHING;
        }
    }
}
