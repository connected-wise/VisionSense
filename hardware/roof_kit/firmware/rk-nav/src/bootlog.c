/* SPDX-License-Identifier: Apache-2.0 */
#include "bootlog.h"

#include <string.h>

#include "rk_crc32.h"

#define MAGIC 0x31474c42u /* the bytes B L G 1 */

typedef struct {
    uint16_t kind, arg;
    uint32_t check;
} word_t;

static uint32_t area_start(const bootlog_t *b, unsigned area) { return b->base + area * BL_PAGES * b->flash->page_size; }
static uint32_t area_end(const bootlog_t *b, unsigned area) { return area_start(b, area + 1u); }

static uint32_t check(const bootlog_t *b, uint16_t kind, uint16_t arg)
{
    const uint32_t v[2] = {(uint32_t)kind << 16 | arg, b->header.sequence};
    return rk_crc32(0, v, sizeof v);
}

static bool read_header(const bootlog_t *b, unsigned area, bl_header_t *h)
{
    return b->flash->read(b->flash->ctx, area_start(b, area), h, sizeof *h) == 0 && h->magic == MAGIC && h->crc == rk_crc32(0, h, offsetof(bl_header_t, crc));
}

void bootlog_open(bootlog_t *b, const rk_flash_t *flash, uint32_t base)
{
    bl_header_t h;

    *b = (bootlog_t){.flash = flash, .base = base, .area = -1};
    for (unsigned a = 0; a < 2u; a++) {
        if (read_header(b, a, &h) && (b->area < 0 || (int32_t)(h.sequence - b->header.sequence) > 0)) {
            b->header = h;
            b->area = (int8_t)a;
        }
    }
    if (b->area < 0)
        return;
    const uint32_t end = area_end(b, (unsigned)b->area);
    b->phase = BL_NEW;
    b->next = end;
    for (uint32_t at = area_start(b, (unsigned)b->area) + sizeof h; at < end; at += sizeof(word_t)) {
        word_t w;
        const bool readable = flash->read(flash->ctx, at, &w, sizeof w) == 0;
        if (readable && w.kind == 0xffffu && w.arg == 0xffffu && w.check == 0xffffffffu) {
            b->next = b->next == end ? at : b->next;
            continue;
        }
        /* A word that a power cut has damaged is skipped. Blank words before a used one cannot be written to safely. */
        b->next = end;
        if (!readable || w.check != check(b, w.kind, w.arg))
            continue;
        if (w.kind == BL_STEP) {
            b->steps = (uint16_t)(w.arg + 1u);
        } else {
            b->phase = (bl_kind_t)w.kind;
            b->arg = w.arg;
            b->steps = 0;
        }
    }
}

bool bootlog_begin(bootlog_t *b, uint32_t image_size, const uint8_t sha256[32], const uint8_t signature[64], bool older_ok)
{
    const rk_flash_t *f = b->flash;
    const unsigned area = b->area == 0 ? 1u : 0u;
    const uint32_t start = area_start(b, area);
    bl_header_t h = {.magic = MAGIC, .sequence = b->area < 0 ? 1u : b->header.sequence + 1u, .image_size = image_size, .older_ok = older_ok ? 1u : 0u}, back;

    memcpy(h.sha256, sha256, sizeof h.sha256);
    memcpy(h.signature, signature, sizeof h.signature);
    h.crc = rk_crc32(0, &h, offsetof(bl_header_t, crc));
    for (unsigned p = 0; p < BL_PAGES; p++) {
        if (f->erase(f->ctx, start + p * f->page_size) != 0)
            return false;
    }
    if (f->program(f->ctx, start, &h, sizeof h) != 0 || !read_header(b, area, &back) || memcmp(&h, &back, sizeof h) != 0)
        return false;
    b->header = h;
    b->area = (int8_t)area;
    b->phase = BL_NEW;
    b->arg = b->steps = 0;
    b->next = start + sizeof h;
    return true;
}

bool bootlog_add(bootlog_t *b, bl_kind_t kind, uint16_t arg)
{
    const rk_flash_t *f = b->flash;
    const word_t w = {.kind = (uint16_t)kind, .arg = arg, .check = check(b, (uint16_t)kind, arg)};
    word_t back;

    if (b->area < 0)
        return false;
    const uint32_t end = area_end(b, (unsigned)b->area);
    while (b->next < end) {
        const uint32_t at = b->next;
        b->next += sizeof w;
        if (f->program(f->ctx, at, &w, sizeof w) == 0 && f->read(f->ctx, at, &back, sizeof back) == 0 && memcmp(&w, &back, sizeof w) == 0) {
            if (kind == BL_STEP) {
                b->steps = (uint16_t)(arg + 1u);
            } else {
                b->phase = kind;
                b->arg = arg;
                b->steps = 0;
            }
            return true;
        }
    }
    return false;
}
