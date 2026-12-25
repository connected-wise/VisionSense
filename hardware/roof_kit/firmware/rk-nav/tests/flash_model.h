/* SPDX-License-Identifier: Apache-2.0 */
/* The whole flash of the chip. Refuses writes into words that are not erased, and can lose power at every erase or write. The step that the
   cut hits leaves a page erased in part or a damaged word, some of them with an ECC error. */
#ifndef FLASH_MODEL_H
#define FLASH_MODEL_H
#include <setjmp.h>
#include <string.h>

#include "check.h"
#include "rk_flash.h"

#define FL_BASE 0x08000000u
#define FL_SIZE (512u * 1024u)
#define FL_PAGE 2048u

static struct {
    uint8_t data[FL_SIZE];
    bool written[FL_SIZE / 8u], broken[FL_SIZE / 8u];
    long steps_left; /* -1: no power cut */
    unsigned long steps, erases, misuse;
    uint32_t low; /* writes below this address are a mistake */
    jmp_buf cut;
} fl;

static void fl_new(void)
{
    memset(&fl, 0, sizeof fl);
    memset(fl.data, 0xff, sizeof fl.data);
    fl.steps_left = -1;
}

static bool fl_power_goes(void)
{
    fl.steps++;
    return fl.steps_left >= 0 && fl.steps_left-- == 0;
}

static int fl_erase(void *ctx, uint32_t addr)
{
    (void)ctx;
    const uint32_t at = addr - FL_BASE;
    if (at % FL_PAGE != 0u || at >= FL_SIZE || addr < fl.low) {
        fl.misuse++;
        return -1;
    }
    const bool cut = fl_power_goes();
    fl.erases++;
    for (uint32_t w = at / 8u; w < (at + FL_PAGE) / 8u; w++) {
        if (cut && below(2) != 0u) {
            fl.broken[w] = below(2) != 0u;
            continue;
        }
        memset(&fl.data[w * 8u], 0xff, 8);
        fl.written[w] = fl.broken[w] = false;
    }
    if (cut)
        longjmp(fl.cut, 1);
    return 0;
}

static int fl_program(void *ctx, uint32_t addr, const void *data, size_t len)
{
    (void)ctx;
    const uint32_t at = addr - FL_BASE;
    if (at % 8u != 0u || len % 8u != 0u || at + len > FL_SIZE || addr < fl.low) {
        fl.misuse++;
        return -1;
    }
    for (uint32_t i = 0; i < len; i += 8u) {
        const uint32_t w = (at + i) / 8u;
        if (fl.written[w]) {
            fl.misuse++;
            return -1;
        }
        fl.written[w] = true;
        if (fl_power_goes()) {
            for (uint32_t k = 0; k < 8u; k++)
                fl.data[w * 8u + k] = (uint8_t)(((const uint8_t *)data)[i + k] | below(256));
            fl.broken[w] = below(2) != 0u;
            longjmp(fl.cut, 1);
        }
        memcpy(&fl.data[w * 8u], (const uint8_t *)data + i, 8);
    }
    return 0;
}

static int fl_read(void *ctx, uint32_t addr, void *data, size_t len)
{
    (void)ctx;
    const uint32_t at = addr - FL_BASE;
    if (at >= FL_SIZE || len > FL_SIZE - at)
        return -1;
    memcpy(data, &fl.data[at], len);
    for (uint32_t w = at / 8u; w * 8u < at + len; w++) {
        if (fl.broken[w])
            return -1;
    }
    return 0;
}

static const rk_flash_t fl_flash = {.page_size = FL_PAGE, .erase = fl_erase, .program = fl_program, .read = fl_read};
#endif
