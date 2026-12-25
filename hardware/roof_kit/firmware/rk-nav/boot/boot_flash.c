/* SPDX-License-Identifier: Apache-2.0 */
#include "boot_flash.h"

#include <string.h>

#include "rk_port.h"

#define BANK_BYTES (256u * 1024u)
#define FLASH_LAST (FLASH_BASE + 2u * BANK_BYTES)
#define ERRORS (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR)
#define LIMIT_LOOPS 4000000u /* far more than an erase takes, there is no tick in the loader */

static bool in_range(uint32_t addr, size_t len)
{
    return addr >= RK_SLOT_RUN && addr <= FLASH_LAST && len <= FLASH_LAST - addr && (FLASH->OPTR & FLASH_OPTR_DBANK) != 0u;
}

static int wait_ready(void)
{
    uint32_t n = LIMIT_LOOPS;
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
        if (--n == 0u)
            return -1;
    }
    return (FLASH->SR & ERRORS) != 0u ? -1 : 0;
}

static int open_flash(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
        FLASH->KEYR = 0x45670123u; /* MEM, the same values as in rk_flash_g4.c */
        FLASH->KEYR = 0xcdef89abu;
    }
    (void)wait_ready();
    FLASH->SR = ERRORS;
    return (FLASH->CR & FLASH_CR_LOCK) != 0u ? -1 : 0;
}

/* The image that starts next must not come out of a cache that holds the old one. */
static int close_flash(int result)
{
    const uint32_t on = FLASH->ACR & (FLASH_ACR_DCEN | FLASH_ACR_ICEN);
    FLASH->CR = FLASH_CR_LOCK;
    FLASH->ACR &= ~(FLASH_ACR_DCEN | FLASH_ACR_ICEN);
    FLASH->ACR |= FLASH_ACR_DCRST | FLASH_ACR_ICRST;
    FLASH->ACR &= ~(FLASH_ACR_DCRST | FLASH_ACR_ICRST);
    FLASH->ACR |= on;
    return result;
}

static int erase(void *ctx, uint32_t addr)
{
    (void)ctx;
    if (!in_range(addr, RK_PAGE) || addr % RK_PAGE != 0u || open_flash() != 0)
        return -1;
    const uint32_t at = addr - FLASH_BASE;
    FLASH->CR = FLASH_CR_PER | (at >= BANK_BYTES ? FLASH_CR_BKER : 0u) | (at % BANK_BYTES / RK_PAGE) << FLASH_CR_PNB_Pos;
    FLASH->CR |= FLASH_CR_STRT;
    return close_flash(wait_ready());
}

static int program(void *ctx, uint32_t addr, const void *data, size_t len)
{
    const uint8_t *p = data;
    int r = 0;

    (void)ctx;
    if (!in_range(addr, len) || addr % RK_FLASH_WORD != 0u || len % RK_FLASH_WORD != 0u || open_flash() != 0)
        return -1;
    FLASH->CR = FLASH_CR_PG;
    for (size_t at = 0; at < len && r == 0; at += RK_FLASH_WORD) {
        uint32_t w[2];
        volatile uint32_t *to = (volatile uint32_t *)(uintptr_t)(addr + at);
        memcpy(w, p + at, sizeof w);
        const uint32_t m = rk_irq_save(); /* the two halves must follow each other */
        to[0] = w[0];
        __ISB();
        to[1] = w[1];
        rk_irq_restore(m);
        r = wait_ready();
    }
    return close_flash(r);
}

/* The common function also finds words with wrong check bits, its NMI handler is linked in. */
static int read(void *ctx, uint32_t addr, void *data, size_t len)
{
    const rk_flash_t *f = rk_flash_g4();
    (void)ctx;
    return f->read(f->ctx, addr, data, len);
}

const rk_flash_t *boot_flash(void)
{
    static const rk_flash_t f = {.page_size = RK_PAGE, .erase = erase, .program = program, .read = read};
    return &f;
}
