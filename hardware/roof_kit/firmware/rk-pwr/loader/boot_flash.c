/* SPDX-License-Identifier: Apache-2.0 */
/* Same steps as in rk_flash_g4.c, for the first bank. This code runs from the first bank too, so the processor waits while a page is
   erased. Key values: general knowledge of the reference manual, see rk_flash_g4.c. */
#include "boot_flash.h"

#include <string.h>

#include "rk_port.h"
#include "slots.h"

#define FIRST SLOT_RUN_ADDR
#define BANK2 (FLASH_BASE + 256u * 1024u)
#define ERRORS (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR)

static int wait_ready(void)
{
    /* No clock runs during a normal start, so this counts. The watchdog ends it if the flag never falls. */
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
    }
    return (FLASH->SR & ERRORS) != 0u ? -1 : 0;
}

static int open_flash(void)
{
    if ((FLASH->OPTR & FLASH_OPTR_DBANK) == 0u)
        return -1;
    if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xcdef89abu;
    }
    (void)wait_ready();
    FLASH->SR = ERRORS;
    return (FLASH->CR & FLASH_CR_LOCK) != 0u ? -1 : 0;
}

static int close_flash(int result)
{
    /* The caches may still hold the old content. */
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
    if (addr >= BANK2)
        return rk_flash_g4()->erase(ctx, addr);
    if (addr < FIRST || addr % RK_PAGE != 0u || open_flash() != 0)
        return -1;
    FLASH->CR = FLASH_CR_PER | (addr - FLASH_BASE) / RK_PAGE << FLASH_CR_PNB_Pos;
    FLASH->CR |= FLASH_CR_STRT;
    return close_flash(wait_ready());
}

static int program(void *ctx, uint32_t addr, const void *data, size_t len)
{
    const uint8_t *p = data;
    int r = 0;

    if (addr >= BANK2)
        return rk_flash_g4()->program(ctx, addr, data, len);
    if (addr < FIRST || len > BANK2 - addr || addr % RK_FLASH_WORD != 0u || len % RK_FLASH_WORD != 0u || open_flash() != 0)
        return -1;
    FLASH->CR = FLASH_CR_PG;
    for (size_t at = 0; at < len && r == 0; at += RK_FLASH_WORD) {
        uint32_t w[2];
        memcpy(w, p + at, sizeof w);
        volatile uint32_t *to = (volatile uint32_t *)(uintptr_t)(addr + at);
        const uint32_t m = rk_irq_save();
        to[0] = w[0];
        __ISB();
        to[1] = w[1];
        rk_irq_restore(m);
        r = wait_ready();
    }
    return close_flash(r);
}

static int read(void *ctx, uint32_t addr, void *data, size_t len) { return rk_flash_g4()->read(ctx, addr, data, len); }

const rk_flash_t *boot_flash(void)
{
    static const rk_flash_t f = {.page_size = RK_PAGE, .erase = erase, .program = program, .read = read};
    return &f;
}
