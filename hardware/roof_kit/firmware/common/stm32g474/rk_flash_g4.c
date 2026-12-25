/* SPDX-License-Identifier: Apache-2.0 */
/* Flash of the STM32G474 in 2 KB pages. Register names from stm32g474xx.h. Two banks of 256 KB with 2 KB pages: search
   excerpt. The two key values: found in an excerpt for the STM32L4 family only, to be checked in RM0440. */
#include <string.h>

#include "rk_port.h"

#define BANK_BYTES (256u * 1024u)
#define FLASH_END (FLASH_BASE + 2u * BANK_BYTES)
#define ERRORS (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR)

static volatile uint32_t ecc_seen;

/* A power cut during a write can leave a word whose check bits do not fit. Reading it raises an NMI. */
void NMI_Handler(void)
{
    if ((FLASH->ECCR & FLASH_ECCR_ECCD) != 0u) {
        FLASH->ECCR |= FLASH_ECCR_ECCD; /* cleared by writing 1 */
        ecc_seen = 1;
        return;
    }
    /* The other source is the crystal watch. After the restart the clock code falls back to the internal oscillator. */
    rk_crash(RK_CRASH_CLOCK, 2, RCC->CIFR);
}

/* The upper half of the flash only. The program itself lies in the lower half and must not be hit by a wrong address. */
static bool in_range(uint32_t addr, size_t len)
{
    return addr >= FLASH_BASE + BANK_BYTES && addr <= FLASH_END && len <= FLASH_END - addr && (FLASH->OPTR & FLASH_OPTR_DBANK) != 0u;
}

static int wait_ready(void)
{
    const uint32_t start = rk_millis();
    while ((FLASH->SR & FLASH_SR_BSY) != 0u) {
        if (rk_millis() - start > 100u)
            return -1;
    }
    return (FLASH->SR & ERRORS) != 0u ? -1 : 0;
}

static int open_flash(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0u) {
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xcdef89abu;
    }
    (void)wait_ready();
    FLASH->SR = ERRORS; /* cleared by writing 1 */
    return (FLASH->CR & FLASH_CR_LOCK) != 0u ? -1 : 0;
}

static int close_flash(int result)
{
    FLASH->CR = FLASH_CR_LOCK;
    /* The data cache may still hold the old content. */
    FLASH->ACR &= ~FLASH_ACR_DCEN;
    FLASH->ACR |= FLASH_ACR_DCRST;
    FLASH->ACR &= ~FLASH_ACR_DCRST;
    FLASH->ACR |= FLASH_ACR_DCEN;
    return result;
}

static int erase(void *ctx, uint32_t addr)
{
    (void)ctx;
    if (!in_range(addr, RK_PAGE) || addr % RK_PAGE != 0u || open_flash() != 0)
        return -1;
    const uint32_t page = (addr - FLASH_BASE - BANK_BYTES) / RK_PAGE;
    FLASH->CR = FLASH_CR_PER | FLASH_CR_BKER | (page << FLASH_CR_PNB_Pos);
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
        memcpy(w, p + at, sizeof w);
        volatile uint32_t *to = (volatile uint32_t *)(uintptr_t)(addr + at);
        const uint32_t m = rk_irq_save(); /* the two halves must follow each other */
        to[0] = w[0];
        __ISB();
        to[1] = w[1];
        rk_irq_restore(m);
        r = wait_ready();
    }
    return close_flash(r);
}

static int read(void *ctx, uint32_t addr, void *data, size_t len)
{
    (void)ctx;
    if (addr < FLASH_BASE || addr > FLASH_END || len > FLASH_END - addr)
        return -1;
    ecc_seen = 0;
    memcpy(data, (const void *)(uintptr_t)addr, len);
    __DSB();
    __ISB();
    return ecc_seen != 0u ? -1 : 0;
}

const rk_flash_t *rk_flash_g4(void)
{
    static const rk_flash_t f = {.page_size = RK_PAGE, .erase = erase, .program = program, .read = read};
    return &f;
}
