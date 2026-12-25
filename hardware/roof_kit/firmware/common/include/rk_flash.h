/* SPDX-License-Identifier: Apache-2.0 */
/* Flash as the shared code sees it. The board gives the functions of stm32g474/rk_flash_g4.c, the tests give a model. */
#ifndef RK_FLASH_H
#define RK_FLASH_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RK_FLASH_WORD 8u /* the STM32G474 writes 8 bytes at once, only into erased flash */

typedef struct {
    uint32_t page_size;
    void *ctx;
    /* All return 0 when good. addr and len of program are multiples of RK_FLASH_WORD. read gives an error for damaged words (ECC). */
    int (*erase)(void *ctx, uint32_t addr);
    int (*program)(void *ctx, uint32_t addr, const void *data, size_t len);
    int (*read)(void *ctx, uint32_t addr, void *data, size_t len);
} rk_flash_t;

/* True if all bytes read as 0xff. */
bool rk_flash_blank(const rk_flash_t *f, uint32_t addr, size_t len);
#endif
