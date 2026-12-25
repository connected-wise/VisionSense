/* SPDX-License-Identifier: Apache-2.0 */
/* Settings in flash with two copies in two pages. A new version goes over the older copy, so a power cut at any moment leaves one good copy. */
#ifndef RK_STORE_H
#define RK_STORE_H
#include "rk_flash.h"

#define RK_STORE_HEADER 24u

typedef enum { RK_STORE_OK = 0, RK_STORE_EMPTY = 1, RK_STORE_ONE_COPY = 2, RK_STORE_ERROR = -1 } rk_store_result_t;

typedef struct {
    const rk_flash_t *flash;
    uint32_t addr[2]; /* start of two pages, data must fit into one page */
    uint32_t sequence;
    uint8_t current; /* 0 or 1, 2 if there is no copy */
} rk_store_t;

void rk_store_init(rk_store_t *s, const rk_flash_t *flash, uint32_t page_a, uint32_t page_b);
/* Reads the newest good copy. Data longer than cap is an error. RK_STORE_ONE_COPY: the data is good, the other copy is missing or damaged. */
rk_store_result_t rk_store_load(rk_store_t *s, void *data, size_t cap, size_t *len);
/* Writes and reads back. On an error the old copy stays valid. Does nothing if the newest copy has the same content. Load first. */
rk_store_result_t rk_store_save(rk_store_t *s, const void *data, size_t len);
#endif
