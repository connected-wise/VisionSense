/* SPDX-License-Identifier: Apache-2.0 */
/* Byte ring buffer for one writer and one reader, for example an interrupt and the main loop. No locks. */
#ifndef RK_RING_H
#define RK_RING_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t *buf;
    uint32_t size; /* power of 2 */
    uint32_t head; /* written by the writer only, counts up without limit */
    uint32_t tail; /* written by the reader only */
} rk_ring_t;

/* False if size is not a power of 2. */
bool rk_ring_init(rk_ring_t *r, uint8_t *buf, uint32_t size);
uint32_t rk_ring_used(const rk_ring_t *r);
uint32_t rk_ring_free(const rk_ring_t *r);
/* Writes all bytes or none. */
bool rk_ring_write(rk_ring_t *r, const uint8_t *data, uint32_t len);
/* Reads up to len bytes and returns the number. */
uint32_t rk_ring_read(rk_ring_t *r, uint8_t *data, uint32_t len);
/* The next bytes that lie in one piece, for DMA. Call rk_ring_skip when they are used up. */
uint32_t rk_ring_peek(const rk_ring_t *r, const uint8_t **data);
void rk_ring_skip(rk_ring_t *r, uint32_t len);
#endif
