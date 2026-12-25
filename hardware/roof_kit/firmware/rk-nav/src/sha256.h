/* SPDX-License-Identifier: Apache-2.0 */
/* SHA-256 as in FIPS 180-4. */
#ifndef SHA256_H
#define SHA256_H
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t h[8];
    uint8_t block[64];
    uint32_t len; /* bytes so far */
} sha256_t;
void sha256_init(sha256_t *s);
void sha256_add(sha256_t *s, const void *data, size_t len);
void sha256_end(sha256_t *s, uint8_t out[32]);
#endif
