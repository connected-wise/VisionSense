/* SPDX-License-Identifier: Apache-2.0 */
/* SHA-256 and SHA-512 after FIPS 180-4. */
#ifndef SHA2_H
#define SHA2_H
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t h[8];
    uint64_t len;
    uint8_t buf[64];
} sha256_t;
void sha256_init(sha256_t *s);
void sha256_add(sha256_t *s, const void *data, size_t len);
void sha256_end(sha256_t *s, uint8_t out[32]);

/* Three pieces one after the other, as Ed25519 needs it. */
void sha512_3(const uint8_t *a, size_t an, const uint8_t *b, size_t bn, const uint8_t *c, size_t cn, uint8_t out[64]);
#endif
