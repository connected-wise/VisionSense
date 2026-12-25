/* SPDX-License-Identifier: Apache-2.0 */
/* The constants are the first bits of the square and cube roots of the first primes (FIPS 180-4), calculated for this file. */
#include "sha2.h"

#include <string.h>

/* ------------------------------------------------------------------ SHA-256 */
static const uint32_t k256[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u, 0xd807aa98u, 0x12835b01u,
    0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u, 0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
    0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u,
    0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u, 0x19a4c116u, 0x1e376c08u,
    0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u, 0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
    0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};
static const uint32_t h256[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};

static uint32_t r32(uint32_t x, unsigned n) { return x >> n | x << (32u - n); }

static void block256(uint32_t h[8], const uint8_t *p)
{
    uint32_t w[16], v[8];

    for (size_t i = 0; i < 16u; i++, p += 4)
        w[i] = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
    memcpy(v, h, sizeof v);
    for (size_t i = 0; i < 64u; i++) {
        if (i >= 16u) {
            const uint32_t a = w[(i + 1u) & 15u], b = w[(i + 14u) & 15u];
            w[i & 15u] += (r32(a, 7) ^ r32(a, 18) ^ a >> 3) + w[(i + 9u) & 15u] + (r32(b, 17) ^ r32(b, 19) ^ b >> 10);
        }
        const uint32_t t1 = v[7] + (r32(v[4], 6) ^ r32(v[4], 11) ^ r32(v[4], 25)) + ((v[4] & v[5]) ^ (~v[4] & v[6])) + k256[i] + w[i & 15u];
        const uint32_t t2 = (r32(v[0], 2) ^ r32(v[0], 13) ^ r32(v[0], 22)) + ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
        v[7] = v[6];
        v[6] = v[5];
        v[5] = v[4];
        v[4] = v[3] + t1;
        v[3] = v[2];
        v[2] = v[1];
        v[1] = v[0];
        v[0] = t1 + t2;
    }
    for (size_t i = 0; i < 8u; i++)
        h[i] += v[i];
}

void sha256_init(sha256_t *s)
{
    memcpy(s->h, h256, sizeof s->h);
    s->len = 0;
}

void sha256_add(sha256_t *s, const void *data, size_t len)
{
    const uint8_t *p = data;
    size_t used = (size_t)(s->len & 63u);

    s->len += len;
    while (len > 0u) {
        if (used == 0u && len >= 64u) {
            block256(s->h, p);
            p += 64;
            len -= 64u;
            continue;
        }
        const size_t n = 64u - used < len ? 64u - used : len;
        memcpy(&s->buf[used], p, n);
        used += n;
        p += n;
        len -= n;
        if (used == 64u) {
            block256(s->h, s->buf);
            used = 0;
        }
    }
}

void sha256_end(sha256_t *s, uint8_t out[32])
{
    static const uint8_t pad[64] = {0x80};
    const uint64_t bits = s->len * 8u;
    uint8_t n[8];

    for (size_t i = 0; i < 8u; i++)
        n[i] = (uint8_t)(bits >> (56u - 8u * i));
    sha256_add(s, pad, (size_t)(1u + ((119u - (s->len & 63u)) & 63u)));
    sha256_add(s, n, sizeof n);
    for (size_t i = 0; i < 32u; i++)
        out[i] = (uint8_t)(s->h[i / 4u] >> (24u - 8u * (i % 4u)));
}

/* ------------------------------------------------------------------ SHA-512 */
static const uint64_t k512[80] = {
    0x428a2f98d728ae22u, 0x7137449123ef65cdu, 0xb5c0fbcfec4d3b2fu, 0xe9b5dba58189dbbcu, 0x3956c25bf348b538u,
    0x59f111f1b605d019u, 0x923f82a4af194f9bu, 0xab1c5ed5da6d8118u, 0xd807aa98a3030242u, 0x12835b0145706fbeu,
    0x243185be4ee4b28cu, 0x550c7dc3d5ffb4e2u, 0x72be5d74f27b896fu, 0x80deb1fe3b1696b1u, 0x9bdc06a725c71235u,
    0xc19bf174cf692694u, 0xe49b69c19ef14ad2u, 0xefbe4786384f25e3u, 0x0fc19dc68b8cd5b5u, 0x240ca1cc77ac9c65u,
    0x2de92c6f592b0275u, 0x4a7484aa6ea6e483u, 0x5cb0a9dcbd41fbd4u, 0x76f988da831153b5u, 0x983e5152ee66dfabu,
    0xa831c66d2db43210u, 0xb00327c898fb213fu, 0xbf597fc7beef0ee4u, 0xc6e00bf33da88fc2u, 0xd5a79147930aa725u,
    0x06ca6351e003826fu, 0x142929670a0e6e70u, 0x27b70a8546d22ffcu, 0x2e1b21385c26c926u, 0x4d2c6dfc5ac42aedu,
    0x53380d139d95b3dfu, 0x650a73548baf63deu, 0x766a0abb3c77b2a8u, 0x81c2c92e47edaee6u, 0x92722c851482353bu,
    0xa2bfe8a14cf10364u, 0xa81a664bbc423001u, 0xc24b8b70d0f89791u, 0xc76c51a30654be30u, 0xd192e819d6ef5218u,
    0xd69906245565a910u, 0xf40e35855771202au, 0x106aa07032bbd1b8u, 0x19a4c116b8d2d0c8u, 0x1e376c085141ab53u,
    0x2748774cdf8eeb99u, 0x34b0bcb5e19b48a8u, 0x391c0cb3c5c95a63u, 0x4ed8aa4ae3418acbu, 0x5b9cca4f7763e373u,
    0x682e6ff3d6b2b8a3u, 0x748f82ee5defb2fcu, 0x78a5636f43172f60u, 0x84c87814a1f0ab72u, 0x8cc702081a6439ecu,
    0x90befffa23631e28u, 0xa4506cebde82bde9u, 0xbef9a3f7b2c67915u, 0xc67178f2e372532bu, 0xca273eceea26619cu,
    0xd186b8c721c0c207u, 0xeada7dd6cde0eb1eu, 0xf57d4f7fee6ed178u, 0x06f067aa72176fbau, 0x0a637dc5a2c898a6u,
    0x113f9804bef90daeu, 0x1b710b35131c471bu, 0x28db77f523047d84u, 0x32caab7b40c72493u, 0x3c9ebe0a15c9bebcu,
    0x431d67c49c100d4cu, 0x4cc5d4becb3e42b6u, 0x597f299cfc657e2au, 0x5fcb6fab3ad6faecu, 0x6c44198c4a475817u};
static const uint64_t h512[8] = {0x6a09e667f3bcc908u, 0xbb67ae8584caa73bu, 0x3c6ef372fe94f82bu, 0xa54ff53a5f1d36f1u, 0x510e527fade682d1u, 0x9b05688c2b3e6c1fu, 0x1f83d9abfb41bd6bu, 0x5be0cd19137e2179u};

static uint64_t r64(uint64_t x, unsigned n) { return x >> n | x << (64u - n); }

static void block512(uint64_t h[8], const uint8_t *p)
{
    uint64_t w[16], v[8];

    for (size_t i = 0; i < 16u; i++) {
        w[i] = 0;
        for (size_t j = 0; j < 8u; j++)
            w[i] = w[i] << 8 | *p++;
    }
    memcpy(v, h, sizeof v);
    for (size_t i = 0; i < 80u; i++) {
        if (i >= 16u) {
            const uint64_t a = w[(i + 1u) & 15u], b = w[(i + 14u) & 15u];
            w[i & 15u] += (r64(a, 1) ^ r64(a, 8) ^ a >> 7) + w[(i + 9u) & 15u] + (r64(b, 19) ^ r64(b, 61) ^ b >> 6);
        }
        const uint64_t t1 = v[7] + (r64(v[4], 14) ^ r64(v[4], 18) ^ r64(v[4], 41)) + ((v[4] & v[5]) ^ (~v[4] & v[6])) + k512[i] + w[i & 15u];
        const uint64_t t2 = (r64(v[0], 28) ^ r64(v[0], 34) ^ r64(v[0], 39)) + ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
        v[7] = v[6];
        v[6] = v[5];
        v[5] = v[4];
        v[4] = v[3] + t1;
        v[3] = v[2];
        v[2] = v[1];
        v[1] = v[0];
        v[0] = t1 + t2;
    }
    for (size_t i = 0; i < 8u; i++)
        h[i] += v[i];
}

typedef struct {
    uint64_t h[8];
    size_t used, total;
    uint8_t buf[128];
} s512_t;

static void add512(s512_t *s, const uint8_t *p, size_t len)
{
    s->total += len;
    for (size_t i = 0; i < len; i++) {
        s->buf[s->used++] = p[i];
        if (s->used == sizeof s->buf) {
            block512(s->h, s->buf);
            s->used = 0;
        }
    }
}

void sha512_3(const uint8_t *a, size_t an, const uint8_t *b, size_t bn, const uint8_t *c, size_t cn, uint8_t out[64])
{
    static const uint8_t pad[128] = {0x80};
    s512_t s = {.used = 0};
    uint8_t n[16] = {0};

    memcpy(s.h, h512, sizeof s.h);
    add512(&s, a, an);
    add512(&s, b, bn);
    add512(&s, c, cn);
    const uint64_t bits = (uint64_t)s.total * 8u;
    for (size_t i = 0; i < 8u; i++)
        n[8u + i] = (uint8_t)(bits >> (56u - 8u * i));
    add512(&s, pad, 1u + ((239u - s.used) & 127u));
    add512(&s, n, sizeof n);
    for (size_t i = 0; i < 64u; i++)
        out[i] = (uint8_t)(s.h[i / 8u] >> (56u - 8u * (i % 8u)));
}
