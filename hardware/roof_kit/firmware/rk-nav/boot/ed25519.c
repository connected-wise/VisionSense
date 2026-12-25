/* SPDX-License-Identifier: Apache-2.0 */
/* Ed25519 after RFC 8032 with SHA-512 after FIPS 180-4. Small rather than fast: numbers are eight 32 bit words, low word first. */
#include "ed25519.h"

#include <string.h>

/* ------------------------------------------------------------------ SHA-512 of one short message */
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

static uint64_t ror(uint64_t x, unsigned n) { return x >> n | x << (64u - n); }

static void sha512_block(uint64_t h[8], const uint8_t *p)
{
    uint64_t w[16], v[8];

    for (size_t i = 0; i < 16u; i++) {
        w[i] = 0;
        for (size_t j = 0; j < 8u; j++)
            w[i] = w[i] << 8 | p[8u * i + j];
    }
    memcpy(v, h, sizeof v);
    for (size_t i = 0; i < 80u; i++) {
        if (i >= 16u) {
            const uint64_t a = w[(i + 1u) & 15u], b = w[(i + 14u) & 15u];
            w[i & 15u] += (ror(a, 1) ^ ror(a, 8) ^ a >> 7) + w[(i + 9u) & 15u] + (ror(b, 19) ^ ror(b, 61) ^ b >> 6);
        }
        const uint64_t t1 = v[7] + (ror(v[4], 14) ^ ror(v[4], 18) ^ ror(v[4], 41)) + ((v[4] & v[5]) ^ (~v[4] & v[6])) + k512[i] + w[i & 15u];
        const uint64_t t2 = (ror(v[0], 28) ^ ror(v[0], 34) ^ ror(v[0], 39)) + ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
        memmove(&v[1], &v[0], 7u * sizeof v[0]);
        v[4] += t1;
        v[0] = t1 + t2;
    }
    for (size_t i = 0; i < 8u; i++)
        h[i] += v[i];
}

/* out: 64 bytes. len is at most 64 + ED25519_MESSAGE_MAX. */
static void sha512(const uint8_t *data, size_t len, uint8_t out[64])
{
    uint64_t h[8] = {0x6a09e667f3bcc908u, 0xbb67ae8584caa73bu, 0x3c6ef372fe94f82bu, 0xa54ff53a5f1d36f1u,
              0x510e527fade682d1u, 0x9b05688c2b3e6c1fu, 0x1f83d9abfb41bd6bu, 0x5be0cd19137e2179u};
    uint8_t buf[256] = {0};
    const size_t total = len + 17u <= 128u ? 128u : 256u;

    memcpy(buf, data, len);
    buf[len] = 0x80;
    buf[total - 2u] = (uint8_t)(len >> 5);
    buf[total - 1u] = (uint8_t)(len << 3);
    for (size_t at = 0; at < total; at += 128u)
        sha512_block(h, &buf[at]);
    for (size_t i = 0; i < 64u; i++)
        out[i] = (uint8_t)(h[i / 8u] >> (56u - 8u * (i % 8u)));
}

/* ------------------------------------------------------------------ numbers modulo p = 2^255 - 19, kept below 2^256 */
typedef struct {
    uint32_t w[8];
} num_t;

static const num_t prime = {{0xffffffedu, 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu, 0x7fffffffu}};
static const num_t order = {{0x5cf5d3edu, 0x5812631au, 0xa2f79cd6u, 0x14def9deu, 0x00000000u, 0x00000000u, 0x00000000u, 0x10000000u}};
static const num_t curve_d2 = {{0x26b2f159u, 0xebd69b94u, 0x8283b156u, 0x00e0149au, 0xeef3d130u, 0x198e80f2u, 0x56dffce7u, 0x2406d9dcu}}; /* 2 d */
static const num_t curve_d = {{0x135978a3u, 0x75eb4dcau, 0x4141d8abu, 0x00700a4du, 0x7779e898u, 0x8cc74079u, 0x2b6ffe73u, 0x52036ceeu}};
static const num_t root_m1 = {{0x4a0ea0b0u, 0xc4ee1b27u, 0xad2fe478u, 0x2f431806u, 0x3dfbd7a7u, 0x2b4d0099u, 0x4fc1df0bu, 0x2b832480u}}; /* square root of -1 */
static const num_t base_x = {{0x8f25d51au, 0xc9562d60u, 0x9525a7b2u, 0x692cc760u, 0xfdd6dc5cu, 0xc0a4e231u, 0xcd6e53feu, 0x216936d3u}};
static const num_t base_y = {{0x66666658u, 0x66666666u, 0x66666666u, 0x66666666u, 0x66666666u, 0x66666666u, 0x66666666u, 0x66666666u}};
static const num_t one = {{1}};

/* r = a - b, returns the borrow. */
static uint32_t sub_words(num_t *r, const num_t *a, const num_t *b)
{
    uint64_t c = 0;
    for (size_t i = 0; i < 8u; i++) {
        c = (uint64_t)a->w[i] - b->w[i] - (c >> 63);
        r->w[i] = (uint32_t)c;
    }
    return (uint32_t)(c >> 63);
}

/* Adds x * 38 = x * 2^256 modulo p. */
static void fold(num_t *r, uint32_t x)
{
    uint64_t c = (uint64_t)x * 38u;
    for (size_t i = 0; i < 8u; i++) {
        c += r->w[i];
        r->w[i] = (uint32_t)c;
        c >>= 32;
    }
    if (c != 0u) /* then the number is tiny, no further carry */
        r->w[0] += 38u;
}

static void add(num_t *r, const num_t *a, const num_t *b)
{
    uint64_t c = 0;
    for (size_t i = 0; i < 8u; i++) {
        c += (uint64_t)a->w[i] + b->w[i];
        r->w[i] = (uint32_t)c;
        c >>= 32;
    }
    fold(r, (uint32_t)c);
}

static void sub(num_t *r, const num_t *a, const num_t *b)
{
    static const num_t correction = {{38}};
    if (sub_words(r, a, b) != 0u && sub_words(r, r, &correction) != 0u) /* below zero: 2^256 was added, so take 38 off */
        (void)sub_words(r, r, &correction);
}

static void mul(num_t *r, const num_t *a, const num_t *b)
{
    uint32_t t[16] = {0};
    for (size_t i = 0; i < 8u; i++) {
        uint64_t c = 0;
        for (size_t j = 0; j < 8u; j++) {
            c += (uint64_t)a->w[i] * b->w[j] + t[i + j];
            t[i + j] = (uint32_t)c;
            c >>= 32;
        }
        t[i + 8u] = (uint32_t)c;
    }
    uint64_t c = 0;
    for (size_t i = 0; i < 8u; i++) {
        c += (uint64_t)t[i + 8u] * 38u + t[i];
        r->w[i] = (uint32_t)c;
        c >>= 32;
    }
    fold(r, (uint32_t)c);
}

static void square_times(num_t *r, unsigned n)
{
    while (n-- != 0u)
        mul(r, r, r);
}

/* Full reduction. */
static void freeze(num_t *r)
{
    num_t t;
    for (unsigned i = 0; i < 2u; i++) {
        if (sub_words(&t, r, &prime) == 0u)
            *r = t;
    }
}

static bool equal(const num_t *a, const num_t *b)
{
    num_t x = *a, y = *b;
    freeze(&x);
    freeze(&y);
    return memcmp(&x, &y, sizeof x) == 0;
}

/* a^(2^252 - 3), the common part of inverse and square root. */
static void power(num_t *r, const num_t *a)
{
    static const uint8_t ones[] = {1, 3, 6, 12, 25, 50, 100, 200};
    num_t x, t = *a, t50 = *a;
    /* t = a^(2^n - 1) for n = ones[i]: n doubles in every step, plus one where the next number is odd */
    for (size_t i = 0; i + 1u < sizeof ones; i++) {
        x = t;
        square_times(&x, ones[i]);
        mul(&t, &x, &t);
        if (ones[i + 1u] == 2u * ones[i] + 1u) {
            square_times(&t, 1);
            mul(&t, &t, a);
        }
        if (ones[i + 1u] == 50u)
            t50 = t;
    }
    square_times(&t, 50);
    mul(&t, &t, &t50); /* n = 250 */
    square_times(&t, 2);
    mul(r, &t, a);
}

static void invert(num_t *r, const num_t *a)
{
    num_t t, a3;
    power(&t, a);
    square_times(&t, 3);
    a3 = *a;
    square_times(&a3, 1);
    mul(&a3, &a3, a);
    mul(r, &t, &a3); /* a^(2^255 - 21) */
}

/* ------------------------------------------------------------------ points (X : Y : Z : T) with T = XY / Z, RFC 8032 5.1.4 */
typedef struct {
    num_t x, y, z, t;
} point_t;

static void point_add(point_t *r, const point_t *p, const point_t *q)
{
    num_t a, b, c, d, e, f, g, h, t;
    sub(&a, &p->y, &p->x);
    sub(&t, &q->y, &q->x);
    mul(&a, &a, &t);
    add(&b, &p->y, &p->x);
    add(&t, &q->y, &q->x);
    mul(&b, &b, &t);
    mul(&c, &p->t, &q->t);
    mul(&c, &c, &curve_d2);
    mul(&d, &p->z, &q->z);
    add(&d, &d, &d);
    sub(&e, &b, &a);
    sub(&f, &d, &c);
    add(&g, &d, &c);
    add(&h, &b, &a);
    mul(&r->x, &e, &f);
    mul(&r->y, &g, &h);
    mul(&r->t, &e, &h);
    mul(&r->z, &f, &g);
}

static void point_double(point_t *p)
{
    num_t a, b, c, e, f, g, h;
    mul(&a, &p->x, &p->x);
    mul(&b, &p->y, &p->y);
    mul(&c, &p->z, &p->z);
    add(&c, &c, &c);
    add(&h, &a, &b);
    add(&e, &p->x, &p->y);
    mul(&e, &e, &e);
    sub(&e, &h, &e);
    sub(&g, &a, &b);
    add(&f, &c, &g);
    mul(&p->x, &e, &f);
    mul(&p->y, &g, &h);
    mul(&p->t, &e, &h);
    mul(&p->z, &f, &g);
}

static void load(num_t *r, const uint8_t b[32])
{
    for (size_t i = 0; i < 8u; i++)
        r->w[i] = (uint32_t)b[4u * i] | (uint32_t)b[4u * i + 1u] << 8 | (uint32_t)b[4u * i + 2u] << 16 | (uint32_t)b[4u * i + 3u] << 24;
}

/* RFC 8032 5.1.3 */
static bool decode(point_t *p, const uint8_t key[32])
{
    num_t u, v, x, t;
    const uint32_t sign = key[31] >> 7;

    load(&p->y, key);
    p->y.w[7] &= 0x7fffffffu;
    if (sub_words(&t, &p->y, &prime) == 0u)
        return false;
    mul(&u, &p->y, &p->y);
    mul(&v, &u, &curve_d);
    sub(&u, &u, &one);
    add(&v, &v, &one);
    /* x = u v^3 (u v^7)^((p-5)/8) */
    num_t v3, v7;
    mul(&v3, &v, &v);
    mul(&v3, &v3, &v);
    mul(&v7, &v3, &v3);
    mul(&v7, &v7, &v);
    mul(&t, &u, &v7);
    power(&x, &t);
    mul(&x, &x, &v3);
    mul(&x, &x, &u);
    mul(&t, &x, &x);
    mul(&t, &t, &v);
    if (!equal(&t, &u)) {
        mul(&x, &x, &root_m1);
        mul(&t, &x, &x);
        mul(&t, &t, &v);
        if (!equal(&t, &u))
            return false;
    }
    freeze(&x);
    static const num_t zero = {{0}};
    if (equal(&x, &zero) && sign != 0u)
        return false;
    if ((x.w[0] & 1u) != sign)
        sub(&x, &zero, &x);
    p->x = x;
    p->z = one;
    mul(&p->t, &p->x, &p->y);
    return true;
}

/* 64 bytes, low byte first, modulo the order of the base point. */
static void reduce(num_t *r, const uint8_t b[64])
{
    num_t t;
    memset(r, 0, sizeof *r);
    for (size_t i = 512; i-- != 0u;) {
        for (size_t j = 8; j-- > 1u;)
            r->w[j] = r->w[j] << 1 | r->w[j - 1u] >> 31;
        r->w[0] = r->w[0] << 1 | ((uint32_t)b[i / 8u] >> (i % 8u) & 1u);
        if (sub_words(&t, r, &order) == 0u)
            *r = t;
    }
}

bool ed25519_verify(const uint8_t key[32], const uint8_t *message, size_t len, const uint8_t signature[64])
{
    uint8_t buf[64u + ED25519_MESSAGE_MAX], hash[64];
    num_t s, h, t;
    point_t a, base = {.x = base_x, .y = base_y, .z = {{1}}}, both, r = {.y = {{1}}, .z = {{1}}};

    load(&s, &signature[32]);
    if (len > ED25519_MESSAGE_MAX || sub_words(&t, &s, &order) == 0u || !decode(&a, key))
        return false;
    memcpy(buf, signature, 32);
    memcpy(&buf[32], key, 32);
    memcpy(&buf[64], message, len);
    sha512(buf, 64u + len, hash);
    reduce(&h, hash);

    /* r = s B - h A, both products in one pass. It must be the point R of the signature. */
    static const num_t zero = {{0}};
    sub(&a.x, &zero, &a.x);
    sub(&a.t, &zero, &a.t);
    mul(&base.t, &base.x, &base.y);
    point_add(&both, &a, &base);
    for (unsigned i = 253; i-- != 0u;) {
        const uint32_t bs = s.w[i / 32u] >> (i % 32u) & 1u, bh = h.w[i / 32u] >> (i % 32u) & 1u;
        point_double(&r);
        if (bs != 0u || bh != 0u)
            point_add(&r, &r, bs == 0u ? &a : bh == 0u ? &base : &both);
    }
    num_t x, y;
    invert(&t, &r.z);
    mul(&x, &r.x, &t);
    mul(&y, &r.y, &t);
    freeze(&x);
    freeze(&y);
    y.w[7] |= x.w[0] << 31;
    load(&t, signature);
    return memcmp(&t, &y, sizeof t) == 0;
}
