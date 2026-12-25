/* SPDX-License-Identifier: Apache-2.0 */
/* Numbers modulo p = 2^255 - 19 are kept in eight 32 bit words, below 2^256. Points use the extended coordinates of RFC 8032, 5.1.4. */
#include "ed25519.h"

#include <string.h>

#include "sha2.h"

typedef struct {
    uint32_t v[8];
} fe_t;
typedef struct {
    fe_t x, y, z, t;
} ge_t;

static const fe_t zero = {{0}}, one = {{1}};
/* d = -121665 / 121666, 2 d, and the square root of -1. Base point: y = 4 / 5. */
static const fe_t d = {{0x135978a3u, 0x75eb4dcau, 0x4141d8abu, 0x00700a4du, 0x7779e898u, 0x8cc74079u, 0x2b6ffe73u, 0x52036ceeu}};
static const fe_t d2 = {{0x26b2f159u, 0xebd69b94u, 0x8283b156u, 0x00e0149au, 0xeef3d130u, 0x198e80f2u, 0x56dffce7u, 0x2406d9dcu}};
static const fe_t root = {{0x4a0ea0b0u, 0xc4ee1b27u, 0xad2fe478u, 0x2f431806u, 0x3dfbd7a7u, 0x2b4d0099u, 0x4fc1df0bu, 0x2b832480u}};
static const fe_t base_x = {{0x8f25d51au, 0xc9562d60u, 0x9525a7b2u, 0x692cc760u, 0xfdd6dc5cu, 0xc0a4e231u, 0xcd6e53feu, 0x216936d3u}};
static const fe_t base_y = {{0x66666658u, 0x66666666u, 0x66666666u, 0x66666666u, 0x66666666u, 0x66666666u, 0x66666666u, 0x66666666u}};
/* Order of the base point: 2^252 + 27742317777372353535851937790883648493 */
static const uint32_t order[8] = {0x5cf5d3edu, 0x5812631au, 0xa2f79cd6u, 0x14def9deu, 0, 0, 0, 0x10000000u};

/* 2^256 = 38 modulo p. */
static void fold(fe_t *r, uint64_t carry)
{
    while (carry != 0u) {
        uint64_t c = carry * 38u;
        for (size_t i = 0; i < 8u; i++) {
            c += r->v[i];
            r->v[i] = (uint32_t)c;
            c >>= 32;
        }
        carry = c;
    }
}

static void add(fe_t *r, const fe_t *a, const fe_t *b)
{
    uint64_t c = 0;
    for (size_t i = 0; i < 8u; i++) {
        c += (uint64_t)a->v[i] + b->v[i];
        r->v[i] = (uint32_t)c;
        c >>= 32;
    }
    fold(r, c);
}

static void sub(fe_t *r, const fe_t *a, const fe_t *b)
{
    /* a - b + 4 p, so that the result is never negative. 4 p = 2^257 - 76 = 2 * 2^256 - 76 */
    int64_t c = -76;
    for (size_t i = 0; i < 8u; i++) {
        c += (int64_t)a->v[i] - (int64_t)b->v[i];
        r->v[i] = (uint32_t)c;
        c >>= 32;
    }
    fold(r, (uint64_t)(c + 2));
}

static void mul(fe_t *r, const fe_t *a, const fe_t *b)
{
    uint32_t t[16] = {0};
    uint64_t c;

    for (size_t i = 0; i < 8u; i++) {
        c = 0;
        for (size_t j = 0; j < 8u; j++) {
            c += (uint64_t)a->v[i] * b->v[j] + t[i + j]; /* at most 2^64 - 1 */
            t[i + j] = (uint32_t)c;
            c >>= 32;
        }
        t[i + 8u] = (uint32_t)c;
    }
    c = 0;
    for (size_t i = 0; i < 8u; i++) {
        c += (uint64_t)t[i + 8u] * 38u + t[i];
        r->v[i] = (uint32_t)c;
        c >>= 32;
    }
    fold(r, c);
}

/* The one representation below p. */
static void normal(fe_t *r)
{
    static const uint32_t p[8] = {0xffffffedu, 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu, 0x7fffffffu};
    for (unsigned round = 0; round < 2u; round++) {
        uint32_t t[8];
        int64_t c = 0;
        for (size_t i = 0; i < 8u; i++) {
            c += (int64_t)r->v[i] - (int64_t)p[i];
            t[i] = (uint32_t)c;
            c >>= 32;
        }
        if (c == 0)
            memcpy(r->v, t, sizeof t);
    }
}

static bool equal(const fe_t *a, const fe_t *b)
{
    fe_t x = *a, y = *b;
    normal(&x);
    normal(&y);
    return memcmp(&x, &y, sizeof x) == 0;
}

static void to_bytes(uint8_t out[32], const fe_t *a)
{
    fe_t x = *a;
    normal(&x);
    for (size_t i = 0; i < 32u; i++)
        out[i] = (uint8_t)(x.v[i / 4u] >> (8u * (i % 4u)));
}

static void from_bytes(uint32_t v[8], const uint8_t in[32])
{
    for (size_t i = 0; i < 8u; i++, in += 4)
        v[i] = in[0] | (uint32_t)in[1] << 8 | (uint32_t)in[2] << 16 | (uint32_t)in[3] << 24;
}

/* a^(2^n - 1) times a^(rest): exponent bits from the top, all ones except the lowest byte low. */
static void power(fe_t *r, const fe_t *a, unsigned bits, uint8_t low)
{
    fe_t x = one;
    for (unsigned i = bits; i-- > 0u;) {
        mul(&x, &x, &x);
        if (i >= 8u || ((uint32_t)low >> i & 1u) != 0u)
            mul(&x, &x, a);
    }
    *r = x;
}

/* RFC 8032, 5.1.4: these formulas are complete, they also double. */
static void ge_add(ge_t *r, const ge_t *p, const ge_t *q)
{
    fe_t a, b, c, e, f, g, h, s, t;

    sub(&s, &p->y, &p->x);
    sub(&t, &q->y, &q->x);
    mul(&a, &s, &t);
    add(&s, &p->y, &p->x);
    add(&t, &q->y, &q->x);
    mul(&b, &s, &t);
    mul(&c, &p->t, &d2);
    mul(&c, &c, &q->t);
    mul(&f, &p->z, &q->z);
    add(&f, &f, &f);
    sub(&e, &b, &a);
    add(&h, &b, &a);
    add(&g, &f, &c);
    sub(&f, &f, &c);
    mul(&r->x, &e, &f);
    mul(&r->y, &g, &h);
    mul(&r->t, &e, &h);
    mul(&r->z, &f, &g);
}

static void ge_double(ge_t *r, const ge_t *p)
{
    fe_t a, b, c, e, f, g, h, s;

    mul(&a, &p->x, &p->x);
    mul(&b, &p->y, &p->y);
    mul(&c, &p->z, &p->z);
    add(&c, &c, &c);
    add(&h, &a, &b);
    add(&s, &p->x, &p->y);
    mul(&s, &s, &s);
    sub(&e, &h, &s);
    sub(&g, &a, &b);
    add(&f, &c, &g);
    mul(&r->x, &e, &f);
    mul(&r->y, &g, &h);
    mul(&r->t, &e, &h);
    mul(&r->z, &f, &g);
}

/* RFC 8032, 5.1.3. Gives the negative of the point. */
static bool ge_from_bytes(ge_t *r, const uint8_t in[32])
{
    fe_t u, v, v3, x, y, check;
    uint8_t back[32];

    from_bytes(y.v, in);
    y.v[7] &= 0x7fffffffu;
    to_bytes(back, &y);
    back[31] |= in[31] & 0x80u;
    if (memcmp(back, in, sizeof back) != 0)
        return false; /* y is not below p */
    mul(&u, &y, &y);
    mul(&v, &u, &d);
    sub(&u, &u, &one);
    add(&v, &v, &one);
    /* x = u v^3 (u v^7)^((p - 5) / 8). The exponent 2^252 - 3 has 252 bits, all ones except the second lowest */
    mul(&v3, &v, &v);
    mul(&v3, &v3, &v);
    mul(&x, &v3, &v3);
    mul(&x, &x, &v);
    mul(&x, &x, &u);
    power(&x, &x, 252, 0xfd);
    mul(&x, &x, &v3);
    mul(&x, &x, &u);
    mul(&check, &x, &x);
    mul(&check, &check, &v);
    if (!equal(&check, &u)) {
        fe_t minus;
        sub(&minus, &zero, &u);
        if (!equal(&check, &minus))
            return false;
        mul(&x, &x, &root);
    }
    to_bytes(back, &x);
    const bool odd = (back[0] & 1u) != 0u, want_odd = (in[31] & 0x80u) != 0u;
    if (equal(&x, &zero) && want_odd)
        return false;
    if (odd == want_odd)
        sub(&x, &zero, &x);
    r->x = x;
    r->y = y;
    r->z = one;
    mul(&r->t, &x, &y);
    return true;
}

static bool below_order(const uint32_t s[8])
{
    for (size_t i = 8; i-- > 0u;) {
        if (s[i] != order[i])
            return s[i] < order[i];
    }
    return false;
}

/* 512 bit number modulo the order, one bit after the other. */
static void reduce(uint32_t r[8], const uint8_t in[64])
{
    memset(r, 0, 32);
    for (size_t bit = 512; bit-- > 0u;) {
        uint32_t carry = (uint32_t)in[bit / 8u] >> (bit % 8u) & 1u;
        for (size_t i = 0; i < 8u; i++) {
            const uint32_t next = r[i] >> 31;
            r[i] = r[i] << 1 | carry;
            carry = next;
        }
        if (!below_order(r)) {
            int64_t c = 0;
            for (size_t i = 0; i < 8u; i++) {
                c += (int64_t)r[i] - (int64_t)order[i];
                r[i] = (uint32_t)c;
                c >>= 32;
            }
        }
    }
}

bool ed25519_verify(const uint8_t public_key[32], const uint8_t *message, size_t len, const uint8_t signature[64])
{
    ge_t a, b = {.x = base_x, .y = base_y, .z = one}, sum, q = {.x = zero, .y = one, .z = one, .t = zero};
    uint32_t s[8], k[8];
    uint8_t hash[64], r[32], sign[32];
    fe_t inverse, x, y;

    from_bytes(s, &signature[32]);
    if (!below_order(s) || !ge_from_bytes(&a, public_key))
        return false;
    sha512_3(signature, 32, public_key, 32, message, len, hash);
    reduce(k, hash);
    mul(&b.t, &b.x, &b.y);
    ge_add(&sum, &a, &b);
    for (size_t bit = 253; bit-- > 0u;) { /* q = s B - k A, both numbers at the same time */
        const unsigned sb = s[bit / 32u] >> (bit % 32u) & 1u, kb = k[bit / 32u] >> (bit % 32u) & 1u;
        ge_double(&q, &q);
        if (sb != 0u && kb != 0u)
            ge_add(&q, &q, &sum);
        else if (sb != 0u)
            ge_add(&q, &q, &b);
        else if (kb != 0u)
            ge_add(&q, &q, &a);
    }
    power(&inverse, &q.z, 255, 0xeb); /* z^(p - 2) */
    mul(&x, &q.x, &inverse);
    mul(&y, &q.y, &inverse);
    to_bytes(r, &y);
    to_bytes(sign, &x);
    r[31] |= (uint8_t)((sign[0] & 1u) << 7);
    return memcmp(r, signature, sizeof r) == 0;
}
