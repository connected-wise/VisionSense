/* SPDX-License-Identifier: Apache-2.0 */
#include "sbf.h"

#include <math.h>
#include <string.h>

#define HEADER 8u

/* CRC-CCITT: polynomial 0x1021, start value 0, high bit first (reference guide 4.1.1). Four bits at a time. */
uint16_t sbf_crc(const uint8_t *data, size_t len)
{
    static const uint16_t t[16] = {0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7, 0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef};
    uint32_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc = (crc << 4 & 0xffffu) ^ t[(crc >> 12 ^ data[i] >> 4) & 15u];
        crc = (crc << 4 & 0xffffu) ^ t[(crc >> 12 ^ data[i]) & 15u];
    }
    return (uint16_t)crc;
}

float sbf_f32(const uint8_t *p)
{
    const uint32_t raw = sbf_u32(p);
    float f;
    memcpy(&f, &raw, sizeof f);
    return f <= -1.9e10f ? NAN : f; /* -2e10 means that there is no value */
}

double sbf_f64(const uint8_t *p)
{
    const uint64_t raw = sbf_u32(p) | (uint64_t)sbf_u32(p + 4) << 32;
    double f;
    memcpy(&f, &raw, sizeof f);
    return f <= -1.9e10 ? (double)NAN : f;
}

void sbf_init(sbf_t *s, void *ctx, void (*block)(void *, uint16_t, const uint8_t *, size_t), void (*line)(void *, const char *, size_t))
{
    memset(s, 0, sizeof *s);
    s->ctx = ctx;
    s->block = block;
    s->line = line;
    s->need = 1;
}

void sbf_flush(sbf_t *s)
{
    s->used = s->text = 0;
    s->need = 1;
}

static void end_line(sbf_t *s)
{
    if (s->text != 0u) {
        s->ascii[s->text] = 0;
        s->line(s->ctx, s->ascii, s->text);
        s->text = 0;
    }
}

static void text(sbf_t *s, uint8_t c)
{
    if (c == '\r' || c == '\n') {
        end_line(s);
        return;
    }
    if (c < 0x20u || c > 0x7eu) { /* rest of a damaged block */
        s->text = 0;
        return;
    }
    if (s->text == SBF_LINE)
        end_line(s);
    s->ascii[s->text++] = (char)c;
    /* A prompt has no line end: COM1> or STOP>. */
    if (c == '>' && (s->text == 5u || s->text == 6u) && (memcmp(s->ascii, "COM", 3) == 0 || memcmp(s->ascii, "STOP", 4) == 0))
        end_line(s);
}

static void drop(sbf_t *s, size_t n)
{
    s->used -= n;
    memmove(s->buf, &s->buf[n], s->used);
}

/* Looks at the bytes in the buffer, delivers what is complete and sets need to the size at which it has to look again. */
static void scan(sbf_t *s)
{
    while (s->used != 0u) {
        const uint8_t *b = s->buf;
        if (b[0] != '$' || (s->used >= 2u && b[1] != '@')) {
            text(s, b[0]);
            drop(s, 1);
            continue;
        }
        if (s->used < HEADER) {
            s->need = s->used < 2u ? 2u : HEADER;
            return;
        }
        const size_t len = sbf_u16(&b[6]);
        const bool possible = len >= 12u && len % 4u == 0u && len <= SBF_MAX;
        if (possible && s->used < len) {
            s->need = len;
            return;
        }
        if (possible && sbf_crc(&b[4], len - 4u) == sbf_u16(&b[2])) {
            s->blocks++;
            s->block(s->ctx, sbf_u16(&b[4]) & 0x1fffu, b, len);
            drop(s, len);
            continue;
        }
        s->crc_errors++;
        s->text = 0;
        drop(s, 2); /* a good block may begin inside of the damaged one */
    }
    s->need = 1;
}

void sbf_push(sbf_t *s, const uint8_t *data, size_t len)
{
    while (len != 0u) {
        size_t n = s->need - s->used;
        n = n < len ? n : len;
        memcpy(&s->buf[s->used], data, n);
        s->used += n;
        data += n;
        len -= n;
        if (s->used == s->need)
            scan(s);
    }
}
