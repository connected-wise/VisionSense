/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_log.h"

#include <string.h>

typedef struct {
    char *out;
    size_t cap, n;
} text_t;

static void put(text_t *t, char c)
{
    if (t->n + 1u < t->cap)
        t->out[t->n++] = c;
}

static void put_field(text_t *t, const char *s, size_t len, size_t width, bool left, bool zero, bool minus)
{
    const size_t total = len + (minus ? 1u : 0u);
    size_t pad = width > total ? width - total : 0u;

    for (; !left && !zero && pad > 0u; pad--)
        put(t, ' ');
    if (minus)
        put(t, '-');
    for (; !left && pad > 0u; pad--)
        put(t, '0');
    for (size_t i = 0; i < len; i++)
        put(t, s[i]);
    for (; pad > 0u; pad--)
        put(t, ' ');
}

size_t rk_vformat(char *out, size_t cap, const char *fmt, va_list ap)
{
    text_t t = {out, cap, 0};
    va_list args;

    if (cap == 0u)
        return 0;
    va_copy(args, ap);
    for (; *fmt != '\0'; fmt++) {
        if (*fmt != '%') {
            put(&t, *fmt);
            continue;
        }
        bool left = false, zero = false, minus = false;
        size_t width = 0;
        unsigned longs = 0;
        for (fmt++; *fmt == '-' || *fmt == '0'; fmt++) {
            left = left || *fmt == '-';
            zero = zero || *fmt == '0';
        }
        for (; *fmt >= '0' && *fmt <= '9'; fmt++)
            width = width < 100u ? width * 10u + (size_t)(*fmt - '0') : width;
        for (; *fmt == 'l' || *fmt == 'z'; fmt++)
            longs = *fmt == 'z' ? 3u : longs + 1u;
        unsigned long long v = 0;
        char digits[24];
        size_t n = 0;
        switch (*fmt) {
        case 'd':
        case 'i': {
            const long long s = longs == 0u ? va_arg(args, int) : longs == 1u ? va_arg(args, long) : longs == 3u ? (long long)va_arg(args, ptrdiff_t) : va_arg(args, long long);
            minus = s < 0;
            v = minus ? 0ull - (unsigned long long)s : (unsigned long long)s;
            break;
        }
        case 'u':
        case 'x':
        case 'X':
            v = longs == 0u ? va_arg(args, unsigned) : longs == 1u ? va_arg(args, unsigned long) : longs == 3u ? va_arg(args, size_t) : va_arg(args, unsigned long long);
            break;
        case 'c':
            digits[0] = (char)va_arg(args, int);
            put_field(&t, digits, 1, width, left, false, false);
            continue;
        case 's': {
            const char *s = va_arg(args, const char *);
            if (s == NULL)
                s = "(null)";
            put_field(&t, s, strlen(s), width, left, false, false);
            continue;
        }
        case '%':
            put(&t, '%');
            continue;
        default: /* not known: stop, because the arguments behind it cannot be read any more */
            put(&t, '?');
            goto end;
        }
        const unsigned base = *fmt == 'x' || *fmt == 'X' ? 16u : 10u;
        const char *set = *fmt == 'X' ? "0123456789ABCDEF" : "0123456789abcdef";
        do {
            digits[sizeof digits - ++n] = set[v % base];
            v /= base;
        } while (v != 0u);
        put_field(&t, &digits[sizeof digits - n], n, width, left, zero && !left, minus);
    }
end:
    va_end(args);
    out[t.n] = '\0';
    return t.n;
}

size_t rk_format(char *out, size_t cap, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    const size_t n = rk_vformat(out, cap, fmt, ap);
    va_end(ap);
    return n;
}

static struct {
    rk_log_sink_t sink;
    void *ctx;
    rk_log_level_t lowest;
    uint32_t lost;
} state;

void rk_log_init(rk_log_sink_t sink, void *ctx, rk_log_level_t lowest)
{
    state.sink = sink;
    state.ctx = ctx;
    state.lowest = lowest;
    state.lost = 0;
}

void rk_log(rk_log_level_t level, const char *fmt, ...)
{
    char line[160];
    size_t n = 0;
    va_list ap;

    if (state.sink == NULL || level < state.lowest)
        return;
    if (state.lost != 0u)
        n = rk_format(line, sizeof line, "[%lu lines lost] ", (unsigned long)state.lost);
    va_start(ap, fmt);
    n += rk_vformat(line + n, sizeof line - n, fmt, ap);
    va_end(ap);
    if (state.sink(state.ctx, level, line, n))
        state.lost = 0;
    else
        state.lost++;
}

uint32_t rk_log_lost(void) { return state.lost; }
