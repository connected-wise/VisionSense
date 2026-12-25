/* SPDX-License-Identifier: Apache-2.0 */
/* Host tests of the shared parts. The flash is a model that refuses wrong writes and can lose power at every step. */
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rk_cobs.h"
#include "rk_crc32.h"
#include "rk_fw_info.h"
#include "rk_node.h"
#include "rk_ring.h"
#include "rk_sched.h"
#include "rk_version.h"
#include "rk_wdt.h"

#define CHECK(x) \
    do { \
        checks++; \
        if (!(x)) { \
            printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); \
            exit(1); \
        } \
    } while (0)

static unsigned long checks;
static uint64_t rng = 0x9e3779b97f4a7c15u;

static uint32_t rnd(uint32_t below)
{
    rng ^= rng << 13;
    rng ^= rng >> 7;
    rng ^= rng << 17;
    return (uint32_t)(rng >> 32) % below;
}

/* ------------------------------------------------------------------ flash model */
#define PAGE 2048u
#define PAGES 10u
#define BASE 0x08078000u
static struct {
    uint8_t data[PAGE * PAGES];
    bool written[PAGE * PAGES / 8u], broken[PAGE * PAGES / 8u];
    long steps_left; /* -1: no power cut */
    unsigned long steps, erases[PAGES], misuse;
    bool fail_writes;
    jmp_buf cut;
} fl;

static void flash_new(void)
{
    memset(&fl, 0, sizeof fl);
    memset(fl.data, 0xff, sizeof fl.data);
    fl.steps_left = -1;
}

/* A step that the power cut hits leaves rubbish behind: a word with random bits, half of the time with bad check bits, or a page erased in part. */
static bool power_goes(void)
{
    fl.steps++;
    return fl.steps_left >= 0 && fl.steps_left-- == 0;
}

static int m_erase(void *ctx, uint32_t addr)
{
    (void)ctx;
    const uint32_t at = addr - BASE;
    if (at % PAGE != 0u || at >= sizeof fl.data) {
        fl.misuse++;
        return -1;
    }
    const bool cut = power_goes();
    for (uint32_t w = at / 8u; w < (at + PAGE) / 8u; w++) {
        if (cut && rnd(2) != 0u) {
            fl.broken[w] = rnd(2) != 0u;
            continue;
        }
        memset(&fl.data[w * 8u], 0xff, 8);
        fl.written[w] = fl.broken[w] = false;
    }
    fl.erases[at / PAGE]++;
    if (cut)
        longjmp(fl.cut, 1);
    return 0;
}

static int m_program(void *ctx, uint32_t addr, const void *data, size_t len)
{
    (void)ctx;
    const uint32_t at = addr - BASE;
    if (at % 8u != 0u || len % 8u != 0u || at + len > sizeof fl.data) {
        fl.misuse++;
        return -1;
    }
    for (size_t i = 0; i < len; i += 8) {
        const size_t w = (at + i) / 8u;
        if (fl.fail_writes)
            return -1;
        if (fl.written[w]) {
            fl.misuse++;
            return -1;
        }
        const bool cut = power_goes();
        memcpy(&fl.data[w * 8u], (const uint8_t *)data + i, 8);
        fl.written[w] = true;
        if (cut) {
            for (size_t k = 0; k < 8; k++)
                fl.data[w * 8u + k] |= (uint8_t)rnd(256);
            fl.broken[w] = rnd(2) != 0u;
            longjmp(fl.cut, 1);
        }
    }
    return 0;
}

static int m_read(void *ctx, uint32_t addr, void *data, size_t len)
{
    (void)ctx;
    const uint32_t at = addr - BASE;
    if (at + len > sizeof fl.data) {
        fl.misuse++;
        return -1;
    }
    memcpy(data, &fl.data[at], len);
    for (size_t w = at / 8u; w < (at + len + 7u) / 8u; w++) {
        if (fl.broken[w])
            return -1;
    }
    return 0;
}

static const rk_flash_t flash = {.page_size = PAGE, .erase = m_erase, .program = m_program, .read = m_read};

/* ------------------------------------------------------------------ small parts */
static void test_crc(void)
{
    uint8_t d[300];
    CHECK(rk_crc32(0, "123456789", 9) == 0xcbf43926u);
    for (unsigned k = 0; k < 500; k++) {
        const size_t n = rnd(sizeof d), cut = rnd((uint32_t)n + 1u);
        uint32_t c = 0xffffffffu;
        for (size_t i = 0; i < n; i++) {
            d[i] = (uint8_t)rnd(256);
            c ^= d[i];
            for (unsigned b = 0; b < 8; b++)
                c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1u)));
        }
        CHECK(rk_crc32(0, d, n) == ~c);
        CHECK(rk_crc32(rk_crc32(0, d, cut), d + cut, n - cut) == ~c);
    }
}

static void test_cobs(void)
{
    uint8_t in[600], out[RK_COBS_MAX(600)], back[600];
    for (unsigned k = 0; k < 20000; k++) {
        const size_t n = rnd(sizeof in + 1u);
        const uint32_t zeros = rnd(4) * 60u;
        for (size_t i = 0; i < n; i++)
            in[i] = rnd(256) < zeros ? 0u : (uint8_t)(1u + rnd(255));
        const size_t c = rk_cobs_encode(in, n, out, sizeof out);
        CHECK(c > 0u && c <= RK_COBS_MAX(n) && memchr(out, 0, c) == NULL);
        CHECK(rk_cobs_encode(in, n, back, c - 1u < sizeof back ? c - 1u : 0u) == 0u);
        CHECK(rk_cobs_decode(out, c, back, sizeof back) == (int)n && memcmp(in, back, n) == 0);
        CHECK(rk_cobs_decode(out, c, out, sizeof out) == (int)n && memcmp(in, out, n) == 0);
        for (size_t i = 0; i < c; i++)
            out[i] = (uint8_t)rnd(256);
        (void)rk_cobs_decode(out, c, back, rnd(sizeof back)); /* must stay inside of its buffers */
    }
}

static void test_ring(void)
{
    uint8_t buf[64], in[80], out[80];
    rk_ring_t r;
    uint8_t w = 0, x = 0;
    CHECK(!rk_ring_init(&r, buf, 63) && !rk_ring_init(&r, buf, 0) && rk_ring_init(&r, buf, 64));
    r.head = r.tail = 0xffffffc8u; /* the counters wrap during the test */
    uint32_t used = 0;
    for (unsigned k = 0; k < 20000; k++) {
        const uint32_t n = rnd(sizeof in);
        if (rnd(2) != 0u) {
            for (uint32_t i = 0; i < n; i++)
                in[i] = (uint8_t)(w + i);
            const bool ok = rk_ring_write(&r, in, n);
            CHECK(ok == (n <= 64u - used));
            if (ok) {
                w = (uint8_t)(w + n);
                used += n;
            }
        } else {
            const uint32_t got = rk_ring_read(&r, out, n);
            CHECK(got == (n < used ? n : used));
            for (uint32_t i = 0; i < got; i++)
                CHECK(out[i] == x++);
            used -= got;
        }
        CHECK(rk_ring_used(&r) == used && rk_ring_free(&r) == 64u - used);
    }
}

static uint32_t fake_us;
static uint32_t micros(void) { return fake_us; }
static void busy(void *arg) { fake_us += *(uint32_t *)arg; }

static void test_sched(void)
{
    uint32_t cost[3] = {100, 50, 0};
    rk_task_t t[3] = {{.name = "a", .run = busy, .arg = &cost[0], .period_ms = 1}, {.name = "b", .run = busy, .arg = &cost[1], .period_ms = 10, .offset_ms = 5}, {.name = "c", .run = busy, .arg = &cost[2], .period_ms = 100}};
    rk_sched_t s;
    uint32_t ms = 0xfffffc00u; /* the clock wraps after 1024 ms */
    fake_us = 0xfff00000u;
    rk_sched_init(&s, t, 3, micros, ms);
    for (unsigned k = 0; k < 3000; k++, ms++) {
        const uint32_t start = fake_us;
        (void)rk_sched_poll(&s, ms);
        fake_us = start + 1000u;
    }
    CHECK(t[0].runs == 3000u && t[1].runs == 300u && t[2].runs == 30u && t[0].late + t[1].late + t[2].late == 0u);
    CHECK(t[0].worst_us == 100u && s.load == 10u);
    ms += 50; /* a long stop costs runs, but does not cause a burst */
    const uint32_t before = t[0].runs;
    CHECK(rk_sched_poll(&s, ms) == 1u && t[0].runs == before + 1u && t[0].late == 50u);
    CHECK(rk_sched_poll(&s, ms) == 1u && t[0].runs == before + 1u);
}

static void test_wdt(void)
{
    rk_wdt_t w;
    uint32_t now = 0xffffff00u;
    rk_wdt_init(&w);
    const uint8_t a = rk_wdt_add(&w, 100, now), b = rk_wdt_add(&w, 500, now);
    for (unsigned k = 0; k < 50; k++, now += 50) {
        rk_wdt_checkin(&w, a, now);
        if (k % 8u == 0u)
            rk_wdt_checkin(&w, b, now);
        CHECK(rk_wdt_ok(&w, now));
    }
    rk_wdt_checkin(&w, b, now);
    CHECK(!rk_wdt_ok(&w, now + 200u) && w.failed == a);
    rk_wdt_checkin(&w, a, now + 200u);
    CHECK(!rk_wdt_ok(&w, now + 200u)); /* stays bad */
    rk_wdt_init(&w);
    for (unsigned k = 0; k < RK_WDT_MAX; k++)
        CHECK(rk_wdt_add(&w, 1, 0) == k);
    CHECK(rk_wdt_add(&w, 1, 0) == RK_WDT_NONE);
}

#define SAME(...) \
    do { \
        char a_[40], b_[40]; \
        const size_t n_ = rk_format(a_, sizeof a_, __VA_ARGS__); \
        const int m_ = snprintf(b_, sizeof b_, __VA_ARGS__); \
        CHECK(strcmp(a_, b_) == 0 && n_ == strlen(b_) && m_ >= 0); \
    } while (0)

static char log_line[200];
static bool log_full;
static bool log_sink(void *ctx, rk_log_level_t level, const char *text, size_t len)
{
    (void)ctx;
    (void)level;
    if (log_full)
        return false;
    memcpy(log_line, text, len + 1u);
    return true;
}

static void test_log(void)
{
    for (unsigned k = 0; k < 3000; k++) {
        const int v = (int)(rnd(0xffffffffu) >> rnd(32)) * (rnd(2) != 0u ? 1 : -1);
        const unsigned u = (unsigned)v;
        SAME("%d %u %x %X", v, u, u, u);
        SAME("[%8d] [%-8d] [%08d]", v, v, v);
        SAME("%ld %lu %llx %zu", (long)v, (unsigned long)u, (unsigned long long)u << 20, (size_t)u);
    }
    SAME("%d %lld", -2147483647 - 1, (long long)(-9223372036854775807ll - 1));
    SAME("%s|%5s|%-5s|%c|%%", "text", "ab", "cd", 'x');
    char small[8];
    CHECK(rk_format(small, sizeof small, "%s", "longer than the buffer") == 7u && strcmp(small, "longer ") == 0);
    rk_log_init(log_sink, NULL, RK_LOG_INFO);
    rk_log(RK_LOG_DEBUG, "not shown");
    CHECK(log_line[0] == '\0');
    log_full = true;
    rk_log(RK_LOG_INFO, "lost");
    rk_log(RK_LOG_INFO, "lost");
    CHECK(rk_log_lost() == 2u);
    log_full = false;
    rk_log(RK_LOG_WARN, "volts %u", 12u);
    CHECK(strcmp(log_line, "[2 lines lost] volts 12") == 0 && rk_log_lost() == 0u);
}

/* ------------------------------------------------------------------ settings */
static size_t make_data(uint8_t *d, uint32_t number)
{
    const size_t n = 1u + (number * 37u) % 500u;
    for (size_t i = 0; i < n; i++)
        d[i] = (uint8_t)(number * 7u + i * 13u);
    return n;
}

static void test_store(void)
{
    static uint8_t want[600], got[600];
    size_t len;
    rk_store_t s;
    volatile unsigned long cuts = 0;

    flash_new();
    rk_store_init(&s, &flash, BASE, BASE + PAGE);
    CHECK(rk_store_load(&s, got, sizeof got, &len) == RK_STORE_EMPTY && len == 0u);
    /* Without power cuts: every version comes back, both pages wear the same, equal data is not written again. */
    for (uint32_t v = 1; v <= 40; v++) {
        const size_t n = make_data(want, v);
        CHECK(rk_store_save(&s, want, n) == RK_STORE_OK);
        const unsigned long steps = fl.steps;
        CHECK(rk_store_save(&s, want, n) == RK_STORE_OK && fl.steps == steps);
        rk_store_init(&s, &flash, BASE, BASE + PAGE);
        CHECK(rk_store_load(&s, got, sizeof got, &len) == (v == 1u ? RK_STORE_ONE_COPY : RK_STORE_OK) && len == n && memcmp(want, got, n) == 0);
    }
    CHECK(fl.erases[0] == 20u && fl.erases[1] == 20u);
    CHECK(rk_store_save(&s, want, PAGE) == RK_STORE_ERROR);
    /* One damaged copy: the other one is used. */
    fl.data[s.addr[s.current] - BASE + 30u] ^= 1u;
    rk_store_init(&s, &flash, BASE, BASE + PAGE);
    CHECK(rk_store_load(&s, got, sizeof got, &len) == RK_STORE_ONE_COPY && len == make_data(want, 39) && memcmp(want, got, len) == 0);

    /* The power goes at every single step of a write, several times in a row. */
    flash_new();
    volatile uint32_t version = 0; /* the newest version that a save reported as good */
    for (volatile long at = 0; at < 80; at++) {
        for (volatile unsigned round = 0; round < 20; round++) {
            rk_store_init(&s, &flash, BASE, BASE + PAGE);
            const rk_store_result_t r = rk_store_load(&s, got, sizeof got, &len);
            if (version == 0u && r == RK_STORE_EMPTY) {
                CHECK(len == 0u);
            } else {
                CHECK(r == RK_STORE_OK || r == RK_STORE_ONE_COPY);
                const bool old = len == make_data(want, version) && memcmp(want, got, len) == 0;
                const bool new = len == make_data(want, version + 1u) && memcmp(want, got, len) == 0;
                CHECK((old && version != 0u) || new);
                if (new)
                    version = version + 1u;
            }
            fl.steps_left = at;
            if (setjmp(fl.cut) == 0) {
                const size_t n = make_data(want, version + 1u);
                CHECK(rk_store_save(&s, want, n) == RK_STORE_OK);
                version = version + 1u;
            } else {
                cuts = cuts + 1u;
            }
            fl.steps_left = -1;
        }
    }
    CHECK(cuts > 500u && fl.misuse == 0u);
    /* A flash that refuses to write: the error is reported and the old copy stays. */
    rk_store_init(&s, &flash, BASE, BASE + PAGE);
    (void)rk_store_load(&s, got, sizeof got, &len);
    fl.fail_writes = true;
    CHECK(rk_store_save(&s, "new", 3) == RK_STORE_ERROR);
    fl.fail_writes = false;
    size_t len2;
    rk_store_init(&s, &flash, BASE, BASE + PAGE);
    CHECK(rk_store_load(&s, want, sizeof want, &len2) == RK_STORE_ONE_COPY && len2 == len && memcmp(want, got, len) == 0);
    printf("     store: %lu power cuts\n", cuts);
}

static const rk_param_def_t defs[] = {RKP_PWR_PARAM_TABLE(RK_PARAM_DEF)};
#define COUNT (sizeof defs / sizeof defs[0])

static uint32_t bits(float v)
{
    uint32_t r;
    memcpy(&r, &v, sizeof r);
    return r;
}

static void test_params(void)
{
    uint32_t value[COUNT], raw;
    uint8_t type;
    rk_store_t s;
    rk_params_t p;
    size_t f = 0, u = 0;

    flash_new();
    rk_store_init(&s, &flash, BASE, BASE + PAGE);
    CHECK(rk_params_init(&p, defs, value, COUNT, &s) == RK_STORE_EMPTY);
    for (size_t i = 0; i < COUNT; i++) {
        CHECK(value[i] == defs[i].def && rk_params_is_stored(&p, defs[i].id));
        CHECK(rk_params_set(&p, defs[i].id, defs[i].type, defs[i].min) == RK_PARAM_OK && rk_params_set(&p, defs[i].id, defs[i].type, defs[i].max) == RK_PARAM_OK);
        CHECK(rk_params_get(&p, defs[i].id, &type, &raw) && type == defs[i].type && raw == defs[i].max);
        if (defs[i].type == 2u)
            f = i;
        if (defs[i].type == 0u && defs[i].max < UINT32_MAX)
            u = i;
    }
    CHECK(rk_params_set(&p, defs[f].id, 2, bits(NAN)) == RK_PARAM_BAD_VALUE && rk_params_set(&p, defs[f].id, 2, bits(INFINITY)) == RK_PARAM_BAD_VALUE);
    CHECK(rk_params_set(&p, defs[f].id, 0, 1) == RK_PARAM_BAD_VALUE && rk_params_set(&p, defs[u].id, 0, defs[u].max + 1u) == RK_PARAM_BAD_VALUE);
    CHECK(rk_params_set(&p, 0xfffe, 0, 1) == RK_PARAM_UNKNOWN && !rk_params_get(&p, 0xfffe, &type, &raw));
    rk_params_defaults(&p);
    CHECK(rk_params_set(&p, defs[u].id, 0, defs[u].max) == RK_PARAM_OK);
    CHECK(rk_params_is_stored(&p, defs[u].id) == (defs[u].max == defs[u].def));
    CHECK(rk_params_save(&p) == RK_PARAM_OK && rk_params_is_stored(&p, defs[u].id));
    memset(value, 0, sizeof value);
    rk_store_init(&s, &flash, BASE, BASE + PAGE);
    CHECK(rk_params_init(&p, defs, value, COUNT, &s) == RK_STORE_ONE_COPY && value[u] == defs[u].max && value[f] == defs[f].def);
    CHECK(rk_param_u32(&p, defs[u].id) == defs[u].max && fabsf(rk_param_f32(&p, defs[f].id)) >= 0.0f);
    /* A newer firmware with tighter limits and a new parameter list keeps what still fits. */
    rk_param_def_t less[2] = {defs[u], {.id = 0x7777, .type = 0, .def = 5, .min = 0, .max = 9}};
    less[0].max = less[0].def;
    CHECK(rk_params_init(&p, less, value, 2, &s) == RK_STORE_ONE_COPY && value[0] == defs[u].def && value[1] == 5u);
    CHECK(fl.misuse == 0u);
}

/* ------------------------------------------------------------------ event log */
#define LOG_BASE (BASE + 2u * PAGE)
#define LOG_PAGES 3u

static rk_event_t event(uint32_t n) { return (rk_event_t){.code = (uint16_t)n, .value = (int32_t)(n * 3u), .uptime_ms = n, .source = 1, .severity = 2}; }

/* The log holds events without gaps in their order, with the right content. Returns the newest index. */
static uint32_t check_log(const rk_evlog_t *l, uint32_t *count)
{
    rk_event_t e;
    uint32_t last = 0;
    *count = 0;
    for (uint32_t from = 0; rk_evlog_read(l, from, &e); from = e.index + 1u) {
        CHECK(e.index > last && e.index < l->next_index);
        CHECK(e.value == (int32_t)(e.uptime_ms * 3u) && e.code == (uint16_t)e.uptime_ms);
        last = e.index;
        (*count)++;
    }
    return last;
}

static void test_evlog(void)
{
    static rk_evlog_t l;
    uint32_t count;
    rk_event_t e;

    flash_new();
    rk_evlog_init(&l, &flash, LOG_BASE, LOG_PAGES);
    CHECK(l.start == 1u && l.next_index == 1u && !rk_evlog_read(&l, 0, &e));
    for (uint32_t n = 1; n <= 1000; n++) {
        e = event(n);
        CHECK(rk_evlog_add(&l, &e) == n);
        while (rk_evlog_flush(&l)) {
        }
        CHECK(check_log(&l, &count) == n && count >= (n < 128u ? n : 128u)); /* two of three pages are always full */
        if (n % 97u == 0u) {
            const uint16_t start = l.start;
            rk_evlog_init(&l, &flash, LOG_BASE, LOG_PAGES);
            CHECK(l.next_index == n + 1u && l.start == start + 1u);
        }
    }
    for (unsigned k = 0; k < RK_EVLOG_QUEUE + 3u; k++) {
        e = event(k);
        (void)rk_evlog_add(&l, &e);
    }
    CHECK(l.lost == 3u);
    while (rk_evlog_flush(&l)) {
    }
    const uint32_t next = l.next_index;
    CHECK(rk_evlog_clear(&l) && !rk_evlog_read(&l, 0, &e) && l.next_index == next);
    fl.fail_writes = true; /* a broken flash loses the event, but does not hang */
    (void)rk_evlog_add(&l, &e);
    unsigned tries = 0;
    while (rk_evlog_flush(&l))
        tries++;
    CHECK(tries < 20u && l.lost == 4u);
    fl.fail_writes = false;

    /* Power cuts everywhere. An event that was flushed before the cut must still be there afterwards. */
    flash_new();
    volatile uint32_t safe = 0;
    volatile unsigned long cuts = 0;
    for (volatile unsigned round = 0; round < 3000; round++) {
        rk_evlog_init(&l, &flash, LOG_BASE, LOG_PAGES);
        const uint32_t newest = check_log(&l, &count);
        CHECK(newest >= safe && newest + 1u == l.next_index && (safe < 130u || count >= 60u));
        safe = newest;
        fl.steps_left = (long)rnd(60);
        if (setjmp(fl.cut) == 0) {
            for (unsigned k = rnd(20); k > 0u; k--) {
                e = event(l.next_index);
                const uint32_t i = rk_evlog_add(&l, &e);
                while (rk_evlog_flush(&l)) {
                }
                CHECK(l.lost == 0u);
                safe = i;
            }
        } else {
            cuts = cuts + 1u;
        }
        fl.steps_left = -1;
    }
    CHECK(cuts > 500u && fl.misuse == 0u && fl.erases[2] > 20u);
    printf("     event log: %lu power cuts, %u events\n", cuts, (unsigned)safe);
}

/* ------------------------------------------------------------------ protocol node against a small host */
#define MAX_OUT 600u
static rkp_frame_t out[MAX_OUT];
static unsigned outs;
static rkp_rx_t host_rx;
static rkp_join_t host_join;
static unsigned commands;
static bool tx_full;

static bool h_uart(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    if (tx_full)
        return false;
    for (size_t i = 0; i < len; i++) {
        const int r = rkp_rx_byte(&host_rx, data[i], &out[outs]);
        CHECK(r >= 0);
        if (r == 1)
            outs = (outs + 1u) % MAX_OUT;
    }
    return true;
}
static bool h_can(void *ctx, uint32_t id, const uint8_t *data, size_t len)
{
    (void)ctx;
    static rkp_frame_t f;
    const int r = rkp_join(&host_join, id, data, len, &f);
    CHECK(r >= 0);
    if (r == 1) {
        out[outs] = f;
        out[outs].flags |= 0x80u; /* mark for this test: came over CAN */
        outs = (outs + 1u) % MAX_OUT;
    }
    return true;
}
static size_t h_free(void *ctx)
{
    (void)ctx;
    return 32;
}
static uint64_t fake_ns;
static uint64_t h_now(void *ctx, uint8_t *flags)
{
    (void)ctx;
    *flags = RKP_FLAG_TIME_LOCKED;
    return fake_ns += 1000u;
}
static uint8_t h_command(void *ctx, unsigned link, const rkp_frame_t *f)
{
    (void)ctx;
    (void)link;
    (void)f;
    commands++;
    return RKP_RESULT_OK;
}
static bool h_get(void *ctx, unsigned link, uint8_t type)
{
    (void)ctx;
    (void)link;
    (void)type;
    return false;
}
static void h_beat(void *ctx, rkp_heartbeat_t *h)
{
    (void)ctx;
    h->cpu_load = 7;
}
static bool service_ok;
static bool h_service(void *ctx, unsigned link)
{
    (void)ctx;
    (void)link;
    return service_ok;
}

static rk_node_t node;
static uint32_t now;

static void to_node(unsigned link, uint8_t type, uint16_t seq, uint8_t version, const uint8_t *p, size_t len)
{
    rkp_frame_t f = {.type = type, .seq = seq, .version = version, .len = (uint8_t)len};
    if (len > 0u)
        memcpy(f.payload, p, len);
    if (link == RK_LINK_UART) {
        /* Built by hand, because the encoder only makes frames of its own version. */
        uint8_t body[RKP_RAW_MAX], w[RKP_WIRE_MAX + 1u];
        const size_t n = (size_t)rkp_body_encode(&f, body, sizeof body);
        body[1] = (uint8_t)(((unsigned)version << 4) | (body[1] & 15u));
        const uint32_t crc = rk_crc32(0, body, n - 4u);
        for (unsigned i = 0; i < 4u; i++)
            body[n - 4u + i] = (uint8_t)(crc >> (8u * i));
        const size_t c = rk_cobs_encode(body, n, w, sizeof w - 1u);
        CHECK(c > 0u);
        w[c] = 0;
        rk_node_uart_rx(&node, w, c + 1u, 5000, now);
    } else {
        uint8_t body[RKP_RAW_MAX], d[64];
        uint32_t id;
        size_t size;
        const int n = rkp_body_encode(&f, body, sizeof body);
        for (unsigned i = 0; (size = rkp_can_piece(body, (size_t)n, RKP_BOARD_PWR, true, i, &id, d)) != 0u; i++)
            rk_node_can_rx(&node, id, d, size, 5000, now);
    }
}

#define SEND(link, seq, NAME, name, ...) \
    do { \
        const rkp_##name##_t m_ = {__VA_ARGS__}; \
        uint8_t p_[RKP_PAYLOAD_MAX]; \
        const int n_ = rkp_##name##_encode(&m_, p_, sizeof p_); \
        CHECK(n_ >= 0); \
        outs = 0; \
        to_node(link, RKP_ID_##NAME, seq, RKP_VERSION, p_, (size_t)n_); \
    } while (0)

static uint8_t ack(uint8_t type, uint16_t seq)
{
    rkp_ack_t a;
    CHECK(outs >= 1u && out[outs - 1u].type == RKP_ID_ACK);
    CHECK(rkp_ack_decode(&a, out[outs - 1u].payload, out[outs - 1u].len) == RKP_OK && a.acked_type == type && a.acked_seq == seq);
    return a.result;
}

static void test_node(void)
{
    static rk_evlog_t l;
    static uint32_t value[COUNT];
    static rk_params_t p;
    static rk_store_t s;
    static const uint8_t uid[12] = {1, 2, 3};
    static const rk_node_config_t cfg = {.board = RKP_BOARD_PWR, .hw_rev = 65, .has_can = true, .fw_minor = 1, .uart_send = h_uart, .can_send = h_can,
                                         .can_free = h_free, .now_ns = h_now, .command = h_command, .get = h_get, .heartbeat = h_beat, .service_allowed = h_service};
    flash_new();
    rk_store_init(&s, &flash, BASE, BASE + PAGE);
    (void)rk_params_init(&p, defs, value, COUNT, &s);
    rk_evlog_init(&l, &flash, LOG_BASE, LOG_PAGES);
    rkp_rx_init(&host_rx);
    rkp_join_init(&host_join, RKP_BOARD_PWR, false);
    now = 0xfffff000u;
    rk_node_init(&node, &cfg, &p, &l, RKP_RESET_CAUSE_POWER, 0, uid, now);

    /* INFO at once and every 10 s, HEARTBEAT every second, on both links. */
    unsigned info = 0, beats = 0, can = 0;
    for (unsigned k = 0; k < 3000; k++, now += 10u) {
        outs = 0;
        rk_node_tick(&node, now);
        for (unsigned i = 0; i < outs; i++) {
            info += out[i].type == RKP_ID_INFO;
            beats += out[i].type == RKP_ID_HEARTBEAT;
            can += (out[i].flags & 0x80u) != 0u;
        }
    }
    CHECK(info == 6u && beats == 60u && can == 33u && host_rx.lost == 0u);

    /* Time request. */
    SEND(RK_LINK_UART, 1, TIME_REQ, time_req, .t1 = 77);
    rkp_time_resp_t tr;
    CHECK(outs == 1u && out[0].type == RKP_ID_TIME_RESP && rkp_time_resp_decode(&tr, out[0].payload, out[0].len) == RKP_OK && tr.t1 == 77u && tr.t2 == 5000u && tr.t3 == fake_ns - 1000u);

    /* Read and write a parameter. */
    rkp_param_value_t pv;
    SEND(RK_LINK_UART, 2, GET, get, .type = RKP_ID_PARAM_VALUE, .param_id = defs[0].id);
    CHECK(outs == 1u && rkp_param_value_decode(&pv, out[0].payload, out[0].len) == RKP_OK && pv.param_id == defs[0].id && pv.value == defs[0].def && pv.stored == 1u);
    SEND(RK_LINK_UART, 3, PARAM_SET, param_set, .param_id = defs[0].id, .value_type = defs[0].type, .store = 1, .value = defs[0].min);
    CHECK(ack(RKP_ID_PARAM_SET, 3) == RKP_RESULT_OK && value[0] == defs[0].min && rk_params_is_stored(&p, defs[0].id));
    const unsigned long erases = fl.erases[0] + fl.erases[1];
    CHECK(erases == 1u);
    SEND(RK_LINK_UART, 4, PARAM_SET, param_set, .param_id = 0xfff0, .value = 1);
    CHECK(ack(RKP_ID_PARAM_SET, 4) == RKP_RESULT_UNKNOWN);
    SEND(RK_LINK_UART, 5, GET, get, .type = 0xee);
    CHECK(ack(RKP_ID_GET, 5) == RKP_RESULT_UNKNOWN);

    /* A command that comes twice with the same number runs once and is answered twice. */
    SEND(RK_LINK_UART, 6, CHANNEL_SET, channel_set, .channel = 1, .action = 1);
    CHECK(ack(RKP_ID_CHANNEL_SET, 6) == RKP_RESULT_OK && commands == 1u);
    SEND(RK_LINK_UART, 6, CHANNEL_SET, channel_set, .channel = 1, .action = 1);
    CHECK(ack(RKP_ID_CHANNEL_SET, 6) == RKP_RESULT_OK && commands == 1u);
    now += 2000u;
    SEND(RK_LINK_UART, 6, CHANNEL_SET, channel_set, .channel = 1, .action = 1);
    CHECK(commands == 2u);

    /* The service bus may not switch channels before service mode is on. */
    SEND(RK_LINK_CAN, 1, CHANNEL_SET, channel_set, .channel = 1, .action = 1);
    CHECK(ack(RKP_ID_CHANNEL_SET, 1) == RKP_RESULT_NOT_ALLOWED && commands == 2u && (out[outs - 1u].flags & 0x80u) != 0u);
    SEND(RK_LINK_CAN, 2, SERVICE, service, .mode = 1, .key = RK_SERVICE_KEY, .timeout_s = 5);
    CHECK(ack(RKP_ID_SERVICE, 2) == RKP_RESULT_NOT_NOW);
    service_ok = true;
    SEND(RK_LINK_CAN, 3, SERVICE, service, .mode = 1, .key = 1, .timeout_s = 5);
    CHECK(ack(RKP_ID_SERVICE, 3) == RKP_RESULT_BAD_VALUE);
    SEND(RK_LINK_CAN, 4, SERVICE, service, .mode = 1, .key = RK_SERVICE_KEY, .timeout_s = 5);
    CHECK(ack(RKP_ID_SERVICE, 4) == RKP_RESULT_OK && rk_node_service(&node, RK_LINK_CAN));
    SEND(RK_LINK_CAN, 5, CHANNEL_SET, channel_set, .channel = 1, .action = 1);
    CHECK(ack(RKP_ID_CHANNEL_SET, 5) == RKP_RESULT_OK && commands == 3u);
    now += 5100u;
    rk_node_tick(&node, now);
    CHECK(!rk_node_service(&node, RK_LINK_UART | RK_LINK_CAN));
    /* The board can end it earlier. */
    SEND(RK_LINK_CAN, 6, SERVICE, service, .mode = 1, .key = RK_SERVICE_KEY, .timeout_s = 3600);
    CHECK(ack(RKP_ID_SERVICE, 6) == RKP_RESULT_OK && rk_node_service(&node, RK_LINK_CAN));
    rk_node_service_end(&node, RK_LINK_CAN);
    SEND(RK_LINK_CAN, 7, CHANNEL_SET, channel_set, .channel = 1, .action = 1);
    CHECK(ack(RKP_ID_CHANNEL_SET, 7) == RKP_RESULT_NOT_ALLOWED && commands == 3u && !rk_node_service(&node, RK_LINK_CAN));

    /* Each link has its own service mode. What the module opens gives no right to the service bus, and the other way round. */
    SEND(RK_LINK_UART, 7, SERVICE, service, .mode = 1, .key = RK_SERVICE_KEY, .timeout_s = 20);
    CHECK(ack(RKP_ID_SERVICE, 7) == RKP_RESULT_OK && rk_node_service(&node, RK_LINK_UART) && !rk_node_service(&node, RK_LINK_CAN));
    SEND(RK_LINK_CAN, 8, CHANNEL_SET, channel_set, .channel = 1, .action = 1);
    CHECK(ack(RKP_ID_CHANNEL_SET, 8) == RKP_RESULT_NOT_ALLOWED && commands == 3u);
    const uint32_t kept = l.next_index;
    SEND(RK_LINK_CAN, 9, EVENT_LOG_REQ, event_log_req, .action = RKP_LOG_ACTION_CLEAR);
    CHECK(ack(RKP_ID_EVENT_LOG_REQ, 9) == RKP_RESULT_NOT_ALLOWED && l.next_index == kept);
    SEND(RK_LINK_CAN, 10, SERVICE, service, .mode = 1, .key = RK_SERVICE_KEY, .timeout_s = 5);
    CHECK(ack(RKP_ID_SERVICE, 10) == RKP_RESULT_OK && rk_node_service(&node, RK_LINK_CAN));
    SEND(RK_LINK_CAN, 11, SERVICE, service, .mode = 0);
    CHECK(ack(RKP_ID_SERVICE, 11) == RKP_RESULT_OK && !rk_node_service(&node, RK_LINK_CAN) && rk_node_service(&node, RK_LINK_UART));
    SEND(RK_LINK_CAN, 12, SERVICE, service, .mode = 1, .key = RK_SERVICE_KEY, .timeout_s = 5);
    CHECK(ack(RKP_ID_SERVICE, 12) == RKP_RESULT_OK);
    now += 5100u; /* each one has its own time */
    rk_node_tick(&node, now);
    CHECK(!rk_node_service(&node, RK_LINK_CAN) && rk_node_service(&node, RK_LINK_UART));
    SEND(RK_LINK_CAN, 13, SERVICE, service, .mode = 1, .key = RK_SERVICE_KEY, .timeout_s = 3600);
    CHECK(ack(RKP_ID_SERVICE, 13) == RKP_RESULT_OK);
    SEND(RK_LINK_UART, 8, SERVICE, service, .mode = 0);
    CHECK(ack(RKP_ID_SERVICE, 8) == RKP_RESULT_OK && !rk_node_service(&node, RK_LINK_UART) && rk_node_service(&node, RK_LINK_CAN));
    SEND(RK_LINK_CAN, 14, CHANNEL_SET, channel_set, .channel = 1, .action = 1);
    CHECK(ack(RKP_ID_CHANNEL_SET, 14) == RKP_RESULT_OK && commands == 4u);
    rk_node_service_end(&node, RK_LINK_CAN);
    commands = 3;

    /* Another protocol version: no answer to the command, but INFO, at most once per second. */
    outs = 0;
    const uint8_t cmd[2] = {1, 1};
    to_node(RK_LINK_UART, RKP_ID_CHANNEL_SET, 9, RKP_VERSION + 1u, cmd, 2);
    to_node(RK_LINK_UART, RKP_ID_CHANNEL_SET, 10, RKP_VERSION + 1u, cmd, 2);
    CHECK(outs == 1u && out[0].type == RKP_ID_INFO && commands == 3u);

    /* HOST_STATE counts as a sign of life for its time. */
    CHECK(!rk_node_host_alive(&node, 3000));
    SEND(RK_LINK_UART, 11, HOST_STATE, host_state, .state = 1);
    CHECK(rk_node_host_alive(&node, 3000));
    now += 3001u;
    rk_node_tick(&node, now);
    CHECK(!rk_node_host_alive(&node, 3000));

    /* The event log comes back over the link. */
    for (unsigned k = 0; k < 10; k++, now += 10u)
        rk_node_tick(&node, now);
    SEND(RK_LINK_UART, 12, EVENT_LOG_REQ, event_log_req, .action = RKP_LOG_ACTION_READ);
    CHECK(ack(RKP_ID_EVENT_LOG_REQ, 12) == RKP_RESULT_OK);
    outs = 0;
    unsigned replay = 0;
    uint32_t last = 0;
    for (unsigned k = 0; k < 100; k++, now += 10u)
        rk_node_tick(&node, now);
    for (unsigned i = 0; i < outs; i++) {
        rkp_event_t e;
        if (out[i].type != RKP_ID_EVENT)
            continue;
        CHECK(rkp_event_decode(&e, out[i].payload, out[i].len) == RKP_OK && (e.flags & RKP_EVENT_FLAGS_REPLAY) != 0u && e.index > last);
        last = e.index;
        replay++;
    }
    CHECK(replay == l.next_index - 1u && replay >= 3u);

    /* A host that stores a new value every second must not wear out the flash: 8 at once, then one per minute. Each value here is new. */
    for (unsigned k = 0; k < 7u; k++, now += 60000u)
        rk_node_tick(&node, now);
    unsigned stored = 0, busy = 0;
    const unsigned long erases_before = fl.erases[0] + fl.erases[1];
    for (unsigned k = 0; k < 3600u; k++, now += 1000u) {
        const uint32_t was = value[0], next = defs[0].min + 1u + k % 2u;
        SEND(RK_LINK_UART, (uint16_t)(100u + k), PARAM_SET, param_set, .param_id = defs[0].id, .value_type = defs[0].type, .store = 1, .value = next);
        const uint8_t r = ack(RKP_ID_PARAM_SET, (uint16_t)(100u + k));
        CHECK(r == RKP_RESULT_OK ? value[0] == next : r == RKP_RESULT_BUSY && value[0] == was);
        stored += r == RKP_RESULT_OK;
        busy += r == RKP_RESULT_BUSY;
        rk_node_tick(&node, now);
    }
    CHECK(stored >= 66u && stored <= 69u && stored + busy == 3600u && fl.erases[0] + fl.erases[1] - erases_before <= 69u);
    SEND(RK_LINK_UART, 8, PARAM_SET, param_set, .param_id = defs[0].id, .value_type = defs[0].type, .store = 0, .value = defs[0].min);
    CHECK(ack(RKP_ID_PARAM_SET, 8) == RKP_RESULT_OK && value[0] == defs[0].min); /* without the flash there is no limit */

    /* A full transmit buffer costs frames, not more. */
    tx_full = true;
    rk_node_event(&node, 1, 1, 1, 1);
    CHECK(node.tx_dropped == 1u);
    tx_full = false;
    CHECK(fl.misuse == 0u);
}

/* ------------------------------------------------------------------ versions */
static void put_info(uint32_t program, uint32_t magic, uint32_t board, uint32_t version, uint32_t patch)
{
    const uint32_t w[4] = {magic, board | version, patch, 0};
    for (uint32_t at = 0; at < sizeof w; at += 8u)
        CHECK(m_program(NULL, program + RK_FW_INFO_OFFSET + at, &w[at / 4u], 8) == 0);
}

/* The rule of both boards and both boot loaders: major, then minor, then patch. */
static void test_version(void)
{
    const uint32_t running = BASE, image = BASE + 4u * PAGE;

    for (unsigned k = 0; k < 4000u; k++) {
        uint32_t a[3], b[3];
        for (unsigned i = 0; i < 3u; i++) { /* often equal, and with the ends of the range */
            a[i] = rnd(4) != 0u ? rnd(3) : i < 2u ? 255u - rnd(2) : 65535u - rnd(2);
            b[i] = rnd(2) != 0u ? a[i] : rnd(3);
        }
        const bool older = a[0] != b[0] ? a[0] < b[0] : a[1] != b[1] ? a[1] < b[1] : a[2] < b[2];
        flash_new();
        put_info(image, RK_FW_MAGIC, 2, a[0] << 8 | a[1] << 16, a[2]);
        put_info(running, RK_FW_MAGIC, 2, b[0] << 8 | b[1] << 16, b[2]);
        CHECK(rk_version_older(&flash, image, running) == older);
    }
    /* Nothing to compare with: no program there, a word that cannot be read, a program for the other board, a copy that was cut before the
       last part of the version. */
    for (unsigned k = 0; k < 7u; k++) {
        flash_new();
        put_info(image, k == 0u ? 0u : RK_FW_MAGIC, k == 1u ? 1u : 2u, 1u << 16, 0);
        if (k != 2u)
            put_info(running, k == 3u ? 0u : RK_FW_MAGIC, 2, k == 6u ? 1u << 16 : 2u << 16, k == 6u ? 0xffffffffu : 0u);
        fl.broken[RK_FW_INFO_OFFSET / 8u] = k == 4u;
        CHECK(rk_version_older(&flash, image, running) == (k == 5u));
    }
    CHECK(fl.misuse == 0u);
}

int main(void)
{
    static const struct {
        const char *name;
        void (*run)(void);
    } tests[] = {{"crc", test_crc}, {"cobs", test_cobs}, {"ring", test_ring}, {"sched", test_sched}, {"wdt", test_wdt}, {"log", test_log},
                 {"store", test_store}, {"params", test_params}, {"evlog", test_evlog}, {"node", test_node}, {"version", test_version}};
    for (size_t i = 0; i < sizeof tests / sizeof tests[0]; i++) {
        const unsigned long before = checks;
        tests[i].run();
        printf("PASS %-8s %lu checks\n", tests[i].name, checks - before);
    }
    return 0;
}
