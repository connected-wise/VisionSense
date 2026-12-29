/* SPDX-License-Identifier: Apache-2.0 */
/* The small parts one by one: record that survives a reset, measurements, expanders, fans, thermal limits, hash and signature. */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "check.h"
#include "ed25519.h"
#include "expand.h"
#include "fans.h"
#include "limits.h"
#include "plant.h"
#include "sha2.h"

/* ------------------------------------------------------------------ keep */
static void test_keep(void)
{
    keep_store_t s, before;
    keep_t k = {0}, r;

    for (unsigned n = 0; n < 200u; n++) { /* rubbish after power on */
        for (size_t i = 0; i < sizeof s; i++)
            ((uint8_t *)&s)[i] = (uint8_t)rand();
        CHECK(!keep_load(&s, &r) && r.bus_on == 0 && r.crc == 0);
    }
    memset(&s, 0, sizeof s);
    CHECK(!keep_load(&s, &r));
    memset(&s, 0xff, sizeof s);
    CHECK(!keep_load(&s, &r));

    keep_erase(&s);
    for (uint32_t n = 0; n < 40u; n++) {
        k.carrier_ms = n;
        k.bus_on = 1;
        keep_save(&s, &k);
        CHECK(keep_load(&s, &r) && r.carrier_ms == n);
    }
    /* A reset in the middle of a write: the first i words of the older copy are new. */
    before = s;
    k.carrier_ms = 1234;
    keep_save(&s, &k);
    for (size_t i = 0; i < sizeof(keep_store_t) / 4u; i++) {
        keep_store_t cut = before;
        const size_t at = k.sequence % 2u == 0u ? 0u : sizeof(keep_t);
        memcpy((uint8_t *)&cut + at, (uint8_t *)&s + at, 4u * i < sizeof(keep_t) ? 4u * i : sizeof(keep_t));
        CHECK(keep_load(&cut, &r) && (r.carrier_ms == 39 || r.carrier_ms == 1234));
    }
    /* The number wraps. */
    k.sequence = UINT32_MAX - 1u;
    keep_save(&s, &k);
    k.carrier_ms = 77;
    keep_save(&s, &k);
    CHECK(keep_load(&s, &r) && r.carrier_ms == 77);
    k.carrier_ms = 78;
    keep_save(&s, &k);
    CHECK(keep_load(&s, &r) && r.carrier_ms == 78);
    /* Every flipped bit is found. */
    keep_erase(&s);
    CHECK(!keep_load(&s, &r));
    keep_erase(&s);
    CHECK(!keep_load(&s, &r)); /* also after a second time */
    keep_save(&s, &k);
    for (unsigned b = 0; b < sizeof(keep_t) * 8u; b++) {
        keep_store_t c = s;
        ((uint8_t *)&c.copy[k.sequence % 2u])[b / 8u] ^= (uint8_t)(1u << b % 8u);
        CHECK(!keep_load(&c, &r));
    }
    k.starts = KEEP_STARTS_MAX;
    CHECK(keep_hold(&k));
    k.starts++;
    CHECK(!keep_hold(&k));
}

/* ------------------------------------------------------------------ measurements */
static void test_meas(void)
{
    const meas_factory_t f = {.vref = 1655, .temp30 = 1036, .temp130 = 1378};
    meas_raw_t r = {.vref = 1505};
    meas_t m;

    /* Thermistor against the formula with double numbers. */
    for (int t = -40; t <= 125; t += 5) {
        const double res = 10000.0 * exp(3435.0 * (1.0 / (t + 273.15) - 1.0 / 298.15)), c = 4095.0 * res / (res + 10000.0);
        CHECK(abs(meas_ntc((uint16_t)(c + 0.5)) - t * 100) < 60);
    }
    CHECK(meas_ntc(0) == INT32_MAX && meas_ntc(4095) == INT32_MAX);

    meas_init(&m, &f);
    r.v_bat = 1000;
    meas_update(&m, &r, 0, false);
    CHECK(m.ok && abs(m.vdda - 3299) <= 1 && abs(m.v_bat - 24973) < 60 && m.t_a == INT32_MAX);
    /* The supply of the converter drifts by 5 %, the result stays. */
    r.vref = 1580;
    r.v_bat = 1050;
    meas_update(&m, &r, 0, false);
    CHECK(abs(m.v_bat - 24973) < 60);
    r.vref = 0;
    r.v_bat = 9;
    meas_update(&m, &r, 0, false);
    CHECK(!m.ok && abs(m.v_bat - 24973) < 60); /* the last good value stays */
    r.vref = 1200;
    meas_update(&m, &r, 0, false);
    CHECK(!m.ok);

    /* Zero of a monitor: found while the output is off, used while it is on. The gain comes from the end of line test. */
    r.vref = 1505;
    r.channel = X_IMON_CAR - 8u;
    r.mux[1] = 12; /* 9.7 mV, that is 97 mA of error */
    for (unsigned i = 0; i < 300u; i++)
        meas_update(&m, &r, UINT32_C(1) << X_IMON_CAR, true);
    CHECK(m.i[X_IMON_CAR] <= 1);
    m.gain[X_IMON_CAR] = 1.02f;
    r.mux[1] = 12 + 869; /* 7.0 A */
    for (unsigned i = 0; i < 30u; i++)
        meas_update(&m, &r, 0, true);
    CHECK(abs(m.i[X_IMON_CAR] - 7143) < 30);
    /* 100 mV with the output off is no offset, it stays visible. */
    r.mux[1] = 124;
    for (unsigned i = 0; i < 300u; i++)
        meas_update(&m, &r, UINT32_C(1) << X_IMON_CAR, true);
    CHECK(m.i[X_IMON_CAR] > 800);
    r.temp = (uint16_t)(1036.0 * 3000.0 / 3300.0);
    meas_update(&m, &r, 0, true);
    CHECK(abs(m.t_chip - 3000) < 60);
    r.temp = (uint16_t)((1036.0 + 342.0 * 55.0 / 100.0) * 3000.0 / 3300.0); /* the second factory value belongs to 130 C */
    meas_update(&m, &r, 0, true);
    CHECK(abs(m.t_chip - 8500) < 60);
    const meas_factory_t none = {.vref = 1655};
    meas_init(&m, &none);
    meas_update(&m, &r, 0, true);
    CHECK(m.ok && m.t_chip == INT32_MAX);
}

/* ------------------------------------------------------------------ expanders */
static struct {
    uint8_t reg[3][0x50];
    unsigned fail, recovers, writes, out_before_dir;
    bool dead;
} X;
static int x_transfer(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
    if (X.dead || X.fail != 0u) {
        X.fail -= X.fail != 0u ? 1u : 0u;
        return -1;
    }
    uint8_t *reg = X.reg[addr - 0x20u];
    for (size_t i = 1; i < wn; i++) {
        reg[w[0] + i - 1u] = w[i];
        X.writes++;
    }
    if (wn > 1u && w[0] == 6u && addr == 0x20u)
        X.out_before_dir += reg[2] == 0xffu && reg[3] == 0xffu ? 1u : 0u;
    if (rn != 0u)
        memcpy(r, &reg[w[0]], rn);
    return 0;
}
static void x_recover(void) { X.recovers++; }
static void x_power(void)
{
    memset(&X, 0, sizeof X);
    memset(X.reg, 0xff, sizeof X.reg);
}

static void test_expand(void)
{
    expand_t e;
    uint32_t t = UINT32_MAX - 40u; /* the clock wraps on the way */

    x_power();
    expand_init(&e, x_transfer, x_recover, t);
    for (unsigned i = 0; i < 20u; i++)
        expand_tick(&e, RK_OUTEXP_ALL_OFF, RK_SYSEXP_OFF_12V, t++);
    CHECK(e.ok && X.reg[0][2] == (RK_OUTEXP_ALL_OFF & 255) && X.reg[0][3] == RK_OUTEXP_ALL_OFF >> 8 && X.reg[2][1] == RK_SYSEXP_OFF_12V);
    CHECK(X.out_before_dir == 0 && X.reg[0][6] == 0 && (X.reg[0][7] & 0x7f) == 0 && (X.reg[2][3] & RK_SYSEXP_OUTPUTS) == 0);
    CHECK(X.reg[1][6] == 0xff && X.reg[1][7] == 0xff && X.reg[1][0x46] == 0xff && X.reg[1][0x47] == 0x1f);
    /* A new level is there within 3 ms. */
    unsigned n = 0;
    while (X.reg[0][2] != 1u && n < 20u) {
        expand_tick(&e, RK_OUTEXP_ALL_OFF | 1u, RK_SYSEXP_OFF_12V, t++);
        n++;
    }
    CHECK(n <= 3);
    /* One expander loses its supply for a moment: found and repaired. */
    memset(X.reg[0], 0xff, sizeof X.reg[0]);
    for (n = 0; n < 2000u && (X.reg[0][6] != 0u || X.reg[0][2] != 1u); n++)
        expand_tick(&e, RK_OUTEXP_ALL_OFF | 1u, RK_SYSEXP_OFF_12V, t++);
    CHECK(n < 1100 && e.repairs >= 1);
    /* Single errors do not matter, a dead bus does. */
    X.fail = 1;
    for (n = 0; n < 20u; n++)
        expand_tick(&e, RK_OUTEXP_ALL_OFF | 1u, RK_SYSEXP_OFF_12V, t++);
    CHECK(e.ok && e.errors >= 1);
    X.dead = true;
    for (n = 0; n < 100u && e.ok; n++)
        expand_tick(&e, RK_OUTEXP_ALL_OFF | 1u, RK_SYSEXP_OFF_12V, t++);
    CHECK(!e.ok && n < 60);
    for (n = 0; n < 3000u; n++)
        expand_tick(&e, RK_OUTEXP_ALL_OFF, RK_SYSEXP_OFF_12V, t++);
    CHECK(X.recovers > 2);
    X.dead = false;
    for (n = 0; n < 3000u && !(e.ok && X.reg[0][2] == 0u); n++)
        expand_tick(&e, RK_OUTEXP_ALL_OFF, RK_SYSEXP_OFF_12V, t++);
    CHECK(n < 1500);
}

/* ------------------------------------------------------------------ hash and signature */
static void hex(uint8_t *out, const char *s)
{
    for (; *s != 0; s += 2) {
        char b[3] = {s[0], s[1], 0};
        *out++ = (uint8_t)strtoul(b, NULL, 16);
    }
}

static void test_crypto(void)
{
    /* FIPS 180-4 examples, RFC 8032 section 7.1 tests 1 to 3. */
    static const char *const v[3][3] = {
        {"d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a", "",
         "e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e065224901555fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b"},
        {"3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c", "72",
         "92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da085ac1e43e15996e458f3613d0f11d8c387b2eaeb4302aeeb00d291612bb0c00"},
        {"fc51cd8e6218a1a38da47ed00230f0580816ed13ba3303ac5deb911548908025", "af82",
         "6291d657deec24024827e69c3abe01a30ce548a284743a445e3680d7db5ac3ac18ff9b538d16f290ae67f760984dc6594a7c15e9716ed28dc027beceea1ec40a"}};
    uint8_t key[32], msg[4], sig[64], h[32], want[32];
    sha256_t s;

    sha256_init(&s);
    sha256_add(&s, (const uint8_t *)"abc", 3);
    sha256_end(&s, h);
    hex(want, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    CHECK(memcmp(h, want, 32) == 0);
    sha256_init(&s);
    for (unsigned i = 0; i < 1000000u; i += 1000u) {
        static uint8_t a[1000];
        memset(a, 'a', sizeof a);
        sha256_add(&s, a, sizeof a);
    }
    sha256_end(&s, h);
    hex(want, "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    CHECK(memcmp(h, want, 32) == 0);

    for (unsigned i = 0; i < 3u; i++) {
        hex(key, v[i][0]);
        hex(msg, v[i][1]);
        hex(sig, v[i][2]);
        CHECK(ed25519_verify(key, msg, i, sig));
        for (unsigned b = 0; b < 512u; b += 37u) {
            sig[b / 8u] ^= (uint8_t)(1u << b % 8u);
            CHECK(!ed25519_verify(key, msg, i, sig));
            sig[b / 8u] ^= (uint8_t)(1u << b % 8u);
        }
        key[7] ^= 1u;
        CHECK(!ed25519_verify(key, msg, i, sig));
        key[7] ^= 1u;
        /* S + L would also fit the equation. RFC 8032 forbids it. */
        static const uint8_t order[32] = {0xed, 0xd3, 0xf5, 0x5c, 0x1a, 0x63, 0x12, 0x58, 0xd6, 0x9c, 0xf7, 0xa2, 0xde, 0xf9, 0xde, 0x14, [31] = 0x10};
        unsigned carry = 0;
        for (unsigned b = 0; b < 32u; b++) {
            carry += (unsigned)sig[32u + b] + order[b];
            sig[32u + b] = (uint8_t)carry;
            carry >>= 8;
        }
        CHECK(!ed25519_verify(key, msg, i, sig));
    }
}

/* ------------------------------------------------------------------ fans and limits */
static fans_t fan;
static fans_in_t fin;
static void fan_run(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        fin.now++;
        for (unsigned f = 0; f < 2u; f++)
            fin.rpm[f] = fan.on[f] && fin.rpm[f] != 1u ? 3000u : fin.rpm[f] == 1u ? 1u : 0u;
        fans_tick(&fan, &fin);
    }
}
static void test_fans(void)
{
    memset(&fin, 0, sizeof fin);
    fin.now = UINT32_MAX - 500u;
    fin.t_host = TEMP_UNKNOWN;
    fin.t_own = 3000;
    fin.request = 255;
    fans_init(&fan, fin.now);
    fan_run(100);
    CHECK(!fan.on[0] && !fan.on[1]);
    fin.power = true;
    fan_run(3000);
    CHECK(fan.on[0] && fan.on[1] && !fan.stopped[0]);
    fin.host_alive = fin.host_was_alive = true;
    fin.t_host = 4000;
    fan_run(20000);
    const uint8_t cool = fan.duty[0];
    fin.t_host = 9000;
    fan_run(20000);
    CHECK(fan.duty[0] == 100 && cool < 60);
    fin.t_host = 4000;
    fin.request = 90;
    fan_run(60000);
    CHECK(fan.duty[0] >= 90);
    fin.request = 0; /* the module can only ask for more */
    fan_run(60000);
    CHECK(fan.duty[0] > 0 && fan.duty[0] < 60);
    fin.host_alive = false; /* no data: full speed */
    fan_run(5000);
    CHECK(fan.duty[0] == 100 && fan.duty[1] == 100);
}

static void test_limits(void)
{
    limits_t l;
    limits_in_t in = {.power = true, .t_a = 5000, .t_b = 5000, .t_fe = 5000, .t_chip = 5000, .t_reduce = 7500, .t_off = 9500, .one_fan = {860, 1150},
                      .module_type = RKP_MODULE_TYPE_T4000, .speed = 0};
    limits_init(&l, 0);
    for (; in.now < 5000u; in.now++)
        limits_tick(&l, &in);
    CHECK(!l.hot && !l.too_hot && !l.sensor_bad && l.request == RKP_LIMIT_REQUEST_NORMAL);
    in.stopped[0] = true;
    for (; in.now < 10000u; in.now++)
        limits_tick(&l, &in);
    CHECK(l.request == RKP_LIMIT_REQUEST_REDUCE && l.module_power <= 860);
    in.stopped[1] = true;
    for (; in.now < 15000u; in.now++)
        limits_tick(&l, &in);
    CHECK(l.request != RKP_LIMIT_REQUEST_NORMAL);
    in.stopped[0] = in.stopped[1] = false;
    in.t_a = 9600;
    for (; in.now < 30000u; in.now++)
        limits_tick(&l, &in);
    CHECK(l.too_hot);
}

int main(void)
{
    test_keep();
    test_meas();
    test_expand();
    test_crypto();
    test_fans();
    test_limits();
    return check_result("test_units");
}
