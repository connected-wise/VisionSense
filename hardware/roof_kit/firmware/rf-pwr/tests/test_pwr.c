/* SPDX-License-Identifier: Apache-2.0 */
/* The real pwr.c and meas.c against a simple car, converter and computer, in steps of 1 ms. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "meas.h"

#define CHECK(c)                                                     \
    do {                                                             \
        if (!(c)) {                                                  \
            printf("FAILED %s:%d %s: %s\n", __FILE__, __LINE__, name, #c); \
            exit(1);                                                 \
        }                                                            \
    } while (0)

static const char *name;
static struct {
    pwr_t p;
    pwr_in_t in;
    uint32_t now, on_for;
    bool on;
    int32_t battery, ign, temp, load;
    bool switch_dead, converter_dead, breaker; /* breaker: the LTC4364 has cut */
    /* computer: boots 20 s, then speaks once per second, needs 12 s to go down */
    bool computer_fitted, computer_hangs;
    uint32_t up_ms, down_ms;
    bool files_open;
    unsigned lost_files; /* the supply went while the computer was running */
    uint8_t extra;
} s;

static void begin(const char *n, uint32_t start)
{
    name = n;
    memset(&s, 0, sizeof s);
    s.now = start;
    s.battery = 12600;
    s.temp = 40;
    s.load = 12000;
    s.computer_fitted = true;
    pwr_init(&s.p, false, s.now);
}

static void step(void)
{
    s.now++;
    const int32_t sag = s.on ? s.load / 40 : 0; /* 25 mOhm in the cable */
    s.in.v_bat = s.battery - sag;
    s.in.v_ign = s.ign;
    s.in.t_fe = s.temp;
    s.on_for = s.on ? s.on_for + 1u : 0u;
    s.in.good = s.on_for > 20u && !s.switch_dead && !s.breaker;
    s.in.fault = s.breaker;
    s.in.v_out = s.in.good ? s.in.v_bat : 0;
    s.in.v_24 = s.in.good && s.on_for > 400u && !s.converter_dead && s.in.v_bat > 9000 ? 24000 : 0;
    s.in.i_bat = s.in.v_24 != 0 ? s.load : 0;

    if (s.in.v_24 == 0) {
        s.lost_files += s.files_open ? 1u : 0u;
        s.files_open = false;
        s.up_ms = s.down_ms = 0;
    } else if (s.computer_fitted) {
        s.up_ms++;
        if (s.up_ms == 5000u)
            s.files_open = true;
        const bool speaks = s.up_ms > 20000u && !s.computer_hangs && s.down_ms < 12000u;
        uint8_t status[8];
        pwr_status(&s.p, &s.in, status);
        if (speaks && ((status[2] & FLAG_STOP) != 0 || s.down_ms != 0u))
            s.down_ms++;
        if (s.down_ms == 12000u)
            s.files_open = false;
        if (speaks && s.now % 1000u == 0u) {
            const uint8_t m[2] = {s.down_ms != 0u ? HOST_GOES_DOWN : HOST_RUNS, s.extra};
            pwr_host(&s.p, m, 2, s.now);
        }
    }
    s.on = pwr_tick(&s.p, &s.in, s.now);
    /* always true: no supply without ignition or a stop that is running, nothing on above the limit for long */
    CHECK(!(s.on && s.p.state == PWR_OFF));
    CHECK(s.p.starts <= 3u);
}
static void run(uint32_t ms)
{
    while (ms-- != 0u)
        step();
}
static void drive(const char *n, uint32_t start)
{
    begin(n, start);
    s.ign = 12600;
    run(8000);
    s.battery = 14200;
    CHECK(s.on && s.p.state == PWR_RUN);
    run(30000);
    CHECK(s.p.host_seen && s.files_open);
}

static void test_normal(uint32_t start)
{
    begin("a day", start);
    run(5000);
    CHECK(!s.on && pwr_idle(&s.p, s.now));
    s.ign = 12600;
    run(2900);
    CHECK(!s.on);
    run(300);
    CHECK(s.on);
    run(60000);
    CHECK(s.p.state == PWR_RUN && s.files_open);
    s.ign = 0;
    run(900);
    CHECK(s.p.state == PWR_RUN);
    run(200);
    CHECK(s.p.state == PWR_STOP && pwr_left(&s.p, s.now) > 170u);
    run(12000);
    CHECK(s.on);
    run(12000);
    CHECK(!s.on && s.lost_files == 0u);
    run(15000);
    CHECK(s.p.state == PWR_OFF && pwr_idle(&s.p, s.now));
}

static void test_limits(void)
{
    begin("empty battery", 0);
    s.ign = s.battery = 11900;
    run(20000);
    CHECK(!s.on && s.p.state == PWR_WAIT);
    s.battery = 13800;
    run(3200);
    CHECK(s.on);

    drive("battery gets empty", 0);
    s.battery = 11100; /* 10.8 V with the load */
    run(59000);
    CHECK(s.p.state == PWR_RUN);
    run(1100);
    CHECK(s.p.state == PWR_STOP && s.p.why == WHY_BATTERY);
    run(40000);
    CHECK(!s.on && s.lost_files == 0u);
    run(60000);
    CHECK(!s.on && s.p.state == PWR_WAIT);

    drive("engine start for 1.5 s down to 9.4 V", 0);
    s.battery = 9700;
    run(1500);
    s.battery = 14200;
    run(5000);
    CHECK(s.p.state == PWR_RUN && s.lost_files == 0u);

    drive("jump start with 24 V", 0);
    s.battery = 26000;
    run(25);
    CHECK(!s.on && s.p.why == WHY_OVERVOLTAGE);
    run(60000);
    CHECK(!s.on);
    s.battery = 14200;
    run(3100);
    CHECK(s.on && s.p.starts == 0u);

    drive("hot", 0);
    s.temp = 108;
    run(6000);
    CHECK(s.p.state == PWR_STOP && s.p.why == WHY_HOT);
    run(40000);
    CHECK(!s.on && s.lost_files == 0u);
    s.temp = 80;
    run(20000);
    CHECK(s.on);

    drive("much too hot", 0);
    s.temp = 125;
    run(1100);
    CHECK(!s.on && s.p.why == WHY_HOT);
}

static void test_faults(void)
{
    begin("dead converter", 0);
    s.converter_dead = true;
    s.ign = 12600;
    run(120000);
    CHECK(!s.on && s.p.state == PWR_LOCK && s.p.why == WHY_CONVERTER && s.p.starts == 3u);
    s.converter_dead = false;
    run(60000);
    CHECK(!s.on);
    s.ign = 0;
    run(4000);
    s.ign = 12600;
    run(4000);
    CHECK(s.on);

    begin("switch does not close", 0);
    s.switch_dead = true;
    s.ign = 12600;
    run(3600);
    CHECK(!s.on && s.p.state == PWR_PAUSE && s.p.why == WHY_SWITCH);

    drive("overload", 0);
    s.load = 42000;
    s.battery = 15000;
    run(600);
    CHECK(!s.on && s.p.why == WHY_CURRENT);
    s.load = 12000;
    run(14000);
    CHECK(s.on);

    drive("the hardware cuts", 0);
    s.breaker = true;
    run(150);
    CHECK(!s.on && s.p.why == WHY_SWITCH);
    s.breaker = false;
    run(14000);
    CHECK(s.on && s.p.starts == 1u);
    run(610000);
    CHECK(s.p.starts == 0u);
}

static void test_computer(void)
{
    drive("ignition off for 3 s before the computer has reacted", 0);
    s.computer_hangs = true;
    s.ign = 0;
    run(3000);
    CHECK(s.p.state == PWR_STOP);
    s.computer_hangs = false;
    s.ign = 12600;
    /* the plant answers STOP at once, so keep it silent until the ignition is back for 1 s */
    s.computer_hangs = true;
    run(1200);
    CHECK(s.p.state == PWR_RUN && s.on);

    drive("ignition comes back while the computer goes down", 0);
    s.ign = 0;
    run(4000);
    s.ign = 12600;
    run(25000);
    CHECK(!s.on && s.lost_files == 0u);
    run(15000);
    CHECK(s.on);

    drive("computer hangs", 0);
    s.computer_hangs = true;
    run(300000);
    CHECK(s.p.state == PWR_RUN); /* a silent computer is no reason to cut on the road */
    s.ign = 0;
    run(12000);
    CHECK(!s.on);

    begin("no program on the computer", 0);
    s.computer_hangs = true;
    s.ign = 12600;
    run(60000);
    s.ign = 0;
    run(180000);
    CHECK(s.on);
    run(2000);
    CHECK(!s.on);

    drive("off by the computer", 0);
    s.extra = HOST_OFF_KEY;
    run(1000);
    CHECK(s.p.state == PWR_STOP && s.p.why == WHY_COMPUTER);
    s.extra = 0;
    run(120000);
    CHECK(!s.on && s.p.state == PWR_LOCK && s.lost_files == 0u);
    s.ign = 0;
    run(4000);
    s.ign = 12600;
    run(4000);
    CHECK(s.on);

    drive("reset of the controller on the road", 0);
    pwr_init(&s.p, true, s.now);
    run(30000);
    CHECK(s.p.state == PWR_RUN && s.on && s.lost_files == 0u);
    pwr_init(&s.p, true, s.now);
    s.ign = 0;
    run(40000);
    CHECK(!s.on && s.lost_files == 0u);
}

static void test_noise(void)
{
    begin("random events", 0xfffff000u);
    srand(1);
    for (unsigned i = 0; i < 400000u; i++) {
        if (rand() % 3000 == 0)
            s.ign = rand() % 2 ? 12600 : 0;
        if (rand() % 5000 == 0)
            s.battery = 6000 + rand() % 24000;
        if (rand() % 9000 == 0)
            s.temp = rand() % 140;
        s.breaker = rand() % 20000 == 0;
        const bool was = s.on;
        step();
        if (!was && s.on)
            CHECK(s.in.v_bat >= 12000 && s.in.v_bat <= 16500 && s.in.t_fe < 90 && s.p.ignition);
        if (s.p.state != PWR_START && s.on && s.p.hold[H_OVER].on)
            CHECK(s.now - s.p.hold[H_OVER].since < 21u);
    }
}

static void test_meas(void)
{
    name = "measuring";
    pwr_in_t v = {0};
    /* 3.3 V supply, reference 1500 steps at 3.0 V */
    const float step_mv = 3300.0f / 4095.0f;
    meas_raw_t r = {.vref = (uint16_t)(1500.0f * 3000.0f / 3300.0f)};
    r.v_bat = (uint16_t)(13500.0f / 31.0f / step_mv);
    r.v_out = (uint16_t)(13400.0f / 16.0f / step_mv);
    r.v_24 = (uint16_t)(24000.0f / 16.0f / step_mv);
    r.v_ign = (uint16_t)(12000.0f / 4.0f / step_mv);
    r.i_bat = (uint16_t)(20000.0f * 0.05f / step_mv);
    r.t_fe = 2047;
    meas(&r, 1500, &v);
    CHECK(abs(v.v_bat - 13500) < 40 && abs(v.v_out - 13400) < 25 && abs(v.v_24 - 24000) < 30 && abs(v.v_ign - 12000) < 15 && abs(v.i_bat - 20000) < 40);
    CHECK(v.t_fe >= 24 && v.t_fe <= 25);
    const float r100 = 10000.0f * expf(3435.0f * (1.0f / 373.15f - 1.0f / 298.15f));
    r.t_fe = (uint16_t)(4095.0f * r100 / (r100 + 10000.0f));
    meas(&r, 1500, &v);
    CHECK(v.t_fe >= 98 && v.t_fe <= 101);
    r.t_fe = 4095;
    meas(&r, 1500, &v);
    CHECK(v.t_fe == MEAS_BROKEN);
    r.vref = 0;
    meas(&r, 1500, &v);
    CHECK(abs(v.v_bat - 13500) < 40);
}

static void test_frames(void)
{
    drive("frames", 0);
    uint8_t a[8], b[8];
    pwr_status(&s.p, &s.in, a);
    CHECK(a[0] == PWR_RUN && a[1] == WHY_NONE && a[2] == (FLAG_IGNITION | FLAG_ON | FLAG_GOOD | FLAG_HOST));
    CHECK((a[4] | a[5] << 8) == s.in.v_bat / 10 && (a[6] | a[7] << 8) == s.in.i_bat / 10);
    pwr_values(&s.p, &s.in, 1, s.now, b);
    CHECK((b[2] | b[3] << 8) == 2400 && b[5] == 40 && b[6] == 1);
    const uint8_t bad[1] = {77};
    pwr_host(&s.p, bad, 1, s.now);
    pwr_host(&s.p, bad, 0, s.now);
    CHECK(s.p.host == HOST_RUNS);
}

int main(void)
{
    test_normal(0);
    test_normal(0xffff8000u); /* the clock wraps on the way */
    test_limits();
    test_faults();
    test_computer();
    test_noise();
    test_meas();
    test_frames();
    puts("rf-pwr: all tests passed");
    return 0;
}
