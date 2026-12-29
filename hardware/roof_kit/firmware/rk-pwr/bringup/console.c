/* SPDX-License-Identifier: Apache-2.0 */
#include "console.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rk_proto.h"

#define CAMERAS (RK_OUTEXP_EN_CAM0 | RK_OUTEXP_EN_CAM1)

static void say(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char *fmt, ...)
{
    char s[160];
    va_list ap;

    va_start(ap, fmt);
    const int n = vsnprintf(s, sizeof s - 2u, fmt, ap);
    va_end(ap);
    if (n < 0)
        return;
    size_t len = (size_t)n < sizeof s - 2u ? (size_t)n : sizeof s - 3u;
    s[len++] = '\r';
    s[len++] = '\n';
    (void)hw_uart_send((const uint8_t *)s, len);
}

static const char *cause_name(uint8_t c)
{
    static const char *const names[] = {
        [RKP_RESET_CAUSE_UNKNOWN] = "unknown",     [RKP_RESET_CAUSE_POWER] = "power",         [RKP_RESET_CAUSE_PIN] = "pin",
        [RKP_RESET_CAUSE_SOFTWARE] = "software",   [RKP_RESET_CAUSE_WATCHDOG] = "watchdog",   [RKP_RESET_CAUSE_BROWN_OUT] = "brown-out",
        [RKP_RESET_CAUSE_LOW_POWER] = "low power", [RKP_RESET_CAUSE_OPTION_BYTES] = "option bytes", [RKP_RESET_CAUSE_CRASH] = "crash",
        [RKP_RESET_CAUSE_UPDATE] = "update"};
    return c < sizeof names / sizeof names[0] ? names[c] : "?";
}

static void hello(const console_t *c)
{
    say("RK-PWR bring-up. This program switches nothing on by itself. Type help");
    say("chip %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x, reset %u (%s), crystal %s, self test %s", c->uid[0], c->uid[1], c->uid[2], c->uid[3], c->uid[4], c->uid[5], c->uid[6],
        c->uid[7], c->uid[8], c->uid[9], c->uid[10], c->uid[11], c->reset_cause, cause_name(c->reset_cause), c->crystal ? "ok" : "MISSING", c->self_test ? "ok" : "FAILED");
}

void console_init(console_t *c, const meas_factory_t *f, uint32_t now)
{
    meas_init(&c->meas, f);
    expand_init(&c->expand, hw_i2c, hw_i2c_recover, now);
    c->out = RK_OUTEXP_ALL_OFF;
    c->sys = RK_SYSEXP_OFF_12V;
    c->last_char = now;
    c->duty[0] = c->duty[1] = 100;
    hello(c);
}

static void apply(console_t *c)
{
    hw_sync(c->sync);
    hw_en_main(c->en);
    hw_sup_ok(c->sup_ok);
    hw_fan_duty(0, c->duty[0]);
    hw_fan_duty(1, c->duty[1]);
}

/* The expanders get one write per call of expand_tick, so the steps wait for each other here. */
static void push(console_t *c)
{
    static uint32_t t;
    for (unsigned i = 0; i < 12u; i++)
        expand_tick(&c->expand, c->out, c->sys, t++);
}

void console_all_off(console_t *c, const char *why)
{
    const bool was = c->en || c->out != RK_OUTEXP_ALL_OFF || c->sup_ok;

    c->sup_ok = false;
    hw_sup_ok(false);
    c->out &= (uint16_t)~CAMERAS;
    push(c);
    c->out = RK_OUTEXP_ALL_OFF;
    c->sys = RK_SYSEXP_OFF_12V;
    push(c);
    c->en = c->sync = false;
    apply(c);
    if (was)
        say("ALL OFF: %s", why);
}

static int32_t hottest(const meas_t *m)
{
    const int32_t t[3] = {m->t_a, m->t_b, m->t_fe};
    int32_t h = INT32_MIN;
    for (unsigned i = 0; i < 3u; i++)
        h = t[i] != INT32_MAX && t[i] > h ? t[i] : h;
    return h;
}

static void show_temp(const char *name, int32_t t)
{
    if (t == INT32_MAX)
        say("  %-6s no value", name);
    else
        say("  %-6s %ld.%ld C", name, (long)(t / 100), labs(t % 100) / 10);
}

static void show(const console_t *c)
{
    const meas_t *m = &c->meas;

    say("VDDA %ld  V_BAT %ld  V_PROT %ld  bus %ld  camera bus %ld  IGN %ld  loop %ld mV%s", (long)m->vdda, (long)m->v_bat, (long)m->v_prot, (long)m->v_bus, (long)m->v_cam,
        (long)m->v_ign, (long)m->v_loop, c->adc_ok ? "" : "  ADC BAD");
    say("PWR_EN %d  FE_FLT %d  OVP %d (%u times)  EN_MAIN %d  SYNC %d  SUP_OK %d", c->pins.pwr_en, c->pins.fe_fault, c->pins.ovp, c->pins.ovp_events, c->en, c->sync, c->sup_ok);
    if (c->expand.ok)
        say("U28 out %04x  U29 in %04x  U30 %02x", c->out, c->expand.in, c->expand.sys);
    else
        say("EXPANDERS DO NOT ANSWER, errors %lu", (unsigned long)c->expand.errors);
}

static void show_currents(const console_t *c)
{
    static const char *const names[MEAS_MONITORS] = {"lidar A", "lidar B", "lidar C", "radar 0", "radar 1", "radar 2", "radar 3", "radar 4",
                                                     "camera A", "camera B", "fan 0", "fan 1", "carrier", "phase A", "phase B", "battery"};
    for (unsigned i = 0; i < MEAS_MONITORS; i += 4u)
        say("  %-8s %5ld   %-8s %5ld   %-8s %5ld   %-8s %5ld mA", names[i], (long)c->meas.i[i], names[i + 1u], (long)c->meas.i[i + 1u], names[i + 2u], (long)c->meas.i[i + 2u],
            names[i + 3u], (long)c->meas.i[i + 3u]);
}

static void show_expanders(void)
{
    static const uint8_t addr[3] = {RK_OUTEXP_ADDR, RK_INEXP_ADDR, RK_SYSEXP_ADDR};
    for (unsigned i = 0; i < 3u; i++) {
        const uint8_t reg = 0;
        uint8_t v[2] = {0, 0};
        const int r = hw_i2c(addr[i], &reg, 1, v, i == 2u ? 1u : 2u);
        say("  %02x: %s, inputs %02x %02x", addr[i], r == 0 ? "answers" : "NO ANSWER", v[0], v[1]);
    }
}

static void help(void)
{
    say("Without load and without the computer module. The numbers in brackets are the steps in section 11 of DESIGN.md");
    say("  s              voltages and signals (4, 5)      i   currents      t   temperatures");
    say("  exp            read the three expanders         w 0|1   repeat s every second");
    say("  en 0|1         converters (6)                   sync 0|1   260 kHz to the converters");
    say("  cam12 0|1      12 V camera bus                  car 0|1   carrier output (12)");
    say("  ch N 0|1       output 0 to 9 (13)               fan N PERCENT   fan on with this speed, 0 is off");
    say("  loop 0|1       feed the stop loop (14)          supok 0|1   relay J14");
    say("  vst 0|1        5 V output on J11                led 0..3   LEDs");
    say("  off            everything off                   sleep   Stop mode (16)      hang   test of the watchdog");
}

static bool bus_good(const console_t *c)
{
    if (c->en && c->adc_ok && c->meas.v_bus >= BUS_READY)
        return true;
    say("refused: the bus is not up");
    return false;
}

static void set_bit(uint16_t *v, unsigned bits, bool on) { *v = (uint16_t)(on ? *v | bits : *v & ~bits); }
static void set_sys(uint8_t *v, unsigned bits, bool on) { *v = (uint8_t)(on ? *v | bits : *v & ~bits); }

static bool switch_command(console_t *c, const char *name, long a, long b, int n)
{
    const bool on = a == 1;

    if (n < 2 || (a != 0 && a != 1 && strcmp(name, "ch") != 0 && strcmp(name, "fan") != 0 && strcmp(name, "led") != 0))
        return false;
    if (strcmp(name, "en") == 0) {
        if (!on)
            console_all_off(c, "command");
        else if (!c->adc_ok || c->meas.v_bat < BUS_START_MIN || c->meas.v_bat > BUS_START_MAX)
            say("refused: the battery is not between 9 and 30 V");
        else if (!c->expand.ok)
            say("refused: the expanders do not answer, the outputs could be on");
        else
            c->en = true;
    } else if (strcmp(name, "sync") == 0) {
        c->sync = on;
    } else if (strcmp(name, "cam12") == 0) {
        if (on && !bus_good(c))
            return true;
        if (!on)
            set_bit(&c->out, CAMERAS, false);
        set_sys(&c->sys, RK_SYSEXP_OFF_12V, !on);
    } else if (strcmp(name, "car") == 0) {
        if (on && !bus_good(c))
            return true;
        if (!on) {
            set_bit(&c->out, CAMERAS, false); /* never a camera with power on a board without */
            push(c);
        }
        set_bit(&c->out, RK_OUTEXP_CAR_OFF, !on);
    } else if (strcmp(name, "ch") == 0) {
        if (n < 3 || a < 0 || a > 9 || (b != 0 && b != 1))
            return false;
        if (b == 1 && !bus_good(c))
            return true;
        if (b == 1 && a >= 8 && (c->out & RK_OUTEXP_CAR_OFF) != 0u) {
            say("refused: cameras only with the carrier on");
            return true;
        }
        set_bit(&c->out, 1u << (unsigned)a, b == 1);
    } else if (strcmp(name, "fan") == 0) {
        if (n < 3 || a < 0 || a > 1 || b < 0 || b > 100)
            return false;
        if (b != 0 && !bus_good(c))
            return true;
        c->duty[a] = (uint8_t)b;
        set_bit(&c->out, RK_OUTEXP_EN_FAN0 << (unsigned)a, b != 0);
    } else if (strcmp(name, "loop") == 0) {
        set_sys(&c->sys, RK_SYSEXP_LOOP_DRV, on);
    } else if (strcmp(name, "vst") == 0) {
        set_sys(&c->sys, RK_SYSEXP_VST_EN, on);
    } else if (strcmp(name, "supok") == 0) {
        c->sup_ok = on;
    } else if (strcmp(name, "led") == 0) {
        if (a < 0 || a > 3)
            return false;
        set_bit(&c->out, RK_OUTEXP_LED_RUN, (a & 1) == 0);
        set_bit(&c->out, RK_OUTEXP_LED_ERR, (a & 2) == 0);
    } else {
        return false;
    }
    say("ok");
    return true;
}

static void run_line(console_t *c)
{
    char *p = c->line;
    long v[2] = {0, 0};
    int n = 1;

    /* The name ends at the first space, up to two numbers follow. */
    const char *const name = p;
    p += strcspn(p, " ");
    while (*p == ' ' && n < 3) {
        char *end;
        *p++ = 0;
        v[n - 1] = strtol(p, &end, 10);
        if (end == p)
            break;
        p = end;
        n++;
    }
    const long a = v[0], b = v[1];
    if (*name == 0)
        return;
    if (c->locked && strcmp(name, "s") != 0 && strcmp(name, "i") != 0 && strcmp(name, "t") != 0) {
        c->locked = false;
        say("unlocked, type the command again");
    } else if (strcmp(name, "help") == 0) {
        help();
    } else if (strcmp(name, "s") == 0) {
        show(c);
    } else if (strcmp(name, "i") == 0) {
        show_currents(c);
    } else if (strcmp(name, "t") == 0) {
        show_temp("A", c->meas.t_a);
        show_temp("B", c->meas.t_b);
        show_temp("FE", c->meas.t_fe);
        show_temp("chip", c->meas.t_chip);
        say("  fans %u and %u rpm", hw_fan_rpm(0), hw_fan_rpm(1));
    } else if (strcmp(name, "exp") == 0) {
        show_expanders();
    } else if (strcmp(name, "off") == 0) {
        console_all_off(c, "command");
        say("ok");
    } else if (strcmp(name, "sleep") == 0) {
        console_all_off(c, "command");
        say("sleeping. The board resets when PWR_EN changes");
        c->sleep = true;
    } else if (strcmp(name, "hang") == 0) {
        console_all_off(c, "command");
        say("waiting for the watchdog");
        c->hang = true;
    } else if (strcmp(name, "w") == 0 && n == 2) {
        c->watch = a != 0;
    } else if (!switch_command(c, name, a, b, n)) {
        say("not understood: %s", name);
    }
}

void console_char(console_t *c, char ch, uint32_t now)
{
    c->last_char = now;
    if (ch == '\r' || ch == '\n') {
        c->line[c->len] = 0;
        if (c->len != 0u)
            run_line(c);
        c->len = 0;
    } else if (ch >= ' ' && ch <= '~' && c->len < sizeof c->line - 1u) {
        c->line[c->len++] = ch;
    }
}

static void trip(console_t *c, const char *why)
{
    console_all_off(c, why);
    c->locked = true;
}

void console_tick(console_t *c, uint32_t now)
{
    meas_raw_t r;

    c->ticks++;
    if (hw_adc_read(&r)) {
        uint32_t off = 0;
        for (unsigned i = 0; i < 12u; i++)
            off |= (c->out >> i & 1u) == 0u ? UINT32_C(1) << i : 0u;
        if ((c->out & RK_OUTEXP_CAR_OFF) != 0u)
            off |= UINT32_C(1) << X_IMON_CAR;
        meas_update(&c->meas, &r, off, c->meas.v_bus > 18000);
        c->adc_ok = c->meas.ok;
    } else if (c->ticks > 10u) {
        c->adc_ok = false;
    }
    hw_pins_read(&c->pins);
    if (!c->locked && c->en) {
        if (!c->adc_ok)
            trip(c, "the converters of the microcontroller do not work");
        else if (c->meas.v_bus > 25000)
            trip(c, "the bus is above 25 V");
        else if (hottest(&c->meas) > TOO_WARM)
            trip(c, "95 C on the board");
        else if (now - c->last_char > QUIET_LIMIT)
            trip(c, "nobody has typed for 10 minutes");
    }
    if (!c->hang)
        hw_wdt_kick();
    apply(c);
    expand_tick(&c->expand, c->out, c->sys, now);
    c->mux = (uint8_t)((c->mux + 1u) % 8u);
    hw_adc_mux(c->mux);
    if (c->watch && (int32_t)(now - c->next_watch) >= 0) {
        c->next_watch = now + 1000u;
        show(c);
    }
}
