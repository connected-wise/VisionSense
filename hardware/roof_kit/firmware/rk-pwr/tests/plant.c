/* SPDX-License-Identifier: Apache-2.0 */
#include "plant.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vectors.h"

plant_t P;
app_t A;
keep_store_t K;
early_t E;
uint8_t F[512 * 1024];
long flash_steps_left = -1, flash_erases;

static const meas_factory_t factory = {.vref = 1655, .temp30 = 1036, .temp130 = 1378};

/* ------------------------------------------------------------------ rules that must hold in every millisecond */
static void rule(bool good, const char *text)
{
    if (!good && P.broken == NULL && !P.quiet_rules) {
        P.broken = text;
        P.broken_at = P.ms;
    }
}

/* ------------------------------------------------------------------ flash */
static bool flash_power(void)
{
    if (flash_steps_left < 0)
        return true;
    if (flash_steps_left == 0)
        return false;
    flash_steps_left--;
    return true;
}
static int f_erase(void *ctx, uint32_t addr)
{
    (void)ctx;
    if (addr < 0x08000000u || addr >= 0x08080000u || addr % 2048u != 0u)
        return -1;
    if (flash_steps_left == 0)
        return -1;
    if (!flash_power()) {
        memset(&F[addr - 0x08000000u], 0x5a, 1024); /* half erased */
        return -1;
    }
    memset(&F[addr - 0x08000000u], 0xff, 2048);
    flash_erases++;
    return 0;
}
static int f_program(void *ctx, uint32_t addr, const void *data, size_t len)
{
    (void)ctx;
    if (addr < 0x08000000u || addr + len > 0x08080000u || addr % 8u != 0u || len % 8u != 0u)
        return -1;
    for (size_t i = 0; i < len; i += 8) {
        uint8_t *to = &F[addr - 0x08000000u + i];
        for (size_t j = 0; j < 8; j++) {
            if (to[j] != 0xffu)
                return -1; /* the chip refuses a second write */
        }
        if (!flash_power())
            return -1;
        memcpy(to, (const uint8_t *)data + i, 8);
    }
    return 0;
}
static int f_read(void *ctx, uint32_t addr, void *data, size_t len)
{
    (void)ctx;
    if (addr < 0x08000000u || addr + len > 0x08080000u)
        return -1;
    memcpy(data, &F[addr - 0x08000000u], len);
    return 0;
}
const rk_flash_t flash_model = {.page_size = 2048, .erase = f_erase, .program = f_program, .read = f_read};
void flash_erase_all(void) { memset(F, 0xff, sizeof F); }

/* ------------------------------------------------------------------ expanders */
/* Level at an output pin of U28 with its resistor on the board: enables down, the rest up. */
static bool u28(unsigned bit)
{
    if (((uint32_t)P.exp[0].dir >> bit & 1u) != 0u)
        return bit >= 12u;
    return ((uint32_t)P.exp[0].out >> bit & 1u) != 0u;
}
bool plant_output(unsigned n) { return u28(n); }
/* U30: P1 pulled up, P2 pulled up, P3 down, P4 down. */
static bool u30(unsigned bit)
{
    if (((uint32_t)P.exp[2].dir >> bit & 1u) != 0u)
        return bit == 1u || bit == 2u;
    return ((uint32_t)P.exp[2].out >> bit & 1u) != 0u;
}

static uint16_t u29_pins(void)
{
    uint16_t v = 0;
    for (unsigned i = 0; i < 12; i++)
        v |= (uint16_t)((P.ch_flt[i] ? 0u : 1u) << i);
    v |= P.vst_short && u30(1) && P.bus > 10.0f ? 0u : 1u << 12;
    /* A fault line without a pull-up floats. The model takes the worse level. */
    v &= (uint16_t)(P.exp[1].pull_en & P.exp[1].pull_sel) | 0xe000u;
    v |= P.car_pg && !P.car_no_pg ? 1u << 13 : 0u;
    v |= P.cam > 11.0f && !P.pg_12_low ? 1u << 14 : 0u;
    return v;
}
static uint8_t u30_pins(void)
{
    const bool pg = P.converter && P.bus > 21.5f;
    unsigned v = P.exp[2].out & (unsigned)~P.exp[2].dir;
    v |= P.fe_on ? 1u : 0u;
    v |= (pg && !P.pg_a_low) || P.pg_a_high ? 1u << 5 : 0u;
    v |= pg && !P.pg_b_low ? 1u << 6 : 0u;
    return (uint8_t)v;
}

int hw_i2c(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn)
{
    P.i2c_transfers++;
    if (P.i2c_stuck)
        return -1;
    if (P.i2c_errors != 0u) {
        P.i2c_errors--;
        return -1;
    }
    if (addr < 0x20u || addr > 0x22u || wn == 0u)
        return -1;
    const unsigned chip = addr - 0x20u;
    uint16_t *reg[4] = {NULL, &P.exp[chip].out, NULL, &P.exp[chip].dir};
    static uint16_t invert[3];
    reg[2] = &invert[chip];
    if (chip == 2u) {
        if (w[0] > 3u || wn > 2u || rn > 1u)
            return -1;
        if (wn == 2u && w[0] != 0u)
            *reg[w[0]] = w[1];
        if (rn == 1u)
            r[0] = w[0] == 0u ? u30_pins() : (uint8_t)*reg[w[0]];
        return 0;
    }
    uint16_t *extra = w[0] == 0x46u ? &P.exp[chip].pull_en : w[0] == 0x48u ? &P.exp[chip].pull_sel : NULL;
    if ((w[0] & 1u) != 0u || (w[0] > 6u && extra == NULL))
        return -1;
    uint16_t *to = extra != NULL ? extra : reg[w[0] / 2u];
    if (wn == 3u && to != NULL)
        *to = (uint16_t)(w[1] | w[2] << 8);
    if (rn == 2u) {
        const uint16_t v = to == NULL ? u29_pins() : *to;
        r[0] = (uint8_t)v;
        r[1] = (uint8_t)(v >> 8);
    }
    return 0;
}
void hw_i2c_recover(void)
{
    if (P.i2c_free_after_pulses)
        P.i2c_stuck = false;
}

static void exp_power_on(void)
{
    for (unsigned i = 0; i < 3; i++) {
        P.exp[i].out = 0xffff;
        P.exp[i].dir = 0xffff;
        P.exp[i].pull_en = 0;
        P.exp[i].pull_sel = 0xffff;
    }
}

/* ------------------------------------------------------------------ analogue */
static uint16_t counts(float v)
{
    const float c = v / 3.3f * 4095.0f + 0.5f;
    return c < 0.0f ? 0u : c > 4095.0f ? 4095u : (uint16_t)c;
}
static uint16_t ntc(int t, bool power)
{
    if (t == NTC_SHORT || !power)
        return 0;
    if (t == NTC_OPEN)
        return 4095;
    const float k = (float)t / 100.0f + 273.15f, r = 10000.0f * expf(3435.0f * (1.0f / k - 1.0f / 298.15f));
    return counts(3.3f * r / (r + 10000.0f));
}
static float loop_voltage(void)
{
    if (!u30(3))
        return 0.0f;
    if (!P.loop_wired || !P.loop_closed)
        return 0.0f;
    return P.pin_sup_ok ? 3.8f : 4.5f; /* DESIGN.md 3.10 */
}
static void take_scan(void)
{
    static const float s[16] = {1.1742f, 1.1742f, 1.1742f, 2.3562f, 2.3562f, 2.3562f, 2.3562f, 2.3562f, 0.9263f, 0.9263f, 2.3562f, 2.3562f, 0.1f, 0.3f, 0.3f, 0.0375f};
    const bool power = P.bus > 6.0f;
    const float phases = P.converter ? P.i_bat * P.prot * 0.95f / (P.bus > 1.0f ? P.bus : 1.0f) : 0.0f;
    float i[16];

    for (unsigned n = 0; n < 12; n++)
        i[n] = P.i_ch[n];
    i[12] = P.i_car;
    i[13] = i[14] = phases / 2.0f;
    i[15] = P.i_bat;
    meas_raw_t *r = &P.scan;
    r->v_bat = counts((P.battery - P.i_bat * 0.02f) / 31.0f);
    r->v_prot = counts(P.prot / 16.0f);
    r->v_bus = counts(P.bus / 11.0f);
    r->v_cam = counts(P.cam / 5.7f);
    r->t_a = ntc(P.ntc[0], power);
    r->t_b = ntc(P.ntc[1], power);
    r->t_fe = ntc(P.ntc[2], power);
    r->stop = counts(loop_voltage() / 5.5455f);
    r->ign = counts(P.ignition / 4.0f);
    r->vref = 1505; /* 3.3 V */
    r->temp = (uint16_t)((1036.0f + ((float)P.chip / 100.0f - 30.0f) * 342.0f / 100.0f) * 3.0f / 3.3f);
    for (unsigned m = 0; m < 2; m++) {
        const unsigned n = m * 8u + P.mux;
        r->mux[m] = power && (P.mon_open >> n & 1u) == 0u ? counts(i[n] * s[n] + 0.008f) : 0u; /* with an offset of 8 mV */
    }
    r->channel = P.mux;
}
/* DESIGN.md 3.9: it closes only while the loop is closed and SUP_OK is high. */
bool plant_contact(void) { return P.pin_sup_ok && u30(3) && P.loop_wired && P.loop_closed; }
bool hw_adc_read(meas_raw_t *r)
{
    const bool good = P.scans >= 2u && !P.adc_dead && (P.adc_every == 0u || P.scans % P.adc_every != 0u);
    if (good)
        *r = P.scan;
    P.scans++;
    take_scan();
    return good;
}
void hw_adc_mux(uint8_t channel) { P.mux = channel; }

/* ------------------------------------------------------------------ pins and rest */
void hw_pins_read(hw_pins_t *p) { *p = (hw_pins_t){.pwr_en = P.pwr_en, .fe_fault = false, .ovp = P.ovp, .ovp_events = P.ovp_events}; }
void hw_en_main(bool on)
{
    if (on && !P.pin_en) {
        P.en_starts++;
        rule(P.pin_sync, "sync clocks before EN_MAIN");
        /* A start into a charged bus may push current back into the input, see V_BUS_EMPTY. While EN_HOLD holds, the converters never stopped. */
        rule(P.en || P.bus < 15.2f || P.en_low_ms >= 60000u, "no start into a charged bus");
    }
    P.pin_en = on;
}
void hw_sup_ok(bool on) { P.pin_sup_ok = on; }
void hw_sync(bool on) { P.pin_sync = on; }
void hw_uart_on(bool on) { P.pin_uart = on; }
void hw_fan_duty(unsigned fan, uint8_t percent)
{
    P.duty[fan] = percent;
    P.pwm_reset = false;
}
uint16_t hw_fan_rpm(unsigned fan) { return (uint16_t)P.rpm[fan]; }
uint32_t hw_lock(void) { return 0; }
void hw_unlock(uint32_t s) { (void)s; }
void hw_wdt_kick(void) { P.wdt_ms = 0; }
uint32_t hw_millis(void) { return P.mcu_ms; }
uint64_t hw_time_ns(void) { return (uint64_t)P.mcu_ms * 1000000u; }

/* ------------------------------------------------------------------ links */
static uint8_t to_board[8192];
static size_t to_board_n;
static hw_can_frame_t can_in[64];
static size_t can_in_n;
static rkp_rx_t from_board;
static rkp_join_t can_from_board;
static uint16_t say_seq;

static void heard(const rkp_frame_t *f, bool uart)
{
    rkp_event_t e;

    switch (f->type) {
    case RKP_ID_PWR_STATE:
        rule(rkp_pwr_state_decode(&P.state, f->payload, f->len) == RKP_OK, "PWR_STATE");
        P.faults = P.state.faults;
        P.latched = P.state.faults_latched;
        break;
    case RKP_ID_PWR_LIMIT:
        rule(rkp_pwr_limit_decode(&P.limit, f->payload, f->len) == RKP_OK, "PWR_LIMIT");
        break;
    case RKP_ID_PWR_CHANNELS:
        rule(rkp_pwr_channels_decode(&P.channels, f->payload, f->len) == RKP_OK, "PWR_CHANNELS");
        break;
    case RKP_ID_PWR_THERMAL:
        rule(rkp_pwr_thermal_decode(&P.thermal, f->payload, f->len) == RKP_OK, "PWR_THERMAL");
        break;
    case RKP_ID_PWR_RAILS:
        rule(rkp_pwr_rails_decode(&P.rails, f->payload, f->len) == RKP_OK, "PWR_RAILS");
        break;
    case RKP_ID_FW_STATUS:
        (void)rkp_fw_status_decode(&P.fw, f->payload, f->len);
        break;
    case RKP_ID_INFO:
        (void)rkp_info_decode(&P.info, f->payload, f->len);
        P.infos++;
        break;
    case RKP_ID_ACK:
        (void)rkp_ack_decode(&P.ack, f->payload, f->len);
        P.acks++;
        break;
    case RKP_ID_EVENT:
        if (!uart && rkp_event_decode(&e, f->payload, f->len) == RKP_OK && (e.flags & RKP_EVENT_FLAGS_REPLAY) == 0u && e.code < 1024u)
            P.events[e.code]++;
        break;
    default:
        break;
    }
}
unsigned plant_event(uint16_t code) { return P.events[code]; }

bool hw_uart_send(const uint8_t *data, size_t len)
{
    rkp_frame_t f;
    if (!P.pin_uart || P.module < MOD_BOOT || P.module == MOD_HALTED)
        return true;
    for (size_t i = 0; i < len; i++) {
        if (rkp_rx_byte(&from_board, data[i], &f) == 1)
            heard(&f, true);
    }
    return true;
}
size_t hw_uart_read(uint8_t *data, size_t cap, uint64_t *t)
{
    const size_t n = to_board_n < cap ? to_board_n : cap;
    memcpy(data, to_board, n);
    memmove(to_board, to_board + n, to_board_n - n);
    to_board_n -= n;
    *t = hw_time_ns();
    return n;
}
bool hw_can_send(uint32_t id, const uint8_t *data, size_t len)
{
    rkp_frame_t f;
    if (rkp_join(&can_from_board, id, data, len, &f) == 1)
        heard(&f, false);
    return true;
}
size_t hw_can_free(void) { return 32; }
bool hw_can_read(hw_can_frame_t *f)
{
    if (can_in_n == 0u)
        return false;
    *f = can_in[0];
    memmove(can_in, can_in + 1, (can_in_n - 1u) * sizeof can_in[0]);
    can_in_n--;
    return true;
}
bool hw_can_poll(void) { return true; }

void plant_say(uint8_t type, const uint8_t *payload, size_t len)
{
    rkp_frame_t f = {.type = type, .version = RKP_VERSION, .len = (uint8_t)len, .seq = say_seq++};
    if (len > 0u)
        memcpy(f.payload, payload, len);
    const int n = rkp_frame_encode(&f, &to_board[to_board_n], sizeof to_board - to_board_n);
    if (n > 0 && P.alive)
        to_board_n += (size_t)n;
}
static void frame_can(uint8_t type, const uint8_t *payload, size_t len, uint8_t board, bool down)
{
    rkp_frame_t f = {.type = type, .version = RKP_VERSION, .len = (uint8_t)len, .seq = say_seq++};
    uint8_t body[RKP_RAW_MAX];
    if (len > 0u)
        memcpy(f.payload, payload, len);
    const int n = rkp_body_encode(&f, body, sizeof body);
    for (unsigned i = 0; can_in_n < 64u; i++) {
        hw_can_frame_t *c = &can_in[can_in_n];
        const size_t size = rkp_can_piece(body, (size_t)n, board, down, i, &c->id, c->data);
        if (size == 0u)
            break;
        c->len = (uint8_t)size;
        c->time_ns = 0;
        can_in_n++;
    }
}
void plant_can(uint8_t type, const uint8_t *payload, size_t len) { frame_can(type, payload, len, RKP_BOARD_PWR, true); }
void plant_cabin(void) { frame_can(RKP_ID_HEARTBEAT, (const uint8_t[24]){0}, 24, RKP_BOARD_CAB, false); }

/* ------------------------------------------------------------------ module */
static void module_ms(void)
{
    const bool power = P.car_on && P.bus > 9.0f;

    P.module_ms++;
    if (!power) {
        P.module = MOD_OFF;
        P.module_ms = 0;
        P.i_car = P.car_on ? 0.02f : 0.0f;
        return;
    }
    switch (P.module) {
    case MOD_OFF:
        P.i_car = 0.05f;
        if (P.module_ms > 3100u) { /* section 3.6: the supply of the module takes 3.1 s */
            P.module = MOD_BOOT;
            P.module_ms = 0;
            rkp_rx_init(&from_board);
        }
        break;
    case MOD_BOOT:
        P.i_car = P.module_dead ? 0.05f : 2.0f;
        if (!P.module_dead && P.module_ms > P.boot_ms) {
            P.module = MOD_READY;
            P.module_ms = 0;
            P.module_said = 1000;
        }
        break;
    case MOD_READY:
    case MOD_STOPPING:
        P.i_car = P.module == MOD_READY ? 3.5f : 1.5f;
        if (P.module == MOD_READY && !P.module_ignores && !P.module_hung && (P.state.state == RKP_POWER_STATE_STOPPING || P.limit.request == RKP_LIMIT_REQUEST_SHUT_DOWN)) {
            P.module = MOD_STOPPING;
            P.module_ms = 0;
            P.module_said = 1000;
        }
        if (P.module == MOD_STOPPING && P.module_ms > P.down_ms) {
            P.module = MOD_HALTED;
            break;
        }
        if (++P.module_said >= 1000u && !P.module_hung) {
            P.module_said = 0;
            SAY(HOST_STATE, host_state, {.state = P.module == MOD_READY ? RKP_HOST_STATE_READY : RKP_HOST_STATE_STOPPING,
                                         .flags = (uint8_t)((P.permit ? RKP_HOST_FLAGS_PERMIT_MOTION : 0u) | (P.host_fault ? RKP_HOST_FLAGS_HOST_FAULT : 0u)),
                                         .module_type = P.module_type, .fan_request = P.fan_request, .module_temperature = (int16_t)P.module_temp, .module_power = 0xffff,
                                         .vehicle_speed = P.speed});
        }
        break;
    case MOD_HALTED:
        P.i_car = 0.05f;
        break;
    default:
        break;
    }
    P.i_car += P.car_extra;
}

/* ------------------------------------------------------------------ power parts */
static void power_ms(void)
{
    float load = P.quiet;

    /* EN_HOLD: follows the pin at once, falls 1 s after it. */
    P.en_low_ms = (P.pin_en && P.alive) || P.held ? 0u : P.en_low_ms + 1u;
    P.en = P.en_low_ms == 0u || (P.en && P.en_low_ms < 1000u);
    /* U36 cuts a load dump at 38 V. After a cut the surge stopper does not start above 30.2 V. */
    if (P.battery > 38.0f)
        P.cut = true;
    else if (P.battery < 30.2f)
        P.cut = false;
    P.fe_on = P.battery > 5.0f && !P.cut;
    P.prot = P.fe_on ? P.battery : 0.0f;
    if (P.ovp_kick > 0.0f && P.converter) {
        P.bus += P.ovp_kick;
        P.ovp_kick = 0.0f;
    }
    const bool over = P.bus > 24.7f;
    if (over && !P.ovp)
        P.ovp_events++;
    P.ovp = over || (P.ovp && P.bus > 22.0f);
    const bool was = P.converter;
    P.converter = P.en && P.prot > 8.0f && !P.ovp && !P.phase_dead;
    if (P.converter && !was) {
        rule(P.battery < 30.3f, "no start above 30 V");
        P.conv_ms = 0;
    }
    P.conv_ms++;
    /* outputs */
    for (unsigned i = 0; i < 12; i++) {
        const float supply = i == 8u || i == 9u ? P.cam : P.bus, least = i == 8u || i == 9u ? 9.9f : 17.8f;
        static const float amps[12] = {0.9f, 0, 0, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 1.0f, 1.0f, 0.3f, 0.3f};
        const bool on = u28(i) && supply > least;
        const bool bad = (P.shorted >> i & 1u) != 0u;
        P.ch_ms[i] = on ? P.ch_ms[i] + 1u : 0u;
        P.ch_flt[i] = on && bad;
        P.ch_on[i] = on && !bad;
        P.i_ch[i] = P.ch_on[i] ? amps[i] : 0.0f;
        load += i == 8u || i == 9u ? P.i_ch[i] * 0.55f : P.i_ch[i];
    }
    /* carrier */
    P.cam_off_ms = (P.ch_ms[8] | P.ch_ms[9]) != 0u ? 0u : P.cam_off_ms + 1u;
    const bool car = !u28(12) && P.bus > 9.0f;
    if (car && !P.car_on) {
        P.car_starts++;
        P.min_car_off = P.car_off_ms < P.min_car_off ? P.car_off_ms : P.min_car_off;
        rule(P.car_off_ms >= 9990u, "carrier off for 10 s");
        P.car_on_ms = 0;
    }
    if (!car && P.car_on) {
        rule(!P.ch_on[8] && !P.ch_on[9] && (P.ch_ms[8] | P.ch_ms[9]) == 0u, "camera boards off before the carrier");
        /* DESIGN.md 12.4 names the order. Without EN_MAIN or without a program there is no time for it. */
        rule(P.cam_off_ms >= 9u || P.bus < 20.0f || !P.alive || !P.pin_en, "10 ms between camera boards and carrier");
        P.car_off_ms = 0;
    }
    P.car_on = car;
    P.car_on_ms++;
    P.car_off_ms++;
    P.car_pg = car && P.car_on_ms > 20u && !P.car_short && P.bus > 17.0f;
    module_ms();
    load += P.i_car;
    /* 12 V bus */
    if (P.bus > 17.6f && !u30(4))
        P.cam += (12.0f - P.cam) * 0.2f;
    else
        P.cam = P.cam > 0.05f ? P.cam - 0.05f : 0.0f;
    /* main bus, 3 mF */
    if (P.bus_short)
        load += 60.0f;
    if (P.converter && !P.bus_short) {
        P.bus += (23.5f - P.bus) * (P.conv_ms < 5u ? 0.02f : 0.12f);
        P.i_bat = P.prot > 1.0f ? load * P.bus / P.prot / 0.94f : 0.0f;
    } else {
        P.i_bat = P.converter ? 20.0f : 0.0f;
        P.bus -= load / 3.0f;
        if (P.bus < 0.0f)
            P.bus = 0.0f;
    }
    /* fans: the gates of the PWM transistors are low while the chip is in reset, that is full speed */
    for (unsigned i = 0; i < 2; i++) {
        const float duty = P.pwm_reset ? 100.0f : (float)P.duty[i], want = P.ch_on[10 + i] && !P.fan_stuck[i] ? 1000.0f + duty * 50.0f : 0.0f;
        P.rpm[i] += (want - P.rpm[i]) * 0.002f;
    }
}

static void check_ms(void)
{
    const app_t *a = &A;

    P.not_ready_ms = P.module == MOD_READY && P.permit ? 0u : P.not_ready_ms + 1u;
    if (P.pin_sup_ok) {
        rule(P.not_ready_ms <= 1050u, /* HOST_STATE comes once a second */ "motion permitted only with a ready module");
        rule(a->ctl.pwr.faults == 0u, "motion permitted only without a fault");
        rule(a->ctl.pwr.state == RKP_POWER_STATE_RUNNING, "motion permitted only in the normal running state");
    }
    if (P.ch_on[8] || P.ch_on[9])
        rule(P.car_on, "camera boards only with the carrier");
    if (P.pin_uart && P.alive)
        rule(P.car_on || P.bus < 9.0f, "UART pins only with the carrier");
    /* The fans may drain the bus after EN_MAIN went low. */
    if (P.alive && !P.asleep && !P.pin_en && a->ctl.pwr.k.step == ST_BUS_OFF && P.ms % 16u == 0u && P.en_low_ms > 100u) {
        for (unsigned i = 0; i < 10; i++)
            rule(!P.ch_on[i], "sensors off with the bus");
        rule(!P.car_on, "carrier off with the bus");
    }
}

/* ------------------------------------------------------------------ chip */
static void nothing(void) {}

/* board_early without its registers. True if EN_MAIN goes high. */
static bool early(bool loader, bool power, uint8_t cause)
{
    handover_read(&E, &K, loader, power);
    const bool hold = keep_hold(&E.k);
    handover_take(&E, &K, loader, cause);
    return hold;
}

/* What loader/loader.c does. The time it takes is in start_ms. */
static void run_loader(void)
{
    slots_t s = {.flash = &flash_model, .board = RKP_BOARD_PWR, .public_key = test_public_key, .alive = nothing, .fast = nothing, .no_try = E.go == GO_BUS};
    const boot_go_t go = boot_decide(&s);
    uint8_t slot = go == BOOT_GO_TRIAL ? RKP_SLOT_SLOT_TRIAL : go == BOOT_GO_PREVIOUS ? RKP_SLOT_SLOT_PREVIOUS : RKP_SLOT_SLOT_RUN;
    rule(go != BOOT_GO_RECOVERY, "the boot loader finds a program");
    if (s.worked) {
        handover_give(&E, &K, slot, GO_START);
        (void)early(true, false, RKP_RESET_CAUSE_SOFTWARE);
        rule(E.go == GO_START, "the boot loader finds its own order");
        slot = E.slot;
    }
    handover_give(&E, &K, slot, 0);
}

static void start_program(void)
{
    static const uint8_t uid[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    app_start_t s = {.flash = &flash_model, .public_key = test_public_key, .factory = factory, .store = &K, .param_a = 0x08078000u, .param_b = 0x08078800u, .log_base = 0x08079000u,
                     .log_pages = 8, .fw_minor = 1};
    memcpy(s.uid, uid, sizeof uid);
    if (P.loader)
        run_loader();
    /* What main.c does before anything else. The boot loader has cleared the reset flags. */
    if (early(false, !P.loader && P.cause == RKP_RESET_CAUSE_POWER, P.loader ? (uint8_t)RKP_RESET_CAUSE_UNKNOWN : P.cause)) {
        P.pin_sync = true;
        hw_en_main(true);
    }
    s.reset_cause = E.cause;
    s.slot = E.slot;
    app_init(&A, &s);
}

static void pins_reset(void)
{
    P.pin_en = P.pin_sup_ok = P.pin_sync = P.pin_uart = false;
    P.pwm_reset = true;
    P.alive = P.asleep = P.held = P.woke = false;
    P.scans = 0;
    P.wdt_ms = 0;
    to_board_n = 0;
    can_in_n = 0;
}

void plant_reset(uint8_t cause)
{
    pins_reset();
    P.cause = cause;
    P.resets++;
    P.boot_left = P.start_ms;
}
void plant_brown_out(uint32_t ms, bool sram_lost)
{
    for (size_t i = 0; sram_lost && i < sizeof K; i++)
        ((uint8_t *)&K)[i] = (uint8_t)rand();
    exp_power_on();
    plant_reset(RKP_RESET_CAUSE_POWER);
    P.boot_left += ms;
}

static void chip_ms(void)
{
    if (!P.alive) {
        if (P.boot_left > 0u) {
            if (P.loader && !P.woke && P.boot_left <= P.start_ms) { /* the supply is back */
                P.woke = true;
                P.held = early(true, P.cause == RKP_RESET_CAUSE_POWER, P.cause);
            }
            P.boot_left--;
            return;
        }
        if (P.cause == 0u)
            return; /* no battery */
        P.alive = true;
        P.held = false;
        P.mcu_ms = P.start_time;
        start_program();
        return;
    }
    if (P.asleep) {
        P.sleep_ms++;
        rule(P.exp[0].out == RK_OUTEXP_ALL_OFF && P.exp[0].dir == 0x8000u, "off state: outputs of U28 off");
        rule(P.exp[2].out == (RK_SYSEXP_CAN_STB | RK_SYSEXP_OFF_12V), "off state: CAN_STB high, LOOP_DRV low, cabin supply off");
        rule(!P.pin_en && !P.pin_uart && !P.pin_sup_ok && !P.pin_sync, "off state: pins");
        const bool edge = P.pwr_en != ((P.sleeps & 1u << 31) != 0u);
        P.sleeps = (P.sleeps & 0x7fffffffu) | (P.pwr_en ? 1u << 31 : 0u);
        if ((can_in_n != 0u || P.sleep_ms % 1000u == 0u || edge) && ctl_off_poll(&A.ctl, can_in_n != 0u))
            plant_reset(RKP_RESET_CAUSE_SOFTWARE);
        return;
    }
    P.mcu_ms++;
    if (++P.wdt_ms > 500u) {
        plant_reset(RKP_RESET_CAUSE_WATCHDOG);
        return;
    }
    ctl_tick(&A.ctl, P.mcu_ms);
    switch (app_poll(&A)) {
    case APP_SLEEP:
        P.asleep = ctl_off_enter(&A.ctl);
        if (P.asleep) {
            P.sleeps = ((P.sleeps & 0x7fffffffu) + 1u) | (P.pwr_en ? 1u << 31 : 0u);
            P.sleep_ms = 0;
        }
        break;
    case APP_RESTART:
    case APP_BOOT_LOADER:
        plant_reset(RKP_RESET_CAUSE_SOFTWARE);
        break;
    case APP_UPDATE:
        P.restarts_update++;
        plant_reset(RKP_RESET_CAUSE_UPDATE);
        break;
    default:
        break;
    }
}

void plant_new(void)
{
    memset(&P, 0, sizeof P);
    P.quiet = 0.02f;
    memset(&A, 0, sizeof A);
    memset(&K, 0x33, sizeof K);
    flash_erase_all();
    flash_steps_left = -1;
    P.battery = 12.6f;
    P.pwr_en = true;
    P.ntc[0] = P.ntc[1] = P.ntc[2] = 4000;
    P.chip = 4500;
    P.boot_ms = 30000;
    P.down_ms = 8000;
    P.permit = true;
    P.module_temp = 5000;
    P.speed = 0;
    P.module_type = RKP_MODULE_TYPE_T4000;
    P.fan_request = 255;
    P.car_off_ms = P.cam_off_ms = 1000000;
    P.min_car_off = UINT32_MAX;
    P.start_ms = 20;
    P.pwm_reset = true;
    exp_power_on();
    rkp_rx_init(&from_board);
    rkp_join_init(&can_from_board, RKP_BOARD_PWR, false);
    to_board_n = can_in_n = 0;
}
void plant_power(void) { plant_reset(RKP_RESET_CAUSE_POWER); }

void plant_run(uint32_t ms)
{
    while (ms-- > 0u) {
        P.ms++;
        chip_ms();
        power_ms();
        check_ms();
    }
}
bool plant_until(uint8_t step, uint32_t limit)
{
    for (uint32_t i = 0; i < limit; i++) {
        plant_run(1);
        if (P.alive && !P.asleep && A.ctl.pwr.k.step == step)
            return true;
    }
    return false;
}
