/* SPDX-License-Identifier: Apache-2.0 */
/* A receiver for the host tests: answers the commands of the reference guide in its reply format, sends SBF blocks, makes a PPS and stamps
   events. It was written from the same guide as the firmware, so it cannot find an error in the reading of the guide. */
#ifndef RECEIVER_H
#define RECEIVER_H
#include <math.h>
#include <string.h>

#include "check.h"
#include "sbf.h"
#include "sim.h"

#define RCV_QUEUE 65536u
#define RCV_LAT 0.84
#define RCV_LON 0.12
#define RCV_HEIGHT 512.345

typedef struct {
    uint8_t data[RCV_QUEUE];
    size_t head, tail;
    unsigned long sent;
} rcv_port_t;

typedef struct {
    bool dual, dual_active, multi, pps, event[2], moderate, com1_sbf, com2_mode, leds[2], offset;
    uint32_t baud[2];
    char stream[6][200];
} rcv_config_t;

typedef struct {
    rcv_config_t current, boot;
    rcv_port_t port[2];
    bool power, reset_pin;
    double boot_at; /* ns, runs from here on */
    char line[300];
    size_t len;
    uint32_t host_baud[2];
    unsigned commands, errors, boots;
    char refuse[40]; /* a command that begins like this gets an error */
    bool mute;       /* hangs, only the reset pin helps */
    /* world */
    double bias_ns;   /* receiver clock minus GNSS time */
    double offset_ns; /* of the next PPS */
    bool fix, rtk, spoofed, jammed, no_main, no_heading; /* no_main: no antenna draws current. no_heading: nothing from the second one */
    uint32_t rx_error;
    int32_t label_error; /* s, wrong seconds in xPPSOffset */
    uint8_t sync_age;
    unsigned meas_satellites;
    double next_epoch; /* ns */
    uint8_t corrections[4096];
    size_t corrections_len;
    uint8_t raw[1048576]; /* everything that went out on COM2 */
    size_t raw_len;
    double damage; /* probability per block */
    unsigned long damaged, events;
} rcv_t;

static void rcv_defaults(rcv_config_t *c)
{
    memset(c, 0, sizeof *c);
    c->baud[0] = c->baud[1] = 115200;
}

static void rcv_put(rcv_t *r, unsigned port, const void *data, size_t len)
{
    rcv_port_t *p = &r->port[port];
    for (size_t i = 0; i < len; i++) {
        CHECK(p->head - p->tail < RCV_QUEUE);
        p->data[p->head++ % RCV_QUEUE] = ((const uint8_t *)data)[i];
    }
    if (port == 1u) {
        CHECK(r->raw_len + len <= sizeof r->raw);
        memcpy(&r->raw[r->raw_len], data, len);
        r->raw_len += len;
    }
}

static void rcv_boot(rcv_t *r, double now)
{
    r->current = r->boot;
    r->current.dual_active = r->boot.dual;
    r->boot_at = now + 6e9;
    r->port[0].tail = r->port[0].head;
    r->port[1].tail = r->port[1].head;
    r->len = 0;
    r->boots++;
    r->mute = false;
}

static bool rcv_runs(const rcv_t *r, double now) { return r->power && !r->reset_pin && now >= r->boot_at && !r->mute; }

static bool rcv_begins(const char *s, const char *with) { return strncmp(s, with, strlen(with)) == 0; }

static void rcv_command(rcv_t *r, double now)
{
    char reply[600];
    char *c = r->line;
    rcv_config_t *k = &r->current;
    const char *body = NULL;
    static char text[400];

    while (*c == 'S' && c[1] == 'S') /* escape sequence */
        c++;
    if (*c == 'S' && c[1] == 0)
        c++;
    if (*c == 0) {
        rcv_put(r, 0, "\r\nCOM1>", 7);
        return;
    }
    r->commands++;
    const bool refused = r->refuse[0] != 0 && rcv_begins(c, r->refuse);
    if (refused) {
    } else if (strcmp(c, "getFrontendMode") == 0) {
        snprintf(text, sizeof text, "  FrontendMode, %s", k->dual_active ? "DualAnt" : "SingleAnt");
        body = text;
    } else if (strcmp(c, "setFrontendMode, DualAnt") == 0) {
        k->dual = true;
        body = "  FrontendMode, DualAnt";
    } else if (strcmp(c, "setGNSSAttitude, MultiAntenna, Float+Fixed") == 0 || strcmp(c, "setGNSSAttitude, MultiAntenna") == 0) {
        k->multi = true;
        body = "  GNSSAttitude, MultiAntenna";
    } else if (strcmp(c, "setAttitudeOffset, 0, 0") == 0) {
        k->offset = true;
        body = "  AttitudeOffset, 0.000, 0.000";
    } else if (strcmp(c, "setReceiverDynamics, Moderate, Automotive") == 0) {
        k->moderate = true;
        body = "  ReceiverDynamics, Moderate, Automotive";
    } else if (strcmp(c, "setPPSParameters, sec1, Low2High, 0, GPS, 60, 100") == 0) {
        k->pps = true;
        body = "  PPSParameters, sec1, Low2High, 0.00, GPS, 60, 100.000000";
    } else if (rcv_begins(c, "setEventParameters, EventA, Low2High")) {
        k->event[0] = true;
        body = "  EventParameters, EventA, Low2High, 0.000000, (Low)";
    } else if (rcv_begins(c, "setEventParameters, EventB, Low2High")) {
        k->event[1] = true;
        body = "  EventParameters, EventB, Low2High, 0.000000, (Low)";
    } else if (strcmp(c, "setGPIO1Mode, GPO, nPVTLED") == 0) {
        k->leds[0] = true;
        body = "  GPIO1Mode, GPO, nPVTLED, (Low)";
    } else if (strcmp(c, "setGPIO2Mode, GPO, nRTKLED") == 0) {
        k->leds[1] = true;
        body = "  GPIO2Mode, GPO, nRTKLED, (Low)";
    } else if (rcv_begins(c, "setCOMSettings, COM")) {
        const unsigned port = (unsigned)(c[19] - '1');
        CHECK(port < 2u && strcmp(c + 20, ", baud921600") == 0);
        k->baud[port] = 921600; /* the reply already comes at the new rate, the firmware must not depend on it */
        snprintf(text, sizeof text, "  COMSettings, COM%u, baud921600, bits8, No, bit1, none", port + 1u);
        body = text;
    } else if (strcmp(c, "setDataInOut, COM1, CMD, SBF") == 0) {
        k->com1_sbf = true;
        body = "  DataInOut, COM1, CMD, SBF, (on)";
    } else if (strcmp(c, "setDataInOut, COM2, RTCMv3, SBF") == 0) {
        k->com2_mode = true;
        body = "  DataInOut, COM2, RTCMv3, SBF, (on)";
    } else if (rcv_begins(c, "setSBFOutput, Stream")) {
        const unsigned n = (unsigned)(c[20] - '0');
        CHECK(n >= 1u && n <= 5u);
        snprintf(k->stream[n], sizeof k->stream[n], "%s", c + 21);
        snprintf(text, sizeof text, "  SBFOutput, Stream%u%s", n, c + 21);
        body = text;
    } else if (strcmp(c, "exeCopyConfigFile, Current, Boot") == 0) {
        r->boot = *k;
        body = "  CopyConfigFile, Current, Boot";
    } else if (strcmp(c, "exeResetReceiver, Hard, none") == 0) {
        const int n = snprintf(reply, sizeof reply, "$R: %s\r\n  ResetReceiver, Hard, none\r\nSTOP>\r\n$TE ResetReceiver Hard\r\nSTOP>", c);
        rcv_put(r, 0, reply, (size_t)n);
        const size_t head = r->port[0].head, tail = r->port[0].tail;
        rcv_boot(r, now);
        r->port[0].head = head;
        r->port[0].tail = tail;
        return;
    } else if (strcmp(c, "lstInternalFile, Identification") == 0) {
        body = "  identification text";
    }
    if (body == NULL)
        r->errors += !refused;
    const int n = body != NULL ? snprintf(reply, sizeof reply, "$R: %s\r\n%s\r\nCOM1>", c, body)
                               : snprintf(reply, sizeof reply, "$R? %s: Invalid command!\r\nCOM1>", c);
    rcv_put(r, 0, reply, (size_t)n);
}

/* A byte from the board. */
static void rcv_byte(rcv_t *r, unsigned port, uint8_t b, double now)
{
    if (!rcv_runs(r, now) || r->host_baud[port] != r->current.baud[port])
        return;
    if (port == 1u) {
        CHECK(r->corrections_len < sizeof r->corrections);
        r->corrections[r->corrections_len++] = b;
        return;
    }
    if (b == '\r') {
        r->line[r->len] = 0;
        r->len = 0;
        rcv_command(r, now);
    } else if (r->len < sizeof r->line - 1u) {
        r->line[r->len++] = (char)b;
    }
}

/* ------------------------------------------------------------------ SBF */
typedef struct {
    uint8_t b[4096];
    size_t len;
} rcv_block_t;

static void put(rcv_block_t *k, const void *v, size_t n)
{
    CHECK(k->len + n <= sizeof k->b);
    memcpy(&k->b[k->len], v, n);
    k->len += n;
}
static void put_u1(rcv_block_t *k, unsigned v) { put(k, &(uint8_t){(uint8_t)v}, 1); }
static void put_u2(rcv_block_t *k, unsigned v) { put(k, &(uint16_t){(uint16_t)v}, 2); }
static void put_u4(rcv_block_t *k, uint32_t v) { put(k, &v, 4); }
static void put_f4(rcv_block_t *k, double v) { put(k, &(float){(float)v}, 4); }
static void put_f8(rcv_block_t *k, double v) { put(k, &v, 8); }
#define NO_VALUE (-2e10)

/* tai_ns: the time stamp of the receiver clock, whole ms. */
static void rcv_begin(rcv_block_t *k, unsigned id, uint64_t tai_ns)
{
    const uint64_t gps = tai_ns / 1000000u - (uint64_t)SBF_GPS_EPOCH_TAI * 1000u;
    k->len = 0;
    put(k, "$@\0\0", 4);
    put_u2(k, id | 1u << 13); /* a revision number, must be ignored */
    put_u2(k, 0);
    put_u4(k, (uint32_t)(gps % 604800000u));
    put_u2(k, (unsigned)(gps / 604800000u));
}

static void rcv_end(rcv_t *r, unsigned port, rcv_block_t *k)
{
    while (k->len % 4u != 0u)
        put_u1(k, 0);
    k->b[6] = (uint8_t)k->len;
    k->b[7] = (uint8_t)(k->len >> 8);
    const uint16_t crc = sbf_crc(&k->b[4], k->len - 4u);
    k->b[2] = (uint8_t)crc;
    k->b[3] = (uint8_t)(crc >> 8);
    if (uniform() < r->damage) {
        k->b[8u + below((uint32_t)k->len - 8u)] ^= (uint8_t)(1u << below(8));
        r->damaged++;
    }
    rcv_put(r, port, k->b, k->len);
}

static bool rcv_wants(const rcv_t *r, const char *block)
{
    if (!r->current.com1_sbf)
        return false;
    for (unsigned i = 1; i < 6u; i++) {
        if (strstr(r->current.stream[i], block) != NULL && strstr(r->current.stream[i], "COM1") != NULL)
            return true;
    }
    return false;
}

static uint64_t rcv_tai(double t) { return (uint64_t)SIM_TAI * 1000000000u + (uint64_t)(int64_t)llround(t); }

/* The time stamp of the receiver for true time t, rounded to ms, and the clock bias. */
static void rcv_epoch(rcv_t *r, double t)
{
    rcv_block_t k;
    const uint64_t tai = rcv_tai(round((t + r->bias_ns) * 1e-6) * 1e6);
    const bool full = r->fix;

    if (rcv_wants(r, "PVTGeodetic")) {
        rcv_begin(&k, 4007, tai);
        put_u1(&k, !full ? 0u : r->rtk ? 4u : 1u);
        put_u1(&k, full ? 0u : 1u);
        put_f8(&k, full ? RCV_LAT : NO_VALUE);
        put_f8(&k, full ? RCV_LON : NO_VALUE);
        put_f8(&k, full ? RCV_HEIGHT : NO_VALUE);
        put_f4(&k, 47.0);
        put_f4(&k, full ? 3.0 : NO_VALUE);
        put_f4(&k, full ? 4.0 : NO_VALUE);
        put_f4(&k, full ? -0.5 : NO_VALUE);
        put_f4(&k, 53.13);
        put_f8(&k, full ? r->bias_ns * 1e-6 : NO_VALUE);
        put_f4(&k, 0.1);
        put_u1(&k, 0);
        put_u1(&k, 0);
        put_u1(&k, full ? 24u : 255u);
        put_u1(&k, 0);
        put_u2(&k, 0);
        put_u2(&k, r->rtk ? 120u : 65535u);
        put_u4(&k, 0);
        put_u1(&k, 0);
        put_u1(&k, 0);
        put_u2(&k, 0);
        put_u2(&k, 125);
        put_u2(&k, 1);
        put_u2(&k, 2);
        put_u1(&k, 0);
        rcv_end(r, 0, &k);
        for (unsigned id = 5906; id <= 5908; id += 2) {
            rcv_begin(&k, id, tai);
            put_u1(&k, 4);
            put_u1(&k, full ? 0u : 1u);
            for (unsigned i = 0; i < 10u; i++)
                put_f4(&k, i < 4u && full ? 0.01 * (i + 1u) : NO_VALUE); /* firmware 1.0.1 gives only the diagonal */
            rcv_end(r, 0, &k);
        }
        rcv_begin(&k, 5921, tai);
        rcv_end(r, 0, &k);
    }
    if (rcv_wants(r, "AttEuler") && r->current.multi) {
        rcv_begin(&k, 5942, tai);
        put_u1(&k, full ? 1u : 0u);
        put_u1(&k, 52);
        put_u2(&k, 0);
        k.len -= 2;
        if (full) {
            put_u1(&k, 20);
            put_u1(&k, 0);
            put_u1(&k, 0);
            put_u1(&k, 1);
            put_f8(&k, 0.236 * sin(0.7));
            put_f8(&k, 0.236 * cos(0.7));
            for (unsigned i = 0; i < 4u; i++)
                put_f8(&k, 0);
        }
        rcv_end(r, 0, &k);
        rcv_begin(&k, 5938, tai);
        put_u1(&k, 20);
        put_u1(&k, full ? 0u : 1u);
        put_u2(&k, full && r->current.dual_active ? 2u : 0u);
        put_u2(&k, 0);
        put_f4(&k, full ? 0.7 * 180.0 / 3.14159265358979 : NO_VALUE);
        put_f4(&k, full ? 1.5 : NO_VALUE);
        for (unsigned i = 0; i < 4u; i++)
            put_f4(&k, NO_VALUE);
        rcv_end(r, 0, &k);
        rcv_begin(&k, 5939, tai);
        put_u1(&k, 0);
        put_u1(&k, full ? 0u : 1u);
        put_f4(&k, full ? 0.25 : NO_VALUE);
        put_f4(&k, full ? 1.0 : NO_VALUE);
        for (unsigned i = 0; i < 4u; i++)
            put_f4(&k, NO_VALUE);
        rcv_end(r, 0, &k);
        rcv_begin(&k, 5943, tai);
        rcv_end(r, 0, &k);
    }
}

static void rcv_measurements(rcv_t *r, unsigned port, uint64_t tai)
{
    rcv_block_t k;
    rcv_begin(&k, 4027, tai);
    put_u1(&k, r->fix ? (r->no_heading ? 1u : 2u) * r->meas_satellites : 0u);
    put_u1(&k, 20);
    put_u1(&k, 12);
    put_u1(&k, 0);
    put_u1(&k, 0);
    put_u1(&k, 0);
    for (unsigned a = 0; r->fix && a < (r->no_heading ? 1u : 2u); a++) {
        for (unsigned s = 0; s < r->meas_satellites; s++) {
            uint8_t one[20] = {0}, two[12] = {0};
            one[1] = (uint8_t)(a << 5); /* signal 0: 10 dB are added */
            one[15] = (uint8_t)((45u - 5u * a - 10u) * 4u);
            one[19] = 2;
            two[0] = (uint8_t)(a << 5 | 2u); /* signal 2: nothing is added */
            two[2] = (uint8_t)((45u - 5u * a) * 4u);
            put(&k, one, sizeof one);
            put(&k, two, sizeof two);
            two[2] = 255; /* no value */
            put(&k, two, sizeof two);
        }
    }
    rcv_end(r, port, &k);
}

/* Once per second, right behind the PPS. true_t: the second. */
static void rcv_second(rcv_t *r, double true_t)
{
    rcv_block_t k;
    const uint64_t tai = rcv_tai(true_t);

    if (rcv_wants(r, "xPPSOffset") && r->current.pps) {
        rcv_begin(&k, 5911, tai + (uint64_t)((int64_t)r->label_error * 1000000000));
        put_u1(&k, r->sync_age);
        put_u1(&k, 1);
        put_f4(&k, r->offset_ns);
        rcv_end(r, 0, &k);
    }
    if (!rcv_wants(r, "ReceiverStatus"))
        return;
    if (rcv_wants(r, "MeasEpoch") && (tai / 1000000000u) % 10u == 0u)
        rcv_measurements(r, 0, tai);
    rcv_begin(&k, 5914, tai);
    for (unsigned i = 0; i < 6u; i++)
        put_u1(&k, 1);
    put_u1(&k, 18);
    put_u1(&k, r->fix ? 7u : 3u);
    rcv_end(r, 0, &k);
    rcv_begin(&k, 4014, tai);
    put_u1(&k, 37);
    put_u1(&k, 0);
    put_u4(&k, 100);
    put_u4(&k, r->no_main ? 0u : 2u);
    put_u4(&k, r->rx_error);
    put_u1(&k, 0);
    put_u1(&k, 4);
    put_u1(&k, 5);
    put_u1(&k, 100 + 41);
    rcv_end(r, 0, &k);
    rcv_begin(&k, 4082, tai);
    put_u1(&k, 2);
    put_u1(&k, 0);
    put_u2(&k, 1u | 9u << 8);
    put_u2(&k, 2u | 7u << 8);
    rcv_end(r, 0, &k);
    rcv_begin(&k, 4092, tai);
    put_u1(&k, 1);
    put_u1(&k, 8);
    put_u1(&k, r->spoofed ? 1u : 0u);
    put_u1(&k, 0);
    put_u2(&k, 0);
    put_u4(&k, 1575420000u);
    put_u2(&k, 1000);
    put_u1(&k, r->jammed ? 8u : 2u);
    put_u1(&k, 0);
    rcv_end(r, 0, &k);
    if (r->current.com2_mode && strstr(r->current.stream[5], "Rinex") != NULL)
        rcv_measurements(r, 1, tai);
}

static void rcv_event(rcv_t *r, unsigned source, double t)
{
    rcv_block_t k;
    if (!rcv_wants(r, "ExtEvent") || !r->current.event[source - 1u] || !r->fix)
        return;
    const double own = t + r->bias_ns, ms = floor(own * 1e-6) * 1e6;
    r->events++;
    rcv_begin(&k, 5924, rcv_tai(ms));
    put_u1(&k, source);
    put_u1(&k, 0);
    put_f4(&k, (own - ms) * 1e-9);
    put_f8(&k, r->bias_ns * 1e-9);
    put_u2(&k, 0);
    rcv_end(r, 0, &k);
}
#endif
