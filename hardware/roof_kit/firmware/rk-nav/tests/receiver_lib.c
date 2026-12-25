/* SPDX-License-Identifier: Apache-2.0 */
/* The simulated receiver of receiver.h as a library for tests/board.py. Times are ns of true time. */
#include "receiver.h"

void lib_power(double now, double start_ns);
void lib_byte(unsigned port, unsigned baud, const uint8_t *data, size_t len, double now);
double lib_ms(double t0, double t1);
size_t lib_read(unsigned port, unsigned baud, uint8_t *data, size_t cap);
void lib_event(unsigned source, double t);
void lib_fix(bool on);
unsigned lib_commands(void);
size_t lib_corrections(uint8_t *data, size_t cap);

static rcv_t r;
static double block_at = -1, epoch_at;
static int64_t second;
static struct {
    double due, t;
    unsigned source;
} waiting[16];
static unsigned waits;

/* Factory state with both antennas on, ready after start_ns. */
void lib_power(double now, double start_ns)
{
    memset(&r, 0, sizeof r);
    rcv_defaults(&r.boot);
    r.boot.dual = true;
    r.power = r.fix = true;
    r.bias_ns = 123456.7;
    r.meas_satellites = 40;
    rcv_boot(&r, now);
    r.boot_at = now + start_ns;
    second = (int64_t)(now * 1e-9);
    epoch_at = ceil(now / 5e7) * 5e7 + 12e6;
}

void lib_byte(unsigned port, unsigned baud, const uint8_t *data, size_t len, double now)
{
    r.host_baud[port] = baud;
    for (size_t i = 0; i < len; i++)
        rcv_byte(&r, port, data[i], now);
}

/* Runs one ms. Returns the time of a PPS edge in it, or -1. */
double lib_ms(double t0, double t1)
{
    const bool runs = rcv_runs(&r, t0);
    const int64_t s = (int64_t)floor(t1 * 1e-9);
    double edge = -1;

    if (s > second) {
        second = s;
        r.offset_ns = (uniform() * 2.0 - 1.0) * 5.0;
        if (runs && r.current.pps && r.fix)
            edge = (double)s * 1e9 + r.offset_ns;
        block_at = (double)s * 1e9 + 5e6;
    }
    if (block_at >= 0 && block_at < t1) {
        block_at = -1;
        if (runs)
            rcv_second(&r, (double)second * 1e9);
    }
    while (epoch_at < t1) {
        if (runs)
            rcv_epoch(&r, epoch_at - 12e6);
        epoch_at += 5e7;
    }
    for (unsigned i = 0; i < waits;) {
        if (waiting[i].due < t1) {
            if (runs)
                rcv_event(&r, waiting[i].source, waiting[i].t);
            waiting[i] = waiting[--waits];
        } else {
            i++;
        }
    }
    return edge;
}

size_t lib_read(unsigned port, unsigned baud, uint8_t *data, size_t cap)
{
    size_t n = 0;
    const size_t most = baud / 10000u;
    r.host_baud[port] = baud;
    while (n < cap && n < most && r.port[port].tail != r.port[port].head) {
        data[n] = r.port[port].data[r.port[port].tail++ % RCV_QUEUE];
        if (baud != r.current.baud[port])
            data[n] = (uint8_t)below(256);
        n++;
    }
    return n;
}

void lib_event(unsigned source, double t)
{
    CHECK(waits < 16u);
    waiting[waits].due = t + 5e6;
    waiting[waits].t = t;
    waiting[waits++].source = source;
}

void lib_fix(bool on) { r.fix = on; }
unsigned lib_commands(void) { return r.commands * 1000u + r.errors; }
size_t lib_corrections(uint8_t *data, size_t cap)
{
    const size_t n = r.corrections_len < cap ? r.corrections_len : cap;
    memcpy(data, r.corrections, n);
    return n;
}
