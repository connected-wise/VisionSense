/* SPDX-License-Identifier: Apache-2.0 */
/* The receiver mosaic-G5 P3H: finds its baud rate, sends the setup of DESIGN.md 12.3, checks every reply, watches the data and turns SBF
   blocks into messages. Command names, reply format and blocks come from the firmware reference guide (RG in DESIGN.md).
   Port 0 is COM1: commands and SBF for this firmware. Port 1 is COM2: corrections in, raw data out. */
#ifndef GNSS_H
#define GNSS_H
#include "rk_proto.h"
#include "sbf.h"

#define GNSS_BAUD 921600u
#define GNSS_BAUD_DEFAULT 115200u /* after a factory reset, RG 1.2.1 */

typedef enum { GNSS_OFF, GNSS_BOOT, GNSS_PROBE, GNSS_SETUP, GNSS_STORE, GNSS_RUN } gnss_state_t;

typedef struct {
    void *ctx;
    bool (*send)(void *ctx, unsigned port, const uint8_t *data, size_t len); /* all or nothing */
    void (*baud)(void *ctx, unsigned port, uint32_t baud);
    void (*reset)(void *ctx, bool low); /* nRST pin */
    void (*pps)(void *ctx, uint32_t tai_second, float offset_ns, uint8_t sync_age, bool usable);
    void (*event)(void *ctx, uint8_t source, uint64_t tai_ns); /* 1: EVENTA, 2: EVENTB */
    void (*pvt)(void *ctx, const rkp_gnss_pvt_t *m, uint64_t tai_ns, bool has_time, uint32_t latency_us);
    void (*heading)(void *ctx, const rkp_gnss_heading_t *m, uint64_t tai_ns, bool has_time);
    void (*text)(void *ctx, bool warn, const char *text, size_t len); /* for the log */
} gnss_hw_t;

typedef struct {
    const gnss_hw_t *hw;
    sbf_t sbf;
    gnss_state_t state;
    uint32_t now, since, sent_at; /* ms */
    uint32_t last_block;          /* ms */
    uint32_t baud;
    uint8_t step, tries, probes;
    bool waiting, replied, matched, error; /* the command that is on its way */
    bool dual, stored, raw_on, raw_wanted;
    bool failed;              /* a setup command was refused: fault GNSS_CONFIG */
    bool probe_reset;         /* the reset pin is low */
    uint32_t failed_commands; /* one bit per step of the table */
    uint16_t resets;
    /* collected data */
    rkp_gnss_pvt_t pvt;
    rkp_gnss_heading_t heading;
    uint32_t pvt_tow, att_tow;
    uint64_t pvt_tai;
    uint32_t pvt_latency_us;
    bool pvt_time, have_pvt, have_att;
    double clock_bias_ms;
    bool fine_time;
    bool leap_known;
    int8_t tai_minus_utc;
    bool leap_event_known;
    uint64_t leap_at; /* TAI second behind the leap */
    int8_t leap_step;
    /* health */
    uint32_t status_at; /* ms of the last ReceiverStatus, 0: none */
    uint8_t cpu;
    uint32_t rx_error, rx_state;
    int16_t temperature; /* 0.01 C, 0x7fff unknown */
    uint8_t cn0[2];      /* dBHz, 0xff unknown */
    uint8_t quality[2];  /* 0 to 10 for main and heading antenna, 15 unknown */
    uint16_t rf_flags;
} gnss_t;

void gnss_init(gnss_t *g, const gnss_hw_t *hw);
/* The supply is good. Starts from the beginning. */
void gnss_power(gnss_t *g, bool on, uint32_t now_ms);
void gnss_rx(gnss_t *g, const uint8_t *data, size_t len, uint32_t now_ms); /* port 0 */
void gnss_poll(gnss_t *g, uint32_t now_ms);
/* Raw output on COM2 on or off. */
void gnss_raw(gnss_t *g, bool on);
/* A command line from the service. False: busy with the setup. */
bool gnss_command(gnss_t *g, const uint8_t *text, size_t len);
/* +1 or -1 if the UTC day of this TAI second ends with a leap second. */
int8_t gnss_leap_pending(const gnss_t *g, uint64_t tai_second);
/* No block for this long. */
bool gnss_silent(const gnss_t *g, uint32_t ms);
#endif
