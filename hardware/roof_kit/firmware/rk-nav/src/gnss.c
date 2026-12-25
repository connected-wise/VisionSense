/* SPDX-License-Identifier: Apache-2.0 */
#include "gnss.h"

#include <math.h>
#include <string.h>

#define REPLY_MS 1500u       /* longest wait for a prompt */
#define STORE_MS 10000u      /* writing the boot configuration */
#define BOOT_MS 3000u        /* the pins float for 1 s and are low for 1 s after a reset (hardware manual) */
#define BOOT_LIMIT_MS 30000u /* start until the first answer. Not in the manuals, a guess on the long side */
#define SILENT_MS 5000u
#define RESET_MS 20u /* nRST is debounced inside, the manual gives no length */
#define TRIES 3u

typedef struct {
    const char *send;
    const char *expect; /* must be in a line of the reply that shows the new setting. NULL: the good reply is enough */
} command_t;

/* DESIGN.md 12.3, then the outputs. The commands do not change anything if the setting is there already. */
static const command_t setup[] = {
    {"setFrontendMode, DualAnt", "DualAnt"},
    {"setGNSSAttitude, MultiAntenna, Float+Fixed", "MultiAntenna"},
    {"setAttitudeOffset, 0, 0", "AttitudeOffset, 0"},
    {"setReceiverDynamics, Moderate, Automotive", "Automotive"},
    {"setPPSParameters, sec1, Low2High, 0, GPS, 60, 100", "sec1, Low2High"},
    {"setEventParameters, EventA, Low2High, 0", "EventA, Low2High"},
    {"setEventParameters, EventB, Low2High, 0", "EventB, Low2High"},
    {"setGPIO1Mode, GPO, nPVTLED", "nPVTLED"},
    {"setGPIO2Mode, GPO, nRTKLED", "nRTKLED"},
    {"setCOMSettings, COM2, baud921600", "baud921600"},
    {"setDataInOut, COM1, CMD, SBF", "CMD, SBF"},
    {"setDataInOut, COM2, RTCMv3, SBF", "RTCMv3, SBF"},
    /* EndOfPVT and EndOfAtt tell that all blocks of an epoch are here. */
    {"setSBFOutput, Stream1, COM1, PVTGeodetic+PosCovGeodetic+VelCovGeodetic+EndOfPVT+AuxAntPositions+AttEuler+AttCovEuler+EndOfAtt, msec50", "msec50"},
    {"setSBFOutput, Stream2, COM1, xPPSOffset+ExtEvent+ReceiverTime+GPSUtc+GALUtc+RFStatus, OnChange", "OnChange"},
    {"setSBFOutput, Stream3, COM1, ReceiverStatus+QualityInd, sec1", "sec1"},
    /* Up to 4 KB, that is 40 ms on the line. Only for the signal strength, so not every second. */
    {"setSBFOutput, Stream4, COM1, MeasEpoch, sec10", "sec10"},
};
#define SETUP_COUNT (sizeof setup / sizeof setup[0])
_Static_assert(SETUP_COUNT <= 31u, "failed_commands has 32 bits");

static const char raw_on[] = "setSBFOutput, Stream5, COM2, Rinex, sec1";
static const char raw_off[] = "setSBFOutput, Stream5, COM2, none, off";

#define DEG 0.017453292519943295 /* rad */

/* ------------------------------------------------------------------ data */
static uint8_t fix_of(uint8_t mode)
{
    static const uint8_t fix[16] = {RKP_FIX_NO_FIX, RKP_FIX_SINGLE, RKP_FIX_DGNSS, RKP_FIX_SINGLE, RKP_FIX_RTK_FIXED, RKP_FIX_RTK_FLOAT, RKP_FIX_SBAS,
                                    RKP_FIX_RTK_FIXED, RKP_FIX_RTK_FLOAT, RKP_FIX_NO_FIX, RKP_FIX_DGNSS};
    const uint8_t f = fix[mode & 15u];
    return f != RKP_FIX_NO_FIX && (mode & 0x80u) != 0u ? RKP_FIX_FIX_2D : f;
}

static void pvt_block(gnss_t *g, const uint8_t *b)
{
    rkp_gnss_pvt_t *m = &g->pvt;
    memset(m, 0, sizeof *m);
    for (unsigned i = 0; i < 6u; i++)
        m->position_cov[i] = m->velocity_cov[i] = NAN;
    m->fix = b[15] == 0u ? fix_of(b[14]) : RKP_FIX_NO_FIX;
    m->satellites = b[74] == 255u ? 0u : b[74];
    m->latitude = sbf_f64(b + 16) / DEG;
    m->longitude = sbf_f64(b + 24) / DEG;
    const double height = sbf_f64(b + 32);
    m->height = isnan(height) || fabs(height) > 2.0e6 ? 0 : (int32_t)lrint(height * 1000.0);
    m->velocity[0] = sbf_f32(b + 48);
    m->velocity[1] = sbf_f32(b + 44);
    m->velocity[2] = sbf_f32(b + 52);
    m->correction_age = sbf_u16(b + 78);
    const bool good = m->fix != RKP_FIX_NO_FIX;
    if (good && !isnan(m->velocity[0]) && !isnan(m->velocity[1]))
        m->flags |= RKP_PVT_FLAGS_VELOCITY_VALID;
    if (good && !isnan(height) && m->fix != RKP_FIX_FIX_2D)
        m->flags |= RKP_PVT_FLAGS_HEIGHT_VALID;
    if (m->fix == RKP_FIX_DGNSS || m->fix == RKP_FIX_RTK_FLOAT || m->fix == RKP_FIX_RTK_FIXED)
        m->flags |= RKP_PVT_FLAGS_CORRECTIONS_USED;
    g->clock_bias_ms = sbf_f64(b + 60);
    g->pvt_time = sbf_has_time(b) && !isnan(g->clock_bias_ms) && fabs(g->clock_bias_ms) < 1000.0;
    if (g->pvt_time) {
        m->flags |= RKP_PVT_FLAGS_TIME_VALID;
        /* The time stamp is in the time of the receiver, which runs up to 0.5 ms beside GNSS time (RG 2.3). */
        g->pvt_tai = sbf_tai_ns(b) - (uint64_t)(int64_t)llrint(g->clock_bias_ms * 1e6);
    }
    const uint16_t latency = sbf_u16(b + 88);
    g->pvt_latency_us = latency == 0xffffu ? 0u : latency * 100u;
    g->pvt_tow = sbf_tow(b);
    g->have_pvt = true;
}

static void heading_start(gnss_t *g, uint32_t tow)
{
    if (g->att_tow == tow && g->have_att)
        return;
    memset(&g->heading, 0, sizeof g->heading);
    g->heading.heading = g->heading.pitch = g->heading.heading_sd = g->heading.pitch_sd = g->heading.baseline = NAN;
    g->att_tow = tow;
    g->have_att = true;
}

static float sd_rad(float deg2) { return isnan(deg2) || deg2 < 0.0f ? NAN : sqrtf(deg2) * (float)DEG; }

static void meas_epoch(gnss_t *g, const uint8_t *b, size_t len)
{
    float sum[2] = {0, 0};
    uint32_t n[2] = {0, 0};
    const size_t len1 = b[15], len2 = b[16];
    size_t at = 20;

    if (len1 < 20u || len2 < 12u)
        return;
    for (unsigned i = 0; i < b[14]; i++) {
        if (at + len1 > len)
            return;
        const unsigned subs = b[at + 19u];
        for (unsigned k = 0; k <= subs; k++) {
            /* The first signal lies in the type 1 block, the others in type 2 blocks behind it. */
            const uint8_t type = k == 0u ? b[at + 1u] : b[at + len1 + (k - 1u) * len2];
            const uint8_t raw = k == 0u ? b[at + 15u] : b[at + len1 + (k - 1u) * len2 + 2u];
            const unsigned antenna = type >> 5, signal = type & 31u;
            if (antenna < 2u && raw != 255u) {
                sum[antenna] += (float)raw * 0.25f + (signal == 1u || signal == 2u ? 0.0f : 10.0f);
                n[antenna]++;
            }
            if (at + len1 + (k + 1u) * len2 > len && k < subs)
                return;
        }
        at += len1 + subs * len2;
    }
    for (unsigned a = 0; a < 2u; a++)
        g->cn0[a] = n[a] == 0u ? 0xffu : (uint8_t)(sum[a] / (float)n[a] + 0.5f);
}

/* Announcement of a leap second. The numbers of the week are the low 8 bits. The leap is at the end of day dn (1 to 7) of week wn. */
static void leap_block(gnss_t *g, const uint8_t *b, uint8_t wn, uint8_t dn, int8_t now, int8_t after)
{
    if (sbf_week(b) == SBF_NO_WEEK || dn < 1u || dn > 7u || now < -100 || after < -100)
        return;
    const int32_t week = sbf_week(b);
    const int32_t at = week + (int8_t)(uint8_t)(wn - (uint8_t)week);
    if (at < 0)
        return;
    g->leap_at = (uint64_t)SBF_GPS_EPOCH_TAI + (uint64_t)at * SBF_WEEK_S + (uint64_t)dn * 86400u + (uint64_t)(int64_t)now;
    g->leap_step = (int8_t)(after - now);
    g->leap_event_known = true;
}

static void on_block(void *ctx, uint16_t number, const uint8_t *b, size_t len)
{
    gnss_t *g = ctx;
    const uint32_t tow = sbf_tow(b);

    if (len < 16u) /* a header, the time stamp and two bytes, the shortest block that is used here */
        return;
    g->last_block = g->now;
    switch (number) {
    case SBF_PVT_GEODETIC:
        if (len >= 90u)
            pvt_block(g, b);
        break;
    case SBF_POS_COV_GEODETIC:
        if (len >= 56u && g->have_pvt && tow == g->pvt_tow && b[15] == 0u) {
            static const uint8_t from[6] = {20, 16, 24, 32, 44, 36}; /* ee nn uu en eu nu */
            for (unsigned i = 0; i < 6u; i++)
                g->pvt.position_cov[i] = sbf_f32(b + from[i]);
            if (!isnan(g->pvt.position_cov[0]) && !isnan(g->pvt.position_cov[1]))
                g->pvt.flags |= RKP_PVT_FLAGS_COVARIANCE_VALID;
        }
        break;
    case SBF_VEL_COV_GEODETIC:
        if (len >= 56u && g->have_pvt && tow == g->pvt_tow && b[15] == 0u) {
            static const uint8_t from[6] = {20, 16, 24, 32, 44, 36};
            for (unsigned i = 0; i < 6u; i++)
                g->pvt.velocity_cov[i] = sbf_f32(b + from[i]);
        }
        break;
    case 5921: /* EndOfPVT */
        if (g->have_pvt && tow == g->pvt_tow)
            g->hw->pvt(g->hw->ctx, &g->pvt, g->pvt_tai, g->pvt_time, g->pvt_latency_us);
        g->have_pvt = false;
        break;
    case SBF_ATT_EULER:
        if (len >= 32u) {
            heading_start(g, tow);
            const uint16_t mode = sbf_u16(b + 16);
            const float heading = sbf_f32(b + 20), pitch = sbf_f32(b + 24);
            g->heading.satellites = b[14] == 255u ? 0u : b[14];
            if (b[15] == 0u && mode != 0u && !isnan(heading)) {
                g->heading.mode = mode == 2u || mode == 4u ? RKP_HEADING_MODE_FIXED : RKP_HEADING_MODE_FLOAT;
                g->heading.heading = heading * (float)DEG;
                g->heading.pitch = pitch * (float)DEG;
            }
        }
        break;
    case SBF_ATT_COV_EULER:
        if (len >= 28u && b[15] == 0u) {
            heading_start(g, tow);
            g->heading.heading_sd = sd_rad(sbf_f32(b + 16));
            g->heading.pitch_sd = sd_rad(sbf_f32(b + 20));
        }
        break;
    case SBF_AUX_ANT_POSITIONS:
        if (len >= 16u + 28u && b[14] >= 1u && b[17] == 0u) {
            heading_start(g, tow);
            const double e = sbf_f64(b + 20), n = sbf_f64(b + 28), u = sbf_f64(b + 36);
            g->heading.baseline = (float)sqrt(e * e + n * n + u * u);
        }
        break;
    case 5943: /* EndOfAtt */
        if (g->have_att && tow == g->att_tow) {
            const bool time = sbf_has_time(b) && g->pvt_time;
            g->hw->heading(g->hw->ctx, &g->heading, time ? sbf_tai_ns(b) - (uint64_t)(int64_t)llrint(g->clock_bias_ms * 1e6) : 0u, time);
        }
        g->have_att = false;
        break;
    case SBF_XPPS_OFFSET:
        if (len >= 20u) {
            const float offset = sbf_f32(b + 16);
            /* The stamp is the second of the pulse. Half a second of tolerance removes the rest of the receiver clock. */
            const uint32_t second = sbf_has_time(b) ? (uint32_t)((sbf_tai_ns(b) + 500000000u) / 1000000000u) : 0u;
            g->hw->pps(g->hw->ctx, second, isnan(offset) ? 0.0f : offset, b[14], b[15] == 1u);
        }
        break;
    case SBF_EXT_EVENT:
        if (len >= 28u && sbf_has_time(b)) {
            const float offset = sbf_f32(b + 16);
            const double bias = sbf_f64(b + 20);
            if (!isnan(offset) && !isnan(bias) && fabs(bias) < 1.0)
                g->hw->event(g->hw->ctx, b[14], sbf_tai_ns(b) + (uint64_t)(int64_t)llrint((double)offset * 1e9 - bias * 1e9));
        }
        break;
    case SBF_RECEIVER_TIME:
        if (len >= 24u) {
            const int8_t dls = (int8_t)b[20];
            g->fine_time = (b[21] & 7u) == 7u;
            g->leap_known = dls != -128;
            if (g->leap_known)
                g->tai_minus_utc = (int8_t)(19 + dls); /* TAI is 19 s ahead of GPS time */
        }
        break;
    case SBF_GPS_UTC: /* t_ot 28, WN_t 32, DEL_t_LS 33, WN_LSF 34, DN 35, DEL_t_LSF 36 */
    case SBF_GAL_UTC: /* the same places */
        if (len >= 37u)
            leap_block(g, b, b[34], b[35], (int8_t)b[33], (int8_t)b[36]);
        break;
    case SBF_RECEIVER_STATUS:
        if (len >= 32u) {
            g->cpu = b[14];
            g->rx_state = sbf_u32(b + 20);
            g->rx_error = sbf_u32(b + 24);
            g->temperature = b[31] == 0u ? 0x7fff : (int16_t)(((int32_t)b[31] - 100) * 100);
            g->status_at = g->now | 1u;
        }
        break;
    case SBF_MEAS_EPOCH:
        if (len >= 20u)
            meas_epoch(g, b, len);
        break;
    case SBF_QUALITY_IND:
        g->quality[0] = g->quality[1] = 15;
        for (size_t i = 0; i < b[14] && 18u + 2u * i <= len; i++) {
            const uint16_t q = sbf_u16(b + 16u + 2u * i);
            if ((q & 255u) == 1u || (q & 255u) == 2u)
                g->quality[(q & 255u) - 1u] = q >> 8 & 15u;
        }
        break;
    case SBF_RF_STATUS: {
        if (len < 20u)
            break;
        uint16_t flags = (b[16] & 3u) != 0u ? 2u : 0u;
        for (size_t i = 0; i < b[14] && b[15] >= 8u && 20u + (i + 1u) * b[15] <= len; i++) {
            if ((b[20u + i * b[15] + 6u] & 15u) == 8u) /* found and not removed */
                flags |= 1u;
        }
        g->rf_flags = flags;
        break;
    }
    default:
        break;
    }
}

int8_t gnss_leap_pending(const gnss_t *g, uint64_t tai_second)
{
    return g->leap_event_known && g->leap_step != 0 && tai_second < g->leap_at && g->leap_at - tai_second <= 86400u ? g->leap_step : 0;
}

/* ------------------------------------------------------------------ commands */
static bool has(const char *text, const char *part) { return strstr(text, part) != NULL; }

static void on_line(void *ctx, const char *text, size_t len)
{
    gnss_t *g = ctx;
    const bool prompt = text[len - 1u] == '>';

    if (g->waiting) {
        if (prompt) {
            g->replied = true;
        } else if (strncmp(text, "$R?", 3) == 0) {
            g->error = true;
        } else if (strncmp(text, "$R", 2) != 0) {
            const char *expect = g->state == GNSS_SETUP && g->step < SETUP_COUNT ? setup[g->step].expect : NULL;
            if (g->state == GNSS_PROBE && has(text, "FrontendMode")) {
                g->matched = true;
                g->dual = has(text, "DualAnt");
            }
            if (expect != NULL && has(text, expect))
                g->matched = true;
        }
    }
    if (g->state == GNSS_RUN && !prompt)
        g->hw->text(g->hw->ctx, false, text, len);
}

static void enter(gnss_t *g, gnss_state_t s)
{
    g->state = s;
    g->since = g->now;
    g->step = g->tries = 0;
    g->waiting = false;
}

static void send(gnss_t *g, const char *text)
{
    uint8_t line[240];
    const size_t n = strlen(text);

    g->replied = g->matched = g->error = false;
    g->waiting = true;
    g->sent_at = g->now;
    if (n < sizeof line) {
        memcpy(line, text, n);
        line[n] = '\r';
        (void)g->hw->send(g->hw->ctx, 0, line, n + 1u);
    }
}

static void set_baud(gnss_t *g, uint32_t baud)
{
    g->baud = baud;
    g->hw->baud(g->hw->ctx, 0, baud);
    sbf_flush(&g->sbf);
}

static void warn(gnss_t *g, const char *text) { g->hw->text(g->hw->ctx, true, text, strlen(text)); }

void gnss_init(gnss_t *g, const gnss_hw_t *hw)
{
    memset(g, 0, sizeof *g);
    g->hw = hw;
    sbf_init(&g->sbf, g, on_block, on_line);
    g->temperature = 0x7fff;
    g->cn0[0] = g->cn0[1] = 0xff;
    g->quality[0] = g->quality[1] = 15;
}

void gnss_power(gnss_t *g, bool on, uint32_t now_ms)
{
    g->now = now_ms;
    g->probes = 0;
    g->stored = false;
    g->raw_on = false;
    enter(g, on ? GNSS_BOOT : GNSS_OFF);
    if (on)
        set_baud(g, GNSS_BAUD);
}

static void hard_reset(gnss_t *g)
{
    g->resets++;
    g->raw_on = false;
    g->probe_reset = true;
    g->hw->reset(g->hw->ctx, true);
    warn(g, "receiver reset by its pin");
    enter(g, GNSS_BOOT);
    set_baud(g, GNSS_BAUD);
}

/* Command is over. 1: good, 0: still waiting, -1: no answer or refused. */
static int answer(const gnss_t *g, uint32_t limit)
{
    if (g->replied)
        return g->error ? -1 : 1;
    return g->now - g->sent_at > limit ? -1 : 0;
}

static void probe(gnss_t *g)
{
    if (!g->waiting) {
        /* Ten S open a port that takes only corrections. An empty line ends whatever was half sent before. */
        send(g, g->tries == 0u ? "getFrontendMode" : "SSSSSSSSSS\rgetFrontendMode");
        return;
    }
    if (g->matched && g->replied) {
        g->probes = 0;
        enter(g, GNSS_SETUP);
        g->failed = false;
        g->failed_commands = 0;
        return;
    }
    /* The escape gives an own prompt, so replied alone does not mean an answer. */
    if (g->now - g->sent_at < REPLY_MS / 3u)
        return;
    g->waiting = false;
    if (++g->tries < TRIES)
        return;
    g->tries = 0;
    set_baud(g, g->baud == GNSS_BAUD ? GNSS_BAUD_DEFAULT : GNSS_BAUD);
    if (++g->probes % 2u == 0u && g->now - g->since > BOOT_LIMIT_MS)
        hard_reset(g);
}

static void run_setup(gnss_t *g)
{
    if (g->baud != GNSS_BAUD) { /* the data does not fit through 115200 baud */
        if (!g->waiting) {
            send(g, "setCOMSettings, COM1, baud921600");
        } else if (g->replied || g->now - g->sent_at > REPLY_MS / 3u) { /* the prompt may come at the old or at the new rate */
            set_baud(g, GNSS_BAUD);
            enter(g, GNSS_PROBE);
        }
        return;
    }
    if (g->step == SETUP_COUNT) {
        if (g->dual || g->stored) {
            g->failed = g->failed || !g->dual;
            if (!g->dual)
                warn(g, "receiver stays in single antenna mode");
            enter(g, GNSS_RUN);
            g->last_block = g->now;
        } else {
            enter(g, GNSS_STORE);
        }
        return;
    }
    if (!g->waiting) {
        send(g, setup[g->step].send);
        return;
    }
    const int a = answer(g, REPLY_MS);
    if (a == 0)
        return;
    g->waiting = false;
    if (a > 0 && (setup[g->step].expect == NULL || g->matched)) {
        g->step++;
        g->tries = 0;
        return;
    }
    if (++g->tries < TRIES)
        return;
    if (!g->replied) { /* no answer at all: look for the receiver again */
        enter(g, GNSS_PROBE);
        return;
    }
    g->failed = true;
    g->failed_commands |= UINT32_C(1) << g->step;
    warn(g, setup[g->step].send);
    g->step++;
    g->tries = 0;
}

/* The antenna mode only changes with a restart, so the setup has to be stored once. */
static void store(gnss_t *g)
{
    if (!g->waiting) {
        send(g, g->step == 0u ? "exeCopyConfigFile, Current, Boot" : "exeResetReceiver, Hard, none");
        return;
    }
    if (g->step == 0u) {
        const int a = answer(g, STORE_MS);
        if (a == 0)
            return;
        g->waiting = false;
        if (a < 0) {
            g->failed = true;
            warn(g, "receiver did not store its setup");
        }
        g->step = 1;
    } else if (g->replied || g->now - g->sent_at > REPLY_MS) {
        g->stored = true;
        g->resets++;
        g->raw_on = false;
        enter(g, GNSS_BOOT);
    }
}

void gnss_poll(gnss_t *g, uint32_t now_ms)
{
    g->now = now_ms;
    switch (g->state) {
    case GNSS_OFF:
        break;
    case GNSS_BOOT:
        if (g->probe_reset && now_ms - g->since >= RESET_MS) {
            g->probe_reset = false;
            g->hw->reset(g->hw->ctx, false);
        }
        if (now_ms - g->since >= BOOT_MS)
            enter(g, GNSS_PROBE);
        break;
    case GNSS_PROBE:
        probe(g);
        break;
    case GNSS_SETUP:
        run_setup(g);
        break;
    case GNSS_STORE:
        store(g);
        break;
    case GNSS_RUN:
        if (g->waiting && answer(g, REPLY_MS) != 0)
            g->waiting = false;
        if (now_ms - g->last_block > SILENT_MS) {
            warn(g, "receiver is silent");
            enter(g, GNSS_PROBE);
        } else if (!g->waiting && g->raw_on != g->raw_wanted) {
            send(g, g->raw_wanted ? raw_on : raw_off);
            g->raw_on = g->raw_wanted;
        }
        break;
    }
}

void gnss_rx(gnss_t *g, const uint8_t *data, size_t len, uint32_t now_ms)
{
    g->now = now_ms;
    sbf_push(&g->sbf, data, len);
}

void gnss_raw(gnss_t *g, bool on) { g->raw_wanted = on; }

bool gnss_command(gnss_t *g, const uint8_t *text, size_t len)
{
    char line[241];
    if (g->state != GNSS_RUN || g->waiting || len == 0u || len >= sizeof line)
        return false;
    for (size_t i = 0; i < len; i++) {
        if (text[i] < 0x20u || text[i] > 0x7eu)
            return false;
        line[i] = (char)text[i];
    }
    line[len] = 0;
    send(g, line);
    return true;
}

bool gnss_silent(const gnss_t *g, uint32_t ms) { return g->state != GNSS_RUN || g->now - g->last_block > ms; }
