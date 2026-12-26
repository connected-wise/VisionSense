/* SPDX-License-Identifier: Apache-2.0 */
/* The whole firmware except the register code on a simulated board. The messages are read as the module gets them. */
#include "world.h"

#define TAI0 ((uint64_t)SIM_TAI * 1000000000u)
#define GYRO_STEP (0.001065264f / 4.0f)

/* What came in since the last call of clear(). */
static struct {
    unsigned long imu, imu_gaps, imu_lost_flag, trig, trig_gaps, trig_stamped, trig_locked, pvt, heading, status, health, raw, logs, events, acks, time_resp, info;
    double imu_stamp_max, imu_delay_max, trig_stamp_max, trig_delay_max, event_diff_max, status_delay_max, pvt_stamp_max;
    uint32_t next_sample, next_frame;
    bool have_sample, have_frame;
    rkp_imu_t last_imu;
    rkp_cam_trig_t last_trig;
    rkp_gnss_pvt_t last_pvt;
    rkp_gnss_heading_t last_heading;
    rkp_time_status_t last_status;
    rkp_nav_health_t last_health;
    rkp_heartbeat_t last_heartbeat;
    rkp_time_resp_t last_time;
    rkp_fw_status_t fw;
    uint8_t ack_result, status_flags, pvt_flags;
    uint16_t event_code[512];
    int32_t event_value[512];
    uint8_t raw_data[1048576];
    size_t raw_len;
    char log[8192];
    size_t log_len;
    double worst_second; /* most bytes on the link in one second */
    double imu_stamp_last; /* with its sign */
} got;

static void clear(void) { memset(&got, 0, sizeof got); }

static double since_true(uint64_t tai, double t) { return (double)(int64_t)(tai - TAI0) - t; }

static void on_frame(const rkp_frame_t *f, double t)
{
    const bool locked = (f->flags & RKP_FLAG_TIME_LOCKED) != 0u;
    switch (f->type) {
    case RKP_ID_IMU: {
        CHECK(rkp_imu_decode(&got.last_imu, f->payload, f->len) == RKP_OK);
        got.imu++;
        got.imu_gaps += got.have_sample && got.last_imu.sample != got.next_sample;
        got.have_sample = true;
        got.next_sample = got.last_imu.sample + 1u;
        got.imu_lost_flag += (got.last_imu.status & RKP_IMU_STATUS_SAMPLE_LOST) != 0u;
        const double edge = w.sample_time[(uint32_t)lrintf(got.last_imu.gyro[0] / GYRO_STEP) % SAMPLES];
        got.imu_stamp_last = since_true(f->time_ns, edge);
        if (locked && !w.imu_stuck)
            got.imu_stamp_max = fmax(got.imu_stamp_max, fabs(since_true(f->time_ns, edge)));
        got.imu_delay_max = fmax(got.imu_delay_max, t - edge);
        break;
    }
    case RKP_ID_CAM_TRIG: {
        rkp_cam_trig_t *m = &got.last_trig;
        CHECK(rkp_cam_trig_decode(m, f->payload, f->len) == RKP_OK);
        got.trig++;
        got.trig_gaps += got.have_frame && m->frame != got.next_frame;
        got.have_frame = true;
        got.next_frame = m->frame + 1u;
        const double edge = w.edge_time[m->frame % 256u];
        got.trig_delay_max = fmax(got.trig_delay_max, t - edge);
        if (locked) {
            got.trig_locked++;
            got.trig_stamp_max = fmax(got.trig_stamp_max, fabs(since_true(f->time_ns, edge)));
        }
        if ((m->flags & RKP_TRIG_FLAGS_EVENT_TIME_VALID) != 0u) {
            got.trig_stamped++;
            got.event_diff_max = fmax(got.event_diff_max, fabs(since_true(m->event_time, edge)));
        }
        break;
    }
    case RKP_ID_GNSS_PVT:
        CHECK(rkp_gnss_pvt_decode(&got.last_pvt, f->payload, f->len) == RKP_OK);
        got.pvt++;
        got.pvt_flags = f->flags;
        if ((got.last_pvt.flags & RKP_PVT_FLAGS_TIME_VALID) != 0u) {
            const double x = since_true(f->time_ns, 0);
            /* The epoch of the receiver: whole ms of its own clock. */
            got.pvt_stamp_max = fmax(got.pvt_stamp_max, fabs(x + w.rcv.bias_ns - round((x + w.rcv.bias_ns) / 5e7) * 5e7));
        }
        break;
    case RKP_ID_GNSS_HEADING:
        CHECK(rkp_gnss_heading_decode(&got.last_heading, f->payload, f->len) == RKP_OK);
        got.heading++;
        break;
    case RKP_ID_TIME_STATUS: {
        CHECK(rkp_time_status_decode(&got.last_status, f->payload, f->len) == RKP_OK);
        got.status++;
        got.status_flags = f->flags;
        if (locked) {
            const double x = since_true(f->time_ns, 0);
            CHECK(fabs(x - round(x * 1e-9) * 1e9) <= 100.0);
            got.status_delay_max = fmax(got.status_delay_max, t - x);
        }
        break;
    }
    case RKP_ID_NAV_HEALTH:
        CHECK(rkp_nav_health_decode(&got.last_health, f->payload, f->len) == RKP_OK);
        got.health++;
        break;
    case RKP_ID_HEARTBEAT:
        CHECK(rkp_heartbeat_decode(&got.last_heartbeat, f->payload, f->len) == RKP_OK);
        break;
    case RKP_ID_GNSS_RAW: {
        rkp_gnss_raw_t m;
        CHECK(rkp_gnss_raw_decode(&m, f->payload, f->len) == RKP_OK && got.raw_len + m.data_len <= sizeof got.raw_data);
        memcpy(&got.raw_data[got.raw_len], m.data, m.data_len);
        got.raw_len += m.data_len;
        got.raw++;
        break;
    }
    case RKP_ID_EVENT: {
        rkp_event_t m;
        CHECK(rkp_event_decode(&m, f->payload, f->len) == RKP_OK && got.events < 512u);
        got.event_code[got.events] = m.code;
        got.event_value[got.events++] = m.value;
        break;
    }
    case RKP_ID_LOG: {
        rkp_log_t m;
        CHECK(rkp_log_decode(&m, f->payload, f->len) == RKP_OK);
        got.logs++;
        if (got.log_len + m.text_len + 2u < sizeof got.log) {
            memcpy(&got.log[got.log_len], m.text, m.text_len);
            got.log_len += m.text_len;
            got.log[got.log_len++] = '\n';
        }
        break;
    }
    case RKP_ID_ACK: {
        rkp_ack_t m;
        CHECK(rkp_ack_decode(&m, f->payload, f->len) == RKP_OK);
        got.acks++;
        got.ack_result = m.result;
        break;
    }
    case RKP_ID_TIME_RESP:
        CHECK(rkp_time_resp_decode(&got.last_time, f->payload, f->len) == RKP_OK);
        got.time_resp++;
        break;
    case RKP_ID_FW_STATUS:
        CHECK(rkp_fw_status_decode(&got.fw, f->payload, f->len) == RKP_OK);
        break;
    case RKP_ID_INFO:
        got.info++;
        break;
    default:
        break;
    }
}

static unsigned events(uint16_t code)
{
    unsigned n = 0;
    for (unsigned long i = 0; i < got.events; i++)
        n += got.event_code[i] == code;
    return n;
}
#define SET(bit) events((uint16_t)(RKP_EVENT_FAULT_SET + (bit)))
#define CLEARED(bit) events((uint16_t)(RKP_EVENT_FAULT_CLEARED + (bit)))

static void run_until_locked(double limit)
{
    const unsigned long start = w.ms;
    while (w.nav.line.state != TB_LOCKED && (double)(w.ms - start) < limit * 1000.0)
        run(0.1);
    CHECK(w.nav.line.state == TB_LOCKED);
}

/* ------------------------------------------------------------------ */
static void test_start_and_full_load(void)
{
    fl_new();
    power_on(22.0, false, RKP_SLOT_NO_LOADER);
    run(0.05);
    CHECK(!w.outputs && w.driven_without_supply == 0u); /* the soft start is not over */
    run_until_locked(90);
    printf("cold start with a receiver in factory state: locked after %.1f s, %u commands, %u boots of the receiver\n", (double)w.ms / 1000.0, w.rcv.commands, w.rcv.boots);
    CHECK(w.rcv.errors == 0u && w.rcv.boots == 1u); /* one reset, to switch the second antenna on */
    const rcv_config_t *k = &w.rcv.current;
    CHECK(k->dual_active && k->multi && k->offset && k->moderate && k->pps && k->event[0] && k->event[1] && k->leds[0] && k->leds[1] && k->com2_mode);
    CHECK(k->baud[0] == 921600u && k->baud[1] == 921600u && w.rcv.boot.dual && !w.nav.gnss.failed);
    CHECK(events(RKP_EVENT_TIME_STEP) == 1u && events(RKP_EVENT_GNSS_RESET) == 1u);
    run(35); /* the fault of the slow start goes away */

    /* All outputs on, corrections in, and a main loop that is blocked for 25 ms three times per second, as by the erase of a flash page. */
    w.block_ms = 25;
    w.block_every_ms = 330;
    HOST_SEND(PARAM_SET, param_set, {.param_id = RKP_PARAM_RAW_OUTPUT, .value_type = RKP_VALUE_TYPE_U32, .value = 1});
    run(3);
    CHECK(got.ack_result == RKP_RESULT_OK && w.nav.gnss.raw_on);
    run((double)(1900u - w.ms % 1000u) * 1e-3); /* nothing is on the way at this moment of the second */
    clear();
    w.rcv.raw_len = w.rcv.corrections_len = 0;
    memset(w.count, 0, sizeof w.count);
    const unsigned long bytes0 = w.up_bytes, sample0 = w.sample, edges0 = w.trigger_edges, start = w.ms;
    static uint8_t sent[4096];
    size_t sent_len = 0;
    const unsigned seconds = 60;
    for (unsigned i = 0; i < seconds; i++) {
        rkp_rtcm_t m = {.data_len = 60};
        uint8_t p[RKP_PAYLOAD_MAX];
        for (unsigned j = 0; j < m.data_len; j++)
            m.data[j] = sent[sent_len++] = (uint8_t)below(256);
        host_send(RKP_ID_RTCM, p, (size_t)rkp_rtcm_encode(&m, p, sizeof p));
        const unsigned long before = w.up_bytes;
        run(1);
        got.worst_second = fmax(got.worst_second, (double)(w.up_bytes - before));
    }
    const double load = (double)(w.up_bytes - bytes0) / (92160.0 * seconds) * 100.0;
    printf("full load, main loop blocked 25 ms three times per second, %u s:\n", seconds);
    printf("  IMU %lu samples made, %lu sent, %lu gaps, time stamp off by at most %.0f ns, %.1f ms until the module has it\n", w.sample - sample0, got.imu, got.imu_gaps, got.imu_stamp_max,
           got.imu_delay_max * 1e-6);
    printf("  trigger %lu edges, %lu messages, %lu with receiver stamp, plan against true edge %.0f ns, message after %.1f ms\n", w.trigger_edges - edges0, got.trig, got.trig_stamped,
           got.trig_stamp_max, got.trig_delay_max * 1e-6);
    printf("  first edge of a second within %.0f ns of the true second (limit 100)\n", w.trigger_error);
    printf("  link up %.1f %% in the mean, %.1f %% in the worst second, raw data %zu bytes, corrections %zu bytes\n", load, got.worst_second / 921.60, got.raw_len, sent_len);
    static const struct {
        uint8_t id;
        const char *name;
    } ids[] = {{RKP_ID_IMU, "IMU"}, {RKP_ID_GNSS_PVT, "GNSS_PVT"}, {RKP_ID_GNSS_HEADING, "GNSS_HEADING"}, {RKP_ID_CAM_TRIG, "CAM_TRIG"}, {RKP_ID_GNSS_RAW, "GNSS_RAW"}};
    for (unsigned i = 0; i < 5u; i++)
        printf("    %-13s %6.1f messages/s %6.0f bytes/s\n", ids[i].name, (double)w.count[ids[i].id].frames / seconds, (double)w.count[ids[i].id].bytes / seconds);
    CHECK(got.imu_gaps == 0u && got.imu_lost_flag == 0u && w.nav.imu.lost == 0u && w.nav.imu.dropped == 0u && labs((long)(w.sample - sample0) - (long)got.imu) <= 6);
    CHECK(got.imu >= seconds * 198u && got.imu_stamp_max < 100.0 && got.imu_delay_max < 40e6);
    CHECK(got.trig_gaps == 0u && got.trig == seconds * 30u && got.trig_stamped * 100u >= got.trig * 99u && got.trig_stamp_max < 100.0 && got.event_diff_max < 1.0 && got.trig_delay_max < 60e6);
    CHECK(w.trigger_error < 100.0 && w.nav.pulse[0].late == 0u);
    CHECK(got.status == seconds && got.status_delay_max < 50e6 && got.pvt == seconds * 20u && got.heading == seconds * 20u && got.health == seconds);
    CHECK(w.up_refused == 0u && w.rx_lost[0] == 0u && w.rx_lost[1] == 0u && load < 40.0);
    CHECK(w.rcv.corrections_len == sent_len && memcmp(w.rcv.corrections, sent, sent_len) == 0 && w.nav.corrections_lost == 0u);
    CHECK(got.raw_len > 10000u && got.raw_len == w.rcv.raw_len && memcmp(got.raw_data, w.rcv.raw, got.raw_len) == 0);
    CHECK((w.ms - start) == seconds * 1000u);

    /* What the messages say. */
    const rkp_gnss_pvt_t *v = &got.last_pvt;
    CHECK(v->fix == RKP_FIX_SINGLE && v->satellites == 24u && fabs(v->latitude - RCV_LAT * 180.0 / 3.14159265358979324) < 1e-10 && v->height == 512345);
    CHECK(fabs(v->longitude - RCV_LON * 180.0 / 3.14159265358979324) < 1e-10 && v->velocity[0] == 4.0f && v->velocity[1] == 3.0f && v->velocity[2] == -0.5f);
    CHECK(v->position_cov[0] == 0.02f && v->position_cov[1] == 0.01f && v->position_cov[2] == 0.03f && isnan(v->position_cov[3]) && isnan(v->position_cov[5]));
    CHECK(v->velocity_cov[0] == 0.02f && v->correction_age == 0xffffu && v->latency >= 10u && v->latency < 60u && got.pvt_flags == RKP_FLAG_TIME_LOCKED);
    CHECK(v->flags == (RKP_PVT_FLAGS_VELOCITY_VALID | RKP_PVT_FLAGS_COVARIANCE_VALID | RKP_PVT_FLAGS_TIME_VALID | RKP_PVT_FLAGS_HEIGHT_VALID) && got.pvt_stamp_max < 300.0);
    const rkp_gnss_heading_t *h = &got.last_heading;
    CHECK(h->mode == RKP_HEADING_MODE_FIXED && fabsf(h->heading - 0.7f) < 1e-6f && fabsf(h->pitch - 0.0261799f) < 1e-6f && fabsf(h->heading_sd - 0.0087266f) < 1e-6f);
    CHECK(fabsf(h->pitch_sd - 0.0174533f) < 1e-6f && fabsf(h->baseline - 0.236f) < 1e-6f && h->satellites == 20u);
    const rkp_time_status_t *s = &got.last_status;
    CHECK(s->state == RKP_TIME_STATE_LOCKED && s->flags == (RKP_TIME_FLAGS_LEAP_KNOWN | RKP_TIME_FLAGS_EVENT_CHECK_VALID) && s->tai_minus_utc == 37 && s->leap_pending == 0);
    CHECK(fabsf(s->oscillator_offset - 22000.0f) < 200.0f && abs(s->phase_error) <= 100 && s->holdover_s == 0u && fabsf(s->pps_error) < 100.0f);
    const rkp_nav_health_t *n = &got.last_health;
    CHECK(n->input == 11600u && n->board_temperature == 4150 && n->chip_temperature == 5500 && abs(n->imu_temperature - 4100) < 2 && n->receiver_temperature == 4100);
    CHECK(n->cn0_main == 45u && n->cn0_heading == 40u && n->receiver_cpu == 37u && n->receiver_error == 0u && n->rf_flags == 0u && n->gnss_resets == 1u);
    CHECK(n->status == (RKP_NAV_STATUS_RAIL_3V3A_GOOD | RKP_NAV_STATUS_GNSS_CONFIGURED | RKP_NAV_STATUS_IMU_RUNNING | RKP_NAV_STATUS_TRIGGER_ON |
                        RKP_NAV_STATUS_CORRECTIONS_FLOWING | RKP_NAV_STATUS_RAW_ON));
    CHECK(fabsf(got.last_imu.accel[2] - 9.80665f) < 0.01f && fabsf(got.last_imu.gyro[1] + 1000.0f * GYRO_STEP) < 1e-6f);
    CHECK(got.last_heartbeat.faults == 0u && got.last_heartbeat.cpu_load == 12u && got.last_heartbeat.stack_free == 4321u && w.sync_led && !w.fault_led);

    /* The same without raw data and corrections: the number of the documents. */
    HOST_SEND(PARAM_SET, param_set, {.param_id = RKP_PARAM_RAW_OUTPUT, .value_type = RKP_VALUE_TYPE_U32, .value = 0});
    run(3);
    const unsigned long bytes1 = w.up_bytes;
    run(20);
    const double quiet = (double)(w.up_bytes - bytes1) / (92160.0 * 20.0) * 100.0;
    printf("  without raw data %.1f %% (calculated in the protocol: 15.4 %%)\n", quiet);
    CHECK(quiet > 10.0 && quiet < 16.0 && !w.nav.gnss.raw_on);
}

/* Clearing the event log erases eight pages in one go. */
static void test_long_block(void)
{
    clear();
    w.block_ms = 200;
    w.block_every_ms = 2000;
    run(20);
    printf("main loop blocked for 200 ms every 2 s: IMU gaps %lu, trigger gaps %lu, restarts of the IMU %u\n", got.imu_gaps, got.trig_gaps, (unsigned)w.nav.imu.restarts);
    CHECK(got.imu_gaps == 0u && got.trig_gaps == 0u && w.nav.imu.restarts == 0u && w.nav.line.state == TB_LOCKED && w.trigger_error < 100.0);
    printf("  bytes of the receiver lost %lu, frames without room on the link %lu\n", w.rx_lost[0], w.up_refused);
    CHECK(w.rx_lost[0] == 0u && w.up_refused == 0u);
    w.block_ms = w.block_every_ms = 0;
    run(2);
}

static void test_known_receiver(void)
{
    power_on(-31.0, true, RKP_SLOT_NO_LOADER);
    clear();
    run_until_locked(60);
    printf("start with a known receiver: locked after %.1f s\n", (double)w.ms / 1000.0);
    CHECK(w.rcv.boots == 0u && (double)w.ms < 40e3);
}

static void test_gnss_loss(void)
{
    /* Loss with a PPS that goes on for 60 s, then none, then back. */
    run(30);
    clear();
    w.cable_min = 1e9;
    w.cable_max = 0;
    w.rcv.fix = false;
    run(100);
    CHECK(got.last_status.state == RKP_TIME_STATE_HOLDOVER && (got.last_status.flags & RKP_TIME_FLAGS_OWN_PPS_ON_CABLE) != 0u && got.status_flags == RKP_FLAG_TIME_HOLDOVER);
    CHECK((got.last_trig.flags & RKP_TRIG_FLAGS_HOLDOVER) != 0u && got.last_pvt.fix == RKP_FIX_NO_FIX && (got.last_pvt.flags & RKP_PVT_FLAGS_TIME_VALID) == 0u);
    CHECK(isnan(got.last_pvt.latitude) && got.last_heading.mode == RKP_HEADING_MODE_NO_HEADING && isnan(got.last_heading.heading));
    CHECK(got.trig_gaps == 0u && got.imu_gaps == 0u && w.pps_sel);
    w.rcv.fix = true;
    run_until_locked(60);
    run(5);
    CHECK(got.last_status.state == RKP_TIME_STATE_LOCKED && !w.pps_sel && events(RKP_EVENT_TIME_STEP) == 0u && events(RKP_EVENT_TIME_STATE) >= 2u);
    printf("GNSS gone for 100 s: pulses on the cable %.6f to %.6f s apart, no step, trigger %lu messages without a gap\n", w.cable_min, w.cable_max, got.trig);
    CHECK(w.cable_min > 0.99998 && w.cable_max < 1.00002 && got.trig_gaps == 0u);

    /* Over the limit of the holdover. */
    HOST_SEND(PARAM_SET, param_set, {.param_id = RKP_PARAM_HOLDOVER_LIMIT, .value_type = RKP_VALUE_TYPE_U32, .value = 20});
    clear();
    w.rcv.fix = false;
    run(95);
    CHECK(got.last_status.state == RKP_TIME_STATE_FREE_RUN && SET(7) == 1u && got.status_flags == 0u);
    w.rcv.fix = true;
    run_until_locked(60);
    run(8);
    CHECK(events(RKP_EVENT_TIME_STEP) == 0u && CLEARED(7) == 1u && got.last_status.state == RKP_TIME_STATE_LOCKED && got.trig_gaps == 0u);
    clear();
    run(5);
    CHECK(got.trig_stamp_max < 100.0 && got.imu_stamp_max < 100.0);

    /* A recording that began before the first lock holds the step back. */
    power_on(-31.0, true, RKP_SLOT_NO_LOADER);
    w.host_state = RKP_HOST_STATE_RECORDING;
    clear();
    run(60);
    CHECK(got.last_status.state == RKP_TIME_STATE_ACQUIRING && events(RKP_EVENT_TIME_STEP) == 0u && got.status_flags == 0u);
    w.host_state = RKP_HOST_STATE_READY;
    run(4);
    CHECK(got.last_status.state == RKP_TIME_STATE_LOCKED && events(RKP_EVENT_TIME_STEP) == 1u);
    clear();
    run(5);
    CHECK(got.trig_stamp_max < 100.0 && got.imu_stamp_max < 100.0 && got.trig_gaps == 0u && got.imu_gaps == 0u);
}

static void test_wrong_second(void)
{
    /* The label of the pulse is wrong by one second. The stamps of EVENTB find it. */
    power_on(3.0, true, RKP_SLOT_NO_LOADER);
    w.rcv.label_error = 1;
    clear();
    run_until_locked(60);
    run(8);
    CHECK(events(RKP_EVENT_TIME_STEP) == 2u && got.event_value[got.events - 1u] != 0);
    clear();
    run(20);
    CHECK(events(RKP_EVENT_TIME_STEP) == 0u && got.trig_stamp_max < 100.0 && got.imu_stamp_max < 100.0 && got.last_status.state == RKP_TIME_STATE_LOCKED);
}

static void test_receiver_faults(void)
{
    /* The receiver hangs. First the firmware asks again, then it pulls the reset pin. */
    clear();
    w.rcv.mute = true;
    w.pps_dead = true;
    run(70);
    CHECK(w.rcv.boots >= 1u && events(RKP_EVENT_GNSS_RESET) >= 1u && strstr(got.log, "receiver is silent") != NULL && SET(2) == 1u);
    w.pps_dead = false;
    run(70);
    CHECK(w.nav.line.state == TB_LOCKED && CLEARED(2) == 1u && got.imu_gaps == 0u && got.trig_gaps == 0u);

    /* It restarts by itself: open PPS pins give thousands of edges. */
    clear();
    const uint32_t before = w.nav.time.rejected;
    rcv_boot(&w.rcv, w.t);
    run(60);
    printf("receiver restarts by itself: %u wrong edges handled, IMU gaps %lu, trigger gaps %lu\n", (unsigned)(w.nav.time.rejected - before), got.imu_gaps, got.trig_gaps);
    CHECK(w.nav.line.state == TB_LOCKED && got.imu_gaps == 0u && got.trig_gaps == 0u && w.nav.time.rejected - before < 200u);

    /* The pulses jump by 120 ms. The switch to the own PPS waits until this wrong pulse is over, see w_pps_select. */
    clear();
    w.pps_shift = 120e6;
    run(5);
    CHECK(w.pps_sel && w.nav.line.state == TB_HOLDOVER);
    w.pps_shift = 0;
    run(25);
    CHECK(!w.pps_sel && w.nav.line.state == TB_LOCKED && got.trig_gaps == 0u && events(RKP_EVENT_TIME_STEP) == 0u);

    /* The same number of edges at the worst moment. The capture must come back. */
    clear();
    w.storm_armed = true;
    for (unsigned i = 0; i < 1000u && !w.storm_fired; i++)
        run(0.1);
    CHECK(w.storm_fired && !w.pps_capture);
    run(3);
    CHECK(w.pps_capture && !w.nav.pps_storm && SET(19) == 1u && (w.nav.faults.active & RKP_NAV_FAULTS_PPS_NOISE) != 0u);
    run(20);
    CHECK(w.nav.line.state == TB_LOCKED && CLEARED(19) == 1u && w.nav.faults.active == 0u);

    /* Ten extra edges per second. The time does not notice, the health message does. */
    clear();
    const uint16_t rejected = w.nav.time.rejected > 0xffffu ? 0xffffu : (uint16_t)w.nav.time.rejected;
    w.noise_per_s = 10;
    run(60);
    w.noise_per_s = 0;
    CHECK(w.nav.line.state == TB_LOCKED && events(RKP_EVENT_TIME_STATE) == 0u && got.trig_gaps == 0u && got.trig_stamp_max < 100.0);
    CHECK(got.last_health.pps_rejected > rejected + 500u && events(RKP_EVENT_PPS_REJECTED) >= 5u);

    /* Damaged blocks: 2 %. */
    clear();
    const uint32_t crc = w.nav.gnss.sbf.crc_errors;
    w.rcv.damage = 0.02;
    w.rcv.damaged = 0;
    run(60);
    w.rcv.damage = 0;
    CHECK(w.rcv.damaged > 50u && w.nav.gnss.sbf.crc_errors > crc && w.nav.line.state == TB_LOCKED && got.pvt > 1050u && got.pvt < 1201u && events(RKP_EVENT_TIME_STATE) <= 4u);

    /* A command is refused: the rest is still done, and the fault bit tells. */
    clear();
    strcpy(w.rcv.refuse, "setGPIO2Mode");
    w.rcv.mute = true;
    w.pps_dead = true;
    run(8);
    w.rcv.mute = false;
    w.pps_dead = false;
    run(40);
    CHECK(w.nav.gnss.state == GNSS_RUN && w.nav.gnss.failed && w.nav.gnss.failed_commands == 1u << 8 && SET(3) == 1u && w.nav.line.state == TB_LOCKED);
    CHECK((got.last_health.status & RKP_NAV_STATUS_GNSS_CONFIGURED) == 0u && strstr(got.log, "setGPIO2Mode") != NULL);
    w.rcv.refuse[0] = 0;

    /* Jamming and spoofing as the receiver reports them. */
    clear();
    w.rcv.jammed = w.rcv.spoofed = true;
    run(6);
    CHECK(SET(15) == 1u && SET(16) == 1u && got.last_health.rf_flags == 3u);
    w.rcv.jammed = w.rcv.spoofed = false;
    run(13);
    CHECK(CLEARED(15) == 1u && CLEARED(16) == 1u);

    /* Congestion, a short circuit at an antenna, no main antenna, no heading antenna. */
    static const struct {
        uint32_t error;
        bool no_main, no_heading;
        uint8_t bit, limit, other;
    } bad[] = {{1u << 6, false, false, 4, 5, 13}, {1u << 5, false, false, 13, 14, 4}, {0, true, false, 13, 14, 4}, {0, false, true, 14, 45, 13}};
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        clear();
        w.rcv.rx_error = bad[i].error;
        w.rcv.no_main = bad[i].no_main;
        w.rcv.no_heading = bad[i].no_heading;
        run(bad[i].limit);
        CHECK(SET(bad[i].bit) == 1u && SET(bad[i].other) == 0u);
        w.rcv.rx_error = 0;
        w.rcv.no_main = w.rcv.no_heading = false;
        run(18);
        CHECK(CLEARED(bad[i].bit) == 1u);
    }
}

/* Edges at random moments on the PPS wire, for 10 minutes each. The guard that stops the capture is part of the program, so its limit counts
   and not the one of the time filter alone. The stop must have a name on the link. */
static void test_pps_noise(void)
{
    static const unsigned rate[] = {40, 60, 80, 100, 120, 150};

    for (unsigned i = 0; i < sizeof rate / sizeof rate[0]; i++) {
        power_on(-7.0, true, RKP_SLOT_NO_LOADER);
        run_until_locked(60);
        clear();
        w.noise_per_s = rate[i];
        unsigned open = 0, stops = 0, named = 0, off = 0;
        bool was = false;
        for (unsigned t = 0; t < 6000u; t++) {
            run(0.1);
            open += w.nav.line.state != TB_LOCKED;
            stops += w.nav.pps_storm && !was;
            was = w.nav.pps_storm;
            off += was;
            named += was && (w.nav.faults.active & RKP_NAV_FAULTS_PPS_NOISE) != 0u;
        }
        w.noise_per_s = 0;
        printf("%3u random edges per second on the PPS wire, 600 s: capture stopped %u times, not locked for %.0f s, trigger stamps %.0f ns at most, gaps %lu, PPS_NOISE %u times, PPS_MISSING %u times\n",
               rate[i], stops, open / 10.0, got.trig_stamp_max, got.trig_gaps, SET(19), SET(5));
        CHECK(got.trig_gaps == 0u && got.trig_stamp_max < 100.0 && got.trig > 17900u);
        CHECK(rate[i] > 60u || (stops == 0u && open == 0u && SET(19) == 0u));
        CHECK(stops == 0u ? SET(19) == 0u : SET(19) >= 1u);
        CHECK(off <= named + stops); /* never more than 0.1 s without the name */
        run_until_locked(60);
        run(11);
        CHECK(w.nav.line.state == TB_LOCKED && (w.nav.faults.active & RKP_NAV_FAULTS_PPS_NOISE) == 0u);
    }
}

static void test_bad_crystal(void)
{
    /* It leaves its 50 ppm: no lock any more, and a fault. */
    power_on(3.0, true, RKP_SLOT_NO_LOADER);
    clear();
    run_until_locked(60);
    CHECK(strstr(got.log, "xPPSOffset comes up to ") != NULL);
    double locked = 0;
    while (w.c.offset_ppm < 65.0) {
        w.c.offset_ppm += 0.01;
        run(0.1);
        if (w.nav.line.state == TB_LOCKED)
            locked = w.c.offset_ppm;
    }
    CHECK(locked > 49.0 && locked < 51.0 && SET(6) >= 1u && SET(5) >= 1u && w.nav.line.state != TB_LOCKED);

    /* Too far away from the start: never locked, and that is a fault too. */
    power_on(80.0, true, RKP_SLOT_NO_LOADER);
    clear();
    run(60);
    CHECK(w.nav.line.state == TB_ACQUIRING && SET(5) == 1u && events(RKP_EVENT_TIME_STATE) <= 2u);
}

static void test_imu_faults(void)
{
    clear();
    w.imu_dead = true; /* no more edges */
    run(4);
    CHECK(SET(8) == 1u && got.imu <= 1u);
    w.imu_dead = false;
    run(4);
    CHECK(CLEARED(8) == 1u && w.nav.imu.restarts >= 1u && got.imu > 100u);
    clear();
    run(2);
    CHECK(got.imu_gaps == 0u && got.imu >= 398u);
    w.imu_stuck = true; /* the same data again and again */
    run(3);
    CHECK(w.nav.imu.restarts >= 2u);
    w.imu_stuck = false;
    w.spi_dead = true;
    imu_power(&w.nav.imu, true, (uint32_t)w.ms);
    run(5);
    CHECK(SET(8) == 1u && !imu_running(&w.nav.imu));
    w.spi_dead = false;
    w.who = 0x47;
    run(4);
    CHECK(imu_running(&w.nav.imu) && SET(9) == 1u && w.nav.imu.who == 0x47u); /* another chip number is a warning only */
    w.who = 0x6f;

    clear();
    w.imu_shock = true;
    run(1);
    CHECK(SET(10) == 1u && (got.last_imu.status & RKP_IMU_STATUS_RANGE_GYRO) != 0u && (got.last_imu.status & RKP_IMU_STATUS_RANGE_ACCEL) == 0u);
    w.imu_shock = false;
    run(8);
    CHECK(CLEARED(10) == 1u && (got.last_imu.status & RKP_IMU_STATUS_RANGE_GYRO) == 0u);

    /* Bias and rate from the settings. */
    float bias = 0.01f;
    uint32_t raw;
    memcpy(&raw, &bias, 4);
    HOST_SEND(PARAM_SET, param_set, {.param_id = RKP_PARAM_GYRO_BIAS_Y, .value_type = RKP_VALUE_TYPE_F32, .value = raw});
    HOST_SEND(PARAM_SET, param_set, {.param_id = RKP_PARAM_IMU_RATE, .value_type = RKP_VALUE_TYPE_U32, .value = 100});
    run(1);
    clear();
    run(4);
    CHECK(got.imu >= 398u && got.imu <= 401u && (got.last_imu.status & RKP_IMU_STATUS_BIAS_APPLIED) != 0u && fabsf(got.last_imu.gyro[1] + 1000.0f * GYRO_STEP + 0.01f) < 1e-6f);
}

static void test_supply(void)
{
    clear();
    w.rail_broken = true;
    run(0.5);
    CHECK(!w.outputs && !w.pps_capture && w.nav.gnss.state == GNSS_OFF && SET(1) == 1u && w.fault_led);
    run(5); /* switched off and on again */
    w.rail_broken = false;
    run(3);
    CHECK(w.outputs && w.nav.rail_drops == 1u && w.driven_without_supply == 0u);
    run_until_locked(60);
    CHECK(CLEARED(1) == 1u && got.trig_gaps == 0u);
    nav_measured(&w.nav, 9000, HEALTH_UNKNOWN, 10500);
    run(8);
    CHECK(SET(0) == 1u && SET(11) == 1u && SET(12) == 1u && got.last_health.board_temperature == 0x7fff && got.last_health.input == 9000u);
    nav_measured(&w.nav, 11600, 3000, 4000);
    run(35);
    CHECK(CLEARED(0) == 1u && CLEARED(11) == 1u && CLEARED(12) == 1u);
}

static uint8_t trig(uint8_t enable, uint8_t rate, uint16_t width, int32_t phase)
{
    HOST_SEND(TRIG_SET, trig_set, {.enable = enable, .rate = rate, .width = width, .phase = phase});
    got.ack_result = 0xee;
    run(0.3);
    return got.ack_result;
}

static void test_commands(void)
{
    static const uint8_t rates[] = {10, 15, 20, 30};
    CHECK(trig(1, 25, 1000, 0) == RKP_RESULT_BAD_VALUE && trig(1, 30, 50, 0) == RKP_RESULT_BAD_VALUE && trig(1, 30, 1000, -1) == RKP_RESULT_BAD_VALUE);
    for (unsigned i = 0; i < 4u; i++) {
        CHECK(trig(1, rates[i], 500, 2000000) == RKP_RESULT_OK);
        run(1);
        clear();
        run(4);
        CHECK(got.trig >= 4u * rates[i] - 1u && got.trig <= 4u * rates[i] + 1u && got.trig_gaps == 0u && got.last_trig.width == 500u);
        const double at = w.edge_time[got.last_trig.frame % 256u] - 2e6, grid = 1e9 / rates[i];
        CHECK(fabs(at - round(at / grid) * grid) < 100.0 && got.trig_stamp_max < 100.0);
    }
    CHECK(trig(0, 30, 1000, 0) == RKP_RESULT_OK);
    clear();
    run(2);
    CHECK(got.trig == 0u && (got.last_health.status & RKP_NAV_STATUS_TRIGGER_ON) == 0u && !w.level[0]);
    CHECK(trig(1, 30, 1000, 0) == RKP_RESULT_OK);
    clear();
    run(1);
    CHECK(got.last_trig.frame < 60u); /* the frame number begins at 0 again */

    /* Text for the receiver only in service mode. */
    static const char ask[] = "lstInternalFile, Identification";
    rkp_gnss_text_t text = {.text_len = sizeof ask - 1u};
    memcpy(text.text, ask, sizeof ask - 1u);
    uint8_t p[RKP_PAYLOAD_MAX];
    const size_t n = (size_t)rkp_gnss_text_encode(&text, p, sizeof p);
    host_send(RKP_ID_GNSS_TEXT, p, n);
    run(0.1);
    CHECK(got.ack_result == RKP_RESULT_NOT_ALLOWED);
    HOST_SEND(SERVICE, service, {.mode = 1, .timeout_s = 5, .key = RK_SERVICE_KEY});
    run(0.1);
    host_send(RKP_ID_GNSS_TEXT, p, n);
    run(0.3);
    CHECK(got.ack_result == RKP_RESULT_OK && strstr(got.log, "identification text") != NULL);
    run(6);
    CHECK((got.last_health.status & RKP_NAV_STATUS_SERVICE_MODE) == 0u);

    /* Time request: t2 is the arrival, t3 the answer, both in board time. */
    const double asked = w.t;
    HOST_SEND(TIME_REQ, time_req, {.t1 = 42});
    run(0.05);
    CHECK(got.time_resp == 1u && got.last_time.t1 == 42u && fabs(since_true(got.last_time.t2, asked)) < 1000.0 && got.last_time.t3 >= got.last_time.t2 &&
          got.last_time.t3 - got.last_time.t2 < 40000000u);

    static const uint8_t ask_for[] = {RKP_ID_TIME_STATUS, RKP_ID_NAV_HEALTH, RKP_ID_INFO};
    for (unsigned i = 0; i < 3u; i++)
        HOST_SEND(GET, get, {.type = ask_for[i]});
    clear();
    run(0.04);
    CHECK(got.status + got.health >= 2u && got.info >= 1u && got.acks == 0u);
    HOST_SEND(GET, get, {.type = RKP_ID_FW_STATUS}); /* no boot loader here */
    run(0.05);
    CHECK(got.acks == 1u && got.ack_result == RKP_RESULT_UNKNOWN);

    /* Settings survive a restart, factory values come back. */
    HOST_SEND(PARAM_SET, param_set, {.param_id = RKP_PARAM_PPS_DELAY, .value_type = RKP_VALUE_TYPE_I32, .value = 5000, .store = 1});
    run(0.1);
    CHECK(got.ack_result == RKP_RESULT_OK && w.nav.time.delay_ns == 5000);
    run(20);
    clear();
    run(5);
    /* The pulse comes 5000 ns after the true second, so it is later than the pulse tells. */
    CHECK(got.imu_stamp_max > 4900.0 && got.imu_stamp_max < 5100.0 && got.imu_stamp_last > 4900.0);
    HOST_SEND(RESET, reset, {.mode = RKP_RESET_MODE_BOOT_LOADER});
    run(0.3);
    CHECK(got.ack_result == RKP_RESULT_NOT_NOW && w.restarted == 0u);
    HOST_SEND(RESET, reset, {.mode = RKP_RESET_MODE_NORMAL});
    run(0.05);
    CHECK(got.ack_result == RKP_RESULT_OK && w.restarted == 0u);
    run(0.2);
    CHECK(w.restarted == RKP_RESET_MODE_NORMAL);
    power_on(3.0, true, RKP_SLOT_NO_LOADER);
    CHECK(w.nav.time.delay_ns == 5000 && w.nav.imu.wanted == 100u); /* storing one value stores all that are in use */
    HOST_SEND(RESET, reset, {.mode = RKP_RESET_MODE_FACTORY_PARAMETERS});
    run(0.3);
    CHECK(w.restarted == RKP_RESET_MODE_FACTORY_PARAMETERS);
    power_on(3.0, true, RKP_SLOT_NO_LOADER);
    CHECK(w.nav.time.delay_ns == 0 && w.nav.imu.wanted == 200u);
}

/* FW_BEGIN to FW_END with an image of 4 KB. */
static void send_image(const uint8_t *image, const rkp_fw_begin_t *b)
{
    uint8_t p[RKP_PAYLOAD_MAX];
    host_send(RKP_ID_FW_BEGIN, p, (size_t)rkp_fw_begin_encode(b, p, sizeof p));
    run(0.1);
    CHECK(got.fw.state == RKP_FW_STATE_RECEIVING);
    for (uint32_t at = 0; at < b->image_size; at += 232u) {
        rkp_fw_data_t d = {.offset = at, .data_len = (uint8_t)(b->image_size - at < 232u ? b->image_size - at : 232u)};
        memcpy(d.data, &image[at], d.data_len);
        host_send(RKP_ID_FW_DATA, p, (size_t)rkp_fw_data_encode(&d, p, sizeof p));
        run(0.01);
        CHECK(got.ack_result == RKP_RESULT_OK);
    }
    HOST_SEND(FW_END, fw_end, {.action = RKP_FW_ACTION_VERIFY_AND_USE});
    run(0.1);
}

static void test_update_over_link(void)
{
    static uint8_t image[4096];
    rkp_fw_begin_t b = {.target = 1, .image_size = sizeof image};
    for (unsigned i = 0; i < sizeof image; i++)
        image[i] = (uint8_t)(i * 7u);
    const uint32_t info[7] = {0x57464b52u, 1, 0, 0, 0, sizeof image, 0x08008000u};
    memcpy(&image[0x200], info, sizeof info);
    sha256_t s;
    sha256_init(&s);
    sha256_add(&s, image, sizeof image);
    sha256_end(&s, b.sha256);

    /* The image on trial must confirm itself before it takes the next one. */
    CHECK(bootlog_begin(&w.boot, 4096, b.sha256, b.signature, false) && bootlog_add(&w.boot, BL_SWAP, 1) && bootlog_add(&w.boot, BL_TRIAL, 1));
    power_on(3.0, true, RKP_SLOT_SLOT_TRIAL);
    clear();
    uint8_t p[RKP_PAYLOAD_MAX];
    run(10);
    host_send(RKP_ID_FW_BEGIN, p, (size_t)rkp_fw_begin_encode(&b, p, sizeof p));
    run(0.1);
    CHECK(got.ack_result == RKP_RESULT_NOT_NOW && w.nav.unconfirmed);
    run(30);
    CHECK(!w.nav.unconfirmed && w.boot.phase == BL_CONFIRMED);

    clear();
    /* The running one has the version 0.0.1, so this one is older. Only service mode lets it in. */
    const uint32_t running[3] = {0x57464b52u, 1, 1};
    memcpy(&fl.data[0x8200], running, sizeof running);
    send_image(image, &b);
    CHECK(got.fw.state == RKP_FW_STATE_FAILED && got.fw.error == RKP_FW_ERROR_OLDER && w.boot.phase == BL_CONFIRMED);
    HOST_SEND(SERVICE, service, {.mode = 1, .timeout_s = 60, .key = RK_SERVICE_KEY});
    run(0.05);
    clear();
    send_image(image, &b);
    CHECK(got.fw.state == RKP_FW_STATE_READY && w.boot.phase == BL_NEW && memcmp(&fl.data[0x40000], image, sizeof image) == 0 && events(RKP_EVENT_UPDATE) == 1u);
    CHECK(got.imu_gaps == 0u);
    HOST_SEND(RESET, reset, {.mode = RKP_RESET_MODE_BOOT_LOADER});
    run(0.3);
    CHECK(w.restarted == RKP_RESET_MODE_BOOT_LOADER && fl.misuse == 0u);

    /* Without the module there is no confirmation, whatever the chips say. */
    CHECK(bootlog_add(&w.boot, BL_TRIAL, 1));
    power_on(3.0, true, RKP_SLOT_SLOT_TRIAL);
    w.host_state_every = 0;
    clear();
    run(200);
    CHECK(w.nav.unconfirmed && SET(17) == 1u);
}

/* The time line moves while an edge is waiting, at every distance from this edge. The order must stay as it is in the registers, or leave
   the 2000 cycles that planning and writing can take. Otherwise the timer misses the edge until it has gone round after 25 s. */
static void test_replan(void)
{
    for (int64_t shift = -1700; shift <= 1700; shift += 425) { /* 10 us, the most that the line slews in a second */
        for (uint64_t before = 0; before < 12000u; before += 7u) {
            tb_line_t l = {.edge = 1000000000u, .second = 100};
            pulse_t p;
            pulse_init(&p, &(pulse_set_t){.on = true, .rate = 30, .width_us = 1000});
            const pulse_order_t o = pulse_next(&p, &l, l.edge + 1000000u);
            const uint64_t now = o.tick - before;
            l.edge += (uint64_t)shift;
            const pulse_order_t n = pulse_replan(&p, &l, now);
            CHECK(n.arm && n.level && ((n.tick == o.tick) || (int64_t)(n.tick - now) > 2000));
            CHECK(n.tick - o.tick < 1701u || o.tick - n.tick < 1701u); /* never pushed to the next place of the grid */
        }
    }
}

/* An interrupt that comes much too late: edges are left out, never doubled or squeezed, and the next one is on the grid again.
   The largest phase moves the last edges behind the end of their second. */
static void test_late(void)
{
    static const int32_t phases[] = {0, 100000000};
    static const uint32_t rates[] = {1, 10, 20, 30};
    for (unsigned r = 0; r < 4u; r++) {
        for (unsigned ph = 0; ph < 2u; ph++) {
            const tb_line_t l = {.edge = 1000000000u, .second = 100, .tai = true, .state = TB_LOCKED};
            const uint32_t period = TB_HZ / rates[r];
            uint64_t last = 0, now = l.edge;
            uint32_t delays = 0, late = 0;
            pulse_t p;
            pulse_init(&p, &(pulse_set_t){.on = true, .rate = (uint8_t)rates[r], .width_us = 1000, .phase_ns = phases[ph]});
            for (unsigned i = 0; i < 600u; i++) {
                const pulse_order_t up = pulse_next(&p, &l, now);
                CHECK(up.arm && up.level && up.tick - now >= PULSE_MARGIN);
                CHECK(last == 0u || up.tick - last > period - period / 10u);
                /* On the grid: a whole number of periods behind the phase, to one tick. */
                const double at = ((double)(int64_t)(up.tick - l.edge) / 0.17 - phases[ph]) * rates[r] / 1e9;
                CHECK(fabs(at - round(at)) * 1e9 / rates[r] < 6.0);
                const pulse_order_t down = pulse_next(&p, &l, up.tick + 300u);
                CHECK(down.arm && !down.level && down.tick - up.tick == 170000u);
                pulse_edge_t e;
                CHECK(pulse_take(&p, &e) && e.tick == up.tick && !pulse_take(&p, &e));
                CHECK(e.in_second_ns < 1000000000u && fabs(((double)(e.second - 100u) + e.in_second_ns / 1e9) * 1.7e8 - (double)(up.tick - l.edge)) < 1.5);
                CHECK(e.skipped == (last != 0u && up.tick - last > period + period / 10u));
                late += e.skipped;
                last = up.tick;
                now = down.tick + 300u;
                if (i % 50u == 49u) { /* one and a half periods */
                    now += period + period / 2u;
                    delays++;
                }
            }
            CHECK(late == delays - 1u && p.late == late); /* the last delay has no edge behind it */
        }
    }
}

/* Small parts that the simulation does not reach. */
static void test_functions(void)
{
    CHECK(sbf_crc((const uint8_t *)"123456789", 9) == 0x31c3u); /* the usual check value of this CRC */
    CHECK(health_tmp102((const uint8_t[2]){0x19, 0x00}) == 2500 && health_tmp102((const uint8_t[2]){0xe7, 0x00}) == -2500 && health_tmp102((const uint8_t[2]){0x00, 0x10}) == 6);
    /* 12 V behind the divider 7.6667 with VDDA 3.3 V: 1.5652 V are 1942 steps. */
    CHECK(abs((int)health_input_mv(1942, 1504, 1655, 7.6667f) - 12003) < 20 && health_input_mv(1942, 0, 1655, 7.6667f) == 0u && health_input_mv(4095, 1, 4095, 7.6667f) == 65535u);
    CHECK(health_chip_temperature(1000, 1500, 1650, 1100, 1500) == 3000 && health_chip_temperature(1000, 0, 1650, 1100, 1500) == HEALTH_UNKNOWN);
    CHECK(health_chip_temperature(4095, 1500, 1650, 1100, 1101) == HEALTH_UNKNOWN);
    CHECK(led_sync(2, 700) && !led_sync(3, 700) && led_sync(3, 1100) && led_sync(1, 260) && !led_sync(1, 200) && led_sync(0, 2010) && !led_sync(0, 100));
    CHECK(led_fault(true, false, 700) && !led_fault(false, true, 700) && led_fault(false, true, 100) && !led_fault(false, false, 0));

    gnss_t *g = &w.nav.gnss;
    g->leap_event_known = false;
    rcv_block_t k;
    /* GPSUtc: a leap second at the end of day 3 of week 5, seen in week 3. */
    const uint64_t at = (uint64_t)SBF_GPS_EPOCH_TAI + (256u * 9u + 3u) * 604800ull;
    rcv_begin(&k, 5894, at * 1000000000u);
    put_u1(&k, 1);
    put_u1(&k, 0);
    put_f4(&k, 0);
    put_f8(&k, 0);
    put_u4(&k, 0);
    put_u1(&k, 3);
    put_u1(&k, 18);
    put_u1(&k, 5);
    put_u1(&k, 3);
    put_u1(&k, 19);
    k.len = 40;
    k.b[37] = k.b[38] = k.b[39] = 0;
    k.b[6] = 40;
    const uint16_t crc = sbf_crc(&k.b[4], 36);
    k.b[2] = (uint8_t)crc;
    k.b[3] = (uint8_t)(crc >> 8);
    gnss_rx(g, k.b, 40, 1);
    const uint64_t leap = at + 2u * 604800u + 3u * 86400u + 18u;
    CHECK(g->leap_event_known && g->leap_at == leap && gnss_leap_pending(g, leap - 100u) == 1 && gnss_leap_pending(g, leap) == 0 && gnss_leap_pending(g, leap - 90000u) == 0);

    /* Rubbish of every kind must not stop the parser. */
    static uint8_t junk[20000];
    for (size_t i = 0; i < sizeof junk; i++)
        junk[i] = i % 7u == 0u ? '$' : i % 7u == 1u ? '@' : (uint8_t)below(256);
    gnss_rx(g, junk, sizeof junk, 1);
    for (unsigned i = 0; i < 10u; i++)
        gnss_rx(g, k.b, 40, 1);
    static uint8_t zero[9000];
    gnss_rx(g, zero, sizeof zero, 1);
    const uint32_t blocks = g->sbf.blocks;
    gnss_rx(g, k.b, 40, 1);
    CHECK(g->sbf.blocks == blocks + 1u);
    /* Blocks that are too short for their number. */
    for (unsigned id = 4000; id < 6000u; id++) {
        rcv_begin(&k, id, at * 1000000000u);
        put_u1(&k, 200);
        put_u1(&k, 200);
        while (k.len < 12u + 4u * below(8))
            put_u1(&k, 255);
        k.len = (k.len + 3u) / 4u * 4u;
        k.b[6] = (uint8_t)k.len;
        const uint16_t x = sbf_crc(&k.b[4], k.len - 4u);
        k.b[2] = (uint8_t)x;
        k.b[3] = (uint8_t)(x >> 8);
        uint8_t *exact = malloc(k.len); /* the address sanitizer sees a read behind the end */
        memcpy(exact, k.b, k.len);
        g->sbf.block(g, (uint16_t)id, exact, k.len);
        free(exact);
    }
}

int main(void)
{
    test_start_and_full_load();
    test_long_block();
    test_known_receiver();
    test_gnss_loss();
    test_wrong_second();
    test_receiver_faults();
    test_pps_noise();
    test_bad_crystal();
    power_on(3.0, true, RKP_SLOT_NO_LOADER);
    run(30);
    test_imu_faults();
    test_supply();
    test_commands();
    test_update_over_link();
    test_functions();
    test_replan();
    test_late();
    CHECK(fl.misuse == 0u && w.driven_without_supply == 0u);
    printf("PASS test_nav, %lu checks\n", checks);
    return 0;
}
