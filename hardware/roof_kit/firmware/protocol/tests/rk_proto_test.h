/* SPDX-License-Identifier: Apache-2.0 */
/* Written by gen_protocol.py from protocol.yaml for the tests. Do not edit. */
#ifndef RK_PROTO_TEST_H
#define RK_PROTO_TEST_H
#include <inttypes.h>
#include <stdio.h>
#include "rk_proto.h"

uint64_t test_random(void);

static inline void show_u8(const char *name, uint8_t v)
{
    uint8_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%02" PRIx64, name, (uint64_t)u);
}
static inline uint8_t make_u8(void)
{
    uint8_t u = (uint8_t)test_random();
    uint8_t v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_i8(const char *name, int8_t v)
{
    uint8_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%02" PRIx64, name, (uint64_t)u);
}
static inline int8_t make_i8(void)
{
    uint8_t u = (uint8_t)test_random();
    int8_t v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_u16(const char *name, uint16_t v)
{
    uint16_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%04" PRIx64, name, (uint64_t)u);
}
static inline uint16_t make_u16(void)
{
    uint16_t u = (uint16_t)test_random();
    uint16_t v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_i16(const char *name, int16_t v)
{
    uint16_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%04" PRIx64, name, (uint64_t)u);
}
static inline int16_t make_i16(void)
{
    uint16_t u = (uint16_t)test_random();
    int16_t v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_u32(const char *name, uint32_t v)
{
    uint32_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%08" PRIx64, name, (uint64_t)u);
}
static inline uint32_t make_u32(void)
{
    uint32_t u = (uint32_t)test_random();
    uint32_t v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_i32(const char *name, int32_t v)
{
    uint32_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%08" PRIx64, name, (uint64_t)u);
}
static inline int32_t make_i32(void)
{
    uint32_t u = (uint32_t)test_random();
    int32_t v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_u64(const char *name, uint64_t v)
{
    uint64_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%016" PRIx64, name, (uint64_t)u);
}
static inline uint64_t make_u64(void)
{
    uint64_t u = (uint64_t)test_random();
    uint64_t v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_i64(const char *name, int64_t v)
{
    uint64_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%016" PRIx64, name, (uint64_t)u);
}
static inline int64_t make_i64(void)
{
    uint64_t u = (uint64_t)test_random();
    int64_t v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_f32(const char *name, float v)
{
    uint32_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%08" PRIx64, name, (uint64_t)u);
}
static inline float make_f32(void)
{
    uint32_t u = (uint32_t)test_random();
    float v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_f64(const char *name, double v)
{
    uint64_t u;
    memcpy(&u, &v, sizeof u);
    printf(" %s=%016" PRIx64, name, (uint64_t)u);
}
static inline double make_f64(void)
{
    uint64_t u = (uint64_t)test_random();
    double v;
    memcpy(&v, &u, sizeof v);
    return v;
}
static inline void show_info(const rkp_info_t *m)
{
    show_u8("board", m->board);
    show_u8("hw_rev", m->hw_rev);
    show_u8("reset_cause", m->reset_cause);
    show_u8("slot", m->slot);
    show_u8("fw_major", m->fw_major);
    show_u8("fw_minor", m->fw_minor);
    show_u16("fw_patch", m->fw_patch);
    show_u32("build_id", m->build_id);
    for (size_t i = 0; i < 12; i++)
        show_u8("uid", m->uid[i]);
    show_u32("uptime_s", m->uptime_s);
    show_u32("schema", m->schema);
}
static inline void make_info(rkp_info_t *m)
{
    memset(m, 0, sizeof *m);
    m->board = make_u8();
    m->hw_rev = make_u8();
    m->reset_cause = make_u8();
    m->slot = make_u8();
    m->fw_major = make_u8();
    m->fw_minor = make_u8();
    m->fw_patch = make_u16();
    m->build_id = make_u32();
    for (size_t i = 0; i < 12; i++)
        m->uid[i] = make_u8();
    m->uptime_s = make_u32();
    m->schema = make_u32();
}
static inline void show_ack(const rkp_ack_t *m)
{
    show_u8("acked_type", m->acked_type);
    show_u8("result", m->result);
    show_u16("acked_seq", m->acked_seq);
}
static inline void make_ack(rkp_ack_t *m)
{
    memset(m, 0, sizeof *m);
    m->acked_type = make_u8();
    m->result = make_u8();
    m->acked_seq = make_u16();
}
static inline void show_log(const rkp_log_t *m)
{
    show_u8("level", m->level);
    for (size_t i = 0; i < m->text_len; i++)
        show_u8("text", m->text[i]);
}
static inline void make_log(rkp_log_t *m)
{
    memset(m, 0, sizeof *m);
    m->level = make_u8();
    m->text_len = (uint16_t)(test_random() % 240u);
    for (size_t i = 0; i < m->text_len; i++)
        m->text[i] = make_u8();
}
static inline void show_time_req(const rkp_time_req_t *m)
{
    show_u64("t1", m->t1);
}
static inline void make_time_req(rkp_time_req_t *m)
{
    memset(m, 0, sizeof *m);
    m->t1 = make_u64();
}
static inline void show_time_resp(const rkp_time_resp_t *m)
{
    show_u64("t1", m->t1);
    show_u64("t2", m->t2);
    show_u64("t3", m->t3);
}
static inline void make_time_resp(rkp_time_resp_t *m)
{
    memset(m, 0, sizeof *m);
    m->t1 = make_u64();
    m->t2 = make_u64();
    m->t3 = make_u64();
}
static inline void show_get(const rkp_get_t *m)
{
    show_u8("type", m->type);
    show_u8("reserved", m->reserved);
    show_u16("param_id", m->param_id);
}
static inline void make_get(rkp_get_t *m)
{
    memset(m, 0, sizeof *m);
    m->type = make_u8();
    m->reserved = make_u8();
    m->param_id = make_u16();
}
static inline void show_param_set(const rkp_param_set_t *m)
{
    show_u16("param_id", m->param_id);
    show_u8("value_type", m->value_type);
    show_u8("store", m->store);
    show_u32("value", m->value);
}
static inline void make_param_set(rkp_param_set_t *m)
{
    memset(m, 0, sizeof *m);
    m->param_id = make_u16();
    m->value_type = make_u8();
    m->store = make_u8();
    m->value = make_u32();
}
static inline void show_param_value(const rkp_param_value_t *m)
{
    show_u16("param_id", m->param_id);
    show_u8("value_type", m->value_type);
    show_u8("stored", m->stored);
    show_u32("value", m->value);
}
static inline void make_param_value(rkp_param_value_t *m)
{
    memset(m, 0, sizeof *m);
    m->param_id = make_u16();
    m->value_type = make_u8();
    m->stored = make_u8();
    m->value = make_u32();
}
static inline void show_fw_begin(const rkp_fw_begin_t *m)
{
    show_u8("target", m->target);
    for (size_t i = 0; i < 3; i++)
        show_u8("reserved", m->reserved[i]);
    show_u32("image_size", m->image_size);
    for (size_t i = 0; i < 32; i++)
        show_u8("sha256", m->sha256[i]);
    for (size_t i = 0; i < 64; i++)
        show_u8("signature", m->signature[i]);
}
static inline void make_fw_begin(rkp_fw_begin_t *m)
{
    memset(m, 0, sizeof *m);
    m->target = make_u8();
    for (size_t i = 0; i < 3; i++)
        m->reserved[i] = make_u8();
    m->image_size = make_u32();
    for (size_t i = 0; i < 32; i++)
        m->sha256[i] = make_u8();
    for (size_t i = 0; i < 64; i++)
        m->signature[i] = make_u8();
}
static inline void show_fw_data(const rkp_fw_data_t *m)
{
    show_u32("offset", m->offset);
    for (size_t i = 0; i < m->data_len; i++)
        show_u8("data", m->data[i]);
}
static inline void make_fw_data(rkp_fw_data_t *m)
{
    memset(m, 0, sizeof *m);
    m->offset = make_u32();
    m->data_len = (uint16_t)(test_random() % 233u);
    for (size_t i = 0; i < m->data_len; i++)
        m->data[i] = make_u8();
}
static inline void show_fw_end(const rkp_fw_end_t *m)
{
    show_u8("action", m->action);
}
static inline void make_fw_end(rkp_fw_end_t *m)
{
    memset(m, 0, sizeof *m);
    m->action = make_u8();
}
static inline void show_reset(const rkp_reset_t *m)
{
    show_u8("mode", m->mode);
}
static inline void make_reset(rkp_reset_t *m)
{
    memset(m, 0, sizeof *m);
    m->mode = make_u8();
}
static inline void show_heartbeat(const rkp_heartbeat_t *m)
{
    show_u32("uptime_ms", m->uptime_ms);
    show_u32("faults", m->faults);
    show_u32("rx_frames", m->rx_frames);
    show_u32("rx_damaged", m->rx_damaged);
    show_u32("tx_dropped", m->tx_dropped);
    show_u16("rx_lost", m->rx_lost);
    show_u16("rx_version", m->rx_version);
    show_u8("cpu_load", m->cpu_load);
    show_u8("reserved", m->reserved);
    show_u16("stack_free", m->stack_free);
}
static inline void make_heartbeat(rkp_heartbeat_t *m)
{
    memset(m, 0, sizeof *m);
    m->uptime_ms = make_u32();
    m->faults = make_u32();
    m->rx_frames = make_u32();
    m->rx_damaged = make_u32();
    m->tx_dropped = make_u32();
    m->rx_lost = make_u16();
    m->rx_version = make_u16();
    m->cpu_load = make_u8();
    m->reserved = make_u8();
    m->stack_free = make_u16();
}
static inline void show_fw_status(const rkp_fw_status_t *m)
{
    show_u8("state", m->state);
    show_u8("error", m->error);
    show_u16("reserved", m->reserved);
    show_u32("next_offset", m->next_offset);
    show_u32("image_size", m->image_size);
}
static inline void make_fw_status(rkp_fw_status_t *m)
{
    memset(m, 0, sizeof *m);
    m->state = make_u8();
    m->error = make_u8();
    m->reserved = make_u16();
    m->next_offset = make_u32();
    m->image_size = make_u32();
}
static inline void show_service(const rkp_service_t *m)
{
    show_u8("mode", m->mode);
    show_u8("reserved", m->reserved);
    show_u16("timeout_s", m->timeout_s);
    show_u32("key", m->key);
}
static inline void make_service(rkp_service_t *m)
{
    memset(m, 0, sizeof *m);
    m->mode = make_u8();
    m->reserved = make_u8();
    m->timeout_s = make_u16();
    m->key = make_u32();
}
static inline void show_imu(const rkp_imu_t *m)
{
    for (size_t i = 0; i < 3; i++)
        show_f32("gyro", m->gyro[i]);
    for (size_t i = 0; i < 3; i++)
        show_f32("accel", m->accel[i]);
    show_i16("temperature", m->temperature);
    show_u16("status", m->status);
    show_u32("sample", m->sample);
}
static inline void make_imu(rkp_imu_t *m)
{
    memset(m, 0, sizeof *m);
    for (size_t i = 0; i < 3; i++)
        m->gyro[i] = make_f32();
    for (size_t i = 0; i < 3; i++)
        m->accel[i] = make_f32();
    m->temperature = make_i16();
    m->status = make_u16();
    m->sample = make_u32();
}
static inline void show_gnss_pvt(const rkp_gnss_pvt_t *m)
{
    show_u8("fix", m->fix);
    show_u8("satellites", m->satellites);
    show_u16("flags", m->flags);
    show_f64("latitude", m->latitude);
    show_f64("longitude", m->longitude);
    show_i32("height", m->height);
    for (size_t i = 0; i < 3; i++)
        show_f32("velocity", m->velocity[i]);
    for (size_t i = 0; i < 6; i++)
        show_f32("position_cov", m->position_cov[i]);
    for (size_t i = 0; i < 6; i++)
        show_f32("velocity_cov", m->velocity_cov[i]);
    show_u16("correction_age", m->correction_age);
    show_u16("latency", m->latency);
}
static inline void make_gnss_pvt(rkp_gnss_pvt_t *m)
{
    memset(m, 0, sizeof *m);
    m->fix = make_u8();
    m->satellites = make_u8();
    m->flags = make_u16();
    m->latitude = make_f64();
    m->longitude = make_f64();
    m->height = make_i32();
    for (size_t i = 0; i < 3; i++)
        m->velocity[i] = make_f32();
    for (size_t i = 0; i < 6; i++)
        m->position_cov[i] = make_f32();
    for (size_t i = 0; i < 6; i++)
        m->velocity_cov[i] = make_f32();
    m->correction_age = make_u16();
    m->latency = make_u16();
}
static inline void show_gnss_heading(const rkp_gnss_heading_t *m)
{
    show_u8("mode", m->mode);
    show_u8("satellites", m->satellites);
    show_u16("flags", m->flags);
    show_f32("heading", m->heading);
    show_f32("pitch", m->pitch);
    show_f32("heading_sd", m->heading_sd);
    show_f32("pitch_sd", m->pitch_sd);
    show_f32("baseline", m->baseline);
}
static inline void make_gnss_heading(rkp_gnss_heading_t *m)
{
    memset(m, 0, sizeof *m);
    m->mode = make_u8();
    m->satellites = make_u8();
    m->flags = make_u16();
    m->heading = make_f32();
    m->pitch = make_f32();
    m->heading_sd = make_f32();
    m->pitch_sd = make_f32();
    m->baseline = make_f32();
}
static inline void show_time_status(const rkp_time_status_t *m)
{
    show_u8("state", m->state);
    show_u8("flags", m->flags);
    show_i8("tai_minus_utc", m->tai_minus_utc);
    show_i8("leap_pending", m->leap_pending);
    show_u32("pps_count", m->pps_count);
    show_f32("pps_error", m->pps_error);
    show_f32("oscillator_offset", m->oscillator_offset);
    show_u32("holdover_s", m->holdover_s);
    show_i32("phase_error", m->phase_error);
}
static inline void make_time_status(rkp_time_status_t *m)
{
    memset(m, 0, sizeof *m);
    m->state = make_u8();
    m->flags = make_u8();
    m->tai_minus_utc = make_i8();
    m->leap_pending = make_i8();
    m->pps_count = make_u32();
    m->pps_error = make_f32();
    m->oscillator_offset = make_f32();
    m->holdover_s = make_u32();
    m->phase_error = make_i32();
}
static inline void show_cam_trig(const rkp_cam_trig_t *m)
{
    show_u32("frame", m->frame);
    show_u64("event_time", m->event_time);
    show_u16("width", m->width);
    show_u16("flags", m->flags);
}
static inline void make_cam_trig(rkp_cam_trig_t *m)
{
    memset(m, 0, sizeof *m);
    m->frame = make_u32();
    m->event_time = make_u64();
    m->width = make_u16();
    m->flags = make_u16();
}
static inline void show_nav_health(const rkp_nav_health_t *m)
{
    show_u16("input", m->input);
    show_i16("board_temperature", m->board_temperature);
    show_i16("imu_temperature", m->imu_temperature);
    show_i16("chip_temperature", m->chip_temperature);
    show_u8("cn0_main", m->cn0_main);
    show_u8("cn0_heading", m->cn0_heading);
    show_u16("rf_flags", m->rf_flags);
    show_u16("status", m->status);
    show_u32("gnss_crc_errors", m->gnss_crc_errors);
    show_u16("pps_rejected", m->pps_rejected);
    show_u16("gnss_resets", m->gnss_resets);
    show_u8("receiver_cpu", m->receiver_cpu);
    show_u8("receiver_error", m->receiver_error);
    show_i16("receiver_temperature", m->receiver_temperature);
}
static inline void make_nav_health(rkp_nav_health_t *m)
{
    memset(m, 0, sizeof *m);
    m->input = make_u16();
    m->board_temperature = make_i16();
    m->imu_temperature = make_i16();
    m->chip_temperature = make_i16();
    m->cn0_main = make_u8();
    m->cn0_heading = make_u8();
    m->rf_flags = make_u16();
    m->status = make_u16();
    m->gnss_crc_errors = make_u32();
    m->pps_rejected = make_u16();
    m->gnss_resets = make_u16();
    m->receiver_cpu = make_u8();
    m->receiver_error = make_u8();
    m->receiver_temperature = make_i16();
}
static inline void show_gnss_raw(const rkp_gnss_raw_t *m)
{
    for (size_t i = 0; i < m->data_len; i++)
        show_u8("data", m->data[i]);
}
static inline void make_gnss_raw(rkp_gnss_raw_t *m)
{
    memset(m, 0, sizeof *m);
    m->data_len = (uint16_t)(test_random() % 241u);
    for (size_t i = 0; i < m->data_len; i++)
        m->data[i] = make_u8();
}
static inline void show_rtcm(const rkp_rtcm_t *m)
{
    for (size_t i = 0; i < m->data_len; i++)
        show_u8("data", m->data[i]);
}
static inline void make_rtcm(rkp_rtcm_t *m)
{
    memset(m, 0, sizeof *m);
    m->data_len = (uint16_t)(test_random() % 241u);
    for (size_t i = 0; i < m->data_len; i++)
        m->data[i] = make_u8();
}
static inline void show_trig_set(const rkp_trig_set_t *m)
{
    show_u8("enable", m->enable);
    show_u8("rate", m->rate);
    show_u16("width", m->width);
    show_i32("phase", m->phase);
}
static inline void make_trig_set(rkp_trig_set_t *m)
{
    memset(m, 0, sizeof *m);
    m->enable = make_u8();
    m->rate = make_u8();
    m->width = make_u16();
    m->phase = make_i32();
}
static inline void show_gnss_text(const rkp_gnss_text_t *m)
{
    for (size_t i = 0; i < m->text_len; i++)
        show_u8("text", m->text[i]);
}
static inline void make_gnss_text(rkp_gnss_text_t *m)
{
    memset(m, 0, sizeof *m);
    m->text_len = (uint16_t)(test_random() % 241u);
    for (size_t i = 0; i < m->text_len; i++)
        m->text[i] = make_u8();
}
static inline void show_pwr_state(const rkp_pwr_state_t *m)
{
    show_u8("state", m->state);
    show_u8("reason", m->reason);
    show_u16("inputs", m->inputs);
    show_u32("faults", m->faults);
    show_u32("faults_latched", m->faults_latched);
    show_u16("timer", m->timer);
    show_u8("step", m->step);
    show_u8("carrier_restarts", m->carrier_restarts);
}
static inline void make_pwr_state(rkp_pwr_state_t *m)
{
    memset(m, 0, sizeof *m);
    m->state = make_u8();
    m->reason = make_u8();
    m->inputs = make_u16();
    m->faults = make_u32();
    m->faults_latched = make_u32();
    m->timer = make_u16();
    m->step = make_u8();
    m->carrier_restarts = make_u8();
}
static inline void show_pwr_rails(const rkp_pwr_rails_t *m)
{
    show_u16("battery", m->battery);
    show_u16("battery_current", m->battery_current);
    show_u16("input", m->input);
    show_u16("bus", m->bus);
    show_u16("phase_a", m->phase_a);
    show_u16("phase_b", m->phase_b);
    show_u16("camera_bus", m->camera_bus);
    show_u16("ignition", m->ignition);
    show_u16("stop_loop", m->stop_loop);
    show_u16("vdda", m->vdda);
    show_f32("energy", m->energy);
}
static inline void make_pwr_rails(rkp_pwr_rails_t *m)
{
    memset(m, 0, sizeof *m);
    m->battery = make_u16();
    m->battery_current = make_u16();
    m->input = make_u16();
    m->bus = make_u16();
    m->phase_a = make_u16();
    m->phase_b = make_u16();
    m->camera_bus = make_u16();
    m->ignition = make_u16();
    m->stop_loop = make_u16();
    m->vdda = make_u16();
    m->energy = make_f32();
}
static inline void show_pwr_channels(const rkp_pwr_channels_t *m)
{
    for (size_t i = 0; i < 13; i++) {
        show_u16("channel.current", m->channel[i].current);
        show_u8("channel.status", m->channel[i].status);
    }
    show_u8("standby_5v", m->standby_5v);
}
static inline void make_pwr_channels(rkp_pwr_channels_t *m)
{
    memset(m, 0, sizeof *m);
    for (size_t i = 0; i < 13; i++) {
        m->channel[i].current = make_u16();
        m->channel[i].status = make_u8();
    }
    m->standby_5v = make_u8();
}
static inline void show_pwr_thermal(const rkp_pwr_thermal_t *m)
{
    show_i16("phase_a", m->phase_a);
    show_i16("phase_b", m->phase_b);
    show_i16("front_end", m->front_end);
    show_i16("chip", m->chip);
    for (size_t i = 0; i < 2; i++)
        show_u16("fan_speed", m->fan_speed[i]);
    for (size_t i = 0; i < 2; i++)
        show_u8("fan_duty", m->fan_duty[i]);
    show_u16("flags", m->flags);
}
static inline void make_pwr_thermal(rkp_pwr_thermal_t *m)
{
    memset(m, 0, sizeof *m);
    m->phase_a = make_i16();
    m->phase_b = make_i16();
    m->front_end = make_i16();
    m->chip = make_i16();
    for (size_t i = 0; i < 2; i++)
        m->fan_speed[i] = make_u16();
    for (size_t i = 0; i < 2; i++)
        m->fan_duty[i] = make_u8();
    m->flags = make_u16();
}
static inline void show_pwr_limit(const rkp_pwr_limit_t *m)
{
    show_u8("request", m->request);
    show_u8("reason", m->reason);
    show_u16("module_power", m->module_power);
}
static inline void make_pwr_limit(rkp_pwr_limit_t *m)
{
    memset(m, 0, sizeof *m);
    m->request = make_u8();
    m->reason = make_u8();
    m->module_power = make_u16();
}
static inline void show_host_state(const rkp_host_state_t *m)
{
    show_u8("state", m->state);
    show_u8("flags", m->flags);
    show_u8("module_type", m->module_type);
    show_u8("fan_request", m->fan_request);
    show_i16("module_temperature", m->module_temperature);
    show_u16("module_power", m->module_power);
    show_u16("vehicle_speed", m->vehicle_speed);
    show_u16("reserved", m->reserved);
}
static inline void make_host_state(rkp_host_state_t *m)
{
    memset(m, 0, sizeof *m);
    m->state = make_u8();
    m->flags = make_u8();
    m->module_type = make_u8();
    m->fan_request = make_u8();
    m->module_temperature = make_i16();
    m->module_power = make_u16();
    m->vehicle_speed = make_u16();
    m->reserved = make_u16();
}
static inline void show_channel_set(const rkp_channel_set_t *m)
{
    show_u8("channel", m->channel);
    show_u8("action", m->action);
}
static inline void make_channel_set(rkp_channel_set_t *m)
{
    memset(m, 0, sizeof *m);
    m->channel = make_u8();
    m->action = make_u8();
}
static inline void show_shutdown(const rkp_shutdown_t *m)
{
    show_u8("action", m->action);
    show_u8("reserved", m->reserved);
    show_u16("timeout", m->timeout);
}
static inline void make_shutdown(rkp_shutdown_t *m)
{
    memset(m, 0, sizeof *m);
    m->action = make_u8();
    m->reserved = make_u8();
    m->timeout = make_u16();
}
static inline void show_fault_clear(const rkp_fault_clear_t *m)
{
    show_u32("mask", m->mask);
}
static inline void make_fault_clear(rkp_fault_clear_t *m)
{
    memset(m, 0, sizeof *m);
    m->mask = make_u32();
}
static inline void show_service_hold(const rkp_service_hold_t *m)
{
    show_u8("action", m->action);
    for (size_t i = 0; i < 3; i++)
        show_u8("reserved", m->reserved[i]);
}
static inline void make_service_hold(rkp_service_hold_t *m)
{
    memset(m, 0, sizeof *m);
    m->action = make_u8();
    for (size_t i = 0; i < 3; i++)
        m->reserved[i] = make_u8();
}
static inline void show_event(const rkp_event_t *m)
{
    show_u32("index", m->index);
    show_u16("start", m->start);
    show_u16("code", m->code);
    show_u8("source", m->source);
    show_u8("severity", m->severity);
    show_u8("flags", m->flags);
    show_u8("reserved", m->reserved);
    show_i32("value", m->value);
    show_u32("uptime_ms", m->uptime_ms);
}
static inline void make_event(rkp_event_t *m)
{
    memset(m, 0, sizeof *m);
    m->index = make_u32();
    m->start = make_u16();
    m->code = make_u16();
    m->source = make_u8();
    m->severity = make_u8();
    m->flags = make_u8();
    m->reserved = make_u8();
    m->value = make_i32();
    m->uptime_ms = make_u32();
}
static inline void show_event_log_req(const rkp_event_log_req_t *m)
{
    show_u32("first", m->first);
    show_u16("count", m->count);
    show_u8("action", m->action);
    show_u8("reserved", m->reserved);
}
static inline void make_event_log_req(rkp_event_log_req_t *m)
{
    memset(m, 0, sizeof *m);
    m->first = make_u32();
    m->count = make_u16();
    m->action = make_u8();
    m->reserved = make_u8();
}
static inline void show_event_log_info(const rkp_event_log_info_t *m)
{
    show_u32("oldest", m->oldest);
    show_u32("next", m->next);
    show_u16("starts", m->starts);
    show_u16("capacity", m->capacity);
}
static inline void make_event_log_info(rkp_event_log_info_t *m)
{
    memset(m, 0, sizeof *m);
    m->oldest = make_u32();
    m->next = make_u32();
    m->starts = make_u16();
    m->capacity = make_u16();
}

/* Decode a payload, print the fields, encode them again into out. Returns the new length or an error. */
static inline int test_decode(uint8_t id, const uint8_t *p, size_t n, uint8_t *out, size_t cap, bool print)
{
    int r;
    switch (id) {
    case RKP_ID_INFO: {
        rkp_info_t m;
        r = rkp_info_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_info(&m);
        return rkp_info_encode(&m, out, cap);
    }
    case RKP_ID_ACK: {
        rkp_ack_t m;
        r = rkp_ack_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_ack(&m);
        return rkp_ack_encode(&m, out, cap);
    }
    case RKP_ID_LOG: {
        rkp_log_t m;
        r = rkp_log_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_log(&m);
        return rkp_log_encode(&m, out, cap);
    }
    case RKP_ID_TIME_REQ: {
        rkp_time_req_t m;
        r = rkp_time_req_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_time_req(&m);
        return rkp_time_req_encode(&m, out, cap);
    }
    case RKP_ID_TIME_RESP: {
        rkp_time_resp_t m;
        r = rkp_time_resp_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_time_resp(&m);
        return rkp_time_resp_encode(&m, out, cap);
    }
    case RKP_ID_GET: {
        rkp_get_t m;
        r = rkp_get_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_get(&m);
        return rkp_get_encode(&m, out, cap);
    }
    case RKP_ID_PARAM_SET: {
        rkp_param_set_t m;
        r = rkp_param_set_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_param_set(&m);
        return rkp_param_set_encode(&m, out, cap);
    }
    case RKP_ID_PARAM_VALUE: {
        rkp_param_value_t m;
        r = rkp_param_value_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_param_value(&m);
        return rkp_param_value_encode(&m, out, cap);
    }
    case RKP_ID_FW_BEGIN: {
        rkp_fw_begin_t m;
        r = rkp_fw_begin_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_fw_begin(&m);
        return rkp_fw_begin_encode(&m, out, cap);
    }
    case RKP_ID_FW_DATA: {
        rkp_fw_data_t m;
        r = rkp_fw_data_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_fw_data(&m);
        return rkp_fw_data_encode(&m, out, cap);
    }
    case RKP_ID_FW_END: {
        rkp_fw_end_t m;
        r = rkp_fw_end_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_fw_end(&m);
        return rkp_fw_end_encode(&m, out, cap);
    }
    case RKP_ID_RESET: {
        rkp_reset_t m;
        r = rkp_reset_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_reset(&m);
        return rkp_reset_encode(&m, out, cap);
    }
    case RKP_ID_HEARTBEAT: {
        rkp_heartbeat_t m;
        r = rkp_heartbeat_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_heartbeat(&m);
        return rkp_heartbeat_encode(&m, out, cap);
    }
    case RKP_ID_FW_STATUS: {
        rkp_fw_status_t m;
        r = rkp_fw_status_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_fw_status(&m);
        return rkp_fw_status_encode(&m, out, cap);
    }
    case RKP_ID_SERVICE: {
        rkp_service_t m;
        r = rkp_service_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_service(&m);
        return rkp_service_encode(&m, out, cap);
    }
    case RKP_ID_IMU: {
        rkp_imu_t m;
        r = rkp_imu_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_imu(&m);
        return rkp_imu_encode(&m, out, cap);
    }
    case RKP_ID_GNSS_PVT: {
        rkp_gnss_pvt_t m;
        r = rkp_gnss_pvt_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_gnss_pvt(&m);
        return rkp_gnss_pvt_encode(&m, out, cap);
    }
    case RKP_ID_GNSS_HEADING: {
        rkp_gnss_heading_t m;
        r = rkp_gnss_heading_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_gnss_heading(&m);
        return rkp_gnss_heading_encode(&m, out, cap);
    }
    case RKP_ID_TIME_STATUS: {
        rkp_time_status_t m;
        r = rkp_time_status_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_time_status(&m);
        return rkp_time_status_encode(&m, out, cap);
    }
    case RKP_ID_CAM_TRIG: {
        rkp_cam_trig_t m;
        r = rkp_cam_trig_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_cam_trig(&m);
        return rkp_cam_trig_encode(&m, out, cap);
    }
    case RKP_ID_NAV_HEALTH: {
        rkp_nav_health_t m;
        r = rkp_nav_health_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_nav_health(&m);
        return rkp_nav_health_encode(&m, out, cap);
    }
    case RKP_ID_GNSS_RAW: {
        rkp_gnss_raw_t m;
        r = rkp_gnss_raw_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_gnss_raw(&m);
        return rkp_gnss_raw_encode(&m, out, cap);
    }
    case RKP_ID_RTCM: {
        rkp_rtcm_t m;
        r = rkp_rtcm_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_rtcm(&m);
        return rkp_rtcm_encode(&m, out, cap);
    }
    case RKP_ID_TRIG_SET: {
        rkp_trig_set_t m;
        r = rkp_trig_set_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_trig_set(&m);
        return rkp_trig_set_encode(&m, out, cap);
    }
    case RKP_ID_GNSS_TEXT: {
        rkp_gnss_text_t m;
        r = rkp_gnss_text_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_gnss_text(&m);
        return rkp_gnss_text_encode(&m, out, cap);
    }
    case RKP_ID_PWR_STATE: {
        rkp_pwr_state_t m;
        r = rkp_pwr_state_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_pwr_state(&m);
        return rkp_pwr_state_encode(&m, out, cap);
    }
    case RKP_ID_PWR_RAILS: {
        rkp_pwr_rails_t m;
        r = rkp_pwr_rails_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_pwr_rails(&m);
        return rkp_pwr_rails_encode(&m, out, cap);
    }
    case RKP_ID_PWR_CHANNELS: {
        rkp_pwr_channels_t m;
        r = rkp_pwr_channels_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_pwr_channels(&m);
        return rkp_pwr_channels_encode(&m, out, cap);
    }
    case RKP_ID_PWR_THERMAL: {
        rkp_pwr_thermal_t m;
        r = rkp_pwr_thermal_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_pwr_thermal(&m);
        return rkp_pwr_thermal_encode(&m, out, cap);
    }
    case RKP_ID_PWR_LIMIT: {
        rkp_pwr_limit_t m;
        r = rkp_pwr_limit_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_pwr_limit(&m);
        return rkp_pwr_limit_encode(&m, out, cap);
    }
    case RKP_ID_HOST_STATE: {
        rkp_host_state_t m;
        r = rkp_host_state_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_host_state(&m);
        return rkp_host_state_encode(&m, out, cap);
    }
    case RKP_ID_CHANNEL_SET: {
        rkp_channel_set_t m;
        r = rkp_channel_set_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_channel_set(&m);
        return rkp_channel_set_encode(&m, out, cap);
    }
    case RKP_ID_SHUTDOWN: {
        rkp_shutdown_t m;
        r = rkp_shutdown_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_shutdown(&m);
        return rkp_shutdown_encode(&m, out, cap);
    }
    case RKP_ID_FAULT_CLEAR: {
        rkp_fault_clear_t m;
        r = rkp_fault_clear_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_fault_clear(&m);
        return rkp_fault_clear_encode(&m, out, cap);
    }
    case RKP_ID_SERVICE_HOLD: {
        rkp_service_hold_t m;
        r = rkp_service_hold_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_service_hold(&m);
        return rkp_service_hold_encode(&m, out, cap);
    }
    case RKP_ID_EVENT: {
        rkp_event_t m;
        r = rkp_event_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_event(&m);
        return rkp_event_encode(&m, out, cap);
    }
    case RKP_ID_EVENT_LOG_REQ: {
        rkp_event_log_req_t m;
        r = rkp_event_log_req_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_event_log_req(&m);
        return rkp_event_log_req_encode(&m, out, cap);
    }
    case RKP_ID_EVENT_LOG_INFO: {
        rkp_event_log_info_t m;
        r = rkp_event_log_info_decode(&m, p, n);
        if (r < 0)
            return r;
        if (print)
            show_event_log_info(&m);
        return rkp_event_log_info_encode(&m, out, cap);
    }
    default:
        (void)r;
        return -100;
    }
}

/* Fill a message with random bits, print it, encode it into out. */
static inline int test_make(uint8_t id, uint8_t *out, size_t cap)
{
    switch (id) {
    case RKP_ID_INFO: {
        rkp_info_t m;
        make_info(&m);
        show_info(&m);
        return rkp_info_encode(&m, out, cap);
    }
    case RKP_ID_ACK: {
        rkp_ack_t m;
        make_ack(&m);
        show_ack(&m);
        return rkp_ack_encode(&m, out, cap);
    }
    case RKP_ID_LOG: {
        rkp_log_t m;
        make_log(&m);
        show_log(&m);
        return rkp_log_encode(&m, out, cap);
    }
    case RKP_ID_TIME_REQ: {
        rkp_time_req_t m;
        make_time_req(&m);
        show_time_req(&m);
        return rkp_time_req_encode(&m, out, cap);
    }
    case RKP_ID_TIME_RESP: {
        rkp_time_resp_t m;
        make_time_resp(&m);
        show_time_resp(&m);
        return rkp_time_resp_encode(&m, out, cap);
    }
    case RKP_ID_GET: {
        rkp_get_t m;
        make_get(&m);
        show_get(&m);
        return rkp_get_encode(&m, out, cap);
    }
    case RKP_ID_PARAM_SET: {
        rkp_param_set_t m;
        make_param_set(&m);
        show_param_set(&m);
        return rkp_param_set_encode(&m, out, cap);
    }
    case RKP_ID_PARAM_VALUE: {
        rkp_param_value_t m;
        make_param_value(&m);
        show_param_value(&m);
        return rkp_param_value_encode(&m, out, cap);
    }
    case RKP_ID_FW_BEGIN: {
        rkp_fw_begin_t m;
        make_fw_begin(&m);
        show_fw_begin(&m);
        return rkp_fw_begin_encode(&m, out, cap);
    }
    case RKP_ID_FW_DATA: {
        rkp_fw_data_t m;
        make_fw_data(&m);
        show_fw_data(&m);
        return rkp_fw_data_encode(&m, out, cap);
    }
    case RKP_ID_FW_END: {
        rkp_fw_end_t m;
        make_fw_end(&m);
        show_fw_end(&m);
        return rkp_fw_end_encode(&m, out, cap);
    }
    case RKP_ID_RESET: {
        rkp_reset_t m;
        make_reset(&m);
        show_reset(&m);
        return rkp_reset_encode(&m, out, cap);
    }
    case RKP_ID_HEARTBEAT: {
        rkp_heartbeat_t m;
        make_heartbeat(&m);
        show_heartbeat(&m);
        return rkp_heartbeat_encode(&m, out, cap);
    }
    case RKP_ID_FW_STATUS: {
        rkp_fw_status_t m;
        make_fw_status(&m);
        show_fw_status(&m);
        return rkp_fw_status_encode(&m, out, cap);
    }
    case RKP_ID_SERVICE: {
        rkp_service_t m;
        make_service(&m);
        show_service(&m);
        return rkp_service_encode(&m, out, cap);
    }
    case RKP_ID_IMU: {
        rkp_imu_t m;
        make_imu(&m);
        show_imu(&m);
        return rkp_imu_encode(&m, out, cap);
    }
    case RKP_ID_GNSS_PVT: {
        rkp_gnss_pvt_t m;
        make_gnss_pvt(&m);
        show_gnss_pvt(&m);
        return rkp_gnss_pvt_encode(&m, out, cap);
    }
    case RKP_ID_GNSS_HEADING: {
        rkp_gnss_heading_t m;
        make_gnss_heading(&m);
        show_gnss_heading(&m);
        return rkp_gnss_heading_encode(&m, out, cap);
    }
    case RKP_ID_TIME_STATUS: {
        rkp_time_status_t m;
        make_time_status(&m);
        show_time_status(&m);
        return rkp_time_status_encode(&m, out, cap);
    }
    case RKP_ID_CAM_TRIG: {
        rkp_cam_trig_t m;
        make_cam_trig(&m);
        show_cam_trig(&m);
        return rkp_cam_trig_encode(&m, out, cap);
    }
    case RKP_ID_NAV_HEALTH: {
        rkp_nav_health_t m;
        make_nav_health(&m);
        show_nav_health(&m);
        return rkp_nav_health_encode(&m, out, cap);
    }
    case RKP_ID_GNSS_RAW: {
        rkp_gnss_raw_t m;
        make_gnss_raw(&m);
        show_gnss_raw(&m);
        return rkp_gnss_raw_encode(&m, out, cap);
    }
    case RKP_ID_RTCM: {
        rkp_rtcm_t m;
        make_rtcm(&m);
        show_rtcm(&m);
        return rkp_rtcm_encode(&m, out, cap);
    }
    case RKP_ID_TRIG_SET: {
        rkp_trig_set_t m;
        make_trig_set(&m);
        show_trig_set(&m);
        return rkp_trig_set_encode(&m, out, cap);
    }
    case RKP_ID_GNSS_TEXT: {
        rkp_gnss_text_t m;
        make_gnss_text(&m);
        show_gnss_text(&m);
        return rkp_gnss_text_encode(&m, out, cap);
    }
    case RKP_ID_PWR_STATE: {
        rkp_pwr_state_t m;
        make_pwr_state(&m);
        show_pwr_state(&m);
        return rkp_pwr_state_encode(&m, out, cap);
    }
    case RKP_ID_PWR_RAILS: {
        rkp_pwr_rails_t m;
        make_pwr_rails(&m);
        show_pwr_rails(&m);
        return rkp_pwr_rails_encode(&m, out, cap);
    }
    case RKP_ID_PWR_CHANNELS: {
        rkp_pwr_channels_t m;
        make_pwr_channels(&m);
        show_pwr_channels(&m);
        return rkp_pwr_channels_encode(&m, out, cap);
    }
    case RKP_ID_PWR_THERMAL: {
        rkp_pwr_thermal_t m;
        make_pwr_thermal(&m);
        show_pwr_thermal(&m);
        return rkp_pwr_thermal_encode(&m, out, cap);
    }
    case RKP_ID_PWR_LIMIT: {
        rkp_pwr_limit_t m;
        make_pwr_limit(&m);
        show_pwr_limit(&m);
        return rkp_pwr_limit_encode(&m, out, cap);
    }
    case RKP_ID_HOST_STATE: {
        rkp_host_state_t m;
        make_host_state(&m);
        show_host_state(&m);
        return rkp_host_state_encode(&m, out, cap);
    }
    case RKP_ID_CHANNEL_SET: {
        rkp_channel_set_t m;
        make_channel_set(&m);
        show_channel_set(&m);
        return rkp_channel_set_encode(&m, out, cap);
    }
    case RKP_ID_SHUTDOWN: {
        rkp_shutdown_t m;
        make_shutdown(&m);
        show_shutdown(&m);
        return rkp_shutdown_encode(&m, out, cap);
    }
    case RKP_ID_FAULT_CLEAR: {
        rkp_fault_clear_t m;
        make_fault_clear(&m);
        show_fault_clear(&m);
        return rkp_fault_clear_encode(&m, out, cap);
    }
    case RKP_ID_SERVICE_HOLD: {
        rkp_service_hold_t m;
        make_service_hold(&m);
        show_service_hold(&m);
        return rkp_service_hold_encode(&m, out, cap);
    }
    case RKP_ID_EVENT: {
        rkp_event_t m;
        make_event(&m);
        show_event(&m);
        return rkp_event_encode(&m, out, cap);
    }
    case RKP_ID_EVENT_LOG_REQ: {
        rkp_event_log_req_t m;
        make_event_log_req(&m);
        show_event_log_req(&m);
        return rkp_event_log_req_encode(&m, out, cap);
    }
    case RKP_ID_EVENT_LOG_INFO: {
        rkp_event_log_info_t m;
        make_event_log_info(&m);
        show_event_log_info(&m);
        return rkp_event_log_info_encode(&m, out, cap);
    }
    default:
        return -100;
    }
}

static const uint8_t test_ids[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 32, 33, 34, 48, 49, 50, 51, 56, 80, 81, 82, 84, 85, 112, 113, 114};
#endif
