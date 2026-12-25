/* SPDX-License-Identifier: Apache-2.0 */
#include "imu.h"

#include <math.h>
#include <string.h>

enum {
    REG_DEVICE_CONFIG = 0x11, /* bit 0: soft reset */
    REG_DRIVE_CONFIG = 0x13,  /* bits 5:3 I2C slew rate, 2:0 SPI slew rate */
    REG_INT_CONFIG = 0x14,    /* INT1: bit 2 latched, bit 1 push-pull, bit 0 active high */
    REG_TEMP_DATA = 0x1d,     /* then accel x y z, gyro x y z, 16 bit each */
    REG_INT_STATUS = 0x2d,    /* bit 4: reset done, bit 3: data ready */
    REG_INTF_CONFIG0 = 0x4c,  /* bit 4: big endian data, bits 1:0 = 3: I2C off */
    REG_PWR_MGMT0 = 0x4e,     /* bits 3:2 gyro mode, 1:0 accel mode, 3 is low noise */
    REG_GYRO_CONFIG0 = 0x4f,  /* bits 7:5 range, 3:0 rate */
    REG_ACCEL_CONFIG0 = 0x50,
    REG_FILTER = 0x52,        /* bandwidth of accel (7:4) and gyro (3:0), 0 is half of the output rate */
    REG_INT_CONFIG1 = 0x64,   /* bit 4 must be cleared for the INT pins to work */
    REG_INT_SOURCE0 = 0x65,   /* bit 3: data ready to INT1 */
    REG_WHO_AM_I = 0x75,
    REG_BANK_SEL = 0x76
};
#define READ 0x80u

/* 500 deg/s and 8 g: a car stays far below, and one step is far below the noise. */
#define GYRO_RANGE 2u
#define ACCEL_RANGE 1u
#define GYRO_SCALE (0.001065264f / 4.0f) /* rad/s per step, 2000 deg/s range divided by 4 */
#define ACCEL_SCALE (0.004788403f / 2.0f) /* m/s2 per step, 16 g range divided by 2 */
#define NEAR_LIMIT 32700

#define POWER_MS 100u /* after the supply is good */
#define RESET_WAIT_MS 2u
#define SETTLE_MS 100u /* the gyroscope needs 60 ms, the filters some samples more */
#define SILENT_MS 100u
#define RETRY_MS 1000u

/* Row i says which sensor axis is axis i of imu_link (x forward, y left, z up), with its sign. NOT CHECKED: the axis drawing of the
   datasheet was not at hand (DESIGN.md 12.4). Bring-up step 11 has to confirm it by turning the board. */
static const struct {
    uint8_t axis;
    float sign;
} mount[3] = {{0, 1.0f}, {1, 1.0f}, {2, 1.0f}};

static bool write_reg(const imu_t *m, uint8_t reg, uint8_t value)
{
    const uint8_t tx[2] = {reg, value};
    uint8_t rx[2];
    return m->hw->transfer(m->hw->ctx, tx, rx, 2);
}

static bool read_reg(const imu_t *m, uint8_t reg, uint8_t *value)
{
    const uint8_t tx[2] = {reg | READ, 0};
    uint8_t rx[2] = {0, 0};
    if (!m->hw->transfer(m->hw->ctx, tx, rx, 2))
        return false;
    *value = rx[1];
    return true;
}

static uint8_t rate_code(uint32_t hz) { return hz >= 200u ? 7u : hz >= 100u ? 8u : 9u; }

static void enter(imu_t *m, imu_state_t s, uint32_t now)
{
    m->state = s;
    m->since = now;
}

static void failed(imu_t *m, uint32_t now)
{
    m->hw->edges(m->hw->ctx, false);
    if (m->failures < 255u)
        m->failures++;
    enter(m, IMU_FAILED, now);
}

void imu_init(imu_t *m, const imu_hw_t *hw)
{
    memset(m, 0, sizeof *m);
    m->hw = hw;
    m->wanted = 200;
    m->temperature = 0x7fff;
}

void imu_set_rate(imu_t *m, uint32_t hz) { m->wanted = hz >= 200u ? 200u : hz >= 100u ? 100u : 50u; }

void imu_power(imu_t *m, bool on, uint32_t now_ms)
{
    m->hw->edges(m->hw->ctx, false);
    enter(m, on ? IMU_POWER : IMU_OFF, now_ms);
}

static bool configure(imu_t *m)
{
    const uint8_t gyro = (uint8_t)(GYRO_RANGE << 5 | rate_code(m->wanted)), accel = (uint8_t)(ACCEL_RANGE << 5 | rate_code(m->wanted));
    uint8_t v = 0, g = 0, a = 0;
    bool ok = write_reg(m, REG_DRIVE_CONFIG, 0x05) && write_reg(m, REG_INTF_CONFIG0, 0x13) && write_reg(m, REG_INT_CONFIG, 0x03);

    ok = ok && read_reg(m, REG_INT_CONFIG1, &v) && write_reg(m, REG_INT_CONFIG1, (uint8_t)(v & ~0x10u));
    ok = ok && write_reg(m, REG_GYRO_CONFIG0, gyro) && write_reg(m, REG_ACCEL_CONFIG0, accel) && write_reg(m, REG_FILTER, 0x00);
    ok = ok && write_reg(m, REG_INT_SOURCE0, 0x08);
    ok = ok && read_reg(m, REG_GYRO_CONFIG0, &g) && read_reg(m, REG_ACCEL_CONFIG0, &a) && g == gyro && a == accel;
    m->rate = m->wanted;
    return ok && write_reg(m, REG_PWR_MGMT0, 0x0f); /* no register may be written for 200 us after this */
}

void imu_poll(imu_t *m, uint32_t now)
{
    const uint32_t in = now - m->since;
    uint8_t v = 0;

    switch (m->state) {
    case IMU_OFF:
        break;
    case IMU_POWER:
        if (in < POWER_MS)
            break;
        if (write_reg(m, REG_BANK_SEL, 0) && write_reg(m, REG_DEVICE_CONFIG, 0x01))
            enter(m, IMU_RESET, now);
        else
            failed(m, now);
        break;
    case IMU_RESET:
        if (in < RESET_WAIT_MS)
            break;
        if (!read_reg(m, REG_WHO_AM_I, &m->who) || m->who == 0x00u || m->who == 0xffu || !read_reg(m, REG_INT_STATUS, &v) || (v & 0x10u) == 0u) {
            failed(m, now); /* nobody answers, or the reset did not end */
            break;
        }
        m->who_wrong = m->who != IMU_WHO_AM_I;
        if (configure(m))
            enter(m, IMU_SETTLE, now);
        else
            failed(m, now);
        break;
    case IMU_SETTLE:
        if (in < SETTLE_MS)
            break;
        m->busy = false;
        m->last_sample = now;
        m->next_sample = m->edges + 1u;
        m->same = 0;
        m->alive = false;
        enter(m, IMU_RUN, now);
        m->hw->edges(m->hw->ctx, true);
        break;
    case IMU_RUN:
        if (m->tail != __atomic_load_n(&m->head, __ATOMIC_ACQUIRE))
            m->last_sample = now; /* samples wait, the main loop was late and not the sensor */
        if (now - m->last_sample > SILENT_MS || m->same >= m->rate) { /* a living sensor never gives the same noise for a second */
            m->restarts++;
            failed(m, now);
        } else if (m->rate != m->wanted) {
            imu_power(m, true, now);
        }
        break;
    case IMU_FAILED:
        if (in >= RETRY_MS)
            enter(m, IMU_POWER, now);
        break;
    }
}

void imu_edge(imu_t *m, uint64_t tick, uint32_t missed)
{
    m->edges += 1u + missed;
    m->dropped += missed;
    if (m->busy || !m->hw->burst(m->hw->ctx, REG_TEMP_DATA | READ)) {
        m->dropped++;
        return;
    }
    m->busy = true;
    m->busy_tick = tick;
    m->busy_sample = m->edges;
}

void imu_burst_done(imu_t *m, const uint8_t *data, bool good)
{
    const uint32_t h = m->head;

    if (!m->busy)
        return;
    m->busy = false;
    if (!good || h - __atomic_load_n(&m->tail, __ATOMIC_ACQUIRE) >= IMU_RING) {
        m->dropped++;
        return;
    }
    imu_raw_t *r = &m->ring[h % IMU_RING];
    r->tick = m->busy_tick;
    r->sample = m->busy_sample;
    memcpy(r->raw, data, sizeof r->raw);
    __atomic_store_n(&m->head, h + 1u, __ATOMIC_RELEASE);
}

static int16_t be16(const uint8_t *p) { return (int16_t)(uint16_t)(p[0] << 8 | p[1]); }

bool imu_take(imu_t *m, imu_sample_t *s, uint32_t now_ms)
{
    if (m->tail == __atomic_load_n(&m->head, __ATOMIC_ACQUIRE))
        return false;
    const imu_raw_t r = m->ring[m->tail % IMU_RING];
    __atomic_store_n(&m->tail, m->tail + 1u, __ATOMIC_RELEASE);

    m->last_sample = now_ms;
    m->failures = 0;
    m->alive = true;
    m->same = memcmp(r.raw, m->last_raw, sizeof r.raw) == 0 ? m->same + 1u : 0u;
    memcpy(m->last_raw, r.raw, sizeof r.raw);
    memset(s, 0, sizeof *s);
    s->tick = r.tick;
    s->sample = r.sample;
    s->lost = r.sample != m->next_sample;
    m->lost += r.sample - m->next_sample;
    m->next_sample = r.sample + 1u;

    const int16_t t = be16(r.raw);
    s->temperature = m->temperature = (int16_t)lrintf((float)t * (100.0f / 132.48f) + 2500.0f);
    for (unsigned i = 0; i < 3u; i++) {
        const int16_t a = be16(&r.raw[2u + 2u * mount[i].axis]), g = be16(&r.raw[8u + 2u * mount[i].axis]);
        s->range_accel = s->range_accel || a > NEAR_LIMIT || a < -NEAR_LIMIT;
        s->range_gyro = s->range_gyro || g > NEAR_LIMIT || g < -NEAR_LIMIT;
        s->accel[i] = (float)a * mount[i].sign * ACCEL_SCALE - m->accel_bias[i];
        s->gyro[i] = (float)g * mount[i].sign * GYRO_SCALE - m->gyro_bias[i];
        s->bias = s->bias || m->accel_bias[i] != 0.0f || m->gyro_bias[i] != 0.0f;
    }
    return true;
}

bool imu_running(const imu_t *m) { return m->state == IMU_RUN && m->alive; }
