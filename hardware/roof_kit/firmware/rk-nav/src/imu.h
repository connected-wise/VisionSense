/* SPDX-License-Identifier: Apache-2.0 */
/* IMU IIM-42652 on SPI. The data ready edge is captured by the timer. Its interrupt starts one DMA burst of 14 bytes, the end of the burst
   puts the raw sample into a ring, the main loop turns it into units and axes.
   Register addresses, bits, scales and waiting times are facts from the Linux driver drivers/iio/imu/inv_icm42600, which supports this part.
   The code here is written new. The SPI mode is that of its device tree binding. Not from there and marked MEM below: WHO_AM_I. */
#ifndef IMU_H
#define IMU_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define IMU_BURST 15u /* address and 14 bytes of data */
#define IMU_RING 64u  /* 320 ms at 200 Hz. Clearing the event log blocks the main loop for about 200 ms */
#define IMU_WHO_AM_I 0x6fu /* MEM. Another value sets a fault, the sensor is used anyway */

typedef struct {
    void *ctx;
    /* Short transfer with chip select, polled. rx may be tx. False: hardware error. */
    bool (*transfer)(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len);
    /* Starts the burst: IMU_BURST bytes, the first one is reg. False: the last one still runs. Called from the capture interrupt. */
    bool (*burst)(void *ctx, uint8_t reg);
    void (*edges)(void *ctx, bool on); /* capture interrupt of INT1 on or off */
} imu_hw_t;

typedef enum { IMU_OFF, IMU_POWER, IMU_RESET, IMU_SETTLE, IMU_RUN, IMU_FAILED } imu_state_t;

typedef struct {
    uint64_t tick;
    uint32_t sample; /* number of the data ready edge */
    uint8_t raw[14];
} imu_raw_t;

typedef struct {
    uint64_t tick;
    uint32_t sample;
    float gyro[3], accel[3]; /* rad/s and m/s2 in imu_link axes */
    int16_t temperature;     /* 0.01 C */
    bool lost, range_accel, range_gyro, bias;
} imu_sample_t;

typedef struct {
    const imu_hw_t *hw;
    imu_state_t state;
    uint32_t since, last_sample; /* ms */
    uint32_t rate;               /* Hz, in use */
    uint32_t wanted;
    uint8_t who, failures;
    bool who_wrong;
    bool alive; /* a sample came since the last start */
    float gyro_bias[3], accel_bias[3];
    /* interrupt side */
    volatile uint32_t edges;    /* data ready edges since the start */
    volatile uint32_t dropped;  /* edges without a stored sample */
    volatile bool busy;
    uint64_t busy_tick;
    uint32_t busy_sample;
    imu_raw_t ring[IMU_RING];
    volatile uint32_t head;
    uint32_t tail;
    /* main loop */
    uint32_t next_sample;
    uint32_t lost, restarts;
    uint8_t last_raw[14];
    uint32_t same;
    int16_t temperature;
} imu_t;

void imu_init(imu_t *m, const imu_hw_t *hw);
/* Rates 50, 100 and 200 Hz exist in the sensor. Another value takes the next lower one. */
void imu_set_rate(imu_t *m, uint32_t hz);
void imu_power(imu_t *m, bool on, uint32_t now_ms);
void imu_poll(imu_t *m, uint32_t now_ms);
/* Interrupts. missed: edges that the capture hardware counted as overwritten. */
void imu_edge(imu_t *m, uint64_t tick, uint32_t missed);
void imu_burst_done(imu_t *m, const uint8_t *data, bool good); /* data: the 14 bytes behind the address */
/* Main loop: next sample in order. */
bool imu_take(imu_t *m, imu_sample_t *s, uint32_t now_ms);
bool imu_running(const imu_t *m);
#endif
