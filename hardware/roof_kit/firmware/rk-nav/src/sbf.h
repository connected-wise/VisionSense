/* SPDX-License-Identifier: Apache-2.0 */
/* Reads the output of the receiver: SBF blocks and the ASCII replies between them. Block numbers, offsets and scales come from the
   mosaic-G5 firmware reference guide, chapter 4. */
#ifndef SBF_H
#define SBF_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SBF_MAX 8192u /* largest block that is taken, MeasEpoch with all satellites stays below it */
#define SBF_LINE 200u

enum {
    SBF_PVT_GEODETIC = 4007, SBF_RECEIVER_STATUS = 4014, SBF_MEAS_EPOCH = 4027, SBF_GAL_UTC = 4031, SBF_QUALITY_IND = 4082, SBF_RF_STATUS = 4092,
    SBF_GPS_UTC = 5894, SBF_POS_COV_GEODETIC = 5906, SBF_VEL_COV_GEODETIC = 5908, SBF_XPPS_OFFSET = 5911, SBF_RECEIVER_TIME = 5914,
    SBF_EXT_EVENT = 5924, SBF_ATT_EULER = 5938, SBF_ATT_COV_EULER = 5939, SBF_AUX_ANT_POSITIONS = 5942
};

typedef struct {
    void *ctx;
    void (*block)(void *ctx, uint16_t number, const uint8_t *data, size_t len); /* CRC is good. data starts with the sync bytes */
    void (*line)(void *ctx, const char *text, size_t len);                     /* ASCII line without its end, or a prompt such as COM1> */
    uint32_t blocks, crc_errors;
    size_t used, need;
    size_t text;
    uint8_t buf[SBF_MAX];
    char ascii[SBF_LINE + 1u];
} sbf_t;

void sbf_init(sbf_t *s, void *ctx, void (*block)(void *, uint16_t, const uint8_t *, size_t), void (*line)(void *, const char *, size_t));
void sbf_push(sbf_t *s, const uint8_t *data, size_t len);
/* Forgets a half read block, for example after a change of the baud rate. */
void sbf_flush(sbf_t *s);
uint16_t sbf_crc(const uint8_t *data, size_t len);

/* Little endian fields. */
static inline uint16_t sbf_u16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static inline uint32_t sbf_u32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
float sbf_f32(const uint8_t *p);  /* NaN if the receiver has no value */
double sbf_f64(const uint8_t *p); /* same */

#define SBF_NO_TOW 0xffffffffu
#define SBF_NO_WEEK 0xffffu
static inline uint32_t sbf_tow(const uint8_t *block) { return sbf_u32(block + 8); }
static inline uint16_t sbf_week(const uint8_t *block) { return sbf_u16(block + 12); }
static inline bool sbf_has_time(const uint8_t *block) { return sbf_tow(block) != SBF_NO_TOW && sbf_week(block) != SBF_NO_WEEK; }

/* GPS week 0 began 315964800 s after 1970 in UTC, and TAI was 19 s ahead of GPS time from the start. */
#define SBF_GPS_EPOCH_TAI 315964819u
#define SBF_WEEK_S 604800u
/* TAI of the time stamp in ns. Only with sbf_has_time. */
static inline uint64_t sbf_tai_ns(const uint8_t *block)
{
    return ((uint64_t)SBF_GPS_EPOCH_TAI + (uint64_t)sbf_week(block) * SBF_WEEK_S) * 1000000000u + (uint64_t)sbf_tow(block) * 1000000u;
}
#endif
