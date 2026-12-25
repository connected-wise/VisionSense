/* SPDX-License-Identifier: Apache-2.0 */
/* Frames of the RK1 protocol: COBS and CRC-32 on a UART, segments on CAN FD, sequence and repeat handling.
   Needs common/src/rk_cobs.c and common/src/rk_crc32.c. No memory allocation, no globals, usable on the board and on the host. */
#ifndef RK_LINK_H
#define RK_LINK_H

#include "rk_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t type;
    uint8_t flags;   /* RKP_FLAG_x */
    uint8_t version; /* set by the decoder */
    uint8_t len;
    uint16_t seq;
    uint64_t time_ns;
    uint8_t payload[RKP_PAYLOAD_MAX];
} rkp_frame_t;

/* Header, payload and CRC without COBS. Encode returns the length, decode returns RKP_OK. After RKP_ERR_VERSION the frame is filled. */
int rkp_body_encode(const rkp_frame_t *f, uint8_t *out, size_t cap);
int rkp_body_decode(rkp_frame_t *f, const uint8_t *in, size_t len);

/* One frame as it goes on the UART, with the closing zero. RKP_WIRE_MAX bytes are always enough. */
int rkp_frame_encode(const rkp_frame_t *f, uint8_t *out, size_t cap);

typedef struct {
    uint8_t buf[RKP_WIRE_MAX];
    uint16_t n;
    bool skip;
    bool have_seq;
    uint16_t last_seq;
    uint32_t good;
    uint32_t damaged; /* COBS, length or CRC */
    uint16_t version; /* good frames of another protocol version */
    uint16_t lost;    /* from gaps in seq */
} rkp_rx_t;

void rkp_rx_init(rkp_rx_t *rx);
/* Returns 1 when f holds a new frame, 0 while there is none, an RKP_ERR_x when a frame was dropped. */
int rkp_rx_byte(rkp_rx_t *rx, uint8_t b, rkp_frame_t *f);

/* CAN FD. Piece number index of a body. Returns the CAN FD data size (also the number of bytes written to data), 0 behind the last piece. */
size_t rkp_can_piece(const uint8_t *body, size_t len, uint8_t board, bool down, unsigned index, uint32_t *id, uint8_t data[64]);

typedef struct {
    uint8_t buf[RKP_RAW_MAX];
    uint16_t n;
    uint8_t next, type, seq;
    uint32_t match;
    uint32_t damaged;
} rkp_join_t;

void rkp_join_init(rkp_join_t *j, uint8_t board, bool down);
/* Same results as rkp_rx_byte. Frames with a foreign identifier give 0. */
int rkp_join(rkp_join_t *j, uint32_t id, const uint8_t *data, size_t size, rkp_frame_t *f);

/* Memory of the last commands. The host repeats a command with the same type and seq when the answer got lost. */
#define RKP_REPEAT_SLOTS 4u
#define RKP_REPEAT_MS 1000u
typedef struct {
    struct {
        uint32_t at;
        uint16_t seq;
        uint8_t type, result;
        bool used;
    } slot[RKP_REPEAT_SLOTS];
    uint8_t next;
} rkp_repeat_t;

/* True if the command was answered less than RKP_REPEAT_MS ago. Then result is the old answer. */
bool rkp_repeat_find(const rkp_repeat_t *r, uint8_t type, uint16_t seq, uint32_t now_ms, uint8_t *result);
void rkp_repeat_store(rkp_repeat_t *r, uint8_t type, uint16_t seq, uint32_t now_ms, uint8_t result);

#ifdef __cplusplus
}
#endif
#endif /* RK_LINK_H */
