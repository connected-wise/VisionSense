/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_link.h"

#include "rk_cobs.h"
#include "rk_crc32.h"

#define CAN_TAG 0x15u
#define CAN_MATCH_MASK 0x1ff80000u
#define CAN_PART 62u

int rkp_body_encode(const rkp_frame_t *f, uint8_t *out, size_t cap)
{
    const size_t len = f->len;
    const size_t body = RKP_HEADER_SIZE + len;

    if (len > RKP_PAYLOAD_MAX)
        return RKP_ERR_LENGTH;
    if (cap < body + RKP_CRC_SIZE)
        return RKP_ERR_SPACE;
    out[0] = f->type;
    out[1] = (uint8_t)((RKP_VERSION << 4) | (f->flags & 0x0fu));
    rkp_put_u16(&out[2], f->seq);
    rkp_put_u64(&out[4], f->time_ns);
    if (len > 0u)
        memcpy(&out[RKP_HEADER_SIZE], f->payload, len);
    rkp_put_u32(&out[body], rk_crc32(0, out, body));
    return (int)(body + RKP_CRC_SIZE);
}

int rkp_body_decode(rkp_frame_t *f, const uint8_t *in, size_t len)
{
    if (len < RKP_HEADER_SIZE + RKP_CRC_SIZE || len > RKP_RAW_MAX)
        return RKP_ERR_LENGTH;
    const size_t body = len - RKP_CRC_SIZE;
    if (rk_crc32(0, in, body) != rkp_get_u32(&in[body]))
        return RKP_ERR_CRC;
    f->type = in[0];
    f->version = in[1] >> 4;
    f->flags = in[1] & 0x0fu;
    f->seq = rkp_get_u16(&in[2]);
    f->time_ns = rkp_get_u64(&in[4]);
    f->len = (uint8_t)(body - RKP_HEADER_SIZE);
    if (f->len > 0u)
        memcpy(f->payload, &in[RKP_HEADER_SIZE], f->len);
    return f->version == RKP_VERSION ? RKP_OK : RKP_ERR_VERSION;
}

int rkp_frame_encode(const rkp_frame_t *f, uint8_t *out, size_t cap)
{
    uint8_t raw[RKP_RAW_MAX];
    const int len = rkp_body_encode(f, raw, sizeof raw);

    if (len < 0)
        return len;
    const size_t n = rk_cobs_encode(raw, (size_t)len, out, cap);
    if (n == 0u || n >= cap)
        return RKP_ERR_SPACE;
    out[n] = 0;
    return (int)(n + 1u);
}

void rkp_rx_init(rkp_rx_t *rx)
{
    memset(rx, 0, sizeof *rx);
}

int rkp_rx_byte(rkp_rx_t *rx, uint8_t b, rkp_frame_t *f)
{
    if (b != 0u) {
        if (rx->n < RKP_WIRE_MAX - 1u)
            rx->buf[rx->n++] = b;
        else
            rx->skip = true;
        return 0;
    }
    const size_t n = rx->n;
    const bool skip = rx->skip;
    rx->n = 0;
    rx->skip = false;
    if (n == 0u)
        return 0;
    int r = RKP_ERR_LENGTH;
    if (!skip) {
        const int len = rk_cobs_decode(rx->buf, n, rx->buf, sizeof rx->buf);
        r = len < 0 ? RKP_ERR_COBS : rkp_body_decode(f, rx->buf, (size_t)len);
    }
    if (r == RKP_ERR_VERSION) {
        rx->version++;
        return r;
    }
    if (r != RKP_OK) {
        rx->damaged++;
        return r;
    }
    rx->good++;
    if (rx->have_seq) {
        const uint16_t gap = (uint16_t)(f->seq - rx->last_seq - 1u);
        /* A repeated or older number is no loss. */
        if (gap < 0x8000u)
            rx->lost = (uint16_t)(rx->lost + gap);
    }
    rx->have_seq = true;
    rx->last_seq = f->seq;
    return 1;
}

static uint32_t can_match(uint8_t board, bool down)
{
    return (CAN_TAG << 24) | ((uint32_t)(board & 0x0fu) << 20) | (down ? UINT32_C(1) << 19 : 0u);
}

size_t rkp_can_piece(const uint8_t *body, size_t len, uint8_t board, bool down, unsigned index, uint32_t *id, uint8_t data[64])
{
    static const uint8_t sizes[] = {8, 12, 16, 20, 24, 32, 48, 64};
    const size_t start = (size_t)index * CAN_PART;

    if (len < RKP_HEADER_SIZE || len > RKP_RAW_MAX || start >= len)
        return 0;
    const size_t part = len - start < CAN_PART ? len - start : CAN_PART;
    size_t size = part + 2u;
    for (size_t i = 0; size > 8u && i < sizeof sizes; i++) {
        if (sizes[i] >= part + 2u) {
            size = sizes[i];
            break;
        }
    }
    memset(data, 0, 64);
    data[0] = body[2]; /* low byte of seq */
    data[1] = (uint8_t)part;
    memcpy(&data[2], &body[start], part);
    *id = can_match(board, down) | ((uint32_t)body[0] << 8) | (start + part == len ? 0x80u : 0u) | (uint32_t)index;
    return size;
}

void rkp_join_init(rkp_join_t *j, uint8_t board, bool down)
{
    memset(j, 0, sizeof *j);
    j->match = can_match(board, down);
}

int rkp_join(rkp_join_t *j, uint32_t id, const uint8_t *data, size_t size, rkp_frame_t *f)
{
    if ((id & CAN_MATCH_MASK) != j->match)
        return 0;
    if (size < 2u || size > 64u || data[1] > size - 2u || data[1] > CAN_PART) {
        j->damaged++;
        j->next = 0;
        return RKP_ERR_LENGTH;
    }
    const uint8_t index = id & 0x7fu;
    const uint8_t type = (id >> 8) & 0xffu;

    if (index == 0u) {
        if (j->next != 0u)
            j->damaged++; /* the frame before has no end */
        j->n = 0;
        j->next = 0;
        j->type = type;
        j->seq = data[0];
    }
    if (index != j->next || type != j->type || data[0] != j->seq || (size_t)j->n + data[1] > sizeof j->buf) {
        j->damaged++;
        j->next = 0;
        j->type = 0;
        return RKP_ERR_LENGTH;
    }
    memcpy(&j->buf[j->n], &data[2], data[1]);
    j->n = (uint16_t)(j->n + data[1]);
    j->next = (uint8_t)(index + 1u);
    if ((id & 0x80u) == 0u)
        return 0;
    j->next = 0;
    int r = rkp_body_decode(f, j->buf, j->n);
    if (r == RKP_OK && f->type != type)
        r = RKP_ERR_CRC;
    if (r == RKP_OK)
        return 1;
    if (r != RKP_ERR_VERSION)
        j->damaged++;
    return r;
}

bool rkp_repeat_find(const rkp_repeat_t *r, uint8_t type, uint16_t seq, uint32_t now_ms, uint8_t *result)
{
    for (size_t i = 0; i < RKP_REPEAT_SLOTS; i++) {
        if (r->slot[i].used && r->slot[i].type == type && r->slot[i].seq == seq && now_ms - r->slot[i].at < RKP_REPEAT_MS) {
            *result = r->slot[i].result;
            return true;
        }
    }
    return false;
}

void rkp_repeat_store(rkp_repeat_t *r, uint8_t type, uint16_t seq, uint32_t now_ms, uint8_t result)
{
    r->slot[r->next].at = now_ms;
    r->slot[r->next].seq = seq;
    r->slot[r->next].type = type;
    r->slot[r->next].result = result;
    r->slot[r->next].used = true;
    r->next = (uint8_t)((r->next + 1u) % RKP_REPEAT_SLOTS);
}
