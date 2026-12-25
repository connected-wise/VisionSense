/* SPDX-License-Identifier: Apache-2.0 */
/* The C side of the round trip test. test_protocol.py talks to it over stdin and stdout, one line per request:
     F <hex>            bytes of a UART. Prints one line per result of the receiver
     J <board> <down> <id>:<hex> ...   CAN FD frames. Prints one line per result of the joiner
     S <board> <down> <hex>            one UART frame. Prints its CAN FD pieces
     M <type> <seq> <flags>            a random message. Prints fields and frame
   Every answer ends with a line holding one dot. "peer fuzz N" runs N rounds of random input instead. */
#include <stdlib.h>

#include "rk_link.h"
#include "rk_proto_test.h"

static uint64_t rng = UINT64_C(88172645463325252);

uint64_t test_random(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 7;
    rng ^= rng << 17;
    return rng * UINT64_C(2685821657736338717);
}

static void print_hex(const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; i++)
        printf("%02x", p[i]);
}

static size_t parse_hex(const char *s, uint8_t *out, size_t cap)
{
    size_t n = 0;
    unsigned v;
    while (n < cap && sscanf(s, "%2x", &v) == 1) {
        out[n++] = (uint8_t)v;
        s += 2;
        if (s[-1] == '\0' || s[0] == '\0' || s[0] == '\n' || s[0] == ' ')
            break;
    }
    return n;
}

/* Prints what the frame holds, then the frame that the C encoder makes from the decoded fields. */
static void report(int r, const rkp_frame_t *f)
{
    if (r < 0) {
        printf("ERR %d\n", r);
        return;
    }
    rkp_frame_t back = *f;
    printf("OK %u %u %u %" PRIu64 " |", f->type, f->seq, f->flags, f->time_ns);
    const int n = test_decode(f->type, f->payload, f->len, back.payload, sizeof back.payload, true);
    if (n < 0) {
        printf(" payload %d\n", n);
        return;
    }
    back.len = (uint8_t)n;
    uint8_t wire[RKP_WIRE_MAX];
    const int w = rkp_frame_encode(&back, wire, sizeof wire);
    printf(" | ");
    print_hex(wire, w > 0 ? (size_t)w : 0u);
    printf("\n");
}

static int fuzz(unsigned long rounds)
{
    rkp_rx_t rx;
    rkp_join_t join;
    static rkp_frame_t f;
    uint8_t buf[300], out[RKP_PAYLOAD_MAX];
    unsigned long accepted = 0;

    rkp_rx_init(&rx);
    rkp_join_init(&join, 2, false);
    for (unsigned long k = 0; k < rounds; k++) {
        const size_t n = test_random() % sizeof buf;
        for (size_t i = 0; i < n; i++)
            buf[i] = (uint8_t)test_random();
        for (size_t i = 0; i < n; i++)
            accepted += rkp_rx_byte(&rx, buf[i], &f) == 1;
        /* Every decoder with every length, also with too short and too long input. */
        const size_t len = n > RKP_PAYLOAD_MAX ? RKP_PAYLOAD_MAX : n;
        (void)test_decode((uint8_t)test_random(), buf, len, out, sizeof out, false);
        (void)test_decode(test_ids[k % sizeof test_ids], buf, len, out, test_random() % sizeof out, false);
        (void)rkp_body_decode(&f, buf, n);
        const uint32_t id = (UINT32_C(0x15) << 24) | (UINT32_C(2) << 20) | (uint32_t)(test_random() & 0x3ffu);
        accepted += rkp_join(&join, id, buf, n > 64u ? 64u : n, &f) == 1;
    }
    printf("fuzz %lu rounds, %lu frames accepted, %u damaged on the UART, %u on CAN\n", rounds, accepted, (unsigned)rx.damaged, (unsigned)join.damaged);
    return accepted == 0u ? 0 : 1; /* a random CRC-32 match is possible, but not in this fixed sequence */
}

int main(int argc, char **argv)
{
    static char line[1 << 20];
    static uint8_t buf[1 << 19];
    static rkp_frame_t f;
    static rkp_rx_t rx;

    if (argc == 3 && strcmp(argv[1], "fuzz") == 0)
        return fuzz(strtoul(argv[2], NULL, 0));
    printf("%u %u\n", RKP_VERSION, (unsigned)RKP_SCHEMA);
    fflush(stdout);
    while (fgets(line, sizeof line, stdin) != NULL) {
        if (line[0] == 'F') {
            rkp_rx_init(&rx);
            const size_t n = parse_hex(line + 2, buf, sizeof buf);
            for (size_t i = 0; i < n; i++) {
                const int r = rkp_rx_byte(&rx, buf[i], &f);
                if (r != 0)
                    report(r, &f);
            }
            printf("SUM %u %u %u %u\n", (unsigned)rx.good, (unsigned)rx.damaged, (unsigned)rx.version, (unsigned)rx.lost);
        } else if (line[0] == 'J' || line[0] == 'S') {
            char *s = line + 2;
            const uint8_t board = (uint8_t)strtoul(s, &s, 10);
            const bool down = strtoul(s, &s, 10) != 0u;
            uint32_t id;
            uint8_t data[64];
            if (line[0] == 'S') {
                rkp_rx_init(&rx);
                const size_t n = parse_hex(s + 1, buf, sizeof buf);
                for (size_t i = 0; i < n; i++) {
                    if (rkp_rx_byte(&rx, buf[i], &f) != 1)
                        continue;
                    uint8_t body[RKP_RAW_MAX];
                    const int len = rkp_body_encode(&f, body, sizeof body);
                    size_t size;
                    for (unsigned k = 0; (size = rkp_can_piece(body, (size_t)len, board, down, k, &id, data)) != 0u; k++) {
                        printf("%u:", (unsigned)id);
                        print_hex(data, size);
                        printf("\n");
                    }
                }
            } else {
                rkp_join_t join;
                rkp_join_init(&join, board, down);
                while (*s == ' ') {
                    id = (uint32_t)strtoul(s + 1, &s, 10);
                    const size_t n = parse_hex(s + 1, data, sizeof data);
                    s += 1u + 2u * n;
                    const int r = rkp_join(&join, id, data, n, &f);
                    if (r != 0)
                        report(r, &f);
                }
                printf("SUM %u\n", (unsigned)join.damaged);
            }
        } else if (line[0] == 'M') {
            char *s = line + 2;
            f.type = (uint8_t)strtoul(s, &s, 10);
            f.seq = (uint16_t)strtoul(s, &s, 10);
            f.flags = (uint8_t)strtoul(s, &s, 10);
            f.time_ns = test_random();
            printf("%" PRIu64 " |", f.time_ns);
            const int n = test_make(f.type, f.payload, sizeof f.payload);
            f.len = (uint8_t)(n < 0 ? 0 : n);
            uint8_t wire[RKP_WIRE_MAX];
            const int w = rkp_frame_encode(&f, wire, sizeof wire);
            printf(" | ");
            print_hex(wire, w > 0 ? (size_t)w : 0u);
            printf("\n");
        }
        printf(".\n");
        fflush(stdout);
    }
    return 0;
}
