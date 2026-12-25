/* SPDX-License-Identifier: Apache-2.0 */
#include "rk_cobs.h"

size_t rk_cobs_encode(const uint8_t *in, size_t len, uint8_t *out, size_t cap)
{
    size_t code_at = 0, n = 1;
    uint8_t code = 1;

    if (cap < RK_COBS_MAX(len))
        return 0;
    for (size_t i = 0; i < len; i++) {
        if (in[i] != 0u) {
            out[n++] = in[i];
            code++;
        }
        if (in[i] == 0u || code == 0xffu) {
            out[code_at] = code;
            code_at = n++;
            code = 1;
        }
    }
    out[code_at] = code;
    return n;
}

int rk_cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t cap)
{
    size_t i = 0, n = 0;

    while (i < len) {
        const uint8_t code = in[i++];
        if (code == 0u || (size_t)code - 1u > len - i || (size_t)code - 1u > cap - n)
            return -1;
        for (uint8_t k = 1; k < code; k++) {
            const uint8_t b = in[i++];
            if (b == 0u)
                return -1;
            out[n++] = b;
        }
        if (code != 0xffu && i < len) {
            if (n >= cap)
                return -1;
            out[n++] = 0;
        }
    }
    return (int)n;
}
