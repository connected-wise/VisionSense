/* SPDX-License-Identifier: Apache-2.0 */
/* COBS: removes every zero byte from a block, so that zero can mark the end of a frame. */
#ifndef RK_COBS_H
#define RK_COBS_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define RK_COBS_MAX(n) ((n) + (n) / 254u + 1u)
/* Returns the number of bytes written, 0 if cap is too small. The closing zero is not written. in and out must not overlap. */
size_t rk_cobs_encode(const uint8_t *in, size_t len, uint8_t *out, size_t cap);
/* Returns the number of bytes written, -1 on damaged input or if cap is too small. out may be the same buffer as in. */
int rk_cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t cap);
#ifdef __cplusplus
}
#endif
#endif
