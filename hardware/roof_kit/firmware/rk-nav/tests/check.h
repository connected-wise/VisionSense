/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CHECK_H
#define CHECK_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
static unsigned long checks;
#define CHECK(x) \
    do { \
        checks++; \
        if (!(x)) { \
            printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); \
            exit(1); \
        } \
    } while (0)
static uint64_t rng = 0x9e3779b97f4a7c15u;
static inline double uniform(void) /* 0 to 1 */
{
    rng ^= rng << 13;
    rng ^= rng >> 7;
    rng ^= rng << 17;
    return (double)(rng >> 11) / 9007199254740992.0;
}
static inline uint32_t below(uint32_t n) { return (uint32_t)(uniform() * n); }
#endif
