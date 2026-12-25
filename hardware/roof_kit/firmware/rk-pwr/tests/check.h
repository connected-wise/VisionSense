/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CHECK_H
#define CHECK_H
#include <stdio.h>

static unsigned check_count, check_bad;
#define CHECK(x) \
    do { \
        check_count++; \
        if (!(x)) { \
            check_bad++; \
            printf("%s:%d: %s\n", __FILE__, __LINE__, #x); \
        } \
    } while (0)
static inline int check_result(const char *name)
{
    printf("%s: %u checks, %u failed\n", name, check_count, check_bad);
    return check_bad != 0u;
}
#endif
