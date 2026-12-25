/* SPDX-License-Identifier: Apache-2.0 */
/* Text log with levels and a small formatter without memory allocation. The board gives a sink that sends the line as LOG message. */
#ifndef RK_LOG_H
#define RK_LOG_H
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Knows %d %i %u %x %X %c %s %% with l, ll and z, a width, and the flags 0 and -. No floating point: print millivolts and the like as integers.
   Returns the length without the closing zero, never more than cap - 1. */
size_t rk_vformat(char *out, size_t cap, const char *fmt, va_list ap);
size_t rk_format(char *out, size_t cap, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

typedef enum { RK_LOG_DEBUG = 0, RK_LOG_INFO = 1, RK_LOG_WARN = 2, RK_LOG_ERROR = 3, RK_LOG_FATAL = 4 } rk_log_level_t; /* same numbers as enum rkp_level */
typedef bool (*rk_log_sink_t)(void *ctx, rk_log_level_t level, const char *text, size_t len); /* false: no room, the line is lost */

void rk_log_init(rk_log_sink_t sink, void *ctx, rk_log_level_t lowest);
void rk_log(rk_log_level_t level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
/* Lines lost since the last line that went out. The next line that goes out starts with this number. */
uint32_t rk_log_lost(void);
#endif
