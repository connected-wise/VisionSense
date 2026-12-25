/* SPDX-License-Identifier: Apache-2.0 */
/* The two main fans: when they run, how fast, and whether they turn. Temperatures in 0.01 C, INT32_MAX if unknown. */
#ifndef FANS_H
#define FANS_H
#include <stdbool.h>
#include <stdint.h>

#define TEMP_UNKNOWN INT32_MAX
#define FAN_WARM 500           /* fans start above this. spec: heat sink above 5 C */
#define FAN_COLD 0             /* and stop below this */
#define FAN_MIN_DUTY 30u       /* proposed */
#define FAN_SPIN_UP 8000u      /* proposed */
#define FAN_LOST 2000u         /* no speed for this long: stopped. Proposed */
#define FAN_RETRY 300000u      /* cooling.md */
#define FAN_MIN_RPM 600u       /* proposed */

typedef struct {
    uint32_t now;
    bool power;                 /* the bus is up */
    int32_t t_host, t_own;      /* module, warmest own sensor */
    bool host_alive, host_was_alive;
    uint8_t request;            /* percent, 255 automatic */
    uint16_t rpm[2];
    bool trip[2];               /* fault line of the switch */
} fans_in_t;

typedef struct {
    bool on[2], stopped[2];
    uint8_t duty[2]; /* percent */
    bool full, cold, host_temp;
    /* internal */
    uint32_t since[2], good_at[2];
    bool powered[2], warm;
} fans_t;

void fans_init(fans_t *f, uint32_t now);
/* After a restart of the processor with the bus on: the fans that ran keep running. */
void fans_adopt(fans_t *f, unsigned on, uint32_t now);
void fans_tick(fans_t *f, const fans_in_t *in);
#endif
