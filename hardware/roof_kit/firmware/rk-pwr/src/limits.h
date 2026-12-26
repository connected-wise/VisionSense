/* SPDX-License-Identifier: Apache-2.0 */
/* What the board asks of the module because of heat and fans: PWR_LIMIT, the reaction to its own thermistors and the orderly stop when
   both fans stand still. Temperatures in 0.01 C, power in 0.1 W, speed in cm/s. Source: mechanical/pod/cooling.md. */
#ifndef LIMITS_H
#define LIMITS_H
#include "fans.h"

#define POWER_NONE 0xffffu
#define POWER_T4000 900u
#define POWER_T5000 1000u       /* 100 W until the four tests in docs/system-design.md, section 13, have passed. The cooling holds 130 W on paper */
#define POWER_NO_FANS 300u      /* both fans stopped */
#define POWER_COLD 900u         /* fans kept off because of cold */
#define SPEED_STANDING 100u     /* below 1 m/s the vehicle stands. Proposed */
#define SPEED_FAST 1389u        /* 50 km/h */
#define FANS_GRACE 30000u       /* from "both stopped" to the start of the shutdown. With 60 s for the module it ends within the 2 minutes of cooling.md */
#define CHIP_RISE 800           /* chip above the air at the board. Estimate: 3 K of the board, 5 K of its own loss */
#define AIR_START 7000          /* air at the board where the limit begins. 45 C ambient gives 68 C (T4000) and 71 C (T5000), RK-CAR holds 72 / 71 C */
#define AIR_SLOPE 130u          /* 0.1 W per K. 40 W more module power give 3 K more air */

typedef struct {
    uint32_t now;
    bool power;
    int32_t t_a, t_b, t_fe, t_chip;
    int32_t t_reduce, t_off;    /* parameters */
    uint32_t one_fan[2];        /* parameters LIMIT_T4000, LIMIT_T5000 */
    bool stopped[2], cold;
    uint8_t module_type;        /* enum rkp_module_type */
    uint16_t speed;             /* 0xffff unknown */
} limits_in_t;

typedef struct {
    uint8_t request, reason;
    uint16_t module_power;
    bool hot, too_hot, sensor_bad, fans_stop;
    /* internal */
    uint32_t step_at, cool_at, no_fans_at, air_at;
    uint32_t hot_limit; /* 0: not active */
    int32_t air; /* filtered */
    bool no_fans, air_valid;
    uint8_t bad_count, too_hot_count;
} limits_t;

void limits_init(limits_t *l, uint32_t now);
void limits_tick(limits_t *l, const limits_in_t *in);
#endif
