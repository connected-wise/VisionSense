/* SPDX-License-Identifier: GPL-2.0-only */
/* Calls that rk_gmsl.ko offers to a camera driver. */
#ifndef RK_GMSL_H
#define RK_GMSL_H

#include <linux/types.h>

struct device;
struct rk_gmsl;

/*
 * Link that the properties rk1,deserializer and rk1,link of a camera name.
 * The camera is unbound before the deserializer goes away. -EPROBE_DEFER while
 * the deserializer has no driver yet.
 */
struct rk_gmsl *rk_gmsl_get(struct device *camera, unsigned int *link);

/*
 * The link of a camera is new, or its stream starts or stops. The camera is
 * reachable at its alias. Do not call rk_gmsl_* from here. NULL removes it.
 */
typedef int (*rk_gmsl_restore_t)(void *priv, bool stream);
void rk_gmsl_set_restore(struct rk_gmsl *g, unsigned int link,
			 rk_gmsl_restore_t fn, void *priv);

int rk_gmsl_wait_up(struct rk_gmsl *g, unsigned int link, unsigned int ms);
int rk_gmsl_set_stream(struct rk_gmsl *g, unsigned int link, bool on);

#endif
