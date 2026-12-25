/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Link logic for one RK-CAM4 board: MAX96724 deserializer, up to four GMSL2
 * cameras with MAX96717F or MAX9295 serializers, supply through a MAX20087.
 *
 * No kernel calls in here. All access goes through struct rk_gmsl_io, so the
 * same file runs in the module and in the test program on a PC.
 */
#ifndef RK_GMSL_CORE_H
#define RK_GMSL_CORE_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/errno.h>
#else
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
#endif

#define RK_GMSL_LINKS		4

enum rk_gmsl_serializer {
	RK_SER_MAX96717F,	/* 3 Gbit/s only */
	RK_SER_MAX9295,
};

enum rk_gmsl_link_state {
	RK_LINK_UNUSED,
	RK_LINK_OFF,		/* supply off, waits for its next try */
	RK_LINK_BOOT,		/* supply on, camera starts */
	RK_LINK_LOCKING,
	RK_LINK_UP,
	RK_LINK_GLITCH,		/* lock lost a moment ago, supply still on */
};

struct rk_gmsl_addr {
	u8 native;
	u8 alias;
};

struct rk_gmsl_link_cfg {
	bool used;
	enum rk_gmsl_serializer serializer;
	u8 rate_gbps;		/* 3 or 6 */
	struct rk_gmsl_addr ser, cam, mem;
	u8 sync_mfp;		/* serializer pin of the camera trigger */
	u8 controller;		/* 1: port A, 2: port B */
	u8 vc;
	u8 data_type;		/* 0x1e: YUV422 8 bit, 0x1f: YUV422 10 bit */
};

struct rk_gmsl_cfg {
	u8 des_addr;
	u16 lane_rate_mbps;
	u8 sync_mfp;		/* deserializer pin with the trigger */
	struct rk_gmsl_link_cfg link[RK_GMSL_LINKS];
};

struct rk_gmsl_io {
	/* 16 bit register, 8 bit value. 0 or a negative errno. */
	int (*read)(void *ctx, u8 addr, u16 reg, u8 *val);
	int (*write)(void *ctx, u8 addr, u16 reg, u8 val);
	int (*power)(void *ctx, unsigned int link, bool on);
	void (*sleep_ms)(void *ctx, unsigned int ms);
	/* Link is up. The camera needs its own registers again. */
	int (*restore)(void *ctx, unsigned int link, bool stream);
	void (*changed)(void *ctx, unsigned int link);
};

struct rk_gmsl_link {
	enum rk_gmsl_link_state state;
	u32 since;		/* ms */
	u32 wait;		/* ms until the next try */
	bool stream;		/* the user wants frames */
	bool was_up;
	/* counters since the module was loaded */
	u32 lock_losses;
	u32 recoveries;
	u32 power_cycles;
	u32 setup_errors;
};

struct rk_gmsl_core {
	struct rk_gmsl_cfg cfg;
	const struct rk_gmsl_io *io;
	void *ctx;
	bool ready;		/* deserializer answers and is set up */
	bool poc_unknown;	/* supply switches not under control yet */
	unsigned int bad_reads;
	u32 board_losses;
	struct rk_gmsl_link link[RK_GMSL_LINKS];
};

/*
 * Times in ms. The maker's figures for camera start and lock are not known.
 * These are assumed and long. Shorten them after measurements.
 */
#define RK_T_POLL		100
#define RK_T_ABSENT		500
#define RK_T_DISCHARGE		300
#define RK_T_BOOT		200
#define RK_T_LOCK		1000
#define RK_T_GLITCH		300
#define RK_T_BACKOFF_MAX	10000

int rk_gmsl_init(struct rk_gmsl_core *c, const struct rk_gmsl_cfg *cfg,
		 const struct rk_gmsl_io *io, void *ctx);
/* One step. Returns the time in ms until the next one is due. */
unsigned int rk_gmsl_poll(struct rk_gmsl_core *c, u32 now);
int rk_gmsl_stream(struct rk_gmsl_core *c, unsigned int link, bool on);
/* CSI output off and all cameras without supply. */
void rk_gmsl_stop(struct rk_gmsl_core *c);
int rk_gmsl_video_lock(struct rk_gmsl_core *c, unsigned int link);
const char *rk_gmsl_state_name(enum rk_gmsl_link_state s);

#endif
