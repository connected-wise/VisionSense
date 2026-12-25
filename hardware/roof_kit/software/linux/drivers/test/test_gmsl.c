// SPDX-License-Identifier: GPL-2.0-only
/*
 * Runs rk_gmsl_core.c against a model of RK-CAM4: one deserializer, four
 * cameras with serializers, one supply output per camera, one switched 12 V.
 *
 * The model knows the register behaviour that rk_gmsl_regs.h names, nothing
 * more. It proves the logic, not the register values.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../rk_gmsl_core.h"
#include "../rk_gmsl_regs.h"

#define NATIVE_SER	0x40
#define NATIVE_CAM	0x5d
#define DES		0x27

struct camera {
	bool coax, power;
	int rate;		/* the only rate this camera can do */
	u32 power_at;
	bool blocked;		/* interference: no lock */
	bool hung;		/* no lock until the supply was off */
	u32 lock_at;
	u8 reg[0x800];
	int starts, stops;
	/* video at the receiver */
	bool flowing;
	int gaps;
};

static struct board {
	bool v12;
	u32 now;
	u8 reg[0x2000];
	struct camera cam[4];
	int collisions, transfers, restores;
	int fail_every;		/* fail every n-th transfer */
	int writes_shared;	/* writes to registers that all links share */
	bool count_shared;
} b;

static struct rk_gmsl_core core;
static int errors;

#define CHECK(x, ...)							\
	do {								\
		if (!(x)) {						\
			printf("  FAIL line %d: %s  ", __LINE__, #x);	\
			printf(" " __VA_ARGS__);				\
			printf("\n");					\
			errors++;					\
		}							\
	} while (0)

static void des_defaults(void)
{
	memset(b.reg, 0, sizeof(b.reg));
	b.reg[0x00] = DES << 1;
	b.reg[DES_LINK_EN] = 0x0f;
	b.reg[DES_CC_PORT] = 0xaa;
	b.reg[DES_RATE(0)] = 0x22;	/* strap: 6 Gbit/s */
	b.reg[DES_RATE(2)] = 0x22;
	b.reg[DES_CSI_OUT] = DES_CSI_OUT_EN;
	b.reg[DES_PHY2] = 0xf4;
}

static void cam_defaults(struct camera *c)
{
	memset(c->reg, 0, sizeof(c->reg));
	c->reg[SER_DEV_ADDR] = NATIVE_SER << 1;
	c->reg[SER_VIDEO_EN] = 0x43;
	c->reg[SER_GPIO_A(7)] = 0x81;
	c->reg[SER_GPIO_C(7)] = 0x47;
}

static bool locked(int l)
{
	struct camera *c = &b.cam[l];
	int rate = b.reg[DES_RATE(l)] >> (4 * (l % 2)) & 3;

	return b.v12 && c->coax && c->power && !c->blocked && !c->hung &&
	       rate == (c->rate == 6 ? DES_RATE_6G : DES_RATE_3G) &&
	       (b.reg[DES_LINK_EN] & 1 << l) && b.now >= c->lock_at &&
	       b.now - c->power_at >= 120;
}

static void model_update(void)
{
	int l;

	for (l = 0; l < 4; l++) {
		struct camera *c = &b.cam[l];
		int ctl = b.reg[DES_MAP_PHY(l)] & 3;
		bool f = locked(l) && (c->reg[SER_VIDEO_EN] & 0x40) &&
			 (b.reg[DES_PIPE_EN] & 1 << l) &&
			 (b.reg[DES_CSI_OUT] & DES_CSI_OUT_EN) && ctl &&
			 (b.reg[DES_PHY2] & DES_PHY_ON(ctl)) == DES_PHY_ON(ctl);

		if (c->flowing && !f)
			c->gaps++;
		c->flowing = f;
	}
}

static u8 *target(u8 addr, u16 reg)
{
	u8 *hit = NULL;
	int l;

	if (addr == DES && b.v12)
		return &b.reg[reg % sizeof(b.reg)];
	for (l = 0; l < 4; l++) {
		struct camera *c = &b.cam[l];

		if (!locked(l) ||
		    (b.reg[DES_CC_PORT] >> (2 * l) & 3) != DES_CC_PORT0)
			continue;
		if (c->reg[SER_DEV_ADDR] >> 1 != addr)
			continue;
		if (hit)
			b.collisions++;
		hit = &c->reg[reg % sizeof(c->reg)];
	}
	return hit;
}

static bool faulty(void)
{
	b.transfers++;
	return b.fail_every && b.transfers % b.fail_every == 0;
}

static int m_read(void *ctx, u8 addr, u16 reg, u8 *val)
{
	u8 *p = target(addr, reg);
	int l;

	(void)ctx;
	if (!p || faulty())
		return -EIO;
	*val = *p;
	if (addr == DES)
		for (l = 0; l < 4; l++)
			if (reg == DES_LOCK(l))
				*val = locked(l) ? DES_LOCKED : 0;
	return 0;
}

static int m_write(void *ctx, u8 addr, u16 reg, u8 val)
{
	u8 *p = target(addr, reg);
	int l;

	(void)ctx;
	if (!p || faulty())
		return -EIO;
	if (addr == DES) {
		if (b.count_shared && reg != DES_CC_PORT && reg != DES_ONESHOT)
			b.writes_shared++;
		if (reg == DES_PWR1 && (val & DES_RESET_ALL)) {
			des_defaults();
			model_update();
			return 0;
		}
		if (reg == DES_ONESHOT) {
			for (l = 0; l < 4; l++)
				if (val & 1 << l)
					b.cam[l].lock_at = b.now + 60;
			model_update();
			return 0;
		}
	}
	*p = val;
	model_update();
	return 0;
}

static int m_power(void *ctx, unsigned int l, bool on)
{
	struct camera *c = &b.cam[l];

	(void)ctx;
	if (on && !c->power) {
		cam_defaults(c);
		c->power_at = b.now;
		c->hung = false;
	}
	c->power = on;
	model_update();
	return 0;
}

static void m_sleep(void *ctx, unsigned int ms)
{
	(void)ctx;
	b.now += ms;
}

static int m_restore(void *ctx, unsigned int l, bool stream)
{
	struct camera *c = &b.cam[l];
	const struct rk_gmsl_link_cfg *k = &core.cfg.link[l];

	(void)ctx;
	b.restores++;
	CHECK(locked(l) && (b.reg[DES_CC_PORT] >> (2 * l) & 3) == DES_CC_PORT0);
	CHECK(c->reg[SER_ALIAS_SRC(0)] == k->cam.alias << 1 &&
	      c->reg[SER_ALIAS_DST(0)] == NATIVE_CAM << 1);
	c->starts += stream;
	c->stops += !stream;
	return 0;
}

static const struct rk_gmsl_io io = {
	.read = m_read, .write = m_write, .power = m_power,
	.sleep_ms = m_sleep, .restore = m_restore,
};

static struct rk_gmsl_cfg config(int links)
{
	struct rk_gmsl_cfg cfg = { .des_addr = DES, .lane_rate_mbps = 1200,
				   .sync_mfp = 2 };
	int l;

	for (l = 0; l < links; l++)
		cfg.link[l] = (struct rk_gmsl_link_cfg){
			.used = true, .serializer = RK_SER_MAX96717F,
			.rate_gbps = 3, .ser = { NATIVE_SER, 0x41 + l },
			.cam = { NATIVE_CAM, 0x11 + l }, .mem = { 0x51, 0x61 + l },
			.sync_mfp = 7, .controller = 1 + l / 2, .vc = l % 2,
			.data_type = 0x1e };
	return cfg;
}

static void start(int links, bool v12)
{
	struct rk_gmsl_cfg cfg = config(links);
	int l;

	memset(&b, 0, sizeof(b));
	b.v12 = v12;
	des_defaults();
	for (l = 0; l < 4; l++) {
		b.cam[l].coax = l < links;
		b.cam[l].rate = 3;
		/* The protector starts with all outputs on. */
		b.cam[l].power = true;
		cam_defaults(&b.cam[l]);
	}
	CHECK(!rk_gmsl_init(&core, &cfg, &io, NULL));
}

static void run(u32 ms)
{
	u32 end = b.now + ms;

	while (b.now < end) {
		unsigned int next = rk_gmsl_poll(&core, b.now);

		CHECK(next >= 10 && next <= 1000);
		b.now += next;
		model_update();
	}
}

static int up(void)
{
	int l, n = 0;

	for (l = 0; l < 4; l++)
		n += core.link[l].state == RK_LINK_UP;
	return n;
}

static void t_cold_start(void)
{
	int l;

	start(4, false);
	run(5000);
	CHECK(!core.ready && up() == 0);
	b.v12 = true;		/* RK-PWR has heard READY */
	run(2500);
	CHECK(up() == 4, "%d links up", up());
	CHECK(b.collisions == 0);
	for (l = 0; l < 4; l++) {
		CHECK(b.cam[l].reg[SER_DEV_ADDR] == (0x41 + l) << 1);
		CHECK(b.cam[l].reg[SER_GPIO_A(7)] == 0x84);
		CHECK((b.cam[l].reg[SER_GPIO_C(7)] & 0x1f) == 2);
		CHECK(b.cam[l].reg[SER_DATA_TYPE(2)] == 0x5e);
		CHECK(!b.cam[l].flowing);	/* nobody asked for video */
	}
}

/* Values of the tables in electronics/rk-cam4/DESIGN.md, section 10. */
static void t_registers(void)
{
	static const struct { u16 reg; u8 val; } want[] = {
		{ 0x0006, 0x0f }, { 0x0010, 0x11 }, { 0x0011, 0x11 },
		{ 0x00f0, 0x40 }, { 0x00f1, 0xc8 }, { 0x00f4, 0x1f },
		{ 0x08a0, 0x04 }, { 0x08a3, 0xe4 }, { 0x08a4, 0xe4 },
		{ 0x08a5, 0x00 }, { 0x08a6, 0x00 }, { 0x094a, 0xc0 },
		{ 0x098a, 0xc0 }, { 0x0418, 0x2c }, { 0x041b, 0x2c },
		{ 0x1d00, 0x01 }, { 0x1e00, 0x01 },
		{ 0x090b, 0x07 }, { 0x094b, 0x07 }, { 0x098b, 0x07 },
		{ 0x09cb, 0x07 },
		{ 0x090d, 0x1e }, { 0x090e, 0x1e }, { 0x090f, 0x00 },
		{ 0x0910, 0x00 }, { 0x0911, 0x01 }, { 0x0912, 0x01 },
		{ 0x094d, 0x1e }, { 0x094e, 0x5e }, { 0x094f, 0x00 },
		{ 0x0950, 0x40 }, { 0x0951, 0x01 }, { 0x0952, 0x41 },
		{ 0x098d, 0x1e }, { 0x098e, 0x1e },
		{ 0x09cd, 0x1e }, { 0x09ce, 0x5e }, { 0x09d2, 0x41 },
		{ 0x092d, 0x15 }, { 0x096d, 0x15 }, { 0x09ad, 0x2a },
		{ 0x09ed, 0x2a }, { 0x08ca, 0xa5 },
		{ 0x04a0, 0x08 }, { 0x0306, 0x83 }, { 0x0003, 0xaa },
	};
	unsigned int i;

	start(4, true);
	run(3000);
	for (i = 0; i < sizeof(want) / sizeof(want[0]); i++)
		CHECK(b.reg[want[i].reg] == want[i].val, "%04x is %02x",
		      want[i].reg, b.reg[want[i].reg]);
}

static void t_board_b(void)
{
	start(2, true);
	run(3000);
	CHECK(up() == 2);
	CHECK(b.reg[0x00f4] == 0x13 && b.reg[0x0006] == 0x03);
	CHECK(!rk_gmsl_stream(&core, 0, true));
	CHECK((b.reg[DES_PHY2] & 0xf0) == 0x30);	/* port B stays off */
	CHECK(rk_gmsl_stream(&core, 2, true) == -EINVAL);
}

static void t_stream(void)
{
	int l;

	start(4, true);
	CHECK(rk_gmsl_stream(&core, 0, true) == -ENOLINK);
	run(3000);
	CHECK(!(b.reg[DES_CSI_OUT] & DES_CSI_OUT_EN));
	for (l = 0; l < 4; l++) {
		CHECK(!rk_gmsl_stream(&core, l, true));
		CHECK(b.cam[l].flowing && b.cam[l].starts == 1);
	}
	CHECK(!rk_gmsl_stream(&core, 2, false));
	CHECK(b.cam[3].flowing && b.cam[3].gaps == 0);
	CHECK(!rk_gmsl_stream(&core, 3, false));
	CHECK((b.reg[DES_PHY2] & 0xf0) == 0x30);
	CHECK(b.cam[0].flowing && b.cam[0].gaps == 0);
	CHECK(!rk_gmsl_stream(&core, 0, false));
	CHECK(!rk_gmsl_stream(&core, 1, false));
	CHECK(!(b.reg[DES_CSI_OUT] & DES_CSI_OUT_EN));
	CHECK((b.reg[DES_PHY2] & 0xf0) == 0);
}

static void all_streaming(void)
{
	int l;

	start(4, true);
	run(3000);
	for (l = 0; l < 4; l++)
		CHECK(!rk_gmsl_stream(&core, l, true));
	b.count_shared = true;
}

static void others_untouched(int except)
{
	int l;

	for (l = 0; l < 4; l++)
		if (l != except)
			CHECK(b.cam[l].gaps == 0 && b.cam[l].flowing,
			      "camera %d, %d gaps", l, b.cam[l].gaps);
	CHECK(b.writes_shared == 0, "%d", b.writes_shared);
	CHECK(b.collisions == 0);
}

static void t_lost_camera(void)
{
	int l;

	for (l = 0; l < 4; l++) {
		all_streaming();
		b.cam[l].coax = false;
		model_update();
		run(30000);
		CHECK(core.link[l].state != RK_LINK_UP);
		CHECK(core.link[l].lock_losses == 1);
		/* 0.3 s, then 0.6 to 10 s between the tries */
		CHECK(core.link[l].power_cycles >= 4 &&
		      core.link[l].power_cycles <= 9, "%u",
		      core.link[l].power_cycles);
		others_untouched(l);
		b.cam[l].coax = true;
		run(12000);
		CHECK(core.link[l].state == RK_LINK_UP);
		CHECK(core.link[l].recoveries == 1);
		CHECK(b.cam[l].flowing && b.cam[l].starts == 2);
		others_untouched(l);
	}
}

static void t_two_lost(void)
{
	all_streaming();
	b.cam[1].coax = b.cam[2].coax = false;
	run(2000);
	b.cam[1].coax = b.cam[2].coax = true;
	run(15000);
	CHECK(up() == 4 && b.collisions == 0);
	CHECK(b.cam[0].gaps == 0 && b.cam[3].gaps == 0);
	CHECK(b.cam[1].flowing && b.cam[2].flowing);
}

static void t_glitch(void)
{
	all_streaming();
	b.cam[1].blocked = true;
	model_update();
	run(150);
	b.cam[1].blocked = false;
	run(1000);
	CHECK(core.link[1].state == RK_LINK_UP && b.cam[1].flowing);
	CHECK(core.link[1].power_cycles == 0);
	CHECK(core.link[1].lock_losses == 1);
	others_untouched(1);
}

static void t_hung(void)
{
	all_streaming();
	b.cam[3].hung = true;
	model_update();
	run(3000);
	CHECK(core.link[3].state == RK_LINK_UP && b.cam[3].flowing);
	CHECK(core.link[3].power_cycles == 1);
	others_untouched(3);
}

static void t_one_error(void)
{
	int l;

	for (l = 0; l < 12; l++) {
		all_streaming();
		b.fail_every = b.transfers + 1 + l;
		run(300);
		b.fail_every = 0;
		run(1000);
		CHECK(core.board_losses == 0);
		others_untouched(-1);
	}
}

static void t_12v_lost(void)
{
	int l;

	all_streaming();
	b.v12 = false;
	for (l = 0; l < 4; l++)
		b.cam[l].power_at = b.now;
	model_update();
	run(2000);
	CHECK(!core.ready && core.board_losses == 1);
	b.v12 = true;
	des_defaults();
	for (l = 0; l < 4; l++)
		cam_defaults(&b.cam[l]);
	run(4000);
	for (l = 0; l < 4; l++)
		CHECK(b.cam[l].flowing, "camera %d %s", l,
		      rk_gmsl_state_name(core.link[l].state));
	CHECK(b.collisions == 0);
}

/* 12 V gone for less than one poll step: only the registers tell. */
static void t_12v_short(void)
{
	int l;

	all_streaming();
	des_defaults();
	for (l = 0; l < 4; l++)
		cam_defaults(&b.cam[l]);
	model_update();
	run(4000);
	CHECK(core.board_losses == 1 && up() == 4);
	for (l = 0; l < 4; l++)
		CHECK(b.cam[l].flowing);
}

static void t_wrong_rate(void)
{
	start(4, true);
	b.cam[2].rate = 6;
	run(5000);
	CHECK(up() == 3 && core.link[2].state != RK_LINK_UP);
	CHECK(rk_gmsl_stream(&core, 2, true) == -ENOLINK);
}

static void t_restart(void)
{
	/* The module was loaded again, the cameras kept their aliases. */
	int l;

	all_streaming();
	rk_gmsl_stop(&core);
	CHECK(!(b.reg[DES_CSI_OUT] & DES_CSI_OUT_EN));
	for (l = 0; l < 4; l++) {
		CHECK(!b.cam[l].power);
		b.cam[l].power = true;
	}
	rk_gmsl_init(&core, &core.cfg, &io, NULL);
	run(3000);
	CHECK(up() == 4 && b.collisions == 0);
}

static void t_bus_errors(void)
{
	int n;

	for (n = 11; n < 400; n += 7) {
		int l, flowing = 0;

		start(4, true);
		b.fail_every = n;
		run(20000);
		for (l = 0; l < 4; l++)
			rk_gmsl_stream(&core, l, true);
		run(5000);
		b.fail_every = 0;
		run(15000);
		for (l = 0; l < 4; l++) {
			CHECK(!rk_gmsl_stream(&core, l, true));
			flowing += b.cam[l].flowing;
		}
		CHECK(up() == 4 && flowing == 4, "every %d: %d up, %d flow", n,
		      up(), flowing);
		CHECK(b.collisions == 0);
	}
}

static void t_config(void)
{
	struct rk_gmsl_cfg cfg = config(4);

	cfg.lane_rate_mbps = 1600;
	CHECK(rk_gmsl_init(&core, &cfg, &io, NULL) == -EINVAL);
	cfg = config(4);
	cfg.link[1].rate_gbps = 6;	/* the MAX96717F cannot */
	CHECK(rk_gmsl_init(&core, &cfg, &io, NULL) == -EINVAL);
	cfg = config(4);
	cfg.link[0].controller = 3;
	CHECK(rk_gmsl_init(&core, &cfg, &io, NULL) == -EINVAL);
	cfg = config(0);
	CHECK(rk_gmsl_init(&core, &cfg, &io, NULL) == -EINVAL);
}

int main(void)
{
	static const struct { const char *name; void (*run)(void); } t[] = {
		{ "cold start, 12 V comes late", t_cold_start },
		{ "register values of DESIGN.md", t_registers },
		{ "board B with two cameras", t_board_b },
		{ "start and stop of streams", t_stream },
		{ "one camera lost and back, others run on", t_lost_camera },
		{ "two cameras lost at once", t_two_lost },
		{ "short loss of lock without power cycle", t_glitch },
		{ "camera hangs until its supply is cut", t_hung },
		{ "one failed I2C transfer changes nothing", t_one_error },
		{ "12 V off and on", t_12v_lost },
		{ "12 V drop shorter than one step", t_12v_short },
		{ "camera with the wrong link rate", t_wrong_rate },
		{ "driver loaded again", t_restart },
		{ "I2C errors", t_bus_errors },
		{ "bad configuration is refused", t_config },
	};
	unsigned int i;
	int total = 0;

	for (i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
		errors = 0;
		t[i].run();
		printf("%s  %s\n", errors ? "FAIL" : "pass", t[i].name);
		total += errors;
	}
	return total != 0;
}
