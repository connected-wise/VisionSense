// SPDX-License-Identifier: GPL-2.0-only
/*
 * Link logic for one RK-CAM4 board. See rk_gmsl_core.h.
 *
 * Rules that shape the code:
 *  - All cameras have the same addresses after power-up. The control channel
 *    is opened for one link only while its serializer gets its alias. Video of
 *    the other links goes on, because their links stay enabled.
 *  - A lost camera is restarted through its own supply output. Registers that
 *    all cameras share are written only when the deserializer itself starts.
 *  - The deserializer has no supply until RK-PWR switches the 12 V on. That can
 *    take a minute and can happen again at any time.
 */
#include "rk_gmsl_core.h"
#include "rk_gmsl_regs.h"

#define TRY(x)			\
	do {			\
		int e_ = (x);	\
				\
		if (e_)		\
			return e_; \
	} while (0)

static int des_write(struct rk_gmsl_core *c, u16 reg, u8 val)
{
	return c->io->write(c->ctx, c->cfg.des_addr, reg, val);
}

static int des_read(struct rk_gmsl_core *c, u16 reg, u8 *val)
{
	return c->io->read(c->ctx, c->cfg.des_addr, reg, val);
}

static int update(struct rk_gmsl_core *c, u8 addr, u16 reg, u8 mask, u8 val)
{
	u8 old, new;

	TRY(c->io->read(c->ctx, addr, reg, &old));
	new = (old & ~mask) | (val & mask);
	return new == old ? 0 : c->io->write(c->ctx, addr, reg, new);
}

static int des_update(struct rk_gmsl_core *c, u16 reg, u8 mask, u8 val)
{
	return update(c, c->cfg.des_addr, reg, mask, val);
}

static u8 used_links(const struct rk_gmsl_core *c)
{
	unsigned int l;
	u8 m = 0;

	for (l = 0; l < RK_GMSL_LINKS; l++)
		m |= c->cfg.link[l].used << l;
	return m;
}

static u8 pipe_en(const struct rk_gmsl_core *c)
{
	return DES_PIPE_ANY_STREAM | used_links(c);
}

/* Cut every link in mask off from the I2C bus. */
static int cut_control(struct rk_gmsl_core *c, u8 mask)
{
	unsigned int l;
	u8 v = 0;

	for (l = 0; l < RK_GMSL_LINKS; l++)
		v |= (mask & (1 << l) ? DES_CC_NONE : DES_CC_PORT0) << (2 * l);
	return des_write(c, DES_CC_PORT, v);
}

static void set_state(struct rk_gmsl_core *c, unsigned int l,
		      enum rk_gmsl_link_state s, u32 now)
{
	struct rk_gmsl_link *k = &c->link[l];

	if (k->state != s) {
		k->state = s;
		if (c->io->changed)
			c->io->changed(c->ctx, l);
	}
	k->since = now;
}

static int setup_mapping(struct rk_gmsl_core *c, unsigned int l)
{
	const struct rk_gmsl_link_cfg *k = &c->cfg.link[l];
	const u8 dt[3] = { k->data_type, CSI_DT_FS, CSI_DT_FE };
	unsigned int i;

	/* Pixel mode: tunnel off and no automatic change to it. */
	TRY(des_update(c, DES_TUNNEL(l), 0x01, 0));
	TRY(des_update(c, DES_TUNNEL_AUTO(l), 0x40, 0x40));
	for (i = 0; i < 3; i++) {
		TRY(des_write(c, DES_MAP_SRC(l, i), dt[i]));
		TRY(des_write(c, DES_MAP_DST(l, i), k->vc << 6 | dt[i]));
	}
	TRY(des_write(c, DES_MAP_PHY(l), k->controller * 0x15));
	TRY(des_update(c, DES_CTRL_SEL, 3 << (2 * l), k->controller << (2 * l)));
	return des_write(c, DES_MAP_EN(l), 0x07);
}

static int setup_port(struct rk_gmsl_core *c, unsigned int x)
{
	u8 rate = c->cfg.lane_rate_mbps / 100;

	TRY(des_update(c, DES_LANES(x), 0xc0 | DES_CPHY, 0xc0));
	TRY(des_write(c, DES_LANE_MAP(x), 0xe4));
	TRY(des_write(c, DES_LANE_POL(x), 0x00));
	/* Deskew is for more than 1.5 Gbit/s. */
	TRY(des_write(c, DES_DESKEW_INIT(x), 0));
	TRY(des_write(c, DES_DESKEW_PER(x), 0));
	TRY(des_update(c, DES_DPLL_RUN(x), 0x01, 0x00));
	TRY(des_update(c, DES_DPLL(x), 0x3f, DES_DPLL_EN | rate));
	return des_update(c, DES_DPLL_RUN(x), 0x01, 0x01);
}

static int setup_sync(struct rk_gmsl_core *c)
{
	/* The transmit ID of a pin is its number, as in the source table. */
	u8 other = 0x20 | c->cfg.sync_mfp;

	TRY(des_write(c, DES_FSYNC_MODE, DES_FSYNC_EXTERNAL));
	TRY(des_write(c, DES_FSYNC_LINKS, 0x9f));
	TRY(des_write(c, DES_MFP2_A, 0x83));
	TRY(des_write(c, DES_MFP2_B, other));
	TRY(des_write(c, DES_MFP2_C, other));
	return des_write(c, DES_MFP2_D, other);
}

static int setup_board(struct rk_gmsl_core *c)
{
	unsigned int l, x, tries;
	u8 v = 0;

	TRY(des_update(c, DES_PWR1, DES_RESET_ALL, DES_RESET_ALL));
	for (tries = 0; tries < 10; tries++) {
		c->io->sleep_ms(c->ctx, 10);
		if (!des_read(c, DES_REG0, &v) && v)
			break;
	}
	if (!v)
		return -ETIMEDOUT;

	TRY(des_update(c, DES_CSI_OUT, DES_CSI_OUT_EN, 0));
	TRY(des_update(c, DES_PHY2, 0xf0, 0));
	TRY(cut_control(c, 0xf));
	for (l = 0; l < RK_GMSL_LINKS; l++) {
		const struct rk_gmsl_link_cfg *k = &c->cfg.link[l];
		unsigned int shift = 4 * (l % 2);

		if (k->used)
			TRY(des_update(c, DES_RATE(l), 0x3 << shift,
				       (k->rate_gbps == 6 ? DES_RATE_6G :
					DES_RATE_3G) << shift));
		TRY(des_update(c, DES_PIPE_SEL(l), 0xf << shift,
			       (l << 2) << shift));
	}
	TRY(des_update(c, DES_LINK_EN, 0x0f, used_links(c)));
	TRY(des_update(c, DES_PHY0, 0x1f, DES_PHY_2X4));
	for (x = 1; x <= 2; x++)
		TRY(setup_port(c, x));
	for (l = 0; l < RK_GMSL_LINKS; l++)
		if (c->cfg.link[l].used)
			TRY(setup_mapping(c, l));
	TRY(setup_sync(c));
	/* Last, because rk_gmsl_poll() takes it as the mark of a set up chip. */
	return des_write(c, DES_PIPE_EN, pipe_en(c));
}

static int setup_serializer(struct rk_gmsl_core *c, unsigned int l)
{
	const struct rk_gmsl_link_cfg *k = &c->cfg.link[l];
	u8 a = k->ser.alias, v;

	/* After a short loss the serializer may still have its alias. */
	if (!c->io->read(c->ctx, k->ser.native, SER_DEV_ADDR, &v))
		TRY(c->io->write(c->ctx, k->ser.native, SER_DEV_ADDR, a << 1));
	TRY(c->io->read(c->ctx, a, SER_DEV_ADDR, &v));
	if (v >> 1 != a)
		return -ENODEV;

	TRY(update(c, a, SER_VIDEO_EN, 0x10 << SER_PIPE, 0));
	TRY(c->io->write(c->ctx, a, SER_ALIAS_SRC(0), k->cam.alias << 1));
	TRY(c->io->write(c->ctx, a, SER_ALIAS_DST(0), k->cam.native << 1));
	TRY(c->io->write(c->ctx, a, SER_ALIAS_SRC(1), k->mem.alias << 1));
	TRY(c->io->write(c->ctx, a, SER_ALIAS_DST(1), k->mem.native << 1));

	if (k->serializer == RK_SER_MAX96717F)
		TRY(update(c, a, SER_TUNNEL, 0x80, 0));
	TRY(update(c, a, SER_FRONT0, 1 << SER_PIPE | 0x10 << SER_PORT, 0xff));
	TRY(update(c, a, SER_START_PIPE, 0x11 << SER_PIPE,
		   1 << (SER_PIPE + 4 * SER_PORT)));
	TRY(c->io->write(c->ctx, a, SER_DATA_TYPE(SER_PIPE),
			 0x40 | k->data_type));

	/* Trigger: receive the pin of the deserializer and drive our pin. */
	TRY(update(c, a, SER_GPIO_C(k->sync_mfp), 0x1f, c->cfg.sync_mfp));
	return update(c, a, SER_GPIO_A(k->sync_mfp),
		      SER_GPIO_RX_EN | SER_GPIO_TX_EN | SER_GPIO_OUT_DIS,
		      SER_GPIO_RX_EN);
}

static u8 wanted_phys(const struct rk_gmsl_core *c)
{
	unsigned int l;
	u8 m = 0;

	for (l = 0; l < RK_GMSL_LINKS; l++)
		if (c->link[l].stream)
			m |= DES_PHY_ON(c->cfg.link[l].controller);
	return m;
}

/*
 * A port is only on while one of its cameras is wanted. So the receiver sees
 * the start of the clock lane also when the other port runs already.
 */
static int apply_output(struct rk_gmsl_core *c)
{
	u8 phys = wanted_phys(c);

	TRY(des_update(c, DES_PHY2, 0xf0, phys));
	return des_update(c, DES_CSI_OUT, DES_CSI_OUT_EN,
			  phys ? DES_CSI_OUT_EN : 0);
}

static int apply_stream(struct rk_gmsl_core *c, unsigned int l)
{
	bool on = c->link[l].stream;

	if (c->io->restore)
		TRY(c->io->restore(c->ctx, l, on));
	return update(c, c->cfg.link[l].ser.alias, SER_VIDEO_EN,
		      0x10 << SER_PIPE, on ? 0xff : 0);
}

static void power_off(struct rk_gmsl_core *c, unsigned int l, u32 wait, u32 now)
{
	/* A failed switch-off shows up as a link that does not come back. */
	c->io->power(c->ctx, l, false);
	c->link[l].wait = wait;
	set_state(c, l, RK_LINK_OFF, now);
}

static void retry_link(struct rk_gmsl_core *c, unsigned int l, u32 now)
{
	struct rk_gmsl_link *k = &c->link[l];
	u32 wait = k->wait < RK_T_DISCHARGE ? RK_T_DISCHARGE : 2 * k->wait;

	k->power_cycles++;
	power_off(c, l, wait > RK_T_BACKOFF_MAX ? RK_T_BACKOFF_MAX : wait, now);
}

static bool link_locked(struct rk_gmsl_core *c, unsigned int l, bool *error)
{
	u8 v = 0;

	*error = des_read(c, DES_LOCK(l), &v) != 0;
	return !*error && (v & DES_LOCKED);
}

static int bring_up(struct rk_gmsl_core *c, unsigned int l)
{
	int err;

	err = cut_control(c, 0xf & ~(1 << l));
	if (!err)
		err = setup_serializer(c, l);
	if (!err)
		err = apply_stream(c, l);
	/* The others wait for their control channel, so open it in any case. */
	if (cut_control(c, 0) && !err)
		err = -EIO;
	return err;
}

static void finish(struct rk_gmsl_core *c, unsigned int l, u32 now)
{
	struct rk_gmsl_link *k = &c->link[l];
	int err = bring_up(c, l);

	if (err) {
		k->setup_errors++;
		retry_link(c, l, now);
		return;
	}
	k->recoveries += k->was_up;
	k->was_up = true;
	k->wait = 0;
	set_state(c, l, RK_LINK_UP, now);
}

/* Returns true if this step switched a supply on. */
static bool step_link(struct rk_gmsl_core *c, unsigned int l, bool may_power,
		      u32 now)
{
	struct rk_gmsl_link *k = &c->link[l];
	u32 age = now - k->since;
	bool error;

	switch (k->state) {
	case RK_LINK_UNUSED:
		break;
	case RK_LINK_OFF:
		if (!may_power || age < k->wait)
			break;
		if (c->io->power(c->ctx, l, true)) {
			retry_link(c, l, now);
			break;
		}
		set_state(c, l, RK_LINK_BOOT, now);
		return true;
	case RK_LINK_BOOT:
		if (age < RK_T_BOOT)
			break;
		/* Bits clear themselves, so no read before the write. */
		if (!des_write(c, DES_ONESHOT, 1 << l))
			set_state(c, l, RK_LINK_LOCKING, now);
		break;
	case RK_LINK_LOCKING:
		if (link_locked(c, l, &error))
			finish(c, l, now);
		else if (!error && age >= RK_T_LOCK)
			retry_link(c, l, now);
		break;
	case RK_LINK_UP:
		if (link_locked(c, l, &error) || error)
			break;
		k->lock_losses++;
		set_state(c, l, RK_LINK_GLITCH, now);
		break;
	case RK_LINK_GLITCH:
		if (link_locked(c, l, &error))
			finish(c, l, now);
		else if (!error && age >= RK_T_GLITCH)
			retry_link(c, l, now);
		break;
	}
	return false;
}

static void lose_board(struct rk_gmsl_core *c, u32 now)
{
	unsigned int l;

	if (c->ready)
		c->board_losses++;
	c->ready = false;
	c->bad_reads = 0;
	for (l = 0; l < RK_GMSL_LINKS; l++)
		if (c->cfg.link[l].used)
			power_off(c, l, RK_T_DISCHARGE, now);
}

int rk_gmsl_init(struct rk_gmsl_core *c, const struct rk_gmsl_cfg *cfg,
		 const struct rk_gmsl_io *io, void *ctx)
{
	unsigned int l;

	*c = (struct rk_gmsl_core){ .cfg = *cfg, .io = io, .ctx = ctx,
				    .poc_unknown = true };
	/* Above 1.5 Gbit/s per lane the capture side is reported to fail. */
	if (cfg->lane_rate_mbps < 100 || cfg->lane_rate_mbps > 1500 ||
	    cfg->lane_rate_mbps % 100 || cfg->sync_mfp != 2)
		return -EINVAL;
	for (l = 0; l < RK_GMSL_LINKS; l++) {
		const struct rk_gmsl_link_cfg *k = &cfg->link[l];

		if (!k->used)
			continue;
		if (k->rate_gbps != 3 &&
		    (k->rate_gbps != 6 || k->serializer == RK_SER_MAX96717F))
			return -EINVAL;
		if (k->controller < 1 || k->controller > 2 || k->vc > 3 ||
		    k->sync_mfp > 10 ||
		    (k->data_type != 0x1e && k->data_type != 0x1f))
			return -EINVAL;
		c->link[l].state = RK_LINK_OFF;
	}
	return used_links(c) ? 0 : -EINVAL;
}

unsigned int rk_gmsl_poll(struct rk_gmsl_core *c, u32 now)
{
	unsigned int l;
	bool powered = false;
	u8 v = 0;
	int err;

	if (c->poc_unknown) {
		lose_board(c, now);
		c->poc_unknown = false;
	}
	if (!c->ready) {
		if (des_read(c, DES_REG0, &v) || !v || setup_board(c))
			return RK_T_ABSENT;
		c->ready = true;
		if (apply_output(c)) {
			c->ready = false;
			return RK_T_ABSENT;
		}
	}

	/* A chip that lost its supply has its reset value here. */
	err = des_read(c, DES_PIPE_EN, &v);
	if (err || v != pipe_en(c)) {
		if (!err || ++c->bad_reads >= 3)
			lose_board(c, now);
		return RK_T_POLL;
	}
	c->bad_reads = 0;

	for (l = 0; l < RK_GMSL_LINKS; l++)
		powered |= step_link(c, l, !powered, now);
	return RK_T_POLL;
}

int rk_gmsl_stream(struct rk_gmsl_core *c, unsigned int l, bool on)
{
	struct rk_gmsl_link *k;
	int err = 0;

	if (l >= RK_GMSL_LINKS || !c->cfg.link[l].used)
		return -EINVAL;
	k = &c->link[l];
	if (on && (!c->ready || k->state != RK_LINK_UP))
		return -ENOLINK;
	if (k->stream == on)
		return 0;
	k->stream = on;
	if (!c->ready)
		return 0;

	/* On: output first, so that the first frame goes out whole. */
	if (on)
		err = apply_output(c);
	if (!err && k->state == RK_LINK_UP)
		err = apply_stream(c, l);
	if (!on) {
		int e = apply_output(c);

		err = err ? err : e;
	}
	if (err && on) {
		k->stream = false;
		apply_output(c);
	}
	return err;
}

void rk_gmsl_stop(struct rk_gmsl_core *c)
{
	unsigned int l;

	for (l = 0; l < RK_GMSL_LINKS; l++)
		c->link[l].stream = false;
	if (c->ready)
		apply_output(c);
	for (l = 0; l < RK_GMSL_LINKS; l++)
		if (c->cfg.link[l].used)
			c->io->power(c->ctx, l, false);
	c->ready = false;
}

int rk_gmsl_video_lock(struct rk_gmsl_core *c, unsigned int l)
{
	u8 v;

	if (!c->ready || l >= RK_GMSL_LINKS)
		return -ENOLINK;
	TRY(des_read(c, DES_VIDEO(l), &v));
	return v & DES_VIDEO_LOCK;
}

const char *rk_gmsl_state_name(enum rk_gmsl_link_state s)
{
	static const char * const name[] = {
		[RK_LINK_UNUSED] = "unused", [RK_LINK_OFF] = "off",
		[RK_LINK_BOOT] = "boot", [RK_LINK_LOCKING] = "locking",
		[RK_LINK_UP] = "up", [RK_LINK_GLITCH] = "glitch",
	};

	return name[s];
}
