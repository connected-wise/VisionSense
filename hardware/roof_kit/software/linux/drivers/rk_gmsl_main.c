// SPDX-License-Identifier: GPL-2.0-only
/*
 * MAX96724 on RK-CAM4 with four GMSL2 cameras and a MAX20087 camera supply.
 *
 * This file connects rk_gmsl_core.c to the kernel: I2C, regulators, a work
 * item that watches the links, and sysfs. The MAX20087 is switched by the
 * max20086 regulator driver. Currents and faults are read here, because that
 * driver has no interface for them and the interrupt pin is not wired.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "rk_gmsl.h"
#include "rk_gmsl_core.h"

/* MAX20087, addresses as in drivers/regulator/max20086-regulator.c */
#define POC_CONFIG		0x01
#define   POC_CONVERT		0x20	/* keep the current readings fresh */
#define POC_STAT		0x03	/* STAT1, STAT2_L, STAT2_H */
#define POC_ADC			0x06	/* ADC1 to ADC4 */
#define POC_MA_PER_STEP		3
#define POC_PERIOD		(HZ)

struct rk_gmsl {
	struct i2c_client *client;
	/* Guards everything below and the order of I2C transfers. */
	struct mutex lock;
	struct rk_gmsl_core core;
	struct delayed_work work;
	wait_queue_head_t wait;

	struct regulator *poc[RK_GMSL_LINKS];
	bool poc_on[RK_GMSL_LINKS];
	bool poc_known[RK_GMSL_LINKS];
	struct i2c_client *poc_chip;
	unsigned long poc_next;
	bool poc_fresh;
	u8 poc_stat[3], poc_seen[3];
	u8 poc_adc[RK_GMSL_LINKS];

	rk_gmsl_restore_t restore[RK_GMSL_LINKS];
	void *restore_priv[RK_GMSL_LINKS];
};

static int rk_read(void *ctx, u8 addr, u16 reg, u8 *val)
{
	struct rk_gmsl *g = ctx;
	u8 out[2] = { reg >> 8, reg };
	struct i2c_msg msg[2] = {
		{ .addr = addr, .len = 2, .buf = out },
		{ .addr = addr, .len = 1, .buf = val, .flags = I2C_M_RD },
	};
	int n = i2c_transfer(g->client->adapter, msg, 2);

	return n == 2 ? 0 : n < 0 ? n : -EIO;
}

static int rk_write(void *ctx, u8 addr, u16 reg, u8 val)
{
	struct rk_gmsl *g = ctx;
	u8 out[3] = { reg >> 8, reg, val };
	struct i2c_msg msg = { .addr = addr, .len = 3, .buf = out };
	int n = i2c_transfer(g->client->adapter, &msg, 1);

	return n == 1 ? 0 : n < 0 ? n : -EIO;
}

static int rk_power(void *ctx, unsigned int l, bool on)
{
	struct rk_gmsl *g = ctx;
	int err = 0;

	if (g->poc_known[l] && g->poc_on[l] == on)
		return 0;
	/*
	 * The chip starts with all outputs on, which the regulator core does
	 * not count. One enable and one disable make the first "off" real.
	 */
	if (on || !g->poc_known[l])
		err = regulator_enable(g->poc[l]);
	if (!err && !on)
		err = regulator_disable(g->poc[l]);
	if (err) {
		dev_dbg(&g->client->dev, "link %u: supply: %d\n", l, err);
		return err;
	}
	g->poc_known[l] = true;
	g->poc_on[l] = on;
	return 0;
}

static void rk_sleep(void *ctx, unsigned int ms)
{
	msleep(ms);
}

static int rk_restore(void *ctx, unsigned int l, bool stream)
{
	struct rk_gmsl *g = ctx;

	return g->restore[l] ? g->restore[l](g->restore_priv[l], stream) : 0;
}

static void rk_changed(void *ctx, unsigned int l)
{
	static const char * const group[] = {
		"link0", "link1", "link2", "link3"
	};
	struct rk_gmsl *g = ctx;
	enum rk_gmsl_link_state s = g->core.link[l].state;

	if (s == RK_LINK_UP || s == RK_LINK_GLITCH)
		dev_info(&g->client->dev, "link %u: %s\n", l,
			 rk_gmsl_state_name(s));
	wake_up_all(&g->wait);
	sysfs_notify(&g->client->dev.kobj, group[l], "state");
}

static const struct rk_gmsl_io rk_io = {
	.read = rk_read,
	.write = rk_write,
	.power = rk_power,
	.sleep_ms = rk_sleep,
	.restore = rk_restore,
	.changed = rk_changed,
};

static void rk_poc_poll(struct rk_gmsl *g)
{
	struct regmap *map;
	int i, v;

	if (!g->poc_chip || time_before(jiffies, g->poc_next))
		return;
	g->poc_next = jiffies + POC_PERIOD;
	g->poc_fresh = false;

	/*
	 * This register also has the switches of the four outputs. The
	 * regulator core turns unused outputs off on its own, without our
	 * lock. The regmap of the regulator driver has the lock that both
	 * writers share. It writes only if the bit is not set, which is the
	 * case after the chip has lost its supply.
	 */
	map = dev_get_regmap(&g->poc_chip->dev, NULL);
	if (!map || regmap_update_bits(map, POC_CONFIG, POC_CONVERT,
				       POC_CONVERT))
		return;
	for (i = 0; i < 3; i++) {
		v = i2c_smbus_read_byte_data(g->poc_chip, POC_STAT + i);
		if (v < 0)
			return;
		g->poc_stat[i] = v;
		g->poc_seen[i] |= v;
	}
	for (i = 0; i < RK_GMSL_LINKS; i++) {
		v = i2c_smbus_read_byte_data(g->poc_chip, POC_ADC + i);
		if (v < 0)
			return;
		g->poc_adc[i] = v;
	}
	g->poc_fresh = true;
}

static void rk_work(struct work_struct *work)
{
	struct rk_gmsl *g = container_of(work, struct rk_gmsl, work.work);
	unsigned int next;
	bool ready;

	mutex_lock(&g->lock);
	ready = g->core.ready;
	next = rk_gmsl_poll(&g->core, jiffies_to_msecs(jiffies));
	rk_poc_poll(g);
	if (ready != g->core.ready)
		dev_info(&g->client->dev, "deserializer %s\n",
			 g->core.ready ? "is set up" : "lost its supply");
	mutex_unlock(&g->lock);
	schedule_delayed_work(&g->work, msecs_to_jiffies(next));
}

struct rk_gmsl *rk_gmsl_get(struct device *camera, unsigned int *link)
{
	struct device_node *np;
	struct i2c_client *client;
	struct rk_gmsl *g;
	u32 l;

	if (of_property_read_u32(camera->of_node, "rk1,link", &l))
		return ERR_PTR(-EINVAL);
	np = of_parse_phandle(camera->of_node, "rk1,deserializer", 0);
	if (!np)
		return ERR_PTR(-EINVAL);
	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!client)
		return ERR_PTR(-EPROBE_DEFER);

	g = i2c_get_clientdata(client);
	if (!g)
		g = ERR_PTR(-EPROBE_DEFER);
	else if (l >= RK_GMSL_LINKS || !g->core.cfg.link[l].used)
		g = ERR_PTR(-EINVAL);
	else if (!device_link_add(camera, &client->dev,
				  DL_FLAG_AUTOREMOVE_CONSUMER))
		g = ERR_PTR(-ENODEV);
	put_device(&client->dev);
	*link = l;
	return g;
}
EXPORT_SYMBOL_GPL(rk_gmsl_get);

void rk_gmsl_set_restore(struct rk_gmsl *g, unsigned int link,
			 rk_gmsl_restore_t fn, void *priv)
{
	mutex_lock(&g->lock);
	g->restore[link] = fn;
	g->restore_priv[link] = priv;
	mutex_unlock(&g->lock);
}
EXPORT_SYMBOL_GPL(rk_gmsl_set_restore);

int rk_gmsl_wait_up(struct rk_gmsl *g, unsigned int link, unsigned int ms)
{
	long left = wait_event_interruptible_timeout(g->wait,
			READ_ONCE(g->core.link[link].state) == RK_LINK_UP,
			msecs_to_jiffies(ms));

	return left < 0 ? left : left ? 0 : -ENOLINK;
}
EXPORT_SYMBOL_GPL(rk_gmsl_wait_up);

int rk_gmsl_set_stream(struct rk_gmsl *g, unsigned int link, bool on)
{
	int err;

	mutex_lock(&g->lock);
	err = rk_gmsl_stream(&g->core, link, on);
	mutex_unlock(&g->lock);
	return err;
}
EXPORT_SYMBOL_GPL(rk_gmsl_set_stream);

/* sysfs: one directory per link, link0 to link3, and a few board files. */

enum rk_field {
	F_STATE, F_LOSSES, F_RECOVERIES, F_CYCLES, F_ERRORS, F_VIDEO,
	F_STREAM, F_CURRENT,
};

struct rk_attr {
	struct device_attribute attr;
	unsigned int link;
	enum rk_field field;
};

static ssize_t rk_show(struct device *dev, struct device_attribute *attr,
		       char *buf)
{
	const struct rk_attr *a = container_of(attr, struct rk_attr, attr);
	struct rk_gmsl *g = dev_get_drvdata(dev);
	struct rk_gmsl_link *k = &g->core.link[a->link];
	ssize_t n = -EIO;
	int v;

	mutex_lock(&g->lock);
	switch (a->field) {
	case F_STATE:
		n = sysfs_emit(buf, "%s\n", rk_gmsl_state_name(k->state));
		break;
	case F_LOSSES:
		n = sysfs_emit(buf, "%u\n", k->lock_losses);
		break;
	case F_RECOVERIES:
		n = sysfs_emit(buf, "%u\n", k->recoveries);
		break;
	case F_CYCLES:
		n = sysfs_emit(buf, "%u\n", k->power_cycles);
		break;
	case F_ERRORS:
		n = sysfs_emit(buf, "%u\n", k->setup_errors);
		break;
	case F_VIDEO:
		v = rk_gmsl_video_lock(&g->core, a->link);
		n = v < 0 ? v : sysfs_emit(buf, "%d\n", v);
		break;
	case F_STREAM:
		n = sysfs_emit(buf, "%d\n", k->stream);
		break;
	case F_CURRENT:
		if (g->poc_fresh)
			n = sysfs_emit(buf, "%u\n", g->poc_adc[a->link] *
				       POC_MA_PER_STEP);
		break;
	}
	mutex_unlock(&g->lock);
	return n;
}

#define RK_ATTR(l, _name, f)						\
	static struct rk_attr rk_##l##_##_name = {			\
		.attr = __ATTR(_name, 0444, rk_show, NULL),		\
		.link = l, .field = f,					\
	}

#define RK_LINK_GROUP(l)						\
	RK_ATTR(l, state, F_STATE);					\
	RK_ATTR(l, lock_losses, F_LOSSES);				\
	RK_ATTR(l, recoveries, F_RECOVERIES);				\
	RK_ATTR(l, power_cycles, F_CYCLES);				\
	RK_ATTR(l, setup_errors, F_ERRORS);				\
	RK_ATTR(l, video_lock, F_VIDEO);				\
	RK_ATTR(l, streaming, F_STREAM);				\
	RK_ATTR(l, current_ma, F_CURRENT);				\
	static struct attribute *rk_link##l##_attrs[] = {		\
		&rk_##l##_state.attr.attr,				\
		&rk_##l##_lock_losses.attr.attr,			\
		&rk_##l##_recoveries.attr.attr,				\
		&rk_##l##_power_cycles.attr.attr,			\
		&rk_##l##_setup_errors.attr.attr,			\
		&rk_##l##_video_lock.attr.attr,				\
		&rk_##l##_streaming.attr.attr,				\
		&rk_##l##_current_ma.attr.attr,				\
		NULL,							\
	};								\
	static const struct attribute_group rk_link##l##_group = {	\
		.name = "link" #l, .attrs = rk_link##l##_attrs,		\
	}

RK_LINK_GROUP(0);
RK_LINK_GROUP(1);
RK_LINK_GROUP(2);
RK_LINK_GROUP(3);

static ssize_t ready_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct rk_gmsl *g = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", g->core.ready);
}
static DEVICE_ATTR_RO(ready);

static ssize_t board_losses_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct rk_gmsl *g = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", g->core.board_losses);
}
static DEVICE_ATTR_RO(board_losses);

/* STAT1 STAT2_L STAT2_H of the MAX20087 now, then all bits seen since load. */
static ssize_t poc_status_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct rk_gmsl *g = dev_get_drvdata(dev);
	ssize_t n = -EIO;

	mutex_lock(&g->lock);
	if (g->poc_fresh)
		n = sysfs_emit(buf, "%02x %02x %02x  %02x %02x %02x\n",
			       g->poc_stat[0], g->poc_stat[1], g->poc_stat[2],
			       g->poc_seen[0], g->poc_seen[1], g->poc_seen[2]);
	mutex_unlock(&g->lock);
	return n;
}
static DEVICE_ATTR_RO(poc_status);

static struct attribute *rk_board_attrs[] = {
	&dev_attr_ready.attr,
	&dev_attr_board_losses.attr,
	&dev_attr_poc_status.attr,
	NULL,
};

static const struct attribute_group rk_board_group = {
	.attrs = rk_board_attrs,
};

static const struct attribute_group *rk_groups[] = {
	&rk_board_group, &rk_link0_group, &rk_link1_group, &rk_link2_group,
	&rk_link3_group, NULL,
};

static int rk_parse_addr(struct device_node *np, const char *prop,
			 struct rk_gmsl_addr *a)
{
	u32 v[2];
	int err = of_property_read_u32_array(np, prop, v, 2);

	if (err || v[0] < 8 || v[0] > 0x77 || v[1] < 8 || v[1] > 0x77)
		return err ?: -EINVAL;
	a->native = v[0];
	a->alias = v[1];
	return 0;
}

static int rk_parse_link(struct device *dev, struct device_node *np,
			 struct rk_gmsl_cfg *cfg)
{
	struct rk_gmsl_link_cfg *k;
	u32 reg, rate, mfp, ctl, vc, dt = 0x1e;
	const char *ser;

	if (of_property_read_u32(np, "reg", &reg) || reg >= RK_GMSL_LINKS ||
	    of_property_read_string(np, "rk1,serializer", &ser) ||
	    of_property_read_u32(np, "rk1,rate-gbps", &rate) ||
	    of_property_read_u32(np, "rk1,sync-mfp", &mfp) ||
	    of_property_read_u32(np, "rk1,csi-controller", &ctl) ||
	    of_property_read_u32(np, "rk1,virtual-channel", &vc))
		return -EINVAL;
	of_property_read_u32(np, "rk1,data-type", &dt);

	k = &cfg->link[reg];
	if (k->used || rk_parse_addr(np, "rk1,serializer-addr", &k->ser) ||
	    rk_parse_addr(np, "rk1,camera-addr", &k->cam) ||
	    rk_parse_addr(np, "rk1,memory-addr", &k->mem))
		return -EINVAL;
	if (!strcmp(ser, "max96717f"))
		k->serializer = RK_SER_MAX96717F;
	else if (!strcmp(ser, "max9295"))
		k->serializer = RK_SER_MAX9295;
	else
		return -EINVAL;
	k->rate_gbps = rate;
	k->sync_mfp = mfp;
	k->controller = ctl;
	k->vc = vc;
	k->data_type = dt;
	k->used = true;
	return 0;
}

static int rk_parse(struct rk_gmsl *g, struct rk_gmsl_cfg *cfg)
{
	struct device *dev = &g->client->dev;
	struct device_node *np;
	char name[8];
	u32 rate, mfp;
	int l, err;

	if (of_property_read_u32(dev->of_node, "rk1,lane-rate-mbps", &rate) ||
	    of_property_read_u32(dev->of_node, "rk1,sync-mfp", &mfp))
		return -EINVAL;
	cfg->des_addr = g->client->addr;
	cfg->lane_rate_mbps = rate;
	cfg->sync_mfp = mfp;
	for_each_available_child_of_node(dev->of_node, np) {
		err = rk_parse_link(dev, np, cfg);
		if (err) {
			dev_err(dev, "%pOFn: bad or missing property\n", np);
			of_node_put(np);
			return err;
		}
	}
	for (l = 0; l < RK_GMSL_LINKS; l++) {
		if (!cfg->link[l].used)
			continue;
		snprintf(name, sizeof(name), "link%d", l);
		g->poc[l] = devm_regulator_get(dev, name);
		if (IS_ERR(g->poc[l]))
			return dev_err_probe(dev, PTR_ERR(g->poc[l]),
					     "supply of %s\n", name);
	}
	return 0;
}

static void rk_put_poc(void *data)
{
	struct i2c_client *chip = data;

	put_device(&chip->dev);
}

static int rk_gmsl_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct rk_gmsl_cfg cfg = { };
	struct device_node *np;
	struct rk_gmsl *g;
	int err;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->client = client;
	mutex_init(&g->lock);
	init_waitqueue_head(&g->wait);
	INIT_DELAYED_WORK(&g->work, rk_work);

	err = rk_parse(g, &cfg);
	if (err)
		return dev_err_probe(dev, err, "device tree\n");
	np = of_parse_phandle(dev->of_node, "rk1,poc-monitor", 0);
	if (np) {
		g->poc_chip = of_find_i2c_device_by_node(np);
		of_node_put(np);
		if (!g->poc_chip)
			return -EPROBE_DEFER;
		err = devm_add_action_or_reset(dev, rk_put_poc, g->poc_chip);
		if (err)
			return err;
	}
	err = rk_gmsl_init(&g->core, &cfg, &rk_io, g);
	if (err)
		return dev_err_probe(dev, err, "configuration not possible\n");

	/*
	 * No access to the chip here. It has no supply until RK-PWR switches
	 * the camera output on, and that comes after user space has started.
	 */
	i2c_set_clientdata(client, g);
	g->poc_next = jiffies;
	schedule_delayed_work(&g->work, 0);
	return 0;
}

static void rk_gmsl_remove(struct i2c_client *client)
{
	struct rk_gmsl *g = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&g->work);
	mutex_lock(&g->lock);
	rk_gmsl_stop(&g->core);
	mutex_unlock(&g->lock);
}

static const struct of_device_id rk_gmsl_of_match[] = {
	{ .compatible = "rk1,max96724" },
	{ }
};
MODULE_DEVICE_TABLE(of, rk_gmsl_of_match);

static struct i2c_driver rk_gmsl_driver = {
	.driver = {
		.name = "rk_gmsl",
		.of_match_table = rk_gmsl_of_match,
		.dev_groups = rk_groups,
	},
	.probe = rk_gmsl_probe,
	.remove = rk_gmsl_remove,
};
module_i2c_driver(rk_gmsl_driver);

MODULE_DESCRIPTION("MAX96724 with GMSL2 cameras on RK-CAM4");
MODULE_AUTHOR("VisionSense RK1");
MODULE_LICENSE("GPL");
