// SPDX-License-Identifier: GPL-2.0-only
/*
 * ISX031 camera module behind a GMSL2 link of RK-CAM4, for the capture path of
 * the vendor's kernel (tegracam). The module has its own image processor and
 * sends YUV422 8 bit, so there is no gain or exposure control in here.
 *
 * The structure follows nv_imx390.c of linux-nv-oot (GPL-2.0-only).
 *
 * YUV422 10 bit is not offered: the format list of the capture framework has
 * no 10 bit YUV format. The link driver can carry it (rk1,data-type = 0x1f).
 */
#include <nvidia/conftest.h>

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>

#include <media/tegra_v4l2_camera.h>
#include <media/tegracam_core.h>

#include "rk_gmsl.h"
#include "rk_isx031_tables.h"

/* Time for a camera that was lost to come back before a start fails. */
#define RK_ISX031_WAIT_LINK_MS	3000

/*
 * Programs read this to know if a frame belongs to an edge of the trigger.
 * Set it at load time only for modules that come from their maker with the
 * external trigger switched on.
 */
static bool external_trigger = RK_ISX031_TABLES_FILLED;
module_param(external_trigger, bool, 0444);
MODULE_PARM_DESC(external_trigger, "the cameras follow the trigger of RK-NAV");

struct rk_isx031 {
	struct tegracam_device tc_dev;
	struct rk_gmsl *gmsl;
	unsigned int link;
};

static const struct regmap_config rk_isx031_regmap = {
	.reg_bits = 16,
	.val_bits = 8,
	.cache_type = REGCACHE_NONE,
};

static const int rk_isx031_rates[] = { 30 };

static const struct camera_common_frmfmt rk_isx031_formats[] = {
	{ { 1920, 1536 }, rk_isx031_rates, 1, 0, 0 },
};

static int rk_isx031_write_table(struct rk_isx031 *cam,
				 const struct rk_isx031_reg *t)
{
	struct regmap *map = cam->tc_dev.s_data->regmap;
	int err;

	for (; t->addr != RK_ISX031_END; t++) {
		if (t->addr == RK_ISX031_WAIT_MS) {
			msleep(t->val);
			continue;
		}
		err = regmap_write(map, t->addr, t->val);
		if (err)
			return err;
	}
	return 0;
}

/* Called by the link driver, also after a camera was lost and came back. */
static int rk_isx031_restore(void *priv, bool stream)
{
	struct rk_isx031 *cam = priv;
	int err;

	if (!stream)
		return rk_isx031_write_table(cam, rk_isx031_stop);
	err = rk_isx031_write_table(cam, rk_isx031_trigger);
	return err ?: rk_isx031_write_table(cam, rk_isx031_start);
}

static int rk_isx031_power_on(struct camera_common_data *s_data)
{
	s_data->power->state = SWITCH_ON;
	return 0;
}

static int rk_isx031_power_off(struct camera_common_data *s_data)
{
	s_data->power->state = SWITCH_OFF;
	return 0;
}

static int rk_isx031_power_get(struct tegracam_device *tc_dev)
{
	return 0;	/* the link driver owns the supply */
}

static int rk_isx031_power_put(struct tegracam_device *tc_dev)
{
	return 0;
}

static int rk_isx031_write_reg(struct camera_common_data *s_data, u16 addr,
			       u8 val)
{
	return regmap_write(s_data->regmap, addr, val);
}

static int rk_isx031_read_reg(struct camera_common_data *s_data, u16 addr,
			      u8 *val)
{
	unsigned int v = 0;
	int err = regmap_read(s_data->regmap, addr, &v);

	*val = v;
	return err;
}

static struct camera_common_pdata *
rk_isx031_parse_dt(struct tegracam_device *tc_dev)
{
	return devm_kzalloc(tc_dev->dev, sizeof(struct camera_common_pdata),
			    GFP_KERNEL);
}

static int rk_isx031_set_mode(struct tegracam_device *tc_dev)
{
	struct rk_isx031 *cam = tegracam_get_privdata(tc_dev);

	return rk_gmsl_wait_up(cam->gmsl, cam->link, RK_ISX031_WAIT_LINK_MS);
}

static int rk_isx031_start_streaming(struct tegracam_device *tc_dev)
{
	struct rk_isx031 *cam = tegracam_get_privdata(tc_dev);

	return rk_gmsl_set_stream(cam->gmsl, cam->link, true);
}

static int rk_isx031_stop_streaming(struct tegracam_device *tc_dev)
{
	struct rk_isx031 *cam = tegracam_get_privdata(tc_dev);
	int err = rk_gmsl_set_stream(cam->gmsl, cam->link, false);

	/*
	 * The stream is off in the deserializer in any case. An error here
	 * would leave the module reference of the framework behind.
	 */
	if (err)
		dev_warn(tc_dev->dev, "camera did not take the stop: %d\n",
			 err);
	return 0;
}

static struct camera_common_sensor_ops rk_isx031_ops = {
	.numfrmfmts = ARRAY_SIZE(rk_isx031_formats),
	.frmfmt_table = rk_isx031_formats,
	.power_on = rk_isx031_power_on,
	.power_off = rk_isx031_power_off,
	.write_reg = rk_isx031_write_reg,
	.read_reg = rk_isx031_read_reg,
	.parse_dt = rk_isx031_parse_dt,
	.power_get = rk_isx031_power_get,
	.power_put = rk_isx031_power_put,
	.set_mode = rk_isx031_set_mode,
	.start_streaming = rk_isx031_start_streaming,
	.stop_streaming = rk_isx031_stop_streaming,
};

static const struct v4l2_subdev_internal_ops rk_isx031_internal_ops = { };

/*
 * The camera is registered without an access to it. All video devices exist
 * from the start and keep their numbers, also when a camera is not there.
 */
static int rk_isx031_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct tegracam_device *tc_dev;
	struct rk_isx031 *cam;
	int err;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->gmsl = rk_gmsl_get(dev, &cam->link);
	if (IS_ERR(cam->gmsl))
		return dev_err_probe(dev, PTR_ERR(cam->gmsl), "GMSL2 link\n");

	tc_dev = &cam->tc_dev;
	tc_dev->client = client;
	tc_dev->dev = dev;
	strscpy(tc_dev->name, "rk_isx031", sizeof(tc_dev->name));
	tc_dev->dev_regmap_config = &rk_isx031_regmap;
	tc_dev->sensor_ops = &rk_isx031_ops;
	tc_dev->v4l2sd_internal_ops = &rk_isx031_internal_ops;

	err = tegracam_device_register(tc_dev);
	if (err)
		return dev_err_probe(dev, err, "tegracam device\n");
	tegracam_set_privdata(tc_dev, cam);
	err = tegracam_v4l2subdev_register(tc_dev, true);
	if (err) {
		tegracam_device_unregister(tc_dev);
		return dev_err_probe(dev, err, "V4L2 sub-device\n");
	}
	rk_gmsl_set_restore(cam->gmsl, cam->link, rk_isx031_restore, cam);
	if (!external_trigger)
		dev_warn(dev,
			 "no register tables: camera runs on its own clock\n");
	return 0;
}

static void rk_isx031_remove(struct i2c_client *client)
{
	struct camera_common_data *s_data = to_camera_common_data(&client->dev);
	struct rk_isx031 *cam = s_data->priv;

	rk_gmsl_set_restore(cam->gmsl, cam->link, NULL, NULL);
	tegracam_v4l2subdev_unregister(&cam->tc_dev);
	tegracam_device_unregister(&cam->tc_dev);
}

static const struct of_device_id rk_isx031_of_match[] = {
	{ .compatible = "rk1,isx031-gmsl2" },
	{ }
};
MODULE_DEVICE_TABLE(of, rk_isx031_of_match);

static struct i2c_driver rk_isx031_driver = {
	.driver = {
		.name = "rk_isx031",
		.of_match_table = rk_isx031_of_match,
	},
	.probe = rk_isx031_probe,
	.remove = rk_isx031_remove,
};
module_i2c_driver(rk_isx031_driver);

MODULE_DESCRIPTION("ISX031 GMSL2 camera module on RK-CAM4");
MODULE_AUTHOR("VisionSense RK1");
MODULE_LICENSE("GPL");
