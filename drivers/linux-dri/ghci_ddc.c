// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_ddc.c: per-display I2C adapter for DDC/EDID and HDMI 2.0 SCDC setup.
 *
 * Transfers are validated and packed into a single CMD_DISP_I2C_XFER command
 * by ghci_i2c_plan() and executed through ghci_dc_i2c(). Lock order is
 * i2c bus_lock -> dc->ctrl_mutex -> ring_lock -> dc->lock.
 */

#include <linux/i2c.h>
#include <linux/module.h>

#include <drm/display/drm_scdc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>

#include "ghci_drv.h"

struct ghci_ddc {
	struct i2c_adapter adap;
	struct ghci_device *gdev;
	struct ghci_dc *dc;
};

static const struct i2c_adapter_quirks ghci_ddc_quirks = {
	.flags = I2C_AQ_NO_ZERO_LEN,
	.max_num_msgs = 3,
	.max_write_len = GHCI_I2C_MAX_BYTES,
	.max_read_len = GHCI_I2C_MAX_BYTES,
};

/* Executes up to three I2C messages as one display controller I2C command. */
static int ghci_ddc_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs,
			 int num)
{
	struct ghci_ddc *ddc;
	struct ghci_dc *dc;
	struct ghci_i2c_msg plan_msgs[3];
	struct ghci_i2c_cmd cmd;
	u32 done;
	int idx;
	int i;
	int ret;

	ddc = i2c_get_adapdata(adap);
	if (num <= 0 || num > 3)
		return -EOPNOTSUPP;

	for (i = 0; i < num; i++) {
		plan_msgs[i].addr = msgs[i].addr;
		plan_msgs[i].read = (msgs[i].flags & I2C_M_RD) != 0;
		plan_msgs[i].plain = (msgs[i].flags & ~I2C_M_RD) == 0;
		plan_msgs[i].len = msgs[i].len;
		plan_msgs[i].buf = msgs[i].buf;
	}

	ret = ghci_i2c_plan(plan_msgs, num, &cmd);
	if (ret < 0)
		return ret;

	/* Enter DRM critical section via ddc->gdev before dereferencing ddc->dc. */
	if (!drm_dev_enter(&ddc->gdev->drm, &idx))
		return -ENODEV;

	if (!READ_ONCE(ddc->gdev->has_display)) {
		drm_dev_exit(idx);
		return -ENODEV;
	}

	dc = ddc->dc;
	done = 0u;
	ret = ghci_dc_i2c(dc, &cmd, msgs[cmd.data].buf, &done);
	drm_dev_exit(idx);
	if (ret < 0)
		return ret;
	if (done != cmd.len)
		return -EIO;

	return num;
}

static u32 ghci_ddc_func(struct i2c_adapter *adap)
{
	(void)adap;
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm ghci_ddc_algo = {
	.xfer = ghci_ddc_xfer,
	.functionality = ghci_ddc_func,
};

static void ghci_ddc_release(struct drm_device *drm, void *res)
{
	struct ghci_ddc *ddc;

	(void)drm;
	ddc = res;
	i2c_del_adapter(&ddc->adap);
}

/* Registers a DRM-managed I2C adapter for one display controller. */
struct i2c_adapter *ghci_ddc_init(struct ghci_dc *dc)
{
	struct ghci_device *gdev;
	struct ghci_ddc *ddc;
	int ret;

	gdev = dc->gdev;
	ddc = drmm_kzalloc(&gdev->drm, sizeof(*ddc), GFP_KERNEL);
	if (!ddc)
		return ERR_PTR(-ENOMEM);

	ddc->gdev = gdev;
	ddc->dc = dc;
	ddc->adap.owner = THIS_MODULE;
	ddc->adap.algo = &ghci_ddc_algo;
	ddc->adap.algo_data = ddc;
	ddc->adap.quirks = &ghci_ddc_quirks;
	ddc->adap.dev.parent = gdev->dev;
	snprintf(ddc->adap.name, sizeof(ddc->adap.name),
		 "ghci-ddc-%u", dc->id);
	i2c_set_adapdata(&ddc->adap, ddc);

	ret = i2c_add_adapter(&ddc->adap);
	if (ret)
		return ERR_PTR(ret);

	ret = drmm_add_action_or_reset(&gdev->drm, ghci_ddc_release, ddc);
	if (ret)
		return ERR_PTR(ret);

	return &ddc->adap;
}

/*
 * Configures HDMI 2.0 SCDC scrambling and 1/4 TMDS clock ratio on the sink.
 * Failures are logged only; display enable proceeds regardless.
 */
bool ghci_scdc_setup(struct drm_connector *connector, bool high)
{
	bool scr_ok;
	bool ratio_ok;

	if (!connector || !connector->ddc)
		return false;

	scr_ok = drm_scdc_set_scrambling(connector, high);
	ratio_ok = drm_scdc_set_high_tmds_clock_ratio(connector, high);
	if (!scr_ok || !ratio_ok) {
		drm_warn(connector->dev,
			 "%s: SCDC %s setup failed (scrambling=%d ratio=%d)\n",
			 connector->name, high ? "high-rate" : "standard-rate",
			 scr_ok, ratio_ok);
		return false;
	}

	return true;
}
