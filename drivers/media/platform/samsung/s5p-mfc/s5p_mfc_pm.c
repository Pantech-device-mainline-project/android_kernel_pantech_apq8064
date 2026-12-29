// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * linux/drivers/media/platform/samsung/s5p-mfc/s5p_mfc_pm.c
 *
 * Copyright (c) 2010 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com/
 */

#include <linux/clk.h>
#include <linux/err.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include "s5p_mfc_common.h"
#include "s5p_mfc_debug.h"
#include "s5p_mfc_pm.h"

int s5p_mfc_init_pm(struct s5p_mfc_dev *dev)
{
	struct s5p_mfc_pm *pm = &dev->pm;
	int i;

	pm->num_clocks = dev->variant->num_clocks;
	pm->clk_names = dev->variant->clk_names;
	pm->device = &dev->plat_dev->dev;
	pm->clock_gate = NULL;

	/* clock control */
	for (i = 0; i < pm->num_clocks; i++) {
		pm->clocks[i] = devm_clk_get(pm->device, pm->clk_names[i]);
		if (IS_ERR(pm->clocks[i])) {
			/* additional clocks are optional */
			if (i && PTR_ERR(pm->clocks[i]) == -ENOENT) {
				pm->clocks[i] = NULL;
				continue;
			}
			mfc_err("Failed to get clock: %s\n",
				pm->clk_names[i]);
			return PTR_ERR(pm->clocks[i]);
		}
	}

	if (dev->variant->use_clock_gating)
		pm->clock_gate = pm->clocks[0];

	if (dev->variant->clk_rate) {
		int ret = clk_set_rate(pm->clocks[0], dev->variant->clk_rate);

		if (ret)
			return ret;
	}

	if (dev->variant->peak_bw) {
		pm->icc_enc = devm_of_icc_get(pm->device, "enc-mem");
		if (IS_ERR(pm->icc_enc))
			return PTR_ERR(pm->icc_enc);

		pm->icc_dec = devm_of_icc_get(pm->device, "dec-mem");
		if (IS_ERR(pm->icc_dec))
			return PTR_ERR(pm->icc_dec);
	}

	pm_runtime_enable(pm->device);
	return 0;
}

void s5p_mfc_final_pm(struct s5p_mfc_dev *dev)
{
	pm_runtime_disable(dev->pm.device);
}

int s5p_mfc_clock_on(struct s5p_mfc_dev *dev)
{
	return clk_enable(dev->pm.clock_gate);
}

void s5p_mfc_clock_off(struct s5p_mfc_dev *dev)
{
	clk_disable(dev->pm.clock_gate);
}

/*
 * What the two ports need, in kB/s, for so many macroblocks in each frame. This
 * is from the vendor kernel, which has the ports of the APQ8064 for it.
 */
struct s5p_mfc_avg_bw {
	unsigned int mbs;
	u32 enc[2];
	u32 dec[2];
};

static const struct s5p_mfc_avg_bw s5p_mfc_avg_bw[] = {
	{ 1263, { 54526, 72352 }, { 40894, 48234 } },
	{ 3600, { 163578, 219152 }, { 121635, 155189 } },
	{ UINT_MAX, { 372244, 501219 }, { 222298, 330301 } },
};

static int s5p_mfc_set_bw(struct s5p_mfc_dev *dev, const u32 *avg_bw,
			  u32 peak_bw)
{
	int ret;

	ret = icc_set_bw(dev->pm.icc_enc, avg_bw[0], peak_bw);
	if (ret)
		return ret;

	return icc_set_bw(dev->pm.icc_dec, avg_bw[1], peak_bw);
}

/* For all of the instances, the one that is not known yet counts as large */
int s5p_mfc_update_bw(struct s5p_mfc_dev *dev)
{
	const struct s5p_mfc_avg_bw *bw = s5p_mfc_avg_bw;
	unsigned int i, mbs = 0;
	bool enc = false;

	if (!dev->variant->peak_bw)
		return 0;

	for (i = 0; i < MFC_NUM_CONTEXTS; i++) {
		const struct s5p_mfc_ctx *ctx = dev->ctx[i];

		if (!ctx)
			continue;

		if (ctx->type == MFCINST_ENCODER)
			enc = true;
		if (ctx->img_width && ctx->img_height)
			mbs += DIV_ROUND_UP(ctx->img_width, 16) *
			       DIV_ROUND_UP(ctx->img_height, 16);
		else
			mbs += 1920 / 16 * 1088 / 16;
	}

	while (mbs > bw->mbs)
		bw++;

	return s5p_mfc_set_bw(dev, enc ? bw->enc : bw->dec, dev->variant->peak_bw);
}

int s5p_mfc_power_on(struct s5p_mfc_dev *dev)
{
	static const u32 none[2] = { };
	int i, ret = 0;

	ret = pm_runtime_resume_and_get(dev->pm.device);
	if (ret < 0)
		return ret;

	ret = s5p_mfc_update_bw(dev);
	if (ret < 0) {
		pm_runtime_put(dev->pm.device);
		return ret;
	}

	/* clock control */
	for (i = 0; i < dev->pm.num_clocks; i++) {
		ret = clk_prepare_enable(dev->pm.clocks[i]);
		if (ret < 0) {
			mfc_err("clock prepare failed for clock: %s\n",
				dev->pm.clk_names[i]);
			goto err;
		}
	}

	/* prepare for software clock gating */
	clk_disable(dev->pm.clock_gate);

	enable_irq(dev->irq);

	return 0;
err:
	while (--i >= 0)
		clk_disable_unprepare(dev->pm.clocks[i]);
	s5p_mfc_set_bw(dev, none, 0);
	pm_runtime_put(dev->pm.device);
	return ret;
}

int s5p_mfc_power_off(struct s5p_mfc_dev *dev)
{
	static const u32 none[2] = { };
	int i;

	disable_irq(dev->irq);

	/* finish software clock gating */
	clk_enable(dev->pm.clock_gate);

	for (i = 0; i < dev->pm.num_clocks; i++)
		clk_disable_unprepare(dev->pm.clocks[i]);

	s5p_mfc_set_bw(dev, none, 0);

	return pm_runtime_put_sync(dev->pm.device);
}

