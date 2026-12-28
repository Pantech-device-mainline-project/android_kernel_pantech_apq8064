// SPDX-License-Identifier: GPL-2.0
/*
 * camss-csiphy-2ph-0-9.c
 *
 * Qualcomm MSM Camera Subsystem - CSIPHY Module of the MSM8960 and the APQ8064
 *
 * The clock lane has registers of its own here, and the interrupt and the
 * timing registers sit lower than those of the 2phase v1.0.
 *
 * Copyright (c) 2011-2015, The Linux Foundation. All rights reserved.
 * Copyright (C) 2016-2018 Linaro Ltd.
 */

#include "camss-csiphy.h"

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>

#define CSIPHY_LNn_CFG2(n)		(0x004 + 0x40 * (n))
#define CSIPHY_LNn_CFG3(n)		(0x008 + 0x40 * (n))
#define CSIPHY_LNCK_CFG2		0x104
#define CSIPHY_LNCK_CFG3		0x108
#define CSIPHY_GLBL_RESET		0x140
#define CSIPHY_GLBL_PWR_CFG		0x144
#define CSIPHY_GLBL_PWR_CFG_EN		BIT(0)
#define CSIPHY_GLBL_PWR_CFG_CLK_LANE	BIT(1)
#define CSIPHY_GLBL_PWR_CFG_LANES	2
#define CSIPHY_GLBL_IRQ_CMD		0x164
#define CSIPHY_INTERRUPT_STATUSn(n)	(0x180 + 0x4 * (n))
#define CSIPHY_INTERRUPT_MASKn(n)	(0x1a0 + 0x4 * (n))
#define CSIPHY_INTERRUPT_CLEARn(n)	(0x1c0 + 0x4 * (n))
#define CSIPHY_GLBL_T_INIT_CFG0		0x1e0
#define CSIPHY_T_WAKEUP_CFG0		0x1e8

#define CSIPHY_INTERRUPT_NUM		5

static u8 csiphy_get_lane_mask(struct csiphy_lanes_cfg *lane_cfg)
{
	u8 lane_mask = 0;
	int i;

	for (i = 0; i < lane_cfg->num_data; i++)
		lane_mask |= 1 << lane_cfg->data[i].pos;

	return lane_mask;
}

/* There is no version register */
static void csiphy_hw_version_read(struct csiphy_device *csiphy,
				   struct device *dev)
{
}

static void csiphy_reset(struct csiphy_device *csiphy)
{
	writel_relaxed(0x1, csiphy->base + CSIPHY_GLBL_RESET);
	usleep_range(5000, 8000);
	writel_relaxed(0x0, csiphy->base + CSIPHY_GLBL_RESET);
}

/* The settle time is the middle of what the D-PHY specification allows */
static u8 csiphy_settle_cnt_calc(s64 link_freq, u32 timer_clk_rate)
{
	u32 ui, timer_period, t_hs_settle; /* ps */

	if (link_freq <= 0 || !timer_clk_rate)
		return 0;

	ui = div64_s64(1000000000000LL, link_freq) / 2;
	t_hs_settle = ((85000 + 6 * ui) + (145000 + 10 * ui)) / 2;
	timer_period = div_u64(1000000000000LL, timer_clk_rate);

	return t_hs_settle / timer_period - 1;
}

static void csiphy_lanes_enable(struct csiphy_device *csiphy,
				struct csiphy_config *cfg,
				s64 link_freq, u8 lane_mask)
{
	struct csiphy_lanes_cfg *c = &cfg->csi2->lane_cfg;
	u8 settle_cnt;
	int i;

	settle_cnt = csiphy_settle_cnt_calc(link_freq, csiphy->timer_clk_rate);

	writel_relaxed(0x1, csiphy->base + CSIPHY_GLBL_T_INIT_CFG0);
	writel_relaxed(0x1, csiphy->base + CSIPHY_T_WAKEUP_CFG0);

	writel_relaxed(lane_mask << CSIPHY_GLBL_PWR_CFG_LANES |
		       CSIPHY_GLBL_PWR_CFG_CLK_LANE | CSIPHY_GLBL_PWR_CFG_EN,
		       csiphy->base + CSIPHY_GLBL_PWR_CFG);

	for (i = 0; i < c->num_data; i++) {
		u8 l = c->data[i].pos;

		writel_relaxed(0x10, csiphy->base + CSIPHY_LNn_CFG2(l));
		writel_relaxed(settle_cnt, csiphy->base + CSIPHY_LNn_CFG3(l));
	}

	writel_relaxed(0x10, csiphy->base + CSIPHY_LNCK_CFG2);
	writel_relaxed(settle_cnt, csiphy->base + CSIPHY_LNCK_CFG3);
}

static void csiphy_lanes_disable(struct csiphy_device *csiphy,
				 struct csiphy_config *cfg)
{
	struct csiphy_lanes_cfg *c = &cfg->csi2->lane_cfg;
	int i;

	for (i = 0; i < c->num_data; i++)
		writel_relaxed(0x0, csiphy->base + CSIPHY_LNn_CFG2(c->data[i].pos));

	writel_relaxed(0x0, csiphy->base + CSIPHY_LNCK_CFG2);
	writel_relaxed(0x0, csiphy->base + CSIPHY_GLBL_PWR_CFG);
}

static irqreturn_t csiphy_isr(int irq, void *dev)
{
	struct csiphy_device *csiphy = dev;
	int i;

	for (i = 0; i < CSIPHY_INTERRUPT_NUM; i++) {
		u8 val = readl_relaxed(csiphy->base + CSIPHY_INTERRUPT_STATUSn(i));

		writel_relaxed(val, csiphy->base + CSIPHY_INTERRUPT_CLEARn(i));
	}

	writel_relaxed(0x1, csiphy->base + CSIPHY_GLBL_IRQ_CMD);
	writel_relaxed(0x0, csiphy->base + CSIPHY_GLBL_IRQ_CMD);

	for (i = 0; i < CSIPHY_INTERRUPT_NUM; i++)
		writel_relaxed(0x0, csiphy->base + CSIPHY_INTERRUPT_CLEARn(i));

	return IRQ_HANDLED;
}

static int csiphy_init(struct csiphy_device *csiphy)
{
	return 0;
}

const struct csiphy_hw_ops csiphy_ops_2ph_0_9 = {
	.get_lane_mask = csiphy_get_lane_mask,
	.hw_version_read = csiphy_hw_version_read,
	.reset = csiphy_reset,
	.lanes_enable = csiphy_lanes_enable,
	.lanes_disable = csiphy_lanes_disable,
	.isr = csiphy_isr,
	.init = csiphy_init,
};
