/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#ifndef __QCOM_CLK_VDD_H__
#define __QCOM_CLK_VDD_H__

#include "clk-regmap.h"

struct device;

/**
 * struct clk_vdd - what a clock needs of the voltage of the digital core
 * @fmax_low: the highest rate, in Hz, at the low level
 * @fmax_nominal: the highest rate, in Hz, at the nominal level
 *
 * Anything above needs the high level.
 */
struct clk_vdd {
	unsigned long fmax_low;
	unsigned long fmax_nominal;
};

#ifdef CONFIG_KRAIT_CLOCKS
int clk_vdd_prepare(struct clk_hw *hw);
void clk_vdd_unprepare(struct clk_hw *hw);
int clk_vdd_pre_rate(struct clk_regmap *rclk, unsigned long rate);
void clk_vdd_post_rate(struct clk_regmap *rclk, unsigned long rate);
int devm_clk_vdd_register(struct device *dev);
#else
static inline int clk_vdd_prepare(struct clk_hw *hw)
{
	return 0;
}

static inline void clk_vdd_unprepare(struct clk_hw *hw)
{
}

static inline int clk_vdd_pre_rate(struct clk_regmap *rclk, unsigned long rate)
{
	return 0;
}

static inline void clk_vdd_post_rate(struct clk_regmap *rclk, unsigned long rate)
{
}
#endif

#endif
