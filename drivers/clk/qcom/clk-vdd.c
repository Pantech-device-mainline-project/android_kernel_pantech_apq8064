// SPDX-License-Identifier: GPL-2.0-only
/*
 * The voltage of the digital core (VDDCX) that the clocks of the Krait SoCs
 * need: each votes for a level while it is prepared, by its rate, and the
 * regulator gets the highest of them.
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/array_size.h>
#include <linux/cleanup.h>
#include <linux/clk-provider.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#include "clk-vdd.h"

/* A clock that does not vote has none of them */
enum {
	CLK_VDD_NONE,
	CLK_VDD_LOW,
	CLK_VDD_NOMINAL,
	CLK_VDD_HIGH,
	CLK_VDD_NUM
};

/* As in the vendor kernel of APQ8064 */
static const int clk_vdd_uV[CLK_VDD_NUM] = {
	[CLK_VDD_NONE]		= 945000,
	[CLK_VDD_LOW]		= 945000,
	[CLK_VDD_NOMINAL]	= 1050000,
	[CLK_VDD_HIGH]		= 1150000,
};

/* A change takes some ms: do not follow the clocks that come and go */
#define CLK_VDD_LOWER_MS	100

static void clk_vdd_lower_work(struct work_struct *work);

static DEFINE_MUTEX(clk_vdd_lock);
static DECLARE_DELAYED_WORK(clk_vdd_work, clk_vdd_lower_work);
static struct regulator *clk_vdd_reg;
static unsigned int clk_vdd_votes[CLK_VDD_NUM];
static unsigned int clk_vdd_level;

/*
 * The clocks that the boot loader left on do not vote. Stay at the highest
 * level until their drivers, some of them modules, have taken them over.
 */
#define CLK_VDD_BOOT_MS		30000

static bool clk_vdd_booted;

static unsigned int clk_vdd_wanted(void)
{
	unsigned int level;

	if (!clk_vdd_booted)
		return CLK_VDD_HIGH;

	for (level = CLK_VDD_NUM - 1; level > CLK_VDD_NONE; level--)
		if (clk_vdd_votes[level])
			break;

	return level;
}

static int clk_vdd_set(unsigned int level)
{
	int ret;

	if (!clk_vdd_reg || level == clk_vdd_level)
		return 0;

	ret = regulator_set_voltage(clk_vdd_reg, clk_vdd_uV[level],
				    clk_vdd_uV[CLK_VDD_HIGH]);
	if (ret) {
		pr_err_ratelimited("clk-vdd: failed to set %d uV: %d\n",
				   clk_vdd_uV[level], ret);
		return ret;
	}

	clk_vdd_level = level;

	return 0;
}

static void clk_vdd_lower_work(struct work_struct *work)
{
	guard(mutex)(&clk_vdd_lock);

	clk_vdd_set(clk_vdd_wanted());
}

/* Up at once, down later */
static int clk_vdd_update(void)
{
	unsigned int level = clk_vdd_wanted();

	if (level > clk_vdd_level)
		return clk_vdd_set(level);
	if (level < clk_vdd_level)
		queue_delayed_work(system_freezable_wq, &clk_vdd_work,
				   msecs_to_jiffies(CLK_VDD_LOWER_MS));

	return 0;
}

static unsigned int clk_vdd_level_of(const struct clk_vdd *vdd,
				     unsigned long rate)
{
	if (rate <= vdd->fmax_low)
		return CLK_VDD_LOW;
	if (rate <= vdd->fmax_nominal)
		return CLK_VDD_NOMINAL;

	return CLK_VDD_HIGH;
}

/* Replace the vote of a clock */
static int clk_vdd_vote(struct clk_regmap *rclk, unsigned int level)
{
	unsigned int old = rclk->vdd_level;
	int ret;

	if (level == old)
		return 0;

	/* Nobody looks at the count of those that do not vote */
	clk_vdd_votes[level]++;
	ret = clk_vdd_update();
	if (ret) {
		clk_vdd_votes[level]--;
		return ret;
	}

	clk_vdd_votes[old]--;
	rclk->vdd_level = level;

	return clk_vdd_update();
}

int clk_vdd_prepare(struct clk_hw *hw)
{
	struct clk_regmap *rclk = to_clk_regmap(hw);

	if (!rclk->vdd)
		return 0;

	guard(mutex)(&clk_vdd_lock);

	return clk_vdd_vote(rclk, clk_vdd_level_of(rclk->vdd,
						   clk_hw_get_rate(hw)));
}
EXPORT_SYMBOL_GPL(clk_vdd_prepare);

void clk_vdd_unprepare(struct clk_hw *hw)
{
	struct clk_regmap *rclk = to_clk_regmap(hw);

	if (!rclk->vdd)
		return;

	guard(mutex)(&clk_vdd_lock);

	clk_vdd_vote(rclk, CLK_VDD_NONE);
}
EXPORT_SYMBOL_GPL(clk_vdd_unprepare);

/* Before the rate of a clock goes up */
int clk_vdd_pre_rate(struct clk_regmap *rclk, unsigned long rate)
{
	unsigned int level;

	if (!rclk->vdd)
		return 0;

	guard(mutex)(&clk_vdd_lock);

	level = clk_vdd_level_of(rclk->vdd, rate);
	if (rclk->vdd_level == CLK_VDD_NONE || level < rclk->vdd_level)
		return 0;

	return clk_vdd_vote(rclk, level);
}
EXPORT_SYMBOL_GPL(clk_vdd_pre_rate);

/* After it went down */
void clk_vdd_post_rate(struct clk_regmap *rclk, unsigned long rate)
{
	if (!rclk->vdd)
		return;

	guard(mutex)(&clk_vdd_lock);

	if (rclk->vdd_level != CLK_VDD_NONE)
		clk_vdd_vote(rclk, clk_vdd_level_of(rclk->vdd, rate));
}
EXPORT_SYMBOL_GPL(clk_vdd_post_rate);

static void clk_vdd_boot_work(struct work_struct *work)
{
	guard(mutex)(&clk_vdd_lock);

	clk_vdd_booted = true;
	clk_vdd_update();
}
static DECLARE_DELAYED_WORK(clk_vdd_booted_work, clk_vdd_boot_work);

static void clk_vdd_unregister(void *data)
{
	cancel_delayed_work_sync(&clk_vdd_booted_work);

	scoped_guard(mutex, &clk_vdd_lock) {
		/* The regulator stays where it is without a consumer */
		clk_vdd_set(CLK_VDD_HIGH);
		clk_vdd_reg = NULL;
		clk_vdd_level = CLK_VDD_NONE;
	}
	cancel_delayed_work_sync(&clk_vdd_work);
}

/**
 * devm_clk_vdd_register - put the votes of the clocks to the regulator
 * @dev: the clock controller of the cores, which has the vddcx-supply
 *
 * The L2 cache gets its clock from there, too, so whoever may ask for less
 * than the nominal level only does so after this.
 */
int devm_clk_vdd_register(struct device *dev)
{
	struct regulator *reg;
	int ret;

	reg = devm_regulator_get_optional(dev, "vddcx");
	if (PTR_ERR_OR_ZERO(reg) == -ENODEV)
		return 0;
	if (IS_ERR(reg))
		return dev_err_probe(dev, PTR_ERR(reg), "failed to get vddcx\n");

	scoped_guard(mutex, &clk_vdd_lock) {
		clk_vdd_reg = reg;
		clk_vdd_level = CLK_VDD_NONE;
		ret = clk_vdd_set(clk_vdd_wanted());
		if (ret) {
			clk_vdd_reg = NULL;
			return ret;
		}
	}

	if (!clk_vdd_booted)
		queue_delayed_work(system_freezable_wq, &clk_vdd_booted_work,
				   msecs_to_jiffies(CLK_VDD_BOOT_MS));

	return devm_add_action_or_reset(dev, clk_vdd_unregister, NULL);
}
EXPORT_SYMBOL_GPL(devm_clk_vdd_register);
