// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 Linaro Ltd
 */
#include <linux/module.h>
#include <linux/ulpi/driver.h>
#include <linux/ulpi/regs.h>
#include <linux/phy/phy.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pinctrl/pinctrl-state.h>
#include <linux/delay.h>
#include <linux/clk.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>

#define ULPI_HSIC_CFG		0x30
#define ULPI_HSIC_IO_CAL	0x33

/* The pads of the APQ8064, in the TLMM */
#define HSIC_STROBE_PAD_CTL	0x20c0
#define HSIC_DATA_PAD_CTL	0x20c4
#define HSIC_CAL_PAD_CTL	0x20c8
#define HSIC_CAL_LV_MODE	0x04
#define HSIC_PAD_VAL		0x0a0aaa10	/* LV mode, DCC 2 */

struct qcom_usb_hsic_phy {
	struct ulpi *ulpi;
	struct phy *phy;
	struct pinctrl *pctl;
	struct pinctrl_state *pins_idle;
	struct pinctrl_state *pins_hsic;
	struct regmap *pads;
	struct clk *phy_clk;
	struct clk *cal_clk;
	struct clk *cal_sleep_clk;
};

static int qcom_usb_hsic_phy_power_on(struct phy *phy)
{
	struct qcom_usb_hsic_phy *uphy = phy_get_drvdata(phy);
	struct ulpi *ulpi = uphy->ulpi;
	int ret;

	ret = clk_prepare_enable(uphy->phy_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(uphy->cal_clk);
	if (ret)
		goto err_cal;

	ret = clk_prepare_enable(uphy->cal_sleep_clk);
	if (ret)
		goto err_sleep;

	if (uphy->pads) {
		ret = regmap_write(uphy->pads, HSIC_CAL_PAD_CTL,
				   HSIC_CAL_LV_MODE);
		if (ret)
			goto err_ulpi;
	}

	/* Set periodic calibration interval to ~2.048sec in HSIC_IO_CAL_REG */
	ret = ulpi_write(ulpi, ULPI_HSIC_IO_CAL, 0xff);
	if (ret)
		goto err_ulpi;

	/* Enable periodic IO calibration in HSIC_CFG register */
	ret = ulpi_write(ulpi, ULPI_HSIC_CFG, 0xa8);
	if (ret)
		goto err_ulpi;

	/* Configure pins for HSIC functionality */
	ret = pinctrl_select_state(uphy->pctl, uphy->pins_hsic);
	if (ret)
		goto err_ulpi;

	if (uphy->pads) {
		ret = regmap_write(uphy->pads, HSIC_STROBE_PAD_CTL,
				   HSIC_PAD_VAL);
		if (!ret)
			ret = regmap_write(uphy->pads, HSIC_DATA_PAD_CTL,
					   HSIC_PAD_VAL);
		if (ret)
			goto err_pins;
	}

	 /* Enable HSIC mode in HSIC_CFG register */
	ret = ulpi_write(ulpi, ULPI_SET(ULPI_HSIC_CFG), 0x01);
	if (ret)
		goto err_pins;

	/* Disable auto-resume */
	ret = ulpi_write(ulpi, ULPI_CLR(ULPI_IFC_CTRL),
			 ULPI_IFC_CTRL_AUTORESUME);
	if (ret)
		goto err_pins;

	return ret;
err_pins:
	if (uphy->pins_idle)
		pinctrl_select_state(uphy->pctl, uphy->pins_idle);
err_ulpi:
	clk_disable_unprepare(uphy->cal_sleep_clk);
err_sleep:
	clk_disable_unprepare(uphy->cal_clk);
err_cal:
	clk_disable_unprepare(uphy->phy_clk);
	return ret;
}

static int qcom_usb_hsic_phy_power_off(struct phy *phy)
{
	struct qcom_usb_hsic_phy *uphy = phy_get_drvdata(phy);

	/*
	 * A device signals its connect only once, when it sees an idle bus.
	 * Do not let the lines look like one while there is no host.
	 */
	if (uphy->pins_idle)
		pinctrl_select_state(uphy->pctl, uphy->pins_idle);

	clk_disable_unprepare(uphy->cal_sleep_clk);
	clk_disable_unprepare(uphy->cal_clk);
	clk_disable_unprepare(uphy->phy_clk);

	return 0;
}

static const struct phy_ops qcom_usb_hsic_phy_ops = {
	.power_on = qcom_usb_hsic_phy_power_on,
	.power_off = qcom_usb_hsic_phy_power_off,
	.owner = THIS_MODULE,
};

static int qcom_usb_hsic_phy_probe(struct ulpi *ulpi)
{
	struct qcom_usb_hsic_phy *uphy;
	struct phy_provider *p;
	struct clk *clk;

	uphy = devm_kzalloc_obj(&ulpi->dev, *uphy);
	if (!uphy)
		return -ENOMEM;
	ulpi_set_drvdata(ulpi, uphy);

	uphy->ulpi = ulpi;
	uphy->pctl = devm_pinctrl_get(&ulpi->dev);
	if (IS_ERR(uphy->pctl))
		return PTR_ERR(uphy->pctl);

	/* With an "active" state the default one keeps the lines low */
	uphy->pins_hsic = pinctrl_lookup_state(uphy->pctl, "active");
	if (!IS_ERR(uphy->pins_hsic)) {
		uphy->pins_idle = pinctrl_lookup_state(uphy->pctl,
						       PINCTRL_STATE_DEFAULT);
		if (IS_ERR(uphy->pins_idle))
			return PTR_ERR(uphy->pins_idle);
	} else {
		uphy->pins_hsic = pinctrl_lookup_state(uphy->pctl,
						       PINCTRL_STATE_DEFAULT);
		if (IS_ERR(uphy->pins_hsic))
			return PTR_ERR(uphy->pins_hsic);
	}

	uphy->phy_clk = clk = devm_clk_get(&ulpi->dev, "phy");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	uphy->cal_clk = clk = devm_clk_get(&ulpi->dev, "cal");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	uphy->cal_sleep_clk = clk = devm_clk_get(&ulpi->dev, "cal_sleep");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	if (of_device_is_compatible(ulpi->dev.of_node,
				    "qcom,usb-hsic-phy-apq8064")) {
		uphy->pads = syscon_regmap_lookup_by_phandle(ulpi->dev.of_node,
							     "qcom,pads");
		if (IS_ERR(uphy->pads))
			return PTR_ERR(uphy->pads);
	}

	uphy->phy = devm_phy_create(&ulpi->dev, ulpi->dev.of_node,
				    &qcom_usb_hsic_phy_ops);
	if (IS_ERR(uphy->phy))
		return PTR_ERR(uphy->phy);
	phy_set_drvdata(uphy->phy, uphy);

	p = devm_of_phy_provider_register(&ulpi->dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(p);
}

static const struct of_device_id qcom_usb_hsic_phy_match[] = {
	{ .compatible = "qcom,usb-hsic-phy", },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_usb_hsic_phy_match);

static struct ulpi_driver qcom_usb_hsic_phy_driver = {
	.probe = qcom_usb_hsic_phy_probe,
	.driver = {
		.name = "qcom_usb_hsic_phy",
		.of_match_table = qcom_usb_hsic_phy_match,
	},
};
module_ulpi_driver(qcom_usb_hsic_phy_driver);

MODULE_DESCRIPTION("Qualcomm USB HSIC phy");
MODULE_LICENSE("GPL v2");
