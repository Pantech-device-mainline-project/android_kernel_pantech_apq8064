// SPDX-License-Identifier: GPL-2.0-only
/*
 * In-cell touch panel of the Pantech VEGA Iron (EF52): 720x1280, DSI command
 * mode, 4 lanes. The name of the controller is not known; it takes standard
 * DCS commands.
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct ef52_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *avdd;
	struct regulator *vddio;
	struct gpio_desc *reset;
	struct gpio_desc *touch_reset;
	struct gpio_descs *vci;
	struct gpio_desc *bl_ctl;
	struct gpio_desc *bl_en;
	bool enabled;
	bool boot_on;		/* as the bootloader left it */
};

static inline struct ef52_panel *to_ef52_panel(struct drm_panel *panel)
{
	return container_of(panel, struct ef52_panel, panel);
}

static void ef52_panel_set_vci(struct ef52_panel *ctx, int value)
{
	unsigned int i;

	for (i = 0; i < ctx->vci->ndescs; i++)
		gpiod_set_value_cansleep(ctx->vci->desc[i], value);
}

static void ef52_panel_power_off(struct ef52_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset, 1);
	gpiod_set_value_cansleep(ctx->bl_ctl, 0);
	ef52_panel_set_vci(ctx, 0);
	regulator_disable(ctx->vddio);
	regulator_disable(ctx->avdd);
}

static void ef52_panel_reset_touch(struct ef52_panel *ctx)
{
	if (ctx->touch_reset) {
		gpiod_set_value_cansleep(ctx->touch_reset, 1);
		msleep(50);
		gpiod_set_value_cansleep(ctx->touch_reset, 0);
	}
}

static int ef52_panel_power_on(struct ef52_panel *ctx)
{
	int ret;

	ret = regulator_enable(ctx->avdd);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	ret = regulator_enable(ctx->vddio);
	if (ret) {
		regulator_disable(ctx->avdd);
		return ret;
	}
	usleep_range(10000, 11000);

	gpiod_set_value_cansleep(ctx->bl_ctl, 1);
	usleep_range(2000, 3000);

	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 11000);
	ef52_panel_set_vci(ctx, 1);
	usleep_range(10000, 11000);

	gpiod_set_value_cansleep(ctx->reset, 1);
	usleep_range(100, 200);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(20000, 21000);
	gpiod_set_value_cansleep(ctx->reset, 1);
	usleep_range(100, 200);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 11000);

	/* The touch controller is in the panel and lost its power with it */
	ef52_panel_reset_touch(ctx);

	return 0;
}

static int ef52_panel_prepare(struct drm_panel *panel)
{
	struct ef52_panel *ctx = to_ef52_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	bool boot_on = ctx->boot_on;
	int ret;

	ctx->boot_on = false;
	if (!boot_on) {
		ret = ef52_panel_power_on(ctx);
		if (ret)
			return ret;
	}

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);

	/* Still lit with the picture of the bootloader: do not blank it */
	if (!boot_on)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x2c);
	/* Adapt the backlight to the content, for moving images */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x03);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	if (dsi_ctx.accum_err)
		ef52_panel_power_off(ctx);

	return dsi_ctx.accum_err;
}

static int ef52_panel_enable(struct drm_panel *panel)
{
	struct ef52_panel *ctx = to_ef52_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	gpiod_set_value_cansleep(ctx->bl_en, 1);
	ctx->enabled = true;

	return 0;
}

static int ef52_panel_disable(struct drm_panel *panel)
{
	struct ef52_panel *ctx = to_ef52_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->enabled = false;
	gpiod_set_value_cansleep(ctx->bl_en, 0);

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 140);

	/* The power is turned off next in any case */
	return 0;
}

static int ef52_panel_unprepare(struct drm_panel *panel)
{
	ef52_panel_power_off(to_ef52_panel(panel));

	return 0;
}

/*
 * The panel times itself at about 60 Hz. The horizontal blanking is not real:
 * it makes the pixel clock that of a link of 498 Mbit/s for each lane. The
 * PLL of the APQ8064 goes in steps of 2 MHz, 12 times this clock has to be one.
 */
static const struct drm_display_mode ef52_panel_mode = {
	.clock = 83000,
	.hdisplay = 720,
	.hsync_start = 720 + 120,
	.hsync_end = 720 + 120 + 120,
	.htotal = 720 + 120 + 120 + 117,
	.vdisplay = 1280,
	.vsync_start = 1280 + 1,
	.vsync_end = 1280 + 1 + 2,
	.vtotal = 1280 + 1 + 2 + 1,
	.width_mm = 62,
	.height_mm = 110,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int ef52_panel_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &ef52_panel_mode);
}

static const struct drm_panel_funcs ef52_panel_funcs = {
	.prepare = ef52_panel_prepare,
	.enable = ef52_panel_enable,
	.disable = ef52_panel_disable,
	.unprepare = ef52_panel_unprepare,
	.get_modes = ef52_panel_get_modes,
};

static int ef52_panel_bl_update_status(struct backlight_device *bl)
{
	struct ef52_panel *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 brightness = backlight_get_brightness(bl);

	/* drm_panel_enable() comes back here */
	if (!ctx->enabled)
		return 0;

	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
					 brightness);

	return dsi_ctx.accum_err;
}

static const struct backlight_ops ef52_panel_bl_ops = {
	.update_status = ef52_panel_bl_update_status,
};

static const struct backlight_properties ef52_panel_bl_props = {
	.type = BACKLIGHT_RAW,
	.brightness = 100,
	.max_brightness = 220,	/* the most that the vendor kernel sets */
};

/* Leaves the panel as it is, for the next probe */
static void ef52_panel_release(struct ef52_panel *ctx)
{
	regulator_disable(ctx->vddio);
	regulator_disable(ctx->avdd);
}

/*
 * The bootloader leaves the panel on with its logo, which stays in the memory
 * of the panel up to the first frame as long as it keeps its power.
 */
static int ef52_panel_take_over(struct ef52_panel *ctx)
{
	unsigned int i;
	int ret;

	ctx->boot_on = !gpiod_get_value_cansleep(ctx->reset) &&
		       gpiod_get_value_cansleep(ctx->bl_en) > 0;

	if (ctx->boot_on) {
		ret = regulator_enable(ctx->avdd);
		if (ret)
			return ret;
		ret = regulator_enable(ctx->vddio);
		if (ret) {
			regulator_disable(ctx->avdd);
			return ret;
		}
	}

	gpiod_direction_output(ctx->reset, !ctx->boot_on);
	for (i = 0; i < ctx->vci->ndescs; i++)
		gpiod_direction_output(ctx->vci->desc[i], ctx->boot_on);
	gpiod_direction_output(ctx->bl_ctl, ctx->boot_on);
	gpiod_direction_output(ctx->bl_en, ctx->boot_on);

	return 0;
}

static int ef52_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ef52_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ef52_panel, panel,
				   &ef52_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ctx->avdd))
		return dev_err_probe(dev, PTR_ERR(ctx->avdd), "failed to get avdd\n");

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio), "failed to get vddio\n");

	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "failed to get reset\n");

	ctx->touch_reset = devm_gpiod_get_optional(dev, "touch-reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->touch_reset))
		return dev_err_probe(dev, PTR_ERR(ctx->touch_reset), "failed to get touch-reset\n");

	ctx->vci = devm_gpiod_get_array(dev, "vci", GPIOD_ASIS);
	if (IS_ERR(ctx->vci))
		return dev_err_probe(dev, PTR_ERR(ctx->vci), "failed to get vci\n");

	ctx->bl_ctl = devm_gpiod_get(dev, "backlight-ctl", GPIOD_ASIS);
	if (IS_ERR(ctx->bl_ctl))
		return dev_err_probe(dev, PTR_ERR(ctx->bl_ctl), "failed to get backlight-ctl\n");

	ctx->bl_en = devm_gpiod_get(dev, "backlight-enable", GPIOD_ASIS);
	if (IS_ERR(ctx->bl_en))
		return dev_err_probe(dev, PTR_ERR(ctx->bl_en), "failed to get backlight-enable\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
							      &ef52_panel_bl_ops,
							      &ef52_panel_bl_props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to register the backlight\n");

	ret = ef52_panel_take_over(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "failed to take the panel over\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		if (ctx->boot_on)
			ef52_panel_release(ctx);
		return dev_err_probe(dev, ret, "failed to attach to the DSI host\n");
	}

	return 0;
}

static void ef52_panel_remove(struct mipi_dsi_device *dsi)
{
	struct ef52_panel *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
	if (ctx->boot_on)
		ef52_panel_power_off(ctx);
}

static const struct of_device_id ef52_panel_of_match[] = {
	{ .compatible = "pantech,ef52-panel" },
	{ }
};
MODULE_DEVICE_TABLE(of, ef52_panel_of_match);

static struct mipi_dsi_driver ef52_panel_driver = {
	.probe = ef52_panel_probe,
	.remove = ef52_panel_remove,
	.driver = {
		.name = "panel-pantech-ef52",
		.of_match_table = ef52_panel_of_match,
	},
};
module_mipi_dsi_driver(ef52_panel_driver);

MODULE_DESCRIPTION("DRM driver for the panel of the Pantech VEGA Iron");
MODULE_LICENSE("GPL");
