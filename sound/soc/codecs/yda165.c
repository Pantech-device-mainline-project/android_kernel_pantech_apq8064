// SPDX-License-Identifier: GPL-2.0-only
/*
 * Yamaha YDA165 (D-4HP3) speaker and headphone amplifier
 *
 * The register settings come from the Pantech vendor driver.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define YDA165_POWER		0x80
#define YDA165_INPUT		0x81
#define   YDA165_INPUT_LINE2_DIFF	BIT(4)
#define YDA165_LIMIT		0x82
#define   YDA165_LIMIT_POWER		GENMASK(7, 4)
#define   YDA165_LIMIT_NG_ATTACK	GENMASK(3, 2)
#define   YDA165_LIMIT_ALC_ATTACK	GENMASK(1, 0)
#define YDA165_SPK_CTRL		0x83
#define YDA165_LINE_VOL		0x84
#define YDA165_SPK_VOL		0x85
#define YDA165_HP_VOL		0x86
#define YDA165_MIXER		0x87
#define   YDA165_MIXER_SPK_LINE1	5
#define   YDA165_MIXER_SPK_LINE2	4
#define   YDA165_MIXER_HP_LINE1		1
#define   YDA165_MIXER_HP_LINE2		0
#define YDA165_STATUS		0x88

/*
 * The settings of the media sounds of the EF52: LINE2, from line outputs, is
 * differential, and the output to the speaker is limited to 800 mW.
 */
static const struct reg_sequence yda165_init[] = {
	{ YDA165_MIXER, 0x00 },
	{ YDA165_POWER, 0x00 },
	{ YDA165_INPUT, YDA165_INPUT_LINE2_DIFF },
	{ YDA165_LIMIT, FIELD_PREP_CONST(YDA165_LIMIT_POWER, 11) |
			FIELD_PREP_CONST(YDA165_LIMIT_NG_ATTACK, 3) |
			FIELD_PREP_CONST(YDA165_LIMIT_ALC_ATTACK, 1) },
	{ YDA165_SPK_CTRL, 0x04 },
	{ YDA165_LINE_VOL, 0x12 },
	{ YDA165_SPK_VOL, 0x5f },
	{ YDA165_HP_VOL, 0x5f },
};

static const char * const yda165_spk_gain_text[] = {
	"16dB", "20dB", "24dB",
};

static SOC_ENUM_SINGLE_DECL(yda165_spk_gain_enum, YDA165_SPK_CTRL, 0,
			    yda165_spk_gain_text);

static const struct snd_kcontrol_new yda165_controls[] = {
	SOC_SINGLE("LINE1 Volume", YDA165_LINE_VOL, 4, 7, 0),
	SOC_SINGLE("LINE2 Volume", YDA165_LINE_VOL, 0, 7, 0),
	SOC_SINGLE("Speaker Volume", YDA165_SPK_VOL, 0, 31, 0),
	SOC_SINGLE("Headphone Volume", YDA165_HP_VOL, 0, 31, 0),
	SOC_SINGLE("Speaker ALC Volume", YDA165_SPK_CTRL, 2, 7, 0),
	SOC_ENUM("Speaker Gain", yda165_spk_gain_enum),
};

static const struct snd_kcontrol_new yda165_spk_line1 =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new yda165_spk_line2 =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new yda165_hp_line1 =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);
static const struct snd_kcontrol_new yda165_hp_line2 =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static int yda165_spk_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kc, int event)
{
	if (event == SND_SOC_DAPM_PRE_PMU)
		msleep(30);
	else
		usleep_range(4000, 4100);

	return 0;
}

/* The amplifiers run as long as an input is on in their mixer */
static const struct snd_soc_dapm_widget yda165_widgets[] = {
	SND_SOC_DAPM_INPUT("LINE1"),
	SND_SOC_DAPM_INPUT("LINE2"),

	SND_SOC_DAPM_SWITCH("Speaker LINE1", SND_SOC_NOPM, 0, 0,
			    &yda165_spk_line1),
	SND_SOC_DAPM_SWITCH("Speaker LINE2", SND_SOC_NOPM, 0, 0,
			    &yda165_spk_line2),
	SND_SOC_DAPM_SWITCH("Headphone LINE1", SND_SOC_NOPM, 0, 0,
			    &yda165_hp_line1),
	SND_SOC_DAPM_SWITCH("Headphone LINE2", SND_SOC_NOPM, 0, 0,
			    &yda165_hp_line2),

	SND_SOC_DAPM_OUT_DRV_E("Speaker Amp LINE1", YDA165_MIXER,
			       YDA165_MIXER_SPK_LINE1, 0, NULL, 0,
			       yda165_spk_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Speaker Amp LINE2", YDA165_MIXER,
			       YDA165_MIXER_SPK_LINE2, 0, NULL, 0,
			       yda165_spk_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUT_DRV("Headphone Amp LINE1", YDA165_MIXER,
			     YDA165_MIXER_HP_LINE1, 0, NULL, 0),
	SND_SOC_DAPM_OUT_DRV("Headphone Amp LINE2", YDA165_MIXER,
			     YDA165_MIXER_HP_LINE2, 0, NULL, 0),

	SND_SOC_DAPM_OUTPUT("SPK"),
	SND_SOC_DAPM_OUTPUT("HP"),
};

static const struct snd_soc_dapm_route yda165_routes[] = {
	{ "Speaker LINE1", "Switch", "LINE1" },
	{ "Speaker LINE2", "Switch", "LINE2" },
	{ "Headphone LINE1", "Switch", "LINE1" },
	{ "Headphone LINE2", "Switch", "LINE2" },
	{ "Speaker Amp LINE1", NULL, "Speaker LINE1" },
	{ "Speaker Amp LINE2", NULL, "Speaker LINE2" },
	{ "Headphone Amp LINE1", NULL, "Headphone LINE1" },
	{ "Headphone Amp LINE2", NULL, "Headphone LINE2" },
	{ "SPK", NULL, "Speaker Amp LINE1" },
	{ "SPK", NULL, "Speaker Amp LINE2" },
	{ "HP", NULL, "Headphone Amp LINE1" },
	{ "HP", NULL, "Headphone Amp LINE2" },
};

static const struct snd_soc_component_driver yda165_component = {
	.controls = yda165_controls,
	.num_controls = ARRAY_SIZE(yda165_controls),
	.dapm_widgets = yda165_widgets,
	.num_dapm_widgets = ARRAY_SIZE(yda165_widgets),
	.dapm_routes = yda165_routes,
	.num_dapm_routes = ARRAY_SIZE(yda165_routes),
};

static bool yda165_volatile_reg(struct device *dev, unsigned int reg)
{
	return reg == YDA165_STATUS;
}

static const struct regmap_config yda165_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = YDA165_STATUS,
	.volatile_reg = yda165_volatile_reg,
	.cache_type = REGCACHE_MAPLE,
};

static int yda165_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regmap *regmap;
	int ret;

	regmap = devm_regmap_init_i2c(client, &yda165_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "Failed to init the regmap\n");

	ret = regmap_multi_reg_write(regmap, yda165_init,
				     ARRAY_SIZE(yda165_init));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set up the chip\n");

	return devm_snd_soc_register_component(dev, &yda165_component, NULL, 0);
}

static const struct of_device_id yda165_of_match[] = {
	{ .compatible = "yamaha,yda165" },
	{ }
};
MODULE_DEVICE_TABLE(of, yda165_of_match);

static const struct i2c_device_id yda165_i2c_id[] = {
	{ "yda165" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, yda165_i2c_id);

static struct i2c_driver yda165_driver = {
	.driver = {
		.name = "yda165",
		.of_match_table = yda165_of_match,
	},
	.probe = yda165_probe,
	.id_table = yda165_i2c_id,
};
module_i2c_driver(yda165_driver);

MODULE_DESCRIPTION("Yamaha YDA165 audio amplifier driver");
MODULE_LICENSE("GPL");
