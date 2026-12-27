// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm WCD9310 ("Tabla") audio codec on SLIMbus
 *
 * Copyright (c) 2011-2012, The Linux Foundation. All rights reserved.
 *
 * The tables of controls, widgets and routes and the power sequences are
 * those of the vendor driver; the SLIMbus side follows wcd9335.c.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slimbus.h>
#include <linux/wait.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/tlv.h>
#include "wcd9310.h"

#define WCD9310_MCLK_RATE		12288000

#define WCD9310_RATES	(SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | \
			 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000 | \
			 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_192000)

/* The ports of the interface device: TX1 to TX10, then RX1 to RX7 */
#define WCD9310_NUM_TX_PORTS		10
#define WCD9310_NUM_RX_PORTS		7
#define WCD9310_RX_PORT_START		WCD9310_NUM_TX_PORTS
#define WCD9310_NUM_PORTS		(WCD9310_NUM_TX_PORTS + WCD9310_NUM_RX_PORTS)

#define WCD9310_NUM_INTERPOLATORS	7
#define WCD9310_NUM_DECIMATORS		10
#define WCD9310_NUM_CFILT		3

/* Value of an RX MIX1 input mux that selects SLIM RX1 */
#define WCD9310_RX_MIX1_INP_RX1		5
/* Value of a SLIM TX mux that selects the first decimator it can take */
#define WCD9310_TX_MUX_DEC1		8

/* Water mark at 12 bytes, port on */
#define WCD9310_PORT_CFG_VAL		((2 << 1) | 1)

#define WCD9310_SLIM_IRQ_OVERFLOW	BIT(0)
#define WCD9310_SLIM_IRQ_UNDERFLOW	BIT(1)
#define WCD9310_SLIM_IRQ_PORT_CLOSED	BIT(2)
#define WCD9310_SLIM_CLOSE_TIMEOUT_MS	1000

/* Corner frequency of the high-pass filter of a decimator */
#define CF_MIN_3DB_150HZ		0x2

enum {
	AIF1_PB,
	AIF1_CAP,
	AIF2_PB,
	AIF2_CAP,
	NUM_CODEC_DAIS,
};

struct wcd9310_slim_ch {
	u32 ch_num;
	u16 port;			/* of the interface device */
	u16 shift;			/* among those of its direction */
	struct list_head list;
};

struct wcd9310_dai_data {
	struct list_head slim_ch_list;
	struct slim_stream_config sconfig;
	unsigned int chs[WCD9310_NUM_TX_PORTS];
	struct slim_stream_runtime *sruntime;
	bool connected;			/* the ports, maybe without channels */
	bool running;
	unsigned long closing;		/* RX ports still to report it */
	wait_queue_head_t close_wait;
};

struct wcd9310_hpf_work {
	struct wcd9310_codec *wcd;
	unsigned int decimator;
	u8 cutoff;
	struct delayed_work dwork;
};

struct wcd9310_codec {
	struct device *dev;
	struct slim_device *slim;
	struct slim_device *slim_ifc_dev;
	struct regmap *regmap;
	struct regmap *if_regmap;
	struct regmap_irq_chip_data *irq_data;
	struct snd_soc_component *component;
	struct gpio_desc *reset_gpio;
	struct clk *mclk;

	struct wcd9310_slim_ch rx_chs[WCD9310_NUM_RX_PORTS];
	struct wcd9310_slim_ch tx_chs[WCD9310_NUM_TX_PORTS];
	unsigned int rx_port_value[WCD9310_NUM_RX_PORTS];
	unsigned int tx_port_value[NUM_CODEC_DAIS];
	struct wcd9310_dai_data dai[NUM_CODEC_DAIS];

	struct wcd9310_hpf_work tx_hpf_work[WCD9310_NUM_DECIMATORS];
	unsigned int cfilt_users[WCD9310_NUM_CFILT];
	unsigned int adc_users;
	unsigned int dmic_users[3];
};

static const char * const wcd9310_supplies[] = {
	"vdd-io", "vdd-cp", "vdd-tx", "vdd-rx", "vdd-dig", "vdd-a",
};

struct wcd9310_reg_mask_val {
	u16 reg;
	u8 mask;
	u8 val;
};

static const DECLARE_TLV_DB_SCALE(digital_gain, 0, 1, 0);
static const DECLARE_TLV_DB_SCALE(line_gain, 0, 7, 1);
static const DECLARE_TLV_DB_SCALE(analog_gain, 0, 25, 1);

/* Which of the two directions a SLIMbus port takes its channels from */
static int wcd9310_slim_rx_mux_get(struct snd_kcontrol *kc,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);

	ucontrol->value.enumerated.item[0] = wcd->rx_port_value[w->shift];

	return 0;
}

static int wcd9310_slim_rx_mux_put(struct snd_kcontrol *kc,
				   struct snd_ctl_elem_value *ucontrol)
{
	static const int dai_ids[] = { -1, AIF1_PB, AIF2_PB };
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);
	struct soc_enum *e = (struct soc_enum *)kc->private_value;
	unsigned int val = ucontrol->value.enumerated.item[0];

	if (val >= ARRAY_SIZE(dai_ids))
		return -EINVAL;
	if (val == wcd->rx_port_value[w->shift])
		return 0;

	/* A port is on at most one list */
	list_del_init(&wcd->rx_chs[w->shift].list);
	wcd->rx_port_value[w->shift] = val;
	if (val)
		list_add_tail(&wcd->rx_chs[w->shift].list,
			      &wcd->dai[dai_ids[val]].slim_ch_list);

	snd_soc_dapm_mux_update_power(w->dapm, kc, val, e, NULL);

	return 1;
}

static int wcd9310_slim_tx_mixer_get(struct snd_kcontrol *kc,
				     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kc->private_value;

	ucontrol->value.integer.value[0] =
		!!(wcd->tx_port_value[w->shift] & BIT(mc->shift));

	return 0;
}

static int wcd9310_slim_tx_mixer_put(struct snd_kcontrol *kc,
				     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kc->private_value;
	bool enable = ucontrol->value.integer.value[0];
	u32 bit = BIT(mc->shift);
	int i;

	if (enable == !!(wcd->tx_port_value[w->shift] & bit))
		return 0;

	if (enable) {
		/* A port is on at most one list */
		for (i = 0; i < NUM_CODEC_DAIS; i++)
			if (wcd->tx_port_value[i] & bit)
				return -EBUSY;
		wcd->tx_port_value[w->shift] |= bit;
		list_add_tail(&wcd->tx_chs[mc->shift].list,
			      &wcd->dai[w->shift].slim_ch_list);
	} else {
		wcd->tx_port_value[w->shift] &= ~bit;
		list_del_init(&wcd->tx_chs[mc->shift].list);
	}

	snd_soc_dapm_mixer_update_power(w->dapm, kc, enable, NULL);

	return 1;
}

/* The number in the name of a widget such as "DEC10 MUX" */
static int wcd9310_widget_index(struct snd_soc_dapm_widget *w, unsigned int max)
{
	const char *p = strpbrk(w->name, "123456789");
	unsigned int n;

	if (!p || sscanf(p, "%u", &n) != 1 || n < 1 || n > max)
		return -EINVAL;

	return n - 1;
}

static int wcd9310_put_dec_enum(struct snd_kcontrol *kc,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_dapm_widget *w = snd_soc_dapm_kcontrol_to_widget(kc);
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct soc_enum *e = (struct soc_enum *)kc->private_value;
	unsigned int val = ucontrol->value.enumerated.item[0];
	int dec = wcd9310_widget_index(w, WCD9310_NUM_DECIMATORS);
	bool dmic;

	if (dec < 0 || val >= e->items)
		return -EINVAL;

	/* Item 1 is a DMIC on DEC1 to DEC6, items 1 and 2 are on the others */
	dmic = val == 1 || (dec >= 6 && val == 2);
	snd_soc_component_update_bits(comp, WCD9310_CDC_TX1_MUX_CTL + 8 * dec,
				      0x1, dmic);

	return snd_soc_dapm_put_enum_double(kc, ucontrol);
}

/* The bandgap and the clock buffer on MCLK */
static int wcd9310_mclk_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		ret = clk_prepare_enable(wcd->mclk);
		if (ret)
			return ret;

		snd_soc_component_update_bits(comp, WCD9310_BIAS_CENTRAL_BG_CTL,
					      0x80, 0x80);
		snd_soc_component_update_bits(comp, WCD9310_BIAS_CENTRAL_BG_CTL,
					      0x04, 0x04);
		snd_soc_component_update_bits(comp, WCD9310_BIAS_CENTRAL_BG_CTL,
					      0x01, 0x01);
		usleep_range(1000, 1100);
		snd_soc_component_update_bits(comp, WCD9310_BIAS_CENTRAL_BG_CTL,
					      0x80, 0x00);

		snd_soc_component_update_bits(comp, WCD9310_CLK_BUFF_EN1,
					      0x08, 0x00);
		snd_soc_component_update_bits(comp, WCD9310_CLK_BUFF_EN1,
					      0x01, 0x01);
		snd_soc_component_update_bits(comp, WCD9310_CLK_BUFF_EN2,
					      0x02, 0x00);
		snd_soc_component_update_bits(comp, WCD9310_CLK_BUFF_EN2,
					      0x04, 0x04);
		snd_soc_component_update_bits(comp, WCD9310_CDC_CLK_MCLK_CTL,
					      0x01, 0x01);
		usleep_range(50, 100);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, WCD9310_CLK_BUFF_EN2,
					      0x04, 0x00);
		usleep_range(50, 100);
		snd_soc_component_update_bits(comp, WCD9310_CLK_BUFF_EN2,
					      0x02, 0x02);
		snd_soc_component_update_bits(comp, WCD9310_CLK_BUFF_EN1,
					      0x05, 0x00);
		usleep_range(50, 100);
		snd_soc_component_write(comp, WCD9310_BIAS_CENTRAL_BG_CTL,
					0x50);
		clk_disable_unprepare(wcd->mclk);
		break;
	}

	return 0;
}

static int wcd9310_codec_enable_ldo_h(struct snd_soc_dapm_widget *w,
				      struct snd_kcontrol *kc, int event)
{
	usleep_range(1000, 1100);

	return 0;
}

static int wcd9310_codec_enable_rx_bias(struct snd_soc_dapm_widget *w,
					struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	/* Without the delay the outputs tick */
	msleep(40);
	snd_soc_component_update_bits(comp, WCD9310_RX_COM_BIAS, 0x80,
				      event == SND_SOC_DAPM_PRE_PMU ? 0x80 : 0);

	return 0;
}

static int wcd9310_codec_enable_charge_pump(struct snd_soc_dapm_widget *w,
					    struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		usleep_range(15000, 15100);
		snd_soc_component_update_bits(comp, WCD9310_CDC_CLK_OTHR_CTL,
					      0x01, 0x01);
		snd_soc_component_update_bits(comp, WCD9310_CDC_CLSG_CTL,
					      0x08, 0x08);
		usleep_range(200, 250);
		snd_soc_component_update_bits(comp, WCD9310_CP_STATIC,
					      0x10, 0x00);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		snd_soc_component_update_bits(comp, WCD9310_CDC_CLK_OTHR_RESET_CTL,
					      0x10, 0x10);
		usleep_range(20, 30);
		snd_soc_component_update_bits(comp, WCD9310_CP_STATIC,
					      0x08, 0x08);
		snd_soc_component_update_bits(comp, WCD9310_CP_STATIC,
					      0x10, 0x10);
		snd_soc_component_update_bits(comp, WCD9310_CDC_CLSG_CTL,
					      0x08, 0x00);
		snd_soc_component_update_bits(comp, WCD9310_CDC_CLK_OTHR_CTL,
					      0x01, 0x00);
		snd_soc_component_update_bits(comp, WCD9310_CDC_CLK_OTHR_RESET_CTL,
					      0x10, 0x00);
		snd_soc_component_update_bits(comp, WCD9310_CP_STATIC,
					      0x08, 0x00);
		break;
	}

	return 0;
}

static int wcd9310_codec_enable_adc(struct snd_soc_dapm_widget *w,
				    struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);
	u8 init = w->shift == 7 ? BIT(7) : BIT(6);
	u16 reg;

	switch (w->reg) {
	case WCD9310_TX_1_2_EN:
		reg = WCD9310_TX_1_2_TEST_CTL;
		break;
	case WCD9310_TX_3_4_EN:
		reg = WCD9310_TX_3_4_TEST_CTL;
		break;
	case WCD9310_TX_5_6_EN:
		reg = WCD9310_TX_5_6_TEST_CTL;
		break;
	default:
		return -EINVAL;
	}

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (wcd->adc_users++ == 0)
			snd_soc_component_update_bits(comp,
						      WCD9310_CDC_CLK_OTHR_CTL, 0x2, 0x2);
		snd_soc_component_update_bits(comp, reg, init, init);
		break;
	case SND_SOC_DAPM_POST_PMU:
		snd_soc_component_update_bits(comp, reg, init, 0);
		break;
	case SND_SOC_DAPM_POST_PMD:
		if (--wcd->adc_users == 0)
			snd_soc_component_update_bits(comp,
						      WCD9310_CDC_CLK_OTHR_CTL, 0x2, 0);
		break;
	}

	return 0;
}

/* DMIC1 and 2, 3 and 4, 5 and 6 share a clock */
static int wcd9310_codec_enable_dmic(struct snd_soc_dapm_widget *w,
				     struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);
	int pair = wcd9310_widget_index(w, 6);
	u8 en;

	if (pair < 0)
		return pair;
	pair /= 2;
	en = 1 << (2 * pair);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (wcd->dmic_users[pair]++ == 0)
			snd_soc_component_update_bits(comp,
						      WCD9310_CDC_CLK_DMIC_CTL, en, en);
		break;
	case SND_SOC_DAPM_POST_PMD:
		if (--wcd->dmic_users[pair] == 0)
			snd_soc_component_update_bits(comp,
						      WCD9310_CDC_CLK_DMIC_CTL, en, 0);
		break;
	}

	return 0;
}

/*
 * A microphone bias, "MIC BIASn External" or "MIC BIASn Internal1..3": the
 * internal ones also switch a bias resistor of the codec onto the input.
 */
static int wcd9310_codec_enable_micbias(struct snd_soc_dapm_widget *w,
					struct snd_kcontrol *kc, int event)
{
	static const u16 cfilt_reg[WCD9310_NUM_CFILT] = {
		WCD9310_MICB_CFILT_1_CTL, WCD9310_MICB_CFILT_2_CTL,
		WCD9310_MICB_CFILT_3_CTL,
	};
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);
	u8 on = 0, off = 0;
	unsigned int cfilt;
	u16 rbias;

	switch (w->reg) {
	case WCD9310_MICB_1_CTL:
		rbias = WCD9310_MICB_1_INT_RBIAS;
		break;
	case WCD9310_MICB_2_CTL:
		rbias = WCD9310_MICB_2_INT_RBIAS;
		break;
	case WCD9310_MICB_3_CTL:
		rbias = WCD9310_MICB_3_INT_RBIAS;
		break;
	case WCD9310_MICB_4_CTL:
		rbias = WCD9310_MICB_4_INT_RBIAS;
		break;
	default:
		return -EINVAL;
	}

	/* The filter that wcd9310_micbias_init() selected */
	cfilt = (snd_soc_component_read(comp, w->reg) >> 5) & 0x3;
	if (cfilt >= WCD9310_NUM_CFILT)
		return -EINVAL;

	if (strstr(w->name, "Internal1")) {
		on = 0xe0;
		off = 0x80;
	} else if (strstr(w->name, "Internal2")) {
		on = 0x1c;
		off = 0x10;
	} else if (strstr(w->name, "Internal3")) {
		on = 0x03;
		off = 0x02;
	}

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, w->reg, 0x0e, 0x0a);
		if (wcd->cfilt_users[cfilt]++ == 0)
			snd_soc_component_update_bits(comp, cfilt_reg[cfilt],
						      0x80, 0x80);
		snd_soc_component_update_bits(comp, rbias, on, on);
		break;
	case SND_SOC_DAPM_POST_PMU:
		msleep(20);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, rbias, off, 0);
		if (--wcd->cfilt_users[cfilt] == 0)
			snd_soc_component_update_bits(comp, cfilt_reg[cfilt],
						      0x80, 0);
		break;
	}

	return 0;
}

static void wcd9310_tx_hpf_work(struct work_struct *work)
{
	struct wcd9310_hpf_work *hpf =
		container_of(to_delayed_work(work), struct wcd9310_hpf_work,
			     dwork);

	snd_soc_component_update_bits(hpf->wcd->component,
				      WCD9310_CDC_TX1_MUX_CTL + 8 * hpf->decimator,
				0x30, hpf->cutoff << 4);
}

/*
 * A decimator, "DECn MUX": the widget switches its clock. Reset it, keep it
 * muted while it powers up, and run its high-pass filter at 150 Hz for the
 * first 300 ms so that the DC of the input settles fast.
 */
static int wcd9310_codec_enable_dec(struct snd_soc_dapm_widget *w,
				    struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);
	int dec = wcd9310_widget_index(w, WCD9310_NUM_DECIMATORS);
	u16 reset_reg, cfg_reg, mux_reg, gain_reg;
	struct wcd9310_hpf_work *hpf;

	if (dec < 0)
		return dec;

	hpf = &wcd->tx_hpf_work[dec];
	reset_reg = WCD9310_CDC_CLK_TX_RESET_B1_CTL + dec / 8;
	cfg_reg = WCD9310_CDC_TX1_VOL_CTL_CFG + 8 * dec;
	mux_reg = WCD9310_CDC_TX1_MUX_CTL + 8 * dec;
	gain_reg = WCD9310_CDC_TX1_VOL_CTL_GAIN + 8 * dec;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, cfg_reg, 0x01, 0x01);

		snd_soc_component_update_bits(comp, reset_reg,
					      BIT(w->shift), BIT(w->shift));
		snd_soc_component_update_bits(comp, reset_reg,
					      BIT(w->shift), 0);

		hpf->cutoff = (snd_soc_component_read(comp, mux_reg) >> 4) & 0x3;
		snd_soc_component_update_bits(comp, mux_reg, 0x38,
					      CF_MIN_3DB_150HZ << 4);
		break;
	case SND_SOC_DAPM_POST_PMU:
		snd_soc_component_update_bits(comp, cfg_reg, 0x01, 0x00);

		if (hpf->cutoff != CF_MIN_3DB_150HZ)
			schedule_delayed_work(&hpf->dwork,
					      msecs_to_jiffies(300));
		/* The digital gain only takes once the decimator runs */
		snd_soc_component_write(comp, gain_reg,
					snd_soc_component_read(comp, gain_reg));
		break;
	case SND_SOC_DAPM_PRE_PMD:
		snd_soc_component_update_bits(comp, cfg_reg, 0x01, 0x01);
		cancel_delayed_work_sync(&hpf->dwork);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, mux_reg, 0x38,
					      0x08 | hpf->cutoff << 4);
		break;
	}

	return 0;
}

static int wcd9310_codec_reset_interpolator(struct snd_soc_dapm_widget *w,
					    struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	u16 gain_reg = WCD9310_CDC_RX1_VOL_CTL_B2_CTL + 8 * w->shift;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9310_CDC_CLK_RX_RESET_CTL,
					      BIT(w->shift), BIT(w->shift));
		snd_soc_component_update_bits(comp, WCD9310_CDC_CLK_RX_RESET_CTL,
					      BIT(w->shift), 0);
		break;
	case SND_SOC_DAPM_POST_PMU:
		/* The digital gain only takes once the interpolator runs */
		snd_soc_component_write(comp, gain_reg,
					snd_soc_component_read(comp, gain_reg));
		break;
	}

	return 0;
}

static int wcd9310_dac_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	snd_soc_component_update_bits(comp, w->reg, 0x40,
				      event == SND_SOC_DAPM_PRE_PMU ? 0x40 : 0);

	return 0;
}

static int wcd9310_hph_pa_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kc, int event)
{
	usleep_range(10000, 10100);

	return 0;
}

static int wcd9310_ear_pa_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, WCD9310_RX_EAR_EN,
					      0x50, 0x50);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		snd_soc_component_update_bits(comp, WCD9310_RX_EAR_EN, 0x10, 0);
		snd_soc_component_update_bits(comp, WCD9310_RX_EAR_EN, 0x40, 0);
		break;
	}

	return 0;
}

static int wcd9310_codec_enable_lineout(struct snd_soc_dapm_widget *w,
					struct snd_kcontrol *kc, int event)
{
	static const u16 gain_reg[] = {
		WCD9310_RX_LINE_1_GAIN, WCD9310_RX_LINE_2_GAIN,
		WCD9310_RX_LINE_3_GAIN, WCD9310_RX_LINE_4_GAIN,
		WCD9310_RX_LINE_5_GAIN,
	};
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(comp, gain_reg[w->shift],
					      0x40, 0x40);
		break;
	case SND_SOC_DAPM_POST_PMU:
		usleep_range(16, 32);
		break;
	case SND_SOC_DAPM_POST_PMD:
		snd_soc_component_update_bits(comp, gain_reg[w->shift],
					      0x40, 0);
		break;
	}

	return 0;
}

static int wcd9310_slim_start(struct wcd9310_dai_data *dai)
{
	int ret;

	if (!dai->connected) {
		ret = slim_stream_prepare(dai->sruntime, &dai->sconfig);
		if (ret)
			return ret;
		dai->connected = true;
	}

	WRITE_ONCE(dai->closing, 0);
	ret = slim_stream_enable(dai->sruntime);
	dai->running = !ret;

	return ret;
}

static void wcd9310_slim_irq_enable(struct wcd9310_codec *wcd,
				    unsigned long ports)
{
	unsigned int port;

	for_each_set_bit(port, &ports, WCD9310_NUM_PORTS)
		regmap_set_bits(wcd->if_regmap,
				WCD9310_SLIM_PGD_PORT_INT_EN0 + port / 8,
				BIT(port % 8));
}

static void wcd9310_slim_stop(struct wcd9310_codec *wcd,
			      struct wcd9310_dai_data *dai)
{
	if (!dai->running)
		return;

	WRITE_ONCE(dai->closing,
		   dai->sconfig.port_mask >> WCD9310_RX_PORT_START);
	/* An overflow may have turned them off */
	wcd9310_slim_irq_enable(wcd, dai->sconfig.port_mask);
	slim_stream_disable(dai->sruntime);
	dai->running = false;
}

/*
 * An RX port only closes once the channel is out of the frame. One that is
 * disconnected before that may report an underflow, so wait for its interrupt.
 */
static void wcd9310_slim_disconnect(struct wcd9310_codec *wcd,
				    struct wcd9310_dai_data *dai)
{
	if (!dai->connected || dai->running)
		return;

	if (!wait_event_timeout(dai->close_wait, !READ_ONCE(dai->closing),
				msecs_to_jiffies(WCD9310_SLIM_CLOSE_TIMEOUT_MS)))
		dev_err(wcd->dev, "RX ports %#lx did not close\n", dai->closing);

	slim_stream_unprepare(dai->sruntime);
	dai->connected = false;
}

static int wcd9310_codec_enable_slimrx(struct snd_soc_dapm_widget *w,
				       struct snd_kcontrol *kc, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(comp);

	/* The AFE port has stopped by now */
	wcd9310_slim_disconnect(wcd, &wcd->dai[w->shift]);

	return 0;
}

static const char * const slim_rx_mux_text[] = {
	"ZERO", "AIF1_PB", "AIF2_PB",
};

static const char * const rx_mix1_text[] = {
	"ZERO", "SRC1", "SRC2", "IIR1", "IIR2", "RX1", "RX2", "RX3", "RX4",
	"RX5", "RX6", "RX7",
};

static const char * const rx_mix2_text[] = {
	"ZERO", "SRC1", "SRC2", "IIR1", "IIR2",
};

static const char * const rx_dsm_text[] = {
	"CIC_OUT", "DSM_INV",
};

static const char * const sb_tx1_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC1",
};

static const char * const sb_tx2_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC2",
};

static const char * const sb_tx3_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC3",
};

static const char * const sb_tx4_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC4",
};

static const char * const sb_tx5_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC5",
};

static const char * const sb_tx6_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC6",
};

static const char * const sb_tx7_to_tx10_mux_text[] = {
	"ZERO", "RMIX1", "RMIX2", "RMIX3", "RMIX4", "RMIX5", "RMIX6", "RMIX7",
	"DEC1", "DEC2", "DEC3", "DEC4", "DEC5", "DEC6", "DEC7", "DEC8", "DEC9",
	"DEC10",
};

static const char * const dec1_mux_text[] = {
	"ZERO", "DMIC1", "ADC6",
};

static const char * const dec2_mux_text[] = {
	"ZERO", "DMIC2", "ADC5",
};

static const char * const dec3_mux_text[] = {
	"ZERO", "DMIC3", "ADC4",
};

static const char * const dec4_mux_text[] = {
	"ZERO", "DMIC4", "ADC3",
};

static const char * const dec5_mux_text[] = {
	"ZERO", "DMIC5", "ADC2",
};

static const char * const dec6_mux_text[] = {
	"ZERO", "DMIC6", "ADC1",
};

static const char * const dec7_mux_text[] = {
	"ZERO", "DMIC1", "DMIC6", "ADC1", "ADC6", "ANC1_FB", "ANC2_FB",
};

static const char * const dec8_mux_text[] = {
	"ZERO", "DMIC2", "DMIC5", "ADC2", "ADC5",
};

static const char * const dec9_mux_text[] = {
	"ZERO", "DMIC4", "DMIC5", "ADC2", "ADC3", "ADCMB", "ANC1_FB",
	"ANC2_FB",
};

static const char * const dec10_mux_text[] = {
	"ZERO", "DMIC3", "DMIC6", "ADC1", "ADC4", "ADCMB", "ANC1_FB",
	"ANC2_FB",
};

static const char * const iir_inp1_text[] = {
	"ZERO", "DEC1", "DEC2", "DEC3", "DEC4", "DEC5", "DEC6", "DEC7", "DEC8",
	"DEC9", "DEC10", "RX1", "RX2", "RX3", "RX4", "RX5", "RX6", "RX7",
};

static const char * const cf_text[] = {
	"MIN_3DB_4Hz", "MIN_3DB_75Hz", "MIN_3DB_150Hz",
};

static const char * const ear_pa_gain_text[] = {
	"POS_6_DB", "POS_2_DB",
};

static const unsigned int ear_pa_gain_values[] = { 0, 4 };

static SOC_VALUE_ENUM_SINGLE_DECL(ear_pa_gain_enum, WCD9310_RX_EAR_GAIN, 5, 0x7,
				  ear_pa_gain_text, ear_pa_gain_values);
static SOC_ENUM_SINGLE_DECL(cf_dec1_enum, WCD9310_CDC_TX1_MUX_CTL, 4, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_dec2_enum, WCD9310_CDC_TX2_MUX_CTL, 4, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_dec3_enum, WCD9310_CDC_TX3_MUX_CTL, 4, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_dec4_enum, WCD9310_CDC_TX4_MUX_CTL, 4, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_dec5_enum, WCD9310_CDC_TX5_MUX_CTL, 4, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_dec6_enum, WCD9310_CDC_TX6_MUX_CTL, 4, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_dec7_enum, WCD9310_CDC_TX7_MUX_CTL, 4, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_dec8_enum, WCD9310_CDC_TX8_MUX_CTL, 4, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_dec9_enum, WCD9310_CDC_TX9_MUX_CTL, 4, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_dec10_enum, WCD9310_CDC_TX10_MUX_CTL, 4,
			    cf_text);
static SOC_ENUM_SINGLE_DECL(cf_rxmix1_enum, WCD9310_CDC_RX1_B4_CTL, 1, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_rxmix2_enum, WCD9310_CDC_RX2_B4_CTL, 1, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_rxmix3_enum, WCD9310_CDC_RX3_B4_CTL, 1, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_rxmix4_enum, WCD9310_CDC_RX4_B4_CTL, 1, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_rxmix5_enum, WCD9310_CDC_RX5_B4_CTL, 1, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_rxmix6_enum, WCD9310_CDC_RX6_B4_CTL, 1, cf_text);
static SOC_ENUM_SINGLE_DECL(cf_rxmix7_enum, WCD9310_CDC_RX7_B4_CTL, 1, cf_text);

static SOC_ENUM_SINGLE_DECL(rx1_mix1_inp1_enum, WCD9310_CDC_CONN_RX1_B1_CTL, 0,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx1_mix1_inp2_enum, WCD9310_CDC_CONN_RX1_B1_CTL, 4,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx2_mix1_inp1_enum, WCD9310_CDC_CONN_RX2_B1_CTL, 0,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx2_mix1_inp2_enum, WCD9310_CDC_CONN_RX2_B1_CTL, 4,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx3_mix1_inp1_enum, WCD9310_CDC_CONN_RX3_B1_CTL, 0,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx3_mix1_inp2_enum, WCD9310_CDC_CONN_RX3_B1_CTL, 4,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx4_mix1_inp1_enum, WCD9310_CDC_CONN_RX4_B1_CTL, 0,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx4_mix1_inp2_enum, WCD9310_CDC_CONN_RX4_B1_CTL, 4,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx5_mix1_inp1_enum, WCD9310_CDC_CONN_RX5_B1_CTL, 0,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx5_mix1_inp2_enum, WCD9310_CDC_CONN_RX5_B1_CTL, 4,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx6_mix1_inp1_enum, WCD9310_CDC_CONN_RX6_B1_CTL, 0,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx6_mix1_inp2_enum, WCD9310_CDC_CONN_RX6_B1_CTL, 4,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx7_mix1_inp1_enum, WCD9310_CDC_CONN_RX7_B1_CTL, 0,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx7_mix1_inp2_enum, WCD9310_CDC_CONN_RX7_B1_CTL, 4,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx1_mix1_inp3_enum, WCD9310_CDC_CONN_RX1_B2_CTL, 0,
			    rx_mix1_text);
static SOC_ENUM_SINGLE_DECL(rx1_mix2_inp1_enum, WCD9310_CDC_CONN_RX1_B3_CTL, 0,
			    rx_mix2_text);
static SOC_ENUM_SINGLE_DECL(rx1_mix2_inp2_enum, WCD9310_CDC_CONN_RX1_B3_CTL, 3,
			    rx_mix2_text);
static SOC_ENUM_SINGLE_DECL(rx2_mix2_inp1_enum, WCD9310_CDC_CONN_RX2_B3_CTL, 0,
			    rx_mix2_text);
static SOC_ENUM_SINGLE_DECL(rx2_mix2_inp2_enum, WCD9310_CDC_CONN_RX2_B3_CTL, 3,
			    rx_mix2_text);
static SOC_ENUM_SINGLE_DECL(rx3_mix2_inp1_enum, WCD9310_CDC_CONN_RX3_B3_CTL, 0,
			    rx_mix2_text);
static SOC_ENUM_SINGLE_DECL(rx3_mix2_inp2_enum, WCD9310_CDC_CONN_RX3_B3_CTL, 3,
			    rx_mix2_text);
static SOC_ENUM_SINGLE_DECL(sb_tx1_enum, WCD9310_CDC_CONN_TX_SB_B1_CTL, 0,
			    sb_tx1_mux_text);
static SOC_ENUM_SINGLE_DECL(sb_tx2_enum, WCD9310_CDC_CONN_TX_SB_B2_CTL, 0,
			    sb_tx2_mux_text);
static SOC_ENUM_SINGLE_DECL(sb_tx3_enum, WCD9310_CDC_CONN_TX_SB_B3_CTL, 0,
			    sb_tx3_mux_text);
static SOC_ENUM_SINGLE_DECL(sb_tx4_enum, WCD9310_CDC_CONN_TX_SB_B4_CTL, 0,
			    sb_tx4_mux_text);
static SOC_ENUM_SINGLE_DECL(sb_tx5_enum, WCD9310_CDC_CONN_TX_SB_B5_CTL, 0,
			    sb_tx5_mux_text);
static SOC_ENUM_SINGLE_DECL(sb_tx6_enum, WCD9310_CDC_CONN_TX_SB_B6_CTL, 0,
			    sb_tx6_mux_text);
static SOC_ENUM_SINGLE_DECL(sb_tx7_enum, WCD9310_CDC_CONN_TX_SB_B7_CTL, 0,
			    sb_tx7_to_tx10_mux_text);
static SOC_ENUM_SINGLE_DECL(sb_tx8_enum, WCD9310_CDC_CONN_TX_SB_B8_CTL, 0,
			    sb_tx7_to_tx10_mux_text);
static SOC_ENUM_SINGLE_DECL(sb_tx9_enum, WCD9310_CDC_CONN_TX_SB_B9_CTL, 0,
			    sb_tx7_to_tx10_mux_text);
static SOC_ENUM_SINGLE_DECL(sb_tx10_enum, WCD9310_CDC_CONN_TX_SB_B10_CTL, 0,
			    sb_tx7_to_tx10_mux_text);
static SOC_ENUM_SINGLE_DECL(iir1_inp1_enum, WCD9310_CDC_CONN_EQ1_B1_CTL, 0,
			    iir_inp1_text);
static SOC_ENUM_SINGLE_DECL(iir2_inp1_enum, WCD9310_CDC_CONN_EQ2_B1_CTL, 0,
			    iir_inp1_text);

static SOC_ENUM_SINGLE_DECL(rx4_dsm_enum, WCD9310_CDC_RX4_B6_CTL, 4,
			    rx_dsm_text);
static SOC_ENUM_SINGLE_DECL(rx6_dsm_enum, WCD9310_CDC_RX6_B6_CTL, 4,
			    rx_dsm_text);
static SOC_ENUM_SINGLE_DECL(dec1_enum, WCD9310_CDC_CONN_TX_B1_CTL, 0,
			    dec1_mux_text);
static SOC_ENUM_SINGLE_DECL(dec2_enum, WCD9310_CDC_CONN_TX_B1_CTL, 2,
			    dec2_mux_text);
static SOC_ENUM_SINGLE_DECL(dec3_enum, WCD9310_CDC_CONN_TX_B1_CTL, 4,
			    dec3_mux_text);
static SOC_ENUM_SINGLE_DECL(dec4_enum, WCD9310_CDC_CONN_TX_B1_CTL, 6,
			    dec4_mux_text);
static SOC_ENUM_SINGLE_DECL(dec5_enum, WCD9310_CDC_CONN_TX_B2_CTL, 0,
			    dec5_mux_text);
static SOC_ENUM_SINGLE_DECL(dec6_enum, WCD9310_CDC_CONN_TX_B2_CTL, 2,
			    dec6_mux_text);
static SOC_ENUM_SINGLE_DECL(dec7_enum, WCD9310_CDC_CONN_TX_B2_CTL, 4,
			    dec7_mux_text);
static SOC_ENUM_SINGLE_DECL(dec8_enum, WCD9310_CDC_CONN_TX_B3_CTL, 0,
			    dec8_mux_text);
static SOC_ENUM_SINGLE_DECL(dec9_enum, WCD9310_CDC_CONN_TX_B3_CTL, 3,
			    dec9_mux_text);
static SOC_ENUM_SINGLE_DECL(dec10_enum, WCD9310_CDC_CONN_TX_B4_CTL, 0,
			    dec10_mux_text);
static SOC_ENUM_SINGLE_VIRT_DECL(slim_rx_enum, slim_rx_mux_text);

static const struct snd_kcontrol_new rx1_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX1 MIX1 INP1 Mux", rx1_mix1_inp1_enum);
static const struct snd_kcontrol_new rx1_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX1 MIX1 INP2 Mux", rx1_mix1_inp2_enum);
static const struct snd_kcontrol_new rx2_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX2 MIX1 INP1 Mux", rx2_mix1_inp1_enum);
static const struct snd_kcontrol_new rx2_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX2 MIX1 INP2 Mux", rx2_mix1_inp2_enum);
static const struct snd_kcontrol_new rx3_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX3 MIX1 INP1 Mux", rx3_mix1_inp1_enum);
static const struct snd_kcontrol_new rx3_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX3 MIX1 INP2 Mux", rx3_mix1_inp2_enum);
static const struct snd_kcontrol_new rx4_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX4 MIX1 INP1 Mux", rx4_mix1_inp1_enum);
static const struct snd_kcontrol_new rx4_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX4 MIX1 INP2 Mux", rx4_mix1_inp2_enum);
static const struct snd_kcontrol_new rx5_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX5 MIX1 INP1 Mux", rx5_mix1_inp1_enum);
static const struct snd_kcontrol_new rx5_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX5 MIX1 INP2 Mux", rx5_mix1_inp2_enum);
static const struct snd_kcontrol_new rx6_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX6 MIX1 INP1 Mux", rx6_mix1_inp1_enum);
static const struct snd_kcontrol_new rx6_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX6 MIX1 INP2 Mux", rx6_mix1_inp2_enum);
static const struct snd_kcontrol_new rx7_mix1_inp1_mux =
	SOC_DAPM_ENUM("RX7 MIX1 INP1 Mux", rx7_mix1_inp1_enum);
static const struct snd_kcontrol_new rx7_mix1_inp2_mux =
	SOC_DAPM_ENUM("RX7 MIX1 INP2 Mux", rx7_mix1_inp2_enum);
static const struct snd_kcontrol_new rx1_mix1_inp3_mux =
	SOC_DAPM_ENUM("RX1 MIX1 INP3 Mux", rx1_mix1_inp3_enum);
static const struct snd_kcontrol_new rx1_mix2_inp1_mux =
	SOC_DAPM_ENUM("RX1 MIX2 INP1 Mux", rx1_mix2_inp1_enum);
static const struct snd_kcontrol_new rx1_mix2_inp2_mux =
	SOC_DAPM_ENUM("RX1 MIX2 INP2 Mux", rx1_mix2_inp2_enum);
static const struct snd_kcontrol_new rx2_mix2_inp1_mux =
	SOC_DAPM_ENUM("RX2 MIX2 INP1 Mux", rx2_mix2_inp1_enum);
static const struct snd_kcontrol_new rx2_mix2_inp2_mux =
	SOC_DAPM_ENUM("RX2 MIX2 INP2 Mux", rx2_mix2_inp2_enum);
static const struct snd_kcontrol_new rx3_mix2_inp1_mux =
	SOC_DAPM_ENUM("RX3 MIX2 INP1 Mux", rx3_mix2_inp1_enum);
static const struct snd_kcontrol_new rx3_mix2_inp2_mux =
	SOC_DAPM_ENUM("RX3 MIX2 INP2 Mux", rx3_mix2_inp2_enum);
static const struct snd_kcontrol_new sb_tx1_mux =
	SOC_DAPM_ENUM("SLIM TX1 MUX Mux", sb_tx1_enum);
static const struct snd_kcontrol_new sb_tx2_mux =
	SOC_DAPM_ENUM("SLIM TX2 MUX Mux", sb_tx2_enum);
static const struct snd_kcontrol_new sb_tx3_mux =
	SOC_DAPM_ENUM("SLIM TX3 MUX Mux", sb_tx3_enum);
static const struct snd_kcontrol_new sb_tx4_mux =
	SOC_DAPM_ENUM("SLIM TX4 MUX Mux", sb_tx4_enum);
static const struct snd_kcontrol_new sb_tx5_mux =
	SOC_DAPM_ENUM("SLIM TX5 MUX Mux", sb_tx5_enum);
static const struct snd_kcontrol_new sb_tx6_mux =
	SOC_DAPM_ENUM("SLIM TX6 MUX Mux", sb_tx6_enum);
static const struct snd_kcontrol_new sb_tx7_mux =
	SOC_DAPM_ENUM("SLIM TX7 MUX Mux", sb_tx7_enum);
static const struct snd_kcontrol_new sb_tx8_mux =
	SOC_DAPM_ENUM("SLIM TX8 MUX Mux", sb_tx8_enum);
static const struct snd_kcontrol_new sb_tx9_mux =
	SOC_DAPM_ENUM("SLIM TX9 MUX Mux", sb_tx9_enum);
static const struct snd_kcontrol_new sb_tx10_mux =
	SOC_DAPM_ENUM("SLIM TX10 MUX Mux", sb_tx10_enum);
static const struct snd_kcontrol_new iir1_inp1_mux =
	SOC_DAPM_ENUM("IIR1 INP1 MUX Mux", iir1_inp1_enum);
static const struct snd_kcontrol_new iir2_inp1_mux =
	SOC_DAPM_ENUM("IIR2 INP1 MUX Mux", iir2_inp1_enum);
static const struct snd_kcontrol_new rx4_dsm_mux =
	SOC_DAPM_ENUM("RX4 DSM MUX Mux", rx4_dsm_enum);
static const struct snd_kcontrol_new rx6_dsm_mux =
	SOC_DAPM_ENUM("RX6 DSM MUX Mux", rx6_dsm_enum);
static const struct snd_kcontrol_new dec1_mux =
	SOC_DAPM_ENUM_EXT("DEC1 MUX Mux", dec1_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);
static const struct snd_kcontrol_new dec2_mux =
	SOC_DAPM_ENUM_EXT("DEC2 MUX Mux", dec2_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);
static const struct snd_kcontrol_new dec3_mux =
	SOC_DAPM_ENUM_EXT("DEC3 MUX Mux", dec3_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);
static const struct snd_kcontrol_new dec4_mux =
	SOC_DAPM_ENUM_EXT("DEC4 MUX Mux", dec4_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);
static const struct snd_kcontrol_new dec5_mux =
	SOC_DAPM_ENUM_EXT("DEC5 MUX Mux", dec5_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);
static const struct snd_kcontrol_new dec6_mux =
	SOC_DAPM_ENUM_EXT("DEC6 MUX Mux", dec6_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);
static const struct snd_kcontrol_new dec7_mux =
	SOC_DAPM_ENUM_EXT("DEC7 MUX Mux", dec7_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);
static const struct snd_kcontrol_new dec8_mux =
	SOC_DAPM_ENUM_EXT("DEC8 MUX Mux", dec8_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);
static const struct snd_kcontrol_new dec9_mux =
	SOC_DAPM_ENUM_EXT("DEC9 MUX Mux", dec9_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);
static const struct snd_kcontrol_new dec10_mux =
	SOC_DAPM_ENUM_EXT("DEC10 MUX Mux", dec10_enum,
			  snd_soc_dapm_get_enum_double, wcd9310_put_dec_enum);

/* One each: DAPM makes a single control of the widgets that share one */
static const struct snd_kcontrol_new slim_rx_mux[] = {
	SOC_DAPM_ENUM_EXT("SLIM RX1 Mux", slim_rx_enum,
			  wcd9310_slim_rx_mux_get, wcd9310_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX2 Mux", slim_rx_enum,
			  wcd9310_slim_rx_mux_get, wcd9310_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX3 Mux", slim_rx_enum,
			  wcd9310_slim_rx_mux_get, wcd9310_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX4 Mux", slim_rx_enum,
			  wcd9310_slim_rx_mux_get, wcd9310_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX5 Mux", slim_rx_enum,
			  wcd9310_slim_rx_mux_get, wcd9310_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX6 Mux", slim_rx_enum,
			  wcd9310_slim_rx_mux_get, wcd9310_slim_rx_mux_put),
	SOC_DAPM_ENUM_EXT("SLIM RX7 Mux", slim_rx_enum,
			  wcd9310_slim_rx_mux_get, wcd9310_slim_rx_mux_put),
};

static const struct snd_kcontrol_new aif1_cap_mixer[] = {
	SOC_SINGLE_EXT("SLIM TX1", SND_SOC_NOPM, 0, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX2", SND_SOC_NOPM, 1, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX3", SND_SOC_NOPM, 2, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX4", SND_SOC_NOPM, 3, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX5", SND_SOC_NOPM, 4, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX6", SND_SOC_NOPM, 5, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX7", SND_SOC_NOPM, 6, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX8", SND_SOC_NOPM, 7, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX9", SND_SOC_NOPM, 8, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX10", SND_SOC_NOPM, 9, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
};

static const struct snd_kcontrol_new aif2_cap_mixer[] = {
	SOC_SINGLE_EXT("SLIM TX1", SND_SOC_NOPM, 0, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX2", SND_SOC_NOPM, 1, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX3", SND_SOC_NOPM, 2, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX4", SND_SOC_NOPM, 3, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX5", SND_SOC_NOPM, 4, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX6", SND_SOC_NOPM, 5, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX7", SND_SOC_NOPM, 6, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX8", SND_SOC_NOPM, 7, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX9", SND_SOC_NOPM, 8, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
	SOC_SINGLE_EXT("SLIM TX10", SND_SOC_NOPM, 9, 1, 0,
		       wcd9310_slim_tx_mixer_get, wcd9310_slim_tx_mixer_put),
};

static const struct snd_kcontrol_new dac1_switch[] = {
	SOC_DAPM_SINGLE("Switch", WCD9310_RX_EAR_EN, 5, 1, 0),
};

static const struct snd_kcontrol_new hphl_switch[] = {
	SOC_DAPM_SINGLE("Switch", WCD9310_RX_HPH_L_DAC_CTL, 6, 1, 0),
};

static const struct snd_kcontrol_new wcd9310_snd_controls[] = {
	SOC_ENUM("EAR PA Gain", ear_pa_gain_enum),

	SOC_SINGLE_TLV("LINEOUT1 Volume", WCD9310_RX_LINE_1_GAIN, 0, 12, 1,
		       line_gain),
	SOC_SINGLE_TLV("LINEOUT2 Volume", WCD9310_RX_LINE_2_GAIN, 0, 12, 1,
		       line_gain),
	SOC_SINGLE_TLV("LINEOUT3 Volume", WCD9310_RX_LINE_3_GAIN, 0, 12, 1,
		       line_gain),
	SOC_SINGLE_TLV("LINEOUT4 Volume", WCD9310_RX_LINE_4_GAIN, 0, 12, 1,
		       line_gain),
	SOC_SINGLE_TLV("LINEOUT5 Volume", WCD9310_RX_LINE_5_GAIN, 0, 12, 1,
		       line_gain),
	SOC_SINGLE_TLV("HPHL Volume", WCD9310_RX_HPH_L_GAIN, 0, 12, 1,
		       line_gain),
	SOC_SINGLE_TLV("HPHR Volume", WCD9310_RX_HPH_R_GAIN, 0, 12, 1,
		       line_gain),

	SOC_SINGLE_S8_TLV("RX1 Digital Volume", WCD9310_CDC_RX1_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX2 Digital Volume", WCD9310_CDC_RX2_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX3 Digital Volume", WCD9310_CDC_RX3_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX4 Digital Volume", WCD9310_CDC_RX4_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX5 Digital Volume", WCD9310_CDC_RX5_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX6 Digital Volume", WCD9310_CDC_RX6_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("RX7 Digital Volume", WCD9310_CDC_RX7_VOL_CTL_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC1 Volume", WCD9310_CDC_TX1_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC2 Volume", WCD9310_CDC_TX2_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC3 Volume", WCD9310_CDC_TX3_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC4 Volume", WCD9310_CDC_TX4_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC5 Volume", WCD9310_CDC_TX5_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC6 Volume", WCD9310_CDC_TX6_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC7 Volume", WCD9310_CDC_TX7_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC8 Volume", WCD9310_CDC_TX8_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC9 Volume", WCD9310_CDC_TX9_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("DEC10 Volume", WCD9310_CDC_TX10_VOL_CTL_GAIN,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("IIR1 INP1 Volume", WCD9310_CDC_IIR1_GAIN_B1_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("IIR1 INP2 Volume", WCD9310_CDC_IIR1_GAIN_B2_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("IIR1 INP3 Volume", WCD9310_CDC_IIR1_GAIN_B3_CTL,
			  -84, 40, digital_gain),
	SOC_SINGLE_S8_TLV("IIR1 INP4 Volume", WCD9310_CDC_IIR1_GAIN_B4_CTL,
			  -84, 40, digital_gain),

	SOC_SINGLE_TLV("ADC1 Volume", WCD9310_TX_1_2_EN, 5, 3, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC2 Volume", WCD9310_TX_1_2_EN, 1, 3, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC3 Volume", WCD9310_TX_3_4_EN, 5, 3, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC4 Volume", WCD9310_TX_3_4_EN, 1, 3, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC5 Volume", WCD9310_TX_5_6_EN, 5, 3, 0,
		       analog_gain),
	SOC_SINGLE_TLV("ADC6 Volume", WCD9310_TX_5_6_EN, 1, 3, 0,
		       analog_gain),

	SOC_SINGLE("MICBIAS1 CAPLESS Switch", WCD9310_MICB_1_CTL, 4, 1, 1),
	SOC_SINGLE("MICBIAS2 CAPLESS Switch", WCD9310_MICB_2_CTL, 4, 1, 1),
	SOC_SINGLE("MICBIAS3 CAPLESS Switch", WCD9310_MICB_3_CTL, 4, 1, 1),
	SOC_SINGLE("MICBIAS4 CAPLESS Switch", WCD9310_MICB_4_CTL, 4, 1, 1),

	SOC_ENUM("TX1 HPF cut off", cf_dec1_enum),
	SOC_ENUM("TX2 HPF cut off", cf_dec2_enum),
	SOC_ENUM("TX3 HPF cut off", cf_dec3_enum),
	SOC_ENUM("TX4 HPF cut off", cf_dec4_enum),
	SOC_ENUM("TX5 HPF cut off", cf_dec5_enum),
	SOC_ENUM("TX6 HPF cut off", cf_dec6_enum),
	SOC_ENUM("TX7 HPF cut off", cf_dec7_enum),
	SOC_ENUM("TX8 HPF cut off", cf_dec8_enum),
	SOC_ENUM("TX9 HPF cut off", cf_dec9_enum),
	SOC_ENUM("TX10 HPF cut off", cf_dec10_enum),
	SOC_ENUM("RX1 HPF cut off", cf_rxmix1_enum),
	SOC_ENUM("RX2 HPF cut off", cf_rxmix2_enum),
	SOC_ENUM("RX3 HPF cut off", cf_rxmix3_enum),
	SOC_ENUM("RX4 HPF cut off", cf_rxmix4_enum),
	SOC_ENUM("RX5 HPF cut off", cf_rxmix5_enum),
	SOC_ENUM("RX6 HPF cut off", cf_rxmix6_enum),
	SOC_ENUM("RX7 HPF cut off", cf_rxmix7_enum),
	SOC_SINGLE("TX1 HPF Switch", WCD9310_CDC_TX1_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("TX2 HPF Switch", WCD9310_CDC_TX2_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("TX3 HPF Switch", WCD9310_CDC_TX3_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("TX4 HPF Switch", WCD9310_CDC_TX4_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("TX5 HPF Switch", WCD9310_CDC_TX5_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("TX6 HPF Switch", WCD9310_CDC_TX6_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("TX7 HPF Switch", WCD9310_CDC_TX7_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("TX8 HPF Switch", WCD9310_CDC_TX8_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("TX9 HPF Switch", WCD9310_CDC_TX9_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("TX10 HPF Switch", WCD9310_CDC_TX10_MUX_CTL, 3, 1, 0),
	SOC_SINGLE("RX1 HPF Switch", WCD9310_CDC_RX1_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX2 HPF Switch", WCD9310_CDC_RX2_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX3 HPF Switch", WCD9310_CDC_RX3_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX4 HPF Switch", WCD9310_CDC_RX4_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX5 HPF Switch", WCD9310_CDC_RX5_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX6 HPF Switch", WCD9310_CDC_RX6_B5_CTL, 2, 1, 0),
	SOC_SINGLE("RX7 HPF Switch", WCD9310_CDC_RX7_B5_CTL, 2, 1, 0),
};

static const struct snd_soc_dapm_widget wcd9310_dapm_widgets[] = {
	/* Supplies */
	SND_SOC_DAPM_SUPPLY_S("MCLK", -1, SND_SOC_NOPM, 0, 0,
			      wcd9310_mclk_event,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("CP", WCD9310_CP_EN, 0, 0,
			    wcd9310_codec_enable_charge_pump,
		SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_SUPPLY("RX_BIAS", SND_SOC_NOPM, 0, 0,
			    wcd9310_codec_enable_rx_bias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("CDC_CONN", WCD9310_CDC_CLK_OTHR_CTL, 2, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY("LDO_H", WCD9310_LDO_H_MODE_1, 7, 0,
			    wcd9310_codec_enable_ldo_h,
		SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_SUPPLY("MIC BIAS1 External", WCD9310_MICB_1_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS1 Internal1", WCD9310_MICB_1_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS1 Internal2", WCD9310_MICB_1_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS2 External", WCD9310_MICB_2_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS2 Internal1", WCD9310_MICB_2_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS2 Internal2", WCD9310_MICB_2_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS2 Internal3", WCD9310_MICB_2_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS3 External", WCD9310_MICB_3_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS3 Internal1", WCD9310_MICB_3_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS3 Internal2", WCD9310_MICB_3_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SUPPLY("MIC BIAS4 External", WCD9310_MICB_4_CTL, 7, 0,
			    wcd9310_codec_enable_micbias,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),

	/* Playback */
	SND_SOC_DAPM_AIF_IN_E("AIF1 PB", "AIF1 Playback", 0, SND_SOC_NOPM,
			      AIF1_PB, 0,
		wcd9310_codec_enable_slimrx,
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_AIF_IN_E("AIF2 PB", "AIF2 Playback", 0, SND_SOC_NOPM,
			      AIF2_PB, 0,
		wcd9310_codec_enable_slimrx,
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX("SLIM RX1 MUX", SND_SOC_NOPM, 0, 0,
			 &slim_rx_mux[0]),
	SND_SOC_DAPM_MUX("SLIM RX2 MUX", SND_SOC_NOPM, 1, 0,
			 &slim_rx_mux[1]),
	SND_SOC_DAPM_MUX("SLIM RX3 MUX", SND_SOC_NOPM, 2, 0,
			 &slim_rx_mux[2]),
	SND_SOC_DAPM_MUX("SLIM RX4 MUX", SND_SOC_NOPM, 3, 0,
			 &slim_rx_mux[3]),
	SND_SOC_DAPM_MUX("SLIM RX5 MUX", SND_SOC_NOPM, 4, 0,
			 &slim_rx_mux[4]),
	SND_SOC_DAPM_MUX("SLIM RX6 MUX", SND_SOC_NOPM, 5, 0,
			 &slim_rx_mux[5]),
	SND_SOC_DAPM_MUX("SLIM RX7 MUX", SND_SOC_NOPM, 6, 0,
			 &slim_rx_mux[6]),
	SND_SOC_DAPM_MIXER("SLIM RX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX2", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX3", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX4", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX5", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX6", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("SLIM RX7", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MUX("RX1 MIX1 INP1", SND_SOC_NOPM, 0, 0,
			 &rx1_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX1 MIX1 INP2", SND_SOC_NOPM, 0, 0,
			 &rx1_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX2 MIX1 INP1", SND_SOC_NOPM, 0, 0,
			 &rx2_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX2 MIX1 INP2", SND_SOC_NOPM, 0, 0,
			 &rx2_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX3 MIX1 INP1", SND_SOC_NOPM, 0, 0,
			 &rx3_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX3 MIX1 INP2", SND_SOC_NOPM, 0, 0,
			 &rx3_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX4 MIX1 INP1", SND_SOC_NOPM, 0, 0,
			 &rx4_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX4 MIX1 INP2", SND_SOC_NOPM, 0, 0,
			 &rx4_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX5 MIX1 INP1", SND_SOC_NOPM, 0, 0,
			 &rx5_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX5 MIX1 INP2", SND_SOC_NOPM, 0, 0,
			 &rx5_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX6 MIX1 INP1", SND_SOC_NOPM, 0, 0,
			 &rx6_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX6 MIX1 INP2", SND_SOC_NOPM, 0, 0,
			 &rx6_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX7 MIX1 INP1", SND_SOC_NOPM, 0, 0,
			 &rx7_mix1_inp1_mux),
	SND_SOC_DAPM_MUX("RX7 MIX1 INP2", SND_SOC_NOPM, 0, 0,
			 &rx7_mix1_inp2_mux),
	SND_SOC_DAPM_MUX("RX1 MIX1 INP3", SND_SOC_NOPM, 0, 0,
			 &rx1_mix1_inp3_mux),
	SND_SOC_DAPM_MUX("RX1 MIX2 INP1", SND_SOC_NOPM, 0, 0,
			 &rx1_mix2_inp1_mux),
	SND_SOC_DAPM_MUX("RX1 MIX2 INP2", SND_SOC_NOPM, 0, 0,
			 &rx1_mix2_inp2_mux),
	SND_SOC_DAPM_MUX("RX2 MIX2 INP1", SND_SOC_NOPM, 0, 0,
			 &rx2_mix2_inp1_mux),
	SND_SOC_DAPM_MUX("RX2 MIX2 INP2", SND_SOC_NOPM, 0, 0,
			 &rx2_mix2_inp2_mux),
	SND_SOC_DAPM_MUX("RX3 MIX2 INP1", SND_SOC_NOPM, 0, 0,
			 &rx3_mix2_inp1_mux),
	SND_SOC_DAPM_MUX("RX3 MIX2 INP2", SND_SOC_NOPM, 0, 0,
			 &rx3_mix2_inp2_mux),
	SND_SOC_DAPM_MIXER("RX1 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX2 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX3 MIX1", SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIXER_E("RX1 MIX2", WCD9310_CDC_CLK_RX_B1_CTL, 0, 0, NULL, 0,
			     wcd9310_codec_reset_interpolator,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX2 MIX2", WCD9310_CDC_CLK_RX_B1_CTL, 1, 0, NULL, 0,
			     wcd9310_codec_reset_interpolator,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX3 MIX2", WCD9310_CDC_CLK_RX_B1_CTL, 2, 0, NULL, 0,
			     wcd9310_codec_reset_interpolator,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX4 MIX1", WCD9310_CDC_CLK_RX_B1_CTL, 3, 0, NULL, 0,
			     wcd9310_codec_reset_interpolator,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX5 MIX1", WCD9310_CDC_CLK_RX_B1_CTL, 4, 0, NULL, 0,
			     wcd9310_codec_reset_interpolator,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX6 MIX1", WCD9310_CDC_CLK_RX_B1_CTL, 5, 0, NULL, 0,
			     wcd9310_codec_reset_interpolator,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MIXER_E("RX7 MIX1", WCD9310_CDC_CLK_RX_B1_CTL, 6, 0, NULL, 0,
			     wcd9310_codec_reset_interpolator,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_MUX_E("RX4 DSM MUX", WCD9310_CDC_CLK_RX_B1_CTL, 3, 0,
			   &rx4_dsm_mux,
		wcd9310_codec_reset_interpolator,
		SND_SOC_DAPM_PRE_PMU),
	SND_SOC_DAPM_MUX_E("RX6 DSM MUX", WCD9310_CDC_CLK_RX_B1_CTL, 5, 0,
			   &rx6_dsm_mux,
		wcd9310_codec_reset_interpolator,
		SND_SOC_DAPM_PRE_PMU),
	/* The bit selects the input of the DEM without the compander */
	SND_SOC_DAPM_MIXER("RX1 CHAIN", WCD9310_CDC_RX1_B6_CTL, 5, 0, NULL, 0),
	SND_SOC_DAPM_MIXER("RX2 CHAIN", WCD9310_CDC_RX2_B6_CTL, 5, 0, NULL, 0),

	/* Outputs */
	SND_SOC_DAPM_MIXER("DAC1", SND_SOC_NOPM, 0, 0, dac1_switch,
			   ARRAY_SIZE(dac1_switch)),
	SND_SOC_DAPM_PGA_E("EAR PA", SND_SOC_NOPM, 0, 0, NULL, 0,
			   wcd9310_ear_pa_event,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_MIXER("HPHL DAC", WCD9310_RX_HPH_L_DAC_CTL, 7, 0, hphl_switch,
			   ARRAY_SIZE(hphl_switch)),
	SND_SOC_DAPM_DAC_E("HPHR DAC", NULL, WCD9310_RX_HPH_R_DAC_CTL, 7, 0,
			   wcd9310_dac_event,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("HPHL", WCD9310_RX_HPH_CNP_EN, 5, 0, NULL, 0,
			   wcd9310_hph_pa_event,
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("HPHR", WCD9310_RX_HPH_CNP_EN, 4, 0, NULL, 0,
			   wcd9310_hph_pa_event,
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("LINEOUT1 DAC", NULL, WCD9310_RX_LINE_1_DAC_CTL, 7, 0,
			   wcd9310_dac_event,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("LINEOUT2 DAC", NULL, WCD9310_RX_LINE_2_DAC_CTL, 7, 0,
			   wcd9310_dac_event,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("LINEOUT3 DAC", NULL, WCD9310_RX_LINE_3_DAC_CTL, 7, 0,
			   wcd9310_dac_event,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("LINEOUT4 DAC", NULL, WCD9310_RX_LINE_4_DAC_CTL, 7, 0,
			   wcd9310_dac_event,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC_E("LINEOUT5 DAC", NULL, WCD9310_RX_LINE_5_DAC_CTL, 7, 0,
			   wcd9310_dac_event,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("LINEOUT1 PA", WCD9310_RX_LINE_CNP_EN, 0, 0, NULL, 0,
			   wcd9310_codec_enable_lineout,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("LINEOUT2 PA", WCD9310_RX_LINE_CNP_EN, 1, 0, NULL, 0,
			   wcd9310_codec_enable_lineout,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("LINEOUT3 PA", WCD9310_RX_LINE_CNP_EN, 2, 0, NULL, 0,
			   wcd9310_codec_enable_lineout,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("LINEOUT4 PA", WCD9310_RX_LINE_CNP_EN, 3, 0, NULL, 0,
			   wcd9310_codec_enable_lineout,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("LINEOUT5 PA", WCD9310_RX_LINE_CNP_EN, 4, 0, NULL, 0,
			   wcd9310_codec_enable_lineout,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("EAR"),
	SND_SOC_DAPM_OUTPUT("HEADPHONE"),
	SND_SOC_DAPM_OUTPUT("LINEOUT1"),
	SND_SOC_DAPM_OUTPUT("LINEOUT2"),
	SND_SOC_DAPM_OUTPUT("LINEOUT3"),
	SND_SOC_DAPM_OUTPUT("LINEOUT4"),
	SND_SOC_DAPM_OUTPUT("LINEOUT5"),

	/* Capture */
	SND_SOC_DAPM_INPUT("AMIC1"),
	SND_SOC_DAPM_INPUT("AMIC2"),
	SND_SOC_DAPM_INPUT("AMIC3"),
	SND_SOC_DAPM_INPUT("AMIC4"),
	SND_SOC_DAPM_INPUT("AMIC5"),
	SND_SOC_DAPM_INPUT("AMIC6"),
	SND_SOC_DAPM_ADC_E("ADC1", NULL, WCD9310_TX_1_2_EN, 7, 0,
			   wcd9310_codec_enable_adc,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("ADC2", NULL, WCD9310_TX_1_2_EN, 3, 0,
			   wcd9310_codec_enable_adc,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("ADC3", NULL, WCD9310_TX_3_4_EN, 7, 0,
			   wcd9310_codec_enable_adc,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("ADC4", NULL, WCD9310_TX_3_4_EN, 3, 0,
			   wcd9310_codec_enable_adc,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("ADC5", NULL, WCD9310_TX_5_6_EN, 7, 0,
			   wcd9310_codec_enable_adc,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("ADC6", NULL, WCD9310_TX_5_6_EN, 3, 0,
			   wcd9310_codec_enable_adc,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("DMIC1", NULL, SND_SOC_NOPM, 0, 0,
			   wcd9310_codec_enable_dmic,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("DMIC2", NULL, SND_SOC_NOPM, 0, 0,
			   wcd9310_codec_enable_dmic,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("DMIC3", NULL, SND_SOC_NOPM, 0, 0,
			   wcd9310_codec_enable_dmic,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("DMIC4", NULL, SND_SOC_NOPM, 0, 0,
			   wcd9310_codec_enable_dmic,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("DMIC5", NULL, SND_SOC_NOPM, 0, 0,
			   wcd9310_codec_enable_dmic,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("DMIC6", NULL, SND_SOC_NOPM, 0, 0,
			   wcd9310_codec_enable_dmic,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC1 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B1_CTL, 0, 0,
			   &dec1_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC2 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B1_CTL, 1, 0,
			   &dec2_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC3 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B1_CTL, 2, 0,
			   &dec3_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC4 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B1_CTL, 3, 0,
			   &dec4_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC5 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B1_CTL, 4, 0,
			   &dec5_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC6 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B1_CTL, 5, 0,
			   &dec6_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC7 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B1_CTL, 6, 0,
			   &dec7_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC8 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B1_CTL, 7, 0,
			   &dec8_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC9 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B2_CTL, 0, 0,
			   &dec9_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX_E("DEC10 MUX", WCD9310_CDC_CLK_TX_CLK_EN_B2_CTL, 1, 0,
			   &dec10_mux,
		wcd9310_codec_enable_dec,
		SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
		SND_SOC_DAPM_PRE_PMD | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX("SLIM TX1 MUX", SND_SOC_NOPM, 0, 0, &sb_tx1_mux),
	SND_SOC_DAPM_MUX("SLIM TX2 MUX", SND_SOC_NOPM, 0, 0, &sb_tx2_mux),
	SND_SOC_DAPM_MUX("SLIM TX3 MUX", SND_SOC_NOPM, 0, 0, &sb_tx3_mux),
	SND_SOC_DAPM_MUX("SLIM TX4 MUX", SND_SOC_NOPM, 0, 0, &sb_tx4_mux),
	SND_SOC_DAPM_MUX("SLIM TX5 MUX", SND_SOC_NOPM, 0, 0, &sb_tx5_mux),
	SND_SOC_DAPM_MUX("SLIM TX6 MUX", SND_SOC_NOPM, 0, 0, &sb_tx6_mux),
	SND_SOC_DAPM_MUX("SLIM TX7 MUX", SND_SOC_NOPM, 0, 0, &sb_tx7_mux),
	SND_SOC_DAPM_MUX("SLIM TX8 MUX", SND_SOC_NOPM, 0, 0, &sb_tx8_mux),
	SND_SOC_DAPM_MUX("SLIM TX9 MUX", SND_SOC_NOPM, 0, 0, &sb_tx9_mux),
	SND_SOC_DAPM_MUX("SLIM TX10 MUX", SND_SOC_NOPM, 0, 0, &sb_tx10_mux),
	SND_SOC_DAPM_MIXER("AIF1_CAP Mixer", SND_SOC_NOPM, AIF1_CAP, 0,
			   aif1_cap_mixer, ARRAY_SIZE(aif1_cap_mixer)),
	SND_SOC_DAPM_AIF_OUT("AIF1 CAP", "AIF1 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MIXER("AIF2_CAP Mixer", SND_SOC_NOPM, AIF2_CAP, 0,
			   aif2_cap_mixer, ARRAY_SIZE(aif2_cap_mixer)),
	SND_SOC_DAPM_AIF_OUT("AIF2 CAP", "AIF2 Capture", 0, SND_SOC_NOPM, 0, 0),

	/* Sidetone */
	SND_SOC_DAPM_MUX("IIR1 INP1 MUX", SND_SOC_NOPM, 0, 0, &iir1_inp1_mux),
	SND_SOC_DAPM_PGA("IIR1", WCD9310_CDC_CLK_SD_CTL, 0, 0, NULL, 0),
	SND_SOC_DAPM_MUX("IIR2 INP1 MUX", SND_SOC_NOPM, 0, 0, &iir2_inp1_mux),
	SND_SOC_DAPM_PGA("IIR2", WCD9310_CDC_CLK_SD_CTL, 1, 0, NULL, 0),
};

static const struct snd_soc_dapm_route wcd9310_audio_map[] = {
	{ "AIF1 CAP", NULL, "AIF1_CAP Mixer" },
	{ "AIF1_CAP Mixer", "SLIM TX1", "SLIM TX1 MUX" },
	{ "AIF1_CAP Mixer", "SLIM TX2", "SLIM TX2 MUX" },
	{ "AIF1_CAP Mixer", "SLIM TX3", "SLIM TX3 MUX" },
	{ "AIF1_CAP Mixer", "SLIM TX4", "SLIM TX4 MUX" },
	{ "AIF1_CAP Mixer", "SLIM TX5", "SLIM TX5 MUX" },
	{ "AIF1_CAP Mixer", "SLIM TX6", "SLIM TX6 MUX" },
	{ "AIF1_CAP Mixer", "SLIM TX7", "SLIM TX7 MUX" },
	{ "AIF1_CAP Mixer", "SLIM TX8", "SLIM TX8 MUX" },
	{ "AIF1_CAP Mixer", "SLIM TX9", "SLIM TX9 MUX" },
	{ "AIF1_CAP Mixer", "SLIM TX10", "SLIM TX10 MUX" },
	{ "AIF2 CAP", NULL, "AIF2_CAP Mixer" },
	{ "AIF2_CAP Mixer", "SLIM TX1", "SLIM TX1 MUX" },
	{ "AIF2_CAP Mixer", "SLIM TX2", "SLIM TX2 MUX" },
	{ "AIF2_CAP Mixer", "SLIM TX3", "SLIM TX3 MUX" },
	{ "AIF2_CAP Mixer", "SLIM TX4", "SLIM TX4 MUX" },
	{ "AIF2_CAP Mixer", "SLIM TX5", "SLIM TX5 MUX" },
	{ "AIF2_CAP Mixer", "SLIM TX6", "SLIM TX6 MUX" },
	{ "AIF2_CAP Mixer", "SLIM TX7", "SLIM TX7 MUX" },
	{ "AIF2_CAP Mixer", "SLIM TX8", "SLIM TX8 MUX" },
	{ "AIF2_CAP Mixer", "SLIM TX9", "SLIM TX9 MUX" },
	{ "AIF2_CAP Mixer", "SLIM TX10", "SLIM TX10 MUX" },
	{ "SLIM RX1 MUX", "AIF1_PB", "AIF1 PB" },
	{ "SLIM RX1 MUX", "AIF2_PB", "AIF2 PB" },
	{ "SLIM RX1", NULL, "SLIM RX1 MUX" },
	{ "SLIM RX2 MUX", "AIF1_PB", "AIF1 PB" },
	{ "SLIM RX2 MUX", "AIF2_PB", "AIF2 PB" },
	{ "SLIM RX2", NULL, "SLIM RX2 MUX" },
	{ "SLIM RX3 MUX", "AIF1_PB", "AIF1 PB" },
	{ "SLIM RX3 MUX", "AIF2_PB", "AIF2 PB" },
	{ "SLIM RX3", NULL, "SLIM RX3 MUX" },
	{ "SLIM RX4 MUX", "AIF1_PB", "AIF1 PB" },
	{ "SLIM RX4 MUX", "AIF2_PB", "AIF2 PB" },
	{ "SLIM RX4", NULL, "SLIM RX4 MUX" },
	{ "SLIM RX5 MUX", "AIF1_PB", "AIF1 PB" },
	{ "SLIM RX5 MUX", "AIF2_PB", "AIF2 PB" },
	{ "SLIM RX5", NULL, "SLIM RX5 MUX" },
	{ "SLIM RX6 MUX", "AIF1_PB", "AIF1 PB" },
	{ "SLIM RX6 MUX", "AIF2_PB", "AIF2 PB" },
	{ "SLIM RX6", NULL, "SLIM RX6 MUX" },
	{ "SLIM RX7 MUX", "AIF1_PB", "AIF1 PB" },
	{ "SLIM RX7 MUX", "AIF2_PB", "AIF2 PB" },
	{ "SLIM RX7", NULL, "SLIM RX7 MUX" },
	{ "RX_BIAS", NULL, "MCLK" },
	{ "LDO_H", NULL, "MCLK" },
	{ "CDC_CONN", NULL, "MCLK" },
	{ "RX1 MIX2", NULL, "MCLK" },
	{ "RX2 MIX2", NULL, "MCLK" },
	{ "RX3 MIX2", NULL, "MCLK" },
	{ "RX4 MIX1", NULL, "MCLK" },
	{ "RX5 MIX1", NULL, "MCLK" },
	{ "RX6 MIX1", NULL, "MCLK" },
	{ "RX7 MIX1", NULL, "MCLK" },
	{ "SLIM TX1 MUX", "DEC1", "DEC1 MUX" },
	{ "SLIM TX2 MUX", "DEC2", "DEC2 MUX" },
	{ "SLIM TX3 MUX", "DEC3", "DEC3 MUX" },
	{ "SLIM TX3 MUX", "RMIX1", "RX1 MIX1" },
	{ "SLIM TX3 MUX", "RMIX2", "RX2 MIX1" },
	{ "SLIM TX3 MUX", "RMIX3", "RX3 MIX1" },
	{ "SLIM TX3 MUX", "RMIX4", "RX4 MIX1" },
	{ "SLIM TX3 MUX", "RMIX5", "RX5 MIX1" },
	{ "SLIM TX3 MUX", "RMIX6", "RX6 MIX1" },
	{ "SLIM TX3 MUX", "RMIX7", "RX7 MIX1" },
	{ "SLIM TX4 MUX", "DEC4", "DEC4 MUX" },
	{ "SLIM TX5 MUX", "DEC5", "DEC5 MUX" },
	{ "SLIM TX5 MUX", "RMIX1", "RX1 MIX1" },
	{ "SLIM TX5 MUX", "RMIX2", "RX2 MIX1" },
	{ "SLIM TX5 MUX", "RMIX3", "RX3 MIX1" },
	{ "SLIM TX5 MUX", "RMIX4", "RX4 MIX1" },
	{ "SLIM TX5 MUX", "RMIX5", "RX5 MIX1" },
	{ "SLIM TX5 MUX", "RMIX6", "RX6 MIX1" },
	{ "SLIM TX5 MUX", "RMIX7", "RX7 MIX1" },
	{ "SLIM TX6 MUX", "DEC6", "DEC6 MUX" },
	{ "SLIM TX7 MUX", "DEC1", "DEC1 MUX" },
	{ "SLIM TX7 MUX", "DEC2", "DEC2 MUX" },
	{ "SLIM TX7 MUX", "DEC3", "DEC3 MUX" },
	{ "SLIM TX7 MUX", "DEC4", "DEC4 MUX" },
	{ "SLIM TX7 MUX", "DEC5", "DEC5 MUX" },
	{ "SLIM TX7 MUX", "DEC6", "DEC6 MUX" },
	{ "SLIM TX7 MUX", "DEC7", "DEC7 MUX" },
	{ "SLIM TX7 MUX", "DEC8", "DEC8 MUX" },
	{ "SLIM TX7 MUX", "DEC9", "DEC9 MUX" },
	{ "SLIM TX7 MUX", "DEC10", "DEC10 MUX" },
	{ "SLIM TX7 MUX", "RMIX1", "RX1 MIX1" },
	{ "SLIM TX7 MUX", "RMIX2", "RX2 MIX1" },
	{ "SLIM TX7 MUX", "RMIX3", "RX3 MIX1" },
	{ "SLIM TX7 MUX", "RMIX4", "RX4 MIX1" },
	{ "SLIM TX7 MUX", "RMIX5", "RX5 MIX1" },
	{ "SLIM TX7 MUX", "RMIX6", "RX6 MIX1" },
	{ "SLIM TX7 MUX", "RMIX7", "RX7 MIX1" },
	{ "SLIM TX8 MUX", "DEC1", "DEC1 MUX" },
	{ "SLIM TX8 MUX", "DEC2", "DEC2 MUX" },
	{ "SLIM TX8 MUX", "DEC3", "DEC3 MUX" },
	{ "SLIM TX8 MUX", "DEC4", "DEC4 MUX" },
	{ "SLIM TX8 MUX", "DEC5", "DEC5 MUX" },
	{ "SLIM TX8 MUX", "DEC6", "DEC6 MUX" },
	{ "SLIM TX8 MUX", "DEC7", "DEC7 MUX" },
	{ "SLIM TX8 MUX", "DEC8", "DEC8 MUX" },
	{ "SLIM TX8 MUX", "DEC9", "DEC9 MUX" },
	{ "SLIM TX8 MUX", "DEC10", "DEC10 MUX" },
	{ "SLIM TX9 MUX", "DEC1", "DEC1 MUX" },
	{ "SLIM TX9 MUX", "DEC2", "DEC2 MUX" },
	{ "SLIM TX9 MUX", "DEC3", "DEC3 MUX" },
	{ "SLIM TX9 MUX", "DEC4", "DEC4 MUX" },
	{ "SLIM TX9 MUX", "DEC5", "DEC5 MUX" },
	{ "SLIM TX9 MUX", "DEC6", "DEC6 MUX" },
	{ "SLIM TX9 MUX", "DEC7", "DEC7 MUX" },
	{ "SLIM TX9 MUX", "DEC8", "DEC8 MUX" },
	{ "SLIM TX9 MUX", "DEC9", "DEC9 MUX" },
	{ "SLIM TX9 MUX", "DEC10", "DEC10 MUX" },
	{ "SLIM TX10 MUX", "DEC1", "DEC1 MUX" },
	{ "SLIM TX10 MUX", "DEC2", "DEC2 MUX" },
	{ "SLIM TX10 MUX", "DEC3", "DEC3 MUX" },
	{ "SLIM TX10 MUX", "DEC4", "DEC4 MUX" },
	{ "SLIM TX10 MUX", "DEC5", "DEC5 MUX" },
	{ "SLIM TX10 MUX", "DEC6", "DEC6 MUX" },
	{ "SLIM TX10 MUX", "DEC7", "DEC7 MUX" },
	{ "SLIM TX10 MUX", "DEC8", "DEC8 MUX" },
	{ "SLIM TX10 MUX", "DEC9", "DEC9 MUX" },
	{ "SLIM TX10 MUX", "DEC10", "DEC10 MUX" },
	{ "EAR", NULL, "EAR PA" },
	{ "EAR PA", NULL, "DAC1" },
	{ "DAC1", NULL, "CP" },
	{ "HEADPHONE", NULL, "HPHL" },
	{ "HEADPHONE", NULL, "HPHR" },
	{ "HPHL", NULL, "HPHL DAC" },
	{ "HPHR", NULL, "HPHR DAC" },
	{ "HPHL DAC", NULL, "CP" },
	{ "HPHR DAC", NULL, "CP" },
	{ "DAC1", "Switch", "RX1 CHAIN" },
	{ "HPHL DAC", "Switch", "RX1 CHAIN" },
	{ "HPHR DAC", NULL, "RX2 CHAIN" },
	{ "LINEOUT1", NULL, "LINEOUT1 PA" },
	{ "LINEOUT2", NULL, "LINEOUT2 PA" },
	{ "LINEOUT3", NULL, "LINEOUT3 PA" },
	{ "LINEOUT4", NULL, "LINEOUT4 PA" },
	{ "LINEOUT5", NULL, "LINEOUT5 PA" },
	{ "LINEOUT1 PA", NULL, "LINEOUT1 DAC" },
	{ "LINEOUT2 PA", NULL, "LINEOUT2 DAC" },
	{ "LINEOUT3 PA", NULL, "LINEOUT3 DAC" },
	{ "LINEOUT4 PA", NULL, "LINEOUT4 DAC" },
	{ "LINEOUT5 PA", NULL, "LINEOUT5 DAC" },
	{ "LINEOUT1 DAC", NULL, "RX3 MIX2" },
	{ "LINEOUT5 DAC", NULL, "RX7 MIX1" },
	{ "RX1 CHAIN", NULL, "RX1 MIX2" },
	{ "RX2 CHAIN", NULL, "RX2 MIX2" },
	{ "CP", NULL, "RX_BIAS" },
	{ "LINEOUT1 DAC", NULL, "RX_BIAS" },
	{ "LINEOUT2 DAC", NULL, "RX_BIAS" },
	{ "LINEOUT3 DAC", NULL, "RX_BIAS" },
	{ "LINEOUT4 DAC", NULL, "RX_BIAS" },
	{ "LINEOUT5 DAC", NULL, "RX_BIAS" },
	{ "RX1 MIX1", NULL, "RX1 MIX1 INP1" },
	{ "RX1 MIX1", NULL, "RX1 MIX1 INP2" },
	{ "RX1 MIX1", NULL, "RX1 MIX1 INP3" },
	{ "RX2 MIX1", NULL, "RX2 MIX1 INP1" },
	{ "RX2 MIX1", NULL, "RX2 MIX1 INP2" },
	{ "RX3 MIX1", NULL, "RX3 MIX1 INP1" },
	{ "RX3 MIX1", NULL, "RX3 MIX1 INP2" },
	{ "RX4 MIX1", NULL, "RX4 MIX1 INP1" },
	{ "RX4 MIX1", NULL, "RX4 MIX1 INP2" },
	{ "RX5 MIX1", NULL, "RX5 MIX1 INP1" },
	{ "RX5 MIX1", NULL, "RX5 MIX1 INP2" },
	{ "RX6 MIX1", NULL, "RX6 MIX1 INP1" },
	{ "RX6 MIX1", NULL, "RX6 MIX1 INP2" },
	{ "RX7 MIX1", NULL, "RX7 MIX1 INP1" },
	{ "RX7 MIX1", NULL, "RX7 MIX1 INP2" },
	{ "RX1 MIX2", NULL, "RX1 MIX1" },
	{ "RX1 MIX2", NULL, "RX1 MIX2 INP1" },
	{ "RX1 MIX2", NULL, "RX1 MIX2 INP2" },
	{ "RX2 MIX2", NULL, "RX2 MIX1" },
	{ "RX2 MIX2", NULL, "RX2 MIX2 INP1" },
	{ "RX2 MIX2", NULL, "RX2 MIX2 INP2" },
	{ "RX3 MIX2", NULL, "RX3 MIX1" },
	{ "RX3 MIX2", NULL, "RX3 MIX2 INP1" },
	{ "RX3 MIX2", NULL, "RX3 MIX2 INP2" },
	{ "RX1 MIX1 INP1", "RX1", "SLIM RX1" },
	{ "RX1 MIX1 INP1", "RX2", "SLIM RX2" },
	{ "RX1 MIX1 INP1", "RX3", "SLIM RX3" },
	{ "RX1 MIX1 INP1", "RX4", "SLIM RX4" },
	{ "RX1 MIX1 INP1", "RX5", "SLIM RX5" },
	{ "RX1 MIX1 INP1", "RX6", "SLIM RX6" },
	{ "RX1 MIX1 INP1", "RX7", "SLIM RX7" },
	{ "RX1 MIX1 INP1", "IIR1", "IIR1" },
	{ "RX1 MIX1 INP1", "IIR2", "IIR2" },
	{ "RX1 MIX1 INP2", "RX1", "SLIM RX1" },
	{ "RX1 MIX1 INP2", "RX2", "SLIM RX2" },
	{ "RX1 MIX1 INP2", "RX3", "SLIM RX3" },
	{ "RX1 MIX1 INP2", "RX4", "SLIM RX4" },
	{ "RX1 MIX1 INP2", "RX5", "SLIM RX5" },
	{ "RX1 MIX1 INP2", "RX6", "SLIM RX6" },
	{ "RX1 MIX1 INP2", "RX7", "SLIM RX7" },
	{ "RX1 MIX1 INP2", "IIR1", "IIR1" },
	{ "RX1 MIX1 INP2", "IIR2", "IIR2" },
	{ "RX1 MIX1 INP3", "RX1", "SLIM RX1" },
	{ "RX1 MIX1 INP3", "RX2", "SLIM RX2" },
	{ "RX1 MIX1 INP3", "RX3", "SLIM RX3" },
	{ "RX1 MIX1 INP3", "RX4", "SLIM RX4" },
	{ "RX1 MIX1 INP3", "RX5", "SLIM RX5" },
	{ "RX1 MIX1 INP3", "RX6", "SLIM RX6" },
	{ "RX1 MIX1 INP3", "RX7", "SLIM RX7" },
	{ "RX2 MIX1 INP1", "RX1", "SLIM RX1" },
	{ "RX2 MIX1 INP1", "RX2", "SLIM RX2" },
	{ "RX2 MIX1 INP1", "RX3", "SLIM RX3" },
	{ "RX2 MIX1 INP1", "RX4", "SLIM RX4" },
	{ "RX2 MIX1 INP1", "RX5", "SLIM RX5" },
	{ "RX2 MIX1 INP1", "RX6", "SLIM RX6" },
	{ "RX2 MIX1 INP1", "RX7", "SLIM RX7" },
	{ "RX2 MIX1 INP1", "IIR1", "IIR1" },
	{ "RX2 MIX1 INP1", "IIR2", "IIR2" },
	{ "RX2 MIX1 INP2", "RX1", "SLIM RX1" },
	{ "RX2 MIX1 INP2", "RX2", "SLIM RX2" },
	{ "RX2 MIX1 INP2", "RX3", "SLIM RX3" },
	{ "RX2 MIX1 INP2", "RX4", "SLIM RX4" },
	{ "RX2 MIX1 INP2", "RX5", "SLIM RX5" },
	{ "RX2 MIX1 INP2", "RX6", "SLIM RX6" },
	{ "RX2 MIX1 INP2", "RX7", "SLIM RX7" },
	{ "RX2 MIX1 INP2", "IIR1", "IIR1" },
	{ "RX2 MIX1 INP2", "IIR2", "IIR2" },
	{ "RX3 MIX1 INP1", "RX1", "SLIM RX1" },
	{ "RX3 MIX1 INP1", "RX2", "SLIM RX2" },
	{ "RX3 MIX1 INP1", "RX3", "SLIM RX3" },
	{ "RX3 MIX1 INP1", "RX4", "SLIM RX4" },
	{ "RX3 MIX1 INP1", "RX5", "SLIM RX5" },
	{ "RX3 MIX1 INP1", "RX6", "SLIM RX6" },
	{ "RX3 MIX1 INP1", "RX7", "SLIM RX7" },
	{ "RX3 MIX1 INP1", "IIR1", "IIR1" },
	{ "RX3 MIX1 INP1", "IIR2", "IIR2" },
	{ "RX3 MIX1 INP2", "RX1", "SLIM RX1" },
	{ "RX3 MIX1 INP2", "RX2", "SLIM RX2" },
	{ "RX3 MIX1 INP2", "RX3", "SLIM RX3" },
	{ "RX3 MIX1 INP2", "RX4", "SLIM RX4" },
	{ "RX3 MIX1 INP2", "RX5", "SLIM RX5" },
	{ "RX3 MIX1 INP2", "RX6", "SLIM RX6" },
	{ "RX3 MIX1 INP2", "RX7", "SLIM RX7" },
	{ "RX3 MIX1 INP2", "IIR1", "IIR1" },
	{ "RX3 MIX1 INP2", "IIR2", "IIR2" },
	{ "RX4 MIX1 INP1", "RX1", "SLIM RX1" },
	{ "RX4 MIX1 INP1", "RX2", "SLIM RX2" },
	{ "RX4 MIX1 INP1", "RX3", "SLIM RX3" },
	{ "RX4 MIX1 INP1", "RX4", "SLIM RX4" },
	{ "RX4 MIX1 INP1", "RX5", "SLIM RX5" },
	{ "RX4 MIX1 INP1", "RX6", "SLIM RX6" },
	{ "RX4 MIX1 INP1", "RX7", "SLIM RX7" },
	{ "RX4 MIX1 INP1", "IIR1", "IIR1" },
	{ "RX4 MIX1 INP1", "IIR2", "IIR2" },
	{ "RX4 MIX1 INP2", "RX1", "SLIM RX1" },
	{ "RX4 MIX1 INP2", "RX2", "SLIM RX2" },
	{ "RX4 MIX1 INP2", "RX3", "SLIM RX3" },
	{ "RX4 MIX1 INP2", "RX5", "SLIM RX5" },
	{ "RX4 MIX1 INP2", "RX4", "SLIM RX4" },
	{ "RX4 MIX1 INP2", "RX6", "SLIM RX6" },
	{ "RX4 MIX1 INP2", "RX7", "SLIM RX7" },
	{ "RX4 MIX1 INP2", "IIR1", "IIR1" },
	{ "RX4 MIX1 INP2", "IIR2", "IIR2" },
	{ "RX5 MIX1 INP1", "RX1", "SLIM RX1" },
	{ "RX5 MIX1 INP1", "RX2", "SLIM RX2" },
	{ "RX5 MIX1 INP1", "RX3", "SLIM RX3" },
	{ "RX5 MIX1 INP1", "RX4", "SLIM RX4" },
	{ "RX5 MIX1 INP1", "RX5", "SLIM RX5" },
	{ "RX5 MIX1 INP1", "RX6", "SLIM RX6" },
	{ "RX5 MIX1 INP1", "RX7", "SLIM RX7" },
	{ "RX5 MIX1 INP1", "IIR1", "IIR1" },
	{ "RX5 MIX1 INP1", "IIR2", "IIR2" },
	{ "RX5 MIX1 INP2", "RX1", "SLIM RX1" },
	{ "RX5 MIX1 INP2", "RX2", "SLIM RX2" },
	{ "RX5 MIX1 INP2", "RX3", "SLIM RX3" },
	{ "RX5 MIX1 INP2", "RX4", "SLIM RX4" },
	{ "RX5 MIX1 INP2", "RX5", "SLIM RX5" },
	{ "RX5 MIX1 INP2", "RX6", "SLIM RX6" },
	{ "RX5 MIX1 INP2", "RX7", "SLIM RX7" },
	{ "RX5 MIX1 INP2", "IIR1", "IIR1" },
	{ "RX5 MIX1 INP2", "IIR2", "IIR2" },
	{ "RX6 MIX1 INP1", "RX1", "SLIM RX1" },
	{ "RX6 MIX1 INP1", "RX2", "SLIM RX2" },
	{ "RX6 MIX1 INP1", "RX3", "SLIM RX3" },
	{ "RX6 MIX1 INP1", "RX4", "SLIM RX4" },
	{ "RX6 MIX1 INP1", "RX5", "SLIM RX5" },
	{ "RX6 MIX1 INP1", "RX6", "SLIM RX6" },
	{ "RX6 MIX1 INP1", "RX7", "SLIM RX7" },
	{ "RX6 MIX1 INP1", "IIR1", "IIR1" },
	{ "RX6 MIX1 INP1", "IIR2", "IIR2" },
	{ "RX6 MIX1 INP2", "RX1", "SLIM RX1" },
	{ "RX6 MIX1 INP2", "RX2", "SLIM RX2" },
	{ "RX6 MIX1 INP2", "RX3", "SLIM RX3" },
	{ "RX6 MIX1 INP2", "RX4", "SLIM RX4" },
	{ "RX6 MIX1 INP2", "RX5", "SLIM RX5" },
	{ "RX6 MIX1 INP2", "RX6", "SLIM RX6" },
	{ "RX6 MIX1 INP2", "RX7", "SLIM RX7" },
	{ "RX6 MIX1 INP2", "IIR1", "IIR1" },
	{ "RX6 MIX1 INP2", "IIR2", "IIR2" },
	{ "RX7 MIX1 INP1", "RX1", "SLIM RX1" },
	{ "RX7 MIX1 INP1", "RX2", "SLIM RX2" },
	{ "RX7 MIX1 INP1", "RX3", "SLIM RX3" },
	{ "RX7 MIX1 INP1", "RX4", "SLIM RX4" },
	{ "RX7 MIX1 INP1", "RX5", "SLIM RX5" },
	{ "RX7 MIX1 INP1", "RX6", "SLIM RX6" },
	{ "RX7 MIX1 INP1", "RX7", "SLIM RX7" },
	{ "RX7 MIX1 INP1", "IIR1", "IIR1" },
	{ "RX7 MIX1 INP1", "IIR2", "IIR2" },
	{ "RX7 MIX1 INP2", "RX1", "SLIM RX1" },
	{ "RX7 MIX1 INP2", "RX2", "SLIM RX2" },
	{ "RX7 MIX1 INP2", "RX3", "SLIM RX3" },
	{ "RX7 MIX1 INP2", "RX4", "SLIM RX4" },
	{ "RX7 MIX1 INP2", "RX5", "SLIM RX5" },
	{ "RX7 MIX1 INP2", "RX6", "SLIM RX6" },
	{ "RX7 MIX1 INP2", "RX7", "SLIM RX7" },
	{ "RX7 MIX1 INP2", "IIR1", "IIR1" },
	{ "RX7 MIX1 INP2", "IIR2", "IIR2" },
	{ "RX1 MIX2 INP1", "IIR1", "IIR1" },
	{ "RX1 MIX2 INP1", "IIR2", "IIR2" },
	{ "RX1 MIX2 INP2", "IIR1", "IIR1" },
	{ "RX1 MIX2 INP2", "IIR2", "IIR2" },
	{ "RX2 MIX2 INP1", "IIR1", "IIR1" },
	{ "RX2 MIX2 INP1", "IIR2", "IIR2" },
	{ "RX2 MIX2 INP2", "IIR1", "IIR1" },
	{ "RX2 MIX2 INP2", "IIR2", "IIR2" },
	{ "RX3 MIX2 INP1", "IIR1", "IIR1" },
	{ "RX3 MIX2 INP1", "IIR2", "IIR2" },
	{ "RX3 MIX2 INP2", "IIR1", "IIR1" },
	{ "RX3 MIX2 INP2", "IIR2", "IIR2" },
	{ "DEC1 MUX", "DMIC1", "DMIC1" },
	{ "DEC1 MUX", "ADC6", "ADC6" },
	{ "DEC1 MUX", NULL, "CDC_CONN" },
	{ "DEC2 MUX", "DMIC2", "DMIC2" },
	{ "DEC2 MUX", "ADC5", "ADC5" },
	{ "DEC2 MUX", NULL, "CDC_CONN" },
	{ "DEC3 MUX", "DMIC3", "DMIC3" },
	{ "DEC3 MUX", "ADC4", "ADC4" },
	{ "DEC3 MUX", NULL, "CDC_CONN" },
	{ "DEC4 MUX", "DMIC4", "DMIC4" },
	{ "DEC4 MUX", "ADC3", "ADC3" },
	{ "DEC4 MUX", NULL, "CDC_CONN" },
	{ "DEC5 MUX", "DMIC5", "DMIC5" },
	{ "DEC5 MUX", "ADC2", "ADC2" },
	{ "DEC5 MUX", NULL, "CDC_CONN" },
	{ "DEC6 MUX", "DMIC6", "DMIC6" },
	{ "DEC6 MUX", "ADC1", "ADC1" },
	{ "DEC6 MUX", NULL, "CDC_CONN" },
	{ "DEC7 MUX", "DMIC1", "DMIC1" },
	{ "DEC7 MUX", "DMIC6", "DMIC6" },
	{ "DEC7 MUX", "ADC1", "ADC1" },
	{ "DEC7 MUX", "ADC6", "ADC6" },
	{ "DEC7 MUX", NULL, "CDC_CONN" },
	{ "DEC8 MUX", "DMIC2", "DMIC2" },
	{ "DEC8 MUX", "DMIC5", "DMIC5" },
	{ "DEC8 MUX", "ADC2", "ADC2" },
	{ "DEC8 MUX", "ADC5", "ADC5" },
	{ "DEC8 MUX", NULL, "CDC_CONN" },
	{ "DEC9 MUX", "DMIC4", "DMIC4" },
	{ "DEC9 MUX", "DMIC5", "DMIC5" },
	{ "DEC9 MUX", "ADC2", "ADC2" },
	{ "DEC9 MUX", "ADC3", "ADC3" },
	{ "DEC9 MUX", NULL, "CDC_CONN" },
	{ "DEC10 MUX", "DMIC3", "DMIC3" },
	{ "DEC10 MUX", "DMIC6", "DMIC6" },
	{ "DEC10 MUX", "ADC1", "ADC1" },
	{ "DEC10 MUX", "ADC4", "ADC4" },
	{ "DEC10 MUX", NULL, "CDC_CONN" },
	{ "ADC1", NULL, "AMIC1" },
	{ "ADC2", NULL, "AMIC2" },
	{ "ADC3", NULL, "AMIC3" },
	{ "ADC4", NULL, "AMIC4" },
	{ "ADC5", NULL, "AMIC5" },
	{ "ADC6", NULL, "AMIC6" },
	{ "IIR1", NULL, "IIR1 INP1 MUX" },
	{ "IIR1 INP1 MUX", "DEC1", "DEC1 MUX" },
	{ "IIR1 INP1 MUX", "DEC2", "DEC2 MUX" },
	{ "IIR1 INP1 MUX", "DEC3", "DEC3 MUX" },
	{ "IIR1 INP1 MUX", "DEC4", "DEC4 MUX" },
	{ "IIR1 INP1 MUX", "DEC5", "DEC5 MUX" },
	{ "IIR1 INP1 MUX", "DEC6", "DEC6 MUX" },
	{ "IIR1 INP1 MUX", "DEC7", "DEC7 MUX" },
	{ "IIR1 INP1 MUX", "DEC8", "DEC8 MUX" },
	{ "IIR1 INP1 MUX", "DEC9", "DEC9 MUX" },
	{ "IIR1 INP1 MUX", "DEC10", "DEC10 MUX" },
	{ "IIR2", NULL, "IIR2 INP1 MUX" },
	{ "IIR2 INP1 MUX", "DEC1", "DEC1 MUX" },
	{ "IIR2 INP1 MUX", "DEC2", "DEC2 MUX" },
	{ "IIR2 INP1 MUX", "DEC3", "DEC3 MUX" },
	{ "IIR2 INP1 MUX", "DEC4", "DEC4 MUX" },
	{ "IIR2 INP1 MUX", "DEC5", "DEC5 MUX" },
	{ "IIR2 INP1 MUX", "DEC6", "DEC6 MUX" },
	{ "IIR2 INP1 MUX", "DEC7", "DEC7 MUX" },
	{ "IIR2 INP1 MUX", "DEC8", "DEC8 MUX" },
	{ "IIR2 INP1 MUX", "DEC9", "DEC9 MUX" },
	{ "IIR2 INP1 MUX", "DEC10", "DEC10 MUX" },
	{ "MIC BIAS1 Internal1", NULL, "LDO_H" },
	{ "MIC BIAS1 Internal2", NULL, "LDO_H" },
	{ "MIC BIAS1 External", NULL, "LDO_H" },
	{ "MIC BIAS2 Internal1", NULL, "LDO_H" },
	{ "MIC BIAS2 Internal2", NULL, "LDO_H" },
	{ "MIC BIAS2 Internal3", NULL, "LDO_H" },
	{ "MIC BIAS2 External", NULL, "LDO_H" },
	{ "MIC BIAS3 Internal1", NULL, "LDO_H" },
	{ "MIC BIAS3 Internal2", NULL, "LDO_H" },
	{ "MIC BIAS3 External", NULL, "LDO_H" },
	{ "MIC BIAS4 External", NULL, "LDO_H" },
	{ "RX4 DSM MUX", "DSM_INV", "RX3 MIX2" },
	{ "RX4 DSM MUX", "CIC_OUT", "RX4 MIX1" },
	{ "LINEOUT3 DAC", NULL, "RX4 DSM MUX" },
	{ "LINEOUT2 DAC", NULL, "RX5 MIX1" },
	{ "RX6 DSM MUX", "DSM_INV", "RX5 MIX1" },
	{ "RX6 DSM MUX", "CIC_OUT", "RX6 MIX1" },
	{ "LINEOUT4 DAC", NULL, "RX6 DSM MUX" },
};

static const struct wcd9310_reg_mask_val wcd9310_reg_init[] = {
	{ WCD9310_MICB_1_INT_RBIAS, 0xff, 0x24 },
	{ WCD9310_MICB_2_INT_RBIAS, 0xff, 0x24 },
	{ WCD9310_MICB_3_INT_RBIAS, 0xff, 0x24 },
	{ WCD9310_RX_HPH_BIAS_PA, 0xff, 0x57 },
	{ WCD9310_RX_HPH_BIAS_LDO, 0xff, 0x56 },
	{ WCD9310_RX_EAR_BIAS_PA, 0xff, 0xa6 },
	{ WCD9310_RX_EAR_GAIN, 0xff, 0x02 },
	{ WCD9310_RX_EAR_VCM, 0xff, 0x03 },
	{ WCD9310_RX_LINE_5_GAIN, 0xff, 0x10 },
	{ WCD9310_CDC_RX1_B5_CTL, 0xff, 0x78 },
	{ WCD9310_CDC_RX2_B5_CTL, 0xff, 0x78 },
	{ WCD9310_CDC_RX3_B5_CTL, 0xff, 0x78 },
	{ WCD9310_CDC_RX4_B5_CTL, 0xff, 0x78 },
	{ WCD9310_CDC_RX5_B5_CTL, 0xff, 0x78 },
	{ WCD9310_CDC_RX6_B5_CTL, 0xff, 0x78 },
	{ WCD9310_CDC_RX7_B5_CTL, 0xff, 0x78 },
	{ WCD9310_CDC_RX1_B6_CTL, 0xff, 0x80 },
	{ WCD9310_CDC_RX2_B6_CTL, 0xff, 0x80 },
	{ WCD9310_CDC_RX3_B6_CTL, 0xff, 0x80 },
	{ WCD9310_CDC_RX4_B6_CTL, 0xff, 0x80 },
	{ WCD9310_CDC_RX5_B6_CTL, 0xff, 0x80 },
	{ WCD9310_CDC_RX6_B6_CTL, 0xff, 0x80 },
	{ WCD9310_CDC_RX7_B6_CTL, 0xff, 0x80 },
	{ WCD9310_CDC_CLSG_FREQ_THRESH_B3_CTL, 0xff, 0x1b },
	{ WCD9310_MICB_2_MBHC, 0xff, 0x02 },
	{ WCD9310_MICB_4_INT_RBIAS, 0xff, 0x24 },
	/* VDDA_RX at 1.8 V */
	{ WCD9310_BIAS_REF_CTL, 0xff, 0x1c },

	/* Initialize current threshold to 350MA number of wait and run cycles to 4096 */
	{ WCD9310_RX_HPH_OCP_CTL, 0xe0, 0x60 },
	{ WCD9310_RX_COM_OCP_COUNT, 0xff, 0xff },
	{ WCD9310_QFUSE_CTL, 0xff, 0x03 },

	/* Initialize gain registers to use register gain */
	{ WCD9310_RX_HPH_L_GAIN, 0x10, 0x10 },
	{ WCD9310_RX_HPH_R_GAIN, 0x10, 0x10 },
	{ WCD9310_RX_LINE_1_GAIN, 0x10, 0x10 },
	{ WCD9310_RX_LINE_2_GAIN, 0x10, 0x10 },
	{ WCD9310_RX_LINE_3_GAIN, 0x10, 0x10 },
	{ WCD9310_RX_LINE_4_GAIN, 0x10, 0x10 },

	/* Set the MICBIAS default output as pull down */
	{ WCD9310_MICB_1_CTL, 0x01, 0x01 },
	{ WCD9310_MICB_2_CTL, 0x01, 0x01 },
	{ WCD9310_MICB_3_CTL, 0x01, 0x01 },

	/* Initialize mic biases to differential mode */
	{ WCD9310_MICB_1_INT_RBIAS, 0x24, 0x24 },
	{ WCD9310_MICB_2_INT_RBIAS, 0x24, 0x24 },
	{ WCD9310_MICB_3_INT_RBIAS, 0x24, 0x24 },
	{ WCD9310_CDC_CONN_CLSG_CTL, 0x3c, 0x14 },

	/* Use 16 bit sample size for TX1 to TX6 */
	{ WCD9310_CDC_CONN_TX_SB_B1_CTL, 0x30, 0x20 },
	{ WCD9310_CDC_CONN_TX_SB_B2_CTL, 0x30, 0x20 },
	{ WCD9310_CDC_CONN_TX_SB_B3_CTL, 0x30, 0x20 },
	{ WCD9310_CDC_CONN_TX_SB_B4_CTL, 0x30, 0x20 },
	{ WCD9310_CDC_CONN_TX_SB_B5_CTL, 0x30, 0x20 },
	{ WCD9310_CDC_CONN_TX_SB_B6_CTL, 0x30, 0x20 },

	/* Use 16 bit sample size for TX7 to TX10 */
	{ WCD9310_CDC_CONN_TX_SB_B7_CTL, 0x60, 0x40 },
	{ WCD9310_CDC_CONN_TX_SB_B8_CTL, 0x60, 0x40 },
	{ WCD9310_CDC_CONN_TX_SB_B9_CTL, 0x60, 0x40 },
	{ WCD9310_CDC_CONN_TX_SB_B10_CTL, 0x60, 0x40 },

	/* Use 16 bit sample size for RX */
	{ WCD9310_CDC_CONN_RX_SB_B1_CTL, 0xff, 0xaa },
	{ WCD9310_CDC_CONN_RX_SB_B2_CTL, 0xff, 0xaa },

	/* enable HPF filter for TX paths */
	{ WCD9310_CDC_TX1_MUX_CTL, 0x08, 0x00 },
	{ WCD9310_CDC_TX2_MUX_CTL, 0x08, 0x00 },
	{ WCD9310_CDC_TX3_MUX_CTL, 0x08, 0x00 },
	{ WCD9310_CDC_TX4_MUX_CTL, 0x08, 0x00 },
	{ WCD9310_CDC_TX5_MUX_CTL, 0x08, 0x00 },
	{ WCD9310_CDC_TX6_MUX_CTL, 0x08, 0x00 },
	{ WCD9310_CDC_TX7_MUX_CTL, 0x08, 0x00 },
	{ WCD9310_CDC_TX8_MUX_CTL, 0x08, 0x00 },
	{ WCD9310_CDC_TX9_MUX_CTL, 0x08, 0x00 },
	{ WCD9310_CDC_TX10_MUX_CTL, 0x08, 0x00 },

	/* config Decimator for DMIC CLK_MODE_1(3.072Mhz@12.88Mhz mclk) */
	{ WCD9310_CDC_TX1_DMIC_CTL, 0x01, 0x01 },
	{ WCD9310_CDC_TX2_DMIC_CTL, 0x01, 0x01 },
	{ WCD9310_CDC_TX3_DMIC_CTL, 0x01, 0x01 },
	{ WCD9310_CDC_TX4_DMIC_CTL, 0x01, 0x01 },
	{ WCD9310_CDC_TX5_DMIC_CTL, 0x01, 0x01 },
	{ WCD9310_CDC_TX6_DMIC_CTL, 0x01, 0x01 },
	{ WCD9310_CDC_TX7_DMIC_CTL, 0x01, 0x01 },
	{ WCD9310_CDC_TX8_DMIC_CTL, 0x01, 0x01 },
	{ WCD9310_CDC_TX9_DMIC_CTL, 0x01, 0x01 },
	{ WCD9310_CDC_TX10_DMIC_CTL, 0x01, 0x01 },

	/* config DMIC clk to CLK_MODE_1 (3.072Mhz@12.88Mhz mclk) */
	{ WCD9310_CDC_CLK_DMIC_CTL, 0x2a, 0x2a },

	/* Set the MICBIAS default output as pull down */
	{ WCD9310_MICB_4_CTL, 0x01, 0x01 },

	/* Initialize mic biases to differential mode */
	{ WCD9310_MICB_4_INT_RBIAS, 0x24, 0x24 },
};

/* The interpolators that take one of the ports run at the rate of the stream */
static void wcd9310_set_interpolator_rate(struct wcd9310_codec *wcd, int dai_id,
					  u8 rate_index)
{
	struct snd_soc_component *comp = wcd->component;
	struct wcd9310_slim_ch *ch;
	unsigned int b1, b2, inp;
	u16 reg;
	int i;

	list_for_each_entry(ch, &wcd->dai[dai_id].slim_ch_list, list) {
		inp = WCD9310_RX_MIX1_INP_RX1 + ch->shift;
		reg = WCD9310_CDC_CONN_RX1_B1_CTL;

		for (i = 0; i < WCD9310_NUM_INTERPOLATORS; i++) {
			b1 = snd_soc_component_read(comp, reg);
			b2 = snd_soc_component_read(comp, reg + 1);

			if ((b1 & 0xf) == inp || (b1 >> 4) == inp ||
			    (b2 & 0xf) == inp)
				snd_soc_component_update_bits(comp,
							      WCD9310_CDC_RX1_B5_CTL + 8 * i,
					0xe0, rate_index << 5);

			/* RX1 to RX3 have a third register */
			reg += i <= 2 ? 3 : 2;
		}
	}
}

/*
 * The decimators that feed the ports run at the rate of the stream. Ports 1
 * to 6 can only take their own decimator, ports 7 to 10 any of them.
 */
static void wcd9310_set_decimator_rate(struct wcd9310_codec *wcd, int dai_id,
				       u8 rate_index)
{
	struct snd_soc_component *comp = wcd->component;
	struct wcd9310_slim_ch *ch;
	unsigned int val, dec;

	list_for_each_entry(ch, &wcd->dai[dai_id].slim_ch_list, list) {
		val = snd_soc_component_read(comp,
					     WCD9310_CDC_CONN_TX_SB_B1_CTL + ch->shift);
		val &= ch->shift < 6 ? 0xf : 0x1f;
		if (val < WCD9310_TX_MUX_DEC1)
			continue;

		dec = ch->shift < 6 ? ch->shift : val - WCD9310_TX_MUX_DEC1;
		if (dec >= WCD9310_NUM_DECIMATORS)
			continue;

		snd_soc_component_update_bits(comp,
					      WCD9310_CDC_TX1_CLK_FS_CTL + 8 * dec,
				0x07, rate_index);
	}
}

static int wcd9310_config_ports(struct wcd9310_codec *wcd,
				struct wcd9310_dai_data *dai, int direction)
{
	struct slim_stream_config *cfg = &dai->sconfig;
	bool rx = direction == SNDRV_PCM_STREAM_PLAYBACK;
	struct wcd9310_slim_ch *ch;
	unsigned int payload = 0;
	int ret;

	cfg->ch_count = 0;
	cfg->port_mask = 0;
	cfg->direction = direction;
	cfg->chs = dai->chs;

	list_for_each_entry(ch, &dai->slim_ch_list, list) {
		dai->chs[cfg->ch_count++] = ch->ch_num;
		cfg->port_mask |= BIT(ch->port);
		payload |= BIT(ch->shift);
	}

	if (!cfg->ch_count) {
		dev_err(wcd->dev, "No SLIMbus port is routed to the DAI\n");
		return -EINVAL;
	}

	/* The ports whose channels each port packs with its own */
	list_for_each_entry(ch, &dai->slim_ch_list, list) {
		if (rx) {
			ret = regmap_write(wcd->if_regmap,
					   WCD9310_SLIM_PGD_RX_PORT_MULTI_CHNL_0(ch->port),
				payload);
		} else {
			ret = regmap_write(wcd->if_regmap,
					   WCD9310_SLIM_PGD_TX_PORT_MULTI_CHNL_0(ch->port),
				payload & 0xff);
			if (!ret)
				ret = regmap_write(wcd->if_regmap,
						   WCD9310_SLIM_PGD_TX_PORT_MULTI_CHNL_1(ch->port),
					payload >> 8);
		}
		if (!ret)
			ret = regmap_write(wcd->if_regmap,
					   WCD9310_SLIM_PGD_PORT_CFG(ch->port),
					   WCD9310_PORT_CFG_VAL);
		if (ret) {
			dev_err(wcd->dev, "Failed to set up port %u: %d\n",
				ch->port, ret);
			return ret;
		}
	}

	return 0;
}

static int wcd9310_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	static const unsigned int rates[] = {
		8000, 16000, 32000, 48000, 96000, 192000,
	};
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9310_dai_data *data = &wcd->dai[dai->id];
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(rates); i++)
		if (rates[i] == params_rate(params))
			break;
	if (i == ARRAY_SIZE(rates))
		return -EINVAL;

	/* One stream per DAI: drop the one of the previous hw_params */
	if (data->sruntime) {
		wcd9310_slim_stop(wcd, data);
		wcd9310_slim_disconnect(wcd, data);
		slim_stream_free(data->sruntime);
		data->sruntime = NULL;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		wcd9310_set_interpolator_rate(wcd, dai->id, i);
	else
		wcd9310_set_decimator_rate(wcd, dai->id, i);

	data->sconfig.bps = params_width(params);
	data->sconfig.rate = params_rate(params);
	ret = wcd9310_config_ports(wcd, data, substream->stream);
	if (ret)
		return ret;

	data->sruntime = slim_stream_allocate(wcd->slim, "WCD9310-SLIM");
	if (IS_ERR(data->sruntime)) {
		ret = PTR_ERR(data->sruntime);
		data->sruntime = NULL;
		return ret;
	}

	return 0;
}

static int wcd9310_trigger(struct snd_pcm_substream *substream, int cmd,
			   struct snd_soc_dai *dai)
{
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(dai->component);
	struct wcd9310_dai_data *data = &wcd->dai[dai->id];

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		return wcd9310_slim_start(data);
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		wcd9310_slim_stop(wcd, data);
		if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
			wcd9310_slim_disconnect(wcd, data);
		break;
	}

	return 0;
}

static int wcd9310_set_channel_map(struct snd_soc_dai *dai,
				   unsigned int tx_num,
				   const unsigned int *tx_slot,
				   unsigned int rx_num,
				   const unsigned int *rx_slot)
{
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(dai->component);
	int i;

	if (!tx_slot || !rx_slot)
		return -EINVAL;

	for (i = 0; i < min(rx_num, WCD9310_NUM_RX_PORTS); i++)
		wcd->rx_chs[i].ch_num = rx_slot[i];
	for (i = 0; i < min(tx_num, WCD9310_NUM_TX_PORTS); i++)
		wcd->tx_chs[i].ch_num = tx_slot[i];

	return 0;
}

static int wcd9310_get_channel_map(const struct snd_soc_dai *dai,
				   unsigned int *tx_num, unsigned int *tx_slot,
				   unsigned int *rx_num, unsigned int *rx_slot)
{
	struct wcd9310_codec *wcd = snd_soc_component_get_drvdata(dai->component);
	bool rx = dai->id == AIF1_PB || dai->id == AIF2_PB;
	unsigned int *num = rx ? rx_num : tx_num;
	unsigned int *slot = rx ? rx_slot : tx_slot;
	struct wcd9310_slim_ch *ch;
	int i = 0;

	if (!num || !slot)
		return -EINVAL;

	list_for_each_entry(ch, &wcd->dai[dai->id].slim_ch_list, list)
		slot[i++] = ch->ch_num;
	*num = i;

	return 0;
}

static const struct snd_soc_dai_ops wcd9310_dai_ops = {
	.hw_params = wcd9310_hw_params,
	.trigger = wcd9310_trigger,
	.set_channel_map = wcd9310_set_channel_map,
	.get_channel_map = wcd9310_get_channel_map,
};

#define WCD9310_PB_DAI(_name, _id, _stream) {		\
	.name = _name,					\
	.id = _id,					\
	.playback = {					\
		.stream_name = _stream,			\
		.rates = WCD9310_RATES,			\
		.formats = SNDRV_PCM_FMTBIT_S16_LE,	\
		.rate_min = 8000,			\
		.rate_max = 192000,			\
		.channels_min = 1,			\
		.channels_max = 2,			\
	},						\
	.ops = &wcd9310_dai_ops,			\
}

#define WCD9310_CAP_DAI(_name, _id, _stream) {		\
	.name = _name,					\
	.id = _id,					\
	.capture = {					\
		.stream_name = _stream,			\
		.rates = WCD9310_RATES,			\
		.formats = SNDRV_PCM_FMTBIT_S16_LE,	\
		.rate_min = 8000,			\
		.rate_max = 192000,			\
		.channels_min = 1,			\
		.channels_max = 4,			\
	},						\
	.ops = &wcd9310_dai_ops,			\
}

static struct snd_soc_dai_driver wcd9310_dais[] = {
	WCD9310_PB_DAI("wcd9310_rx1", AIF1_PB, "AIF1 Playback"),
	WCD9310_CAP_DAI("wcd9310_tx1", AIF1_CAP, "AIF1 Capture"),
	WCD9310_PB_DAI("wcd9310_rx2", AIF2_PB, "AIF2 Playback"),
	WCD9310_CAP_DAI("wcd9310_tx2", AIF2_CAP, "AIF2 Capture"),
};

static bool wcd9310_slim_port_closing(struct wcd9310_codec *wcd,
				      unsigned int port)
{
	unsigned int i;

	if (port < WCD9310_RX_PORT_START)
		return false;

	for (i = 0; i < NUM_CODEC_DAIS; i++)
		if (test_bit(port - WCD9310_RX_PORT_START, &wcd->dai[i].closing))
			return true;

	return false;
}

/* Overflows, underflows and closings of the ports of the interface device */
static irqreturn_t wcd9310_slimbus_irq(int irq, void *data)
{
	struct wcd9310_codec *wcd = data;
	unsigned long status = 0;
	unsigned int i, port, val;
	irqreturn_t ret = IRQ_NONE;

	for (i = 0; i < DIV_ROUND_UP(WCD9310_NUM_PORTS, 8); i++) {
		if (regmap_read(wcd->if_regmap,
				WCD9310_SLIM_PGD_PORT_INT_STATUS0 + i, &val))
			return IRQ_NONE;
		status |= (unsigned long)val << (8 * i);
	}

	for_each_set_bit(port, &status, WCD9310_NUM_PORTS) {
		if (regmap_read(wcd->if_regmap,
				WCD9310_SLIM_PGD_PORT_INT_SOURCE0 + port, &val))
			val = 0;

		/*
		 * It goes on for as long as nothing takes the samples of the
		 * port, or feeds it: say so once, until the stream stops. Then
		 * the interrupt is needed to know when the port has closed.
		 */
		if (val & (WCD9310_SLIM_IRQ_OVERFLOW | WCD9310_SLIM_IRQ_UNDERFLOW) &&
		    !wcd9310_slim_port_closing(wcd, port)) {
			dev_err_ratelimited(wcd->dev, "%s on port %u\n",
					    val & WCD9310_SLIM_IRQ_OVERFLOW ?
				"Overflow" : "Underflow", port);
			regmap_clear_bits(wcd->if_regmap,
					  WCD9310_SLIM_PGD_PORT_INT_EN0 + port / 8,
					  BIT(port % 8));
		}

		regmap_write(wcd->if_regmap,
			     WCD9310_SLIM_PGD_PORT_INT_CLR0 + port / 8,
			     BIT(port % 8));
		ret = IRQ_HANDLED;

		if (port < WCD9310_RX_PORT_START ||
		    !(val & WCD9310_SLIM_IRQ_PORT_CLOSED))
			continue;

		for (i = 0; i < NUM_CODEC_DAIS; i++)
			if (test_and_clear_bit(port - WCD9310_RX_PORT_START,
					       &wcd->dai[i].closing))
				wake_up(&wcd->dai[i].close_wait);
	}

	return ret;
}

/*
 * LDO_H at 2.85 V, CFILT1 and CFILT3 at 1.8 V, CFILT2 at 2.7 V for the bias of
 * the headset. The value of a CFILT is k = 44 * mV / 2700 - 4, rounded up.
 */
static void wcd9310_micbias_init(struct wcd9310_codec *wcd)
{
	struct regmap *rm = wcd->regmap;

	regmap_update_bits(rm, WCD9310_LDO_H_MODE_1, 0x0c, 0x3 << 2);
	regmap_update_bits(rm, WCD9310_MICB_CFILT_1_VAL, 0xfc, 26 << 2);
	regmap_update_bits(rm, WCD9310_MICB_CFILT_2_VAL, 0xfc, 40 << 2);
	regmap_update_bits(rm, WCD9310_MICB_CFILT_3_VAL, 0xfc, 26 << 2);
	regmap_update_bits(rm, WCD9310_MICB_1_CTL, 0x60, 0 << 5);
	regmap_update_bits(rm, WCD9310_MICB_2_CTL, 0x60, 1 << 5);
	regmap_update_bits(rm, WCD9310_MICB_3_CTL, 0x60, 2 << 5);
	regmap_update_bits(rm, WCD9310_MICB_4_CTL, 0x60, 2 << 5);
}

static int wcd9310_component_probe(struct snd_soc_component *comp)
{
	struct wcd9310_codec *wcd = dev_get_drvdata(comp->dev);
	int i, irq, ret;

	snd_soc_component_init_regmap(comp, wcd->regmap);
	wcd->component = comp;

	for (i = 0; i < ARRAY_SIZE(wcd9310_reg_init); i++)
		regmap_update_bits(wcd->regmap, wcd9310_reg_init[i].reg,
				   wcd9310_reg_init[i].mask,
				   wcd9310_reg_init[i].val);
	wcd9310_micbias_init(wcd);

	irq = regmap_irq_get_virq(wcd->irq_data, WCD9310_IRQ_SLIMBUS);
	if (irq < 0)
		return irq;

	ret = request_threaded_irq(irq, NULL, wcd9310_slimbus_irq, IRQF_ONESHOT,
				   "wcd9310-slimbus", wcd);
	if (ret)
		return ret;

	for (i = 0; i < DIV_ROUND_UP(WCD9310_NUM_PORTS, 8); i++)
		regmap_write(wcd->if_regmap,
			     WCD9310_SLIM_PGD_PORT_INT_EN0 + i, 0xff);

	return 0;
}

static void wcd9310_component_remove(struct snd_soc_component *comp)
{
	struct wcd9310_codec *wcd = dev_get_drvdata(comp->dev);
	int i;

	free_irq(regmap_irq_get_virq(wcd->irq_data, WCD9310_IRQ_SLIMBUS), wcd);

	for (i = 0; i < WCD9310_NUM_DECIMATORS; i++)
		cancel_delayed_work_sync(&wcd->tx_hpf_work[i].dwork);

	for (i = 0; i < NUM_CODEC_DAIS; i++) {
		if (wcd->dai[i].sruntime)
			slim_stream_free(wcd->dai[i].sruntime);
		wcd->dai[i].sruntime = NULL;
	}
}

static const struct snd_soc_component_driver wcd9310_component_drv = {
	.probe = wcd9310_component_probe,
	.remove = wcd9310_component_remove,
	.controls = wcd9310_snd_controls,
	.num_controls = ARRAY_SIZE(wcd9310_snd_controls),
	.dapm_widgets = wcd9310_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(wcd9310_dapm_widgets),
	.dapm_routes = wcd9310_audio_map,
	.num_dapm_routes = ARRAY_SIZE(wcd9310_audio_map),
	.endianness = 1,
};

static bool wcd9310_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	/* The chip status and the interrupt controller */
	case WCD9310_REG(0x000) ... WCD9310_REG(0x0ff):
	case WCD9310_RX_HPH_L_STATUS:
	case WCD9310_RX_HPH_R_STATUS:
	case WCD9310_CDC_ANC1_FILT1_B1_CTL ... WCD9310_CDC_ANC1_FILT2_B3_CTL:
	case WCD9310_CDC_ANC2_FILT1_B1_CTL ... WCD9310_CDC_ANC2_FILT2_B3_CTL:
	case WCD9310_CDC_IIR1_COEF_B1_CTL ... WCD9310_CDC_IIR2_COEF_B5_CTL:
	case WCD9310_CDC_COMP1_SHUT_DOWN_STATUS:
	case WCD9310_CDC_COMP2_SHUT_DOWN_STATUS:
	/* Written again, with the same value, for the gain to take effect */
	case WCD9310_CDC_RX1_VOL_CTL_B2_CTL:
	case WCD9310_CDC_RX2_VOL_CTL_B2_CTL:
	case WCD9310_CDC_RX3_VOL_CTL_B2_CTL:
	case WCD9310_CDC_RX4_VOL_CTL_B2_CTL:
	case WCD9310_CDC_RX5_VOL_CTL_B2_CTL:
	case WCD9310_CDC_RX6_VOL_CTL_B2_CTL:
	case WCD9310_CDC_RX7_VOL_CTL_B2_CTL:
	case WCD9310_CDC_TX1_VOL_CTL_GAIN:
	case WCD9310_CDC_TX2_VOL_CTL_GAIN:
	case WCD9310_CDC_TX3_VOL_CTL_GAIN:
	case WCD9310_CDC_TX4_VOL_CTL_GAIN:
	case WCD9310_CDC_TX5_VOL_CTL_GAIN:
	case WCD9310_CDC_TX6_VOL_CTL_GAIN:
	case WCD9310_CDC_TX7_VOL_CTL_GAIN:
	case WCD9310_CDC_TX8_VOL_CTL_GAIN:
	case WCD9310_CDC_TX9_VOL_CTL_GAIN:
	case WCD9310_CDC_TX10_VOL_CTL_GAIN:
	case WCD9310_CDC_MBHC_EN_CTL ... WCD9310_MAX_REGISTER:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config wcd9310_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.cache_type = REGCACHE_MAPLE,
	.max_register = WCD9310_MAX_REGISTER,
	.volatile_reg = wcd9310_volatile_reg,
};

static const struct regmap_config wcd9310_ifc_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = WCD9310_MAX_REGISTER,
};

static const struct regmap_irq wcd9310_irqs[] = {
	REGMAP_IRQ_REG(WCD9310_IRQ_SLIMBUS, 0, BIT(0)),
	REGMAP_IRQ_REG(WCD9310_IRQ_MBHC_REMOVAL, 0, BIT(1)),
	REGMAP_IRQ_REG(WCD9310_IRQ_MBHC_SHORT_TERM, 0, BIT(2)),
	REGMAP_IRQ_REG(WCD9310_IRQ_MBHC_PRESS, 0, BIT(3)),
	REGMAP_IRQ_REG(WCD9310_IRQ_MBHC_RELEASE, 0, BIT(4)),
	REGMAP_IRQ_REG(WCD9310_IRQ_MBHC_POTENTIAL, 0, BIT(5)),
	REGMAP_IRQ_REG(WCD9310_IRQ_MBHC_INSERTION, 0, BIT(6)),
	REGMAP_IRQ_REG(WCD9310_IRQ_HPH_PA_OCPL_FAULT, 2, BIT(0)),
	REGMAP_IRQ_REG(WCD9310_IRQ_HPH_PA_OCPR_FAULT, 2, BIT(1)),
};

static const struct regmap_irq_chip wcd9310_irq_chip = {
	.name = "wcd9310",
	.status_base = WCD9310_INTR_STATUS0,
	.mask_base = WCD9310_INTR_MASK0,
	.ack_base = WCD9310_INTR_CLEAR0,
	.num_regs = 3,
	.irqs = wcd9310_irqs,
	.num_irqs = ARRAY_SIZE(wcd9310_irqs),
};

static int wcd9310_bring_up(struct wcd9310_codec *wcd)
{
	struct regmap *rm = wcd->regmap;
	unsigned int id[4], version;
	int i, ret;

	ret = regmap_write(rm, WCD9310_LEAKAGE_CTL, 0x4);
	if (ret)
		return ret;
	regmap_write(rm, WCD9310_CDC_CTL, 0);
	usleep_range(5000, 5100);
	regmap_write(rm, WCD9310_CDC_CTL, 3);
	regmap_write(rm, WCD9310_LEAKAGE_CTL, 3);

	for (i = 0; i < ARRAY_SIZE(id); i++) {
		ret = regmap_read(rm, WCD9310_CHIP_ID_BYTE_0 + i, &id[i]);
		if (ret)
			return ret;
	}
	ret = regmap_read(rm, WCD9310_CHIP_VERSION, &version);
	if (ret)
		return ret;
	version &= 0x1f;

	dev_info(wcd->dev, "WCD9310 id %02x%02x%02x%02x version %u\n",
		 id[3], id[2], id[1], id[0], version);

	/* The registers of MIC BIAS4 are elsewhere on the 1.x chips */
	if (version < 2) {
		dev_err(wcd->dev, "Unsupported version\n");
		return -ENODEV;
	}

	/* Only the interrupt of the ports is a level */
	regmap_write(rm, WCD9310_INTR_LEVEL0, 0x01);
	regmap_write(rm, WCD9310_INTR_LEVEL1, 0);
	regmap_write(rm, WCD9310_INTR_LEVEL2, 0);

	return 0;
}

static int wcd9310_slim_probe(struct slim_device *slim)
{
	struct device *dev = &slim->dev;
	struct wcd9310_codec *wcd;
	int i, ret;

	/* The interface device only gives access to its registers */
	if (slim->e_addr.dev_index == WCD9310_SLIM_INTERFACE_DEVICE_INDEX)
		return 0;

	wcd = devm_kzalloc(dev, sizeof(*wcd), GFP_KERNEL);
	if (!wcd)
		return -ENOMEM;

	wcd->dev = dev;
	wcd->slim = slim;

	for (i = 0; i < NUM_CODEC_DAIS; i++) {
		INIT_LIST_HEAD(&wcd->dai[i].slim_ch_list);
		init_waitqueue_head(&wcd->dai[i].close_wait);
	}
	for (i = 0; i < WCD9310_NUM_RX_PORTS; i++) {
		wcd->rx_chs[i].port = WCD9310_RX_PORT_START + i;
		wcd->rx_chs[i].shift = i;
		INIT_LIST_HEAD(&wcd->rx_chs[i].list);
	}
	for (i = 0; i < WCD9310_NUM_TX_PORTS; i++) {
		wcd->tx_chs[i].port = i;
		wcd->tx_chs[i].shift = i;
		INIT_LIST_HEAD(&wcd->tx_chs[i].list);
	}
	for (i = 0; i < WCD9310_NUM_DECIMATORS; i++) {
		wcd->tx_hpf_work[i].wcd = wcd;
		wcd->tx_hpf_work[i].decimator = i;
		INIT_DELAYED_WORK(&wcd->tx_hpf_work[i].dwork,
				  wcd9310_tx_hpf_work);
	}

	/* Held in reset until the supplies are up */
	wcd->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(wcd->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(wcd->reset_gpio),
				     "Failed to get the reset GPIO\n");

	wcd->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(wcd->mclk))
		return dev_err_probe(dev, PTR_ERR(wcd->mclk),
				     "Failed to get MCLK\n");

	ret = clk_set_rate(wcd->mclk, WCD9310_MCLK_RATE);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set the MCLK rate\n");

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(wcd9310_supplies),
					     wcd9310_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable the supplies\n");

	/* The codec enumerates as soon as it is out of reset */
	dev_set_drvdata(dev, wcd);

	msleep(20);
	gpiod_set_value_cansleep(wcd->reset_gpio, 0);
	msleep(20);

	return 0;
}

static int wcd9310_slim_status(struct slim_device *slim,
			       enum slim_device_status status)
{
	struct device *dev = &slim->dev;
	struct wcd9310_codec *wcd;
	struct device_node *np;
	int irq, ret;

	if (slim->e_addr.dev_index == WCD9310_SLIM_INTERFACE_DEVICE_INDEX)
		return 0;

	wcd = dev_get_drvdata(dev);
	if (status != SLIM_DEVICE_STATUS_UP || wcd->regmap)
		return 0;

	np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!np) {
		dev_err(dev, "No interface device in the DT\n");
		return -EINVAL;
	}
	wcd->slim_ifc_dev = of_slim_get_device(slim->ctrl, np);
	of_node_put(np);
	if (!wcd->slim_ifc_dev) {
		dev_err(dev, "Failed to get the interface device\n");
		return -EINVAL;
	}

	/*
	 * It enumerates once the codec is out of reset, after its own probe
	 * asked for its address: ask again.
	 */
	slim_get_logical_addr(wcd->slim_ifc_dev);

	wcd->if_regmap = devm_regmap_init_slimbus(wcd->slim_ifc_dev,
						  &wcd9310_ifc_regmap_config);
	if (IS_ERR(wcd->if_regmap))
		return PTR_ERR(wcd->if_regmap);

	wcd->regmap = devm_regmap_init_slimbus(slim, &wcd9310_regmap_config);
	if (IS_ERR(wcd->regmap)) {
		ret = PTR_ERR(wcd->regmap);
		wcd->regmap = NULL;
		return ret;
	}

	ret = wcd9310_bring_up(wcd);
	if (ret) {
		dev_err(dev, "Failed to bring up the codec: %d\n", ret);
		return ret;
	}

	irq = of_irq_get(dev->of_node, 0);
	if (irq <= 0)
		return irq ?: -EINVAL;

	ret = devm_regmap_add_irq_chip(dev, wcd->regmap, irq,
				       IRQF_TRIGGER_HIGH | IRQF_ONESHOT, 0,
				       &wcd9310_irq_chip, &wcd->irq_data);
	if (ret) {
		dev_err(dev, "Failed to add the interrupt chip: %d\n", ret);
		return ret;
	}

	return devm_snd_soc_register_component(dev, &wcd9310_component_drv,
					       wcd9310_dais,
					       ARRAY_SIZE(wcd9310_dais));
}

static const struct slim_device_id wcd9310_slim_id[] = {
	{ SLIM_MANF_ID_QCOM, SLIM_PROD_CODE_WCD9310, 0x1, 0x0 },
	{ SLIM_MANF_ID_QCOM, SLIM_PROD_CODE_WCD9310, 0x0, 0x0 },
	{ }
};
MODULE_DEVICE_TABLE(slim, wcd9310_slim_id);

static struct slim_driver wcd9310_slim_driver = {
	.driver = {
		.name = "wcd9310-slim",
	},
	.probe = wcd9310_slim_probe,
	.device_status = wcd9310_slim_status,
	.id_table = wcd9310_slim_id,
};
module_slim_driver(wcd9310_slim_driver);

MODULE_DESCRIPTION("Qualcomm WCD9310 audio codec driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("slim:217:060:*");
