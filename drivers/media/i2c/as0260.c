// SPDX-License-Identifier: GPL-2.0-only
/*
 * Aptina AS0260, a 2 megapixel sensor with an image processor
 *
 * Copyright (c) 2011, PANTECH. All rights reserved.
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define AS0260_REG_BOOT_MODE		0x001c
#define AS0260_BOOT_STATE_MASK			0xff00
#define AS0260_BOOT_STATE_RUNNING		0x2f00
#define AS0260_REG_COMMAND		0x0080
#define AS0260_COMMAND_SET_STATE		BIT(1)
#define AS0260_COMMAND_OK			BIT(15)
#define AS0260_REG_LOGICAL_ACCESS	0x098e
#define AS0260_REG_CHIP_ID		0x3000
#define AS0260_CHIP_ID				0x4580
#define AS0260_REG_FRAME_LINES		0x300a
#define AS0260_REG_EXPOSURE		0x3012
#define AS0260_REG_GAIN			0x305e
#define AS0260_GAIN_FINE			GENMASK(6, 0)
#define AS0260_GAIN_HALF_MORE			BIT(7)	/* only without the next but one */
#define AS0260_GAIN_THIRDS			GENMASK(9, 8)
#define AS0260_GAIN_COLUMN			GENMASK(11, 10)
#define AS0260_GAIN_DIGITAL			GENMASK(15, 12)
#define AS0260_REG_RED_GAIN		0x32d4
#define AS0260_REG_BLUE_GAIN		0x32da
#define AS0260_REG_AE_ALGO		0xa804
#define AS0260_AE_ALGO_ON			0x00bf
#define AS0260_AE_ALGO_LOCKED			0x00be
#define AS0260_REG_READ_MODE		0xc830
#define AS0260_READ_MODE_MIRROR			BIT(0)
#define AS0260_READ_MODE_FLIP			BIT(1)
#define AS0260_REG_OUTPUT_WIDTH		0xc86c
#define AS0260_REG_OUTPUT_HEIGHT	0xc86e
#define AS0260_REG_OUTPUT_FORMAT	0xc870
#define AS0260_OUTPUT_YUV			0x4010
#define AS0260_OUTPUT_RAW			0x4282
#define AS0260_REG_AE_MAX_DIGITAL_GAIN	0xc88a
#define AS0260_REG_AE_MIN_RATE		0xc890
#define AS0260_REG_AWB_RATIOS		0xc8ca
#define AS0260_REG_COLOR_TEMPERATURE	0xc8f2
#define AS0260_REG_AWB_MODE		0xc941
#define AS0260_AWB_MODE_MANUAL			0x01
#define AS0260_AWB_MODE_AUTO			0x03
#define AS0260_REG_AWB_GAINS		0xc944
#define AS0260_REG_GAMMA		0xc9c4
#define AS0260_REG_NEXT_STATE		0xdc00
#define AS0260_STATE_CHANGE_CONFIG		0x28
#define AS0260_STATE_START_STREAMING		0x34
#define AS0260_STATE_SUSPEND			0x40
#define AS0260_STATE_SUSPENDED			0x41

/* 24 MHz to 768 Mbit/s for each lane */
#define AS0260_LINK_FREQ		384000000
#define AS0260_LANES			2

#define AS0260_LINES_PER_SECOND		35069
#define AS0260_FRAME_LINES_MIN		1178	/* 30 frames in a second */
#define AS0260_EXPOSURE_MARGIN		11
#define AS0260_GAIN_ONE			32
#define AS0260_WB_ONE			1024
#define AS0260_WB_SCALE			8	/* 128 in the registers */

/* Consecutive registers are written at once, up to this many bytes */
#define AS0260_BURST			32

struct as0260_reg {
	u16 reg;
	u16 val;
	u8 op;
};

enum {
	AS0260_OP_WRITE8 = 1,
	AS0260_OP_WRITE16 = 2,
	AS0260_OP_BOOTED,	/* wait for the controller of the sensor */
	AS0260_OP_DONE,		/* wait for the bits of the command to clear */
	AS0260_OP_TRIM,		/* add 2 to the value, 7 is the most */
	AS0260_OP_SIZE,		/* the size of the output */
};

#define AS0260_8(_reg, _val)	{ _reg, _val, AS0260_OP_WRITE8 }
#define AS0260_16(_reg, _val)	{ _reg, _val, AS0260_OP_WRITE16 }
#define AS0260_BOOTED		{ AS0260_REG_BOOT_MODE, 0, AS0260_OP_BOOTED }
#define AS0260_DONE(_val)	{ AS0260_REG_COMMAND, _val, AS0260_OP_DONE }
#define AS0260_TRIM(_reg)	{ _reg, 0, AS0260_OP_TRIM }
#define AS0260_SIZE		{ AS0260_REG_OUTPUT_WIDTH, 0, AS0260_OP_SIZE }

#include "as0260_table.h"

struct as0260_mode {
	u32 width;
	u32 height;
};

static const struct as0260_mode as0260_modes[] = {
	{ 1280, 720 },
	{ 1920, 1088 },
};

/* Nominal ones, 100 is a gain of one */
static const s64 as0260_isos[] = {
	50, 64, 80, 100, 125, 160, 200, 250, 320, 400, 500, 640, 800, 1000, 1250, 1600
};

static const s64 as0260_link_freqs[] = { AS0260_LINK_FREQ };

struct as0260_supply {
	const char *name;
	unsigned int delay_us;
};

/* In the order that they are switched on in, with the delay after each */
static const struct as0260_supply as0260_supplies[] = {
	{ "vdd", 50000 },		/* 1.2 V, core */
	{ "vddi2c", 0 },		/* 1.8 V, pull-ups of the bus */
	{ "vddio", 1000 },		/* 1.8 V */
	{ "vaa", 1000 },		/* 2.8 V */
};

struct as0260 {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct gpio_desc *standby;
	struct regulator *supplies[ARRAY_SIZE(as0260_supplies)];

	struct v4l2_ctrl_handler ctrls;
	struct {
		struct v4l2_ctrl *exposure_auto;
		struct v4l2_ctrl *exposure;
		struct v4l2_ctrl *iso;
	};
	struct {
		struct v4l2_ctrl *wb;
		struct v4l2_ctrl *red;
		struct v4l2_ctrl *blue;
	};
	struct {
		struct v4l2_ctrl *hflip;
		struct v4l2_ctrl *vflip;
	};
	struct v4l2_ctrl *lock;
	u32 code;
	const struct as0260_mode *mode;
	bool configured;	/* the sensor can be written to */
	bool streaming;
	/* What the controller had before the exposure was set by hand */
	bool manual;
	u16 automatic[3];
	/* The balance to keep while it is locked, also over a stop of the stream */
	int locked_red, locked_blue, locked_temperature;
};

#define to_as0260(_sd) container_of(_sd, struct as0260, sd)

static int as0260_send(struct as0260 *as, const u8 *buf, size_t len)
{
	int ret = i2c_master_send(as->client, buf, len);

	if (ret == len)
		return 0;

	dev_err(&as->client->dev, "write to 0x%04x failed: %d\n",
		get_unaligned_be16(buf), ret);
	return ret < 0 ? ret : -EIO;
}

static int as0260_write8(struct as0260 *as, u16 reg, u8 val)
{
	u8 buf[3];

	put_unaligned_be16(reg, buf);
	buf[2] = val;

	return as0260_send(as, buf, sizeof(buf));
}

static int as0260_write16(struct as0260 *as, u16 reg, u16 val)
{
	u8 buf[4];

	put_unaligned_be16(reg, buf);
	put_unaligned_be16(val, buf + 2);

	return as0260_send(as, buf, sizeof(buf));
}

static int as0260_read16(struct as0260 *as, u16 reg)
{
	struct i2c_client *client = as->client;
	__be16 addr = cpu_to_be16(reg), val;
	struct i2c_msg msgs[] = {
		{ .addr = client->addr, .len = 2, .buf = (u8 *)&addr },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = 2, .buf = (u8 *)&val },
	};
	int ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret == ARRAY_SIZE(msgs))
		return be16_to_cpu(val);

	return ret < 0 ? ret : -EIO;
}

static int as0260_wait_done(struct as0260 *as, u16 mask)
{
	int val, ret;

	ret = read_poll_timeout(as0260_read16, val, val < 0 || !(val & mask),
				5000, 500000, false, as, AS0260_REG_COMMAND);
	if (val < 0)
		return val;
	if (ret)
		dev_err(&as->client->dev, "command 0x%04x does not end\n", val);

	return ret;
}

static int as0260_wait_booted(struct as0260 *as)
{
	int val, ret;

	ret = read_poll_timeout(as0260_read16, val, val < 0 ||
				(val & AS0260_BOOT_STATE_MASK) >= AS0260_BOOT_STATE_RUNNING,
				5000, 1000000, false, as, AS0260_REG_BOOT_MODE);
	if (val < 0)
		return val;
	if (ret)
		dev_err(&as->client->dev, "does not start: 0x%04x\n", val);

	return ret;
}

static int as0260_write_size(struct as0260 *as)
{
	int ret = as0260_write16(as, AS0260_REG_OUTPUT_WIDTH, as->mode->width);

	return ret ?: as0260_write16(as, AS0260_REG_OUTPUT_HEIGHT, as->mode->height);
}

static int as0260_write_table(struct as0260 *as, const struct as0260_reg *t,
			      unsigned int num)
{
	const struct as0260_reg *end = t + num;
	u8 buf[2 + AS0260_BURST];
	unsigned int len;
	int ret = 0;
	u16 next;

	while (!ret && t < end) {
		switch (t->op) {
		case AS0260_OP_BOOTED:
			ret = as0260_wait_booted(as);
			t++;
			break;
		case AS0260_OP_DONE:
			ret = as0260_wait_done(as, t->val);
			t++;
			break;
		case AS0260_OP_TRIM:
			ret = as0260_read16(as, t->reg);
			if (ret >= 0)
				ret = as0260_write16(as, t->reg, min(ret + 2, 7));
			t++;
			break;
		case AS0260_OP_SIZE:
			/* It already sends frames before the end of the table */
			ret = as0260_write_size(as);
			t++;
			break;
		default:
			put_unaligned_be16(t->reg, buf);
			len = 2;
			next = t->reg;
			while (t < end && t->op <= AS0260_OP_WRITE16 &&
			       t->reg == next && len + t->op <= sizeof(buf)) {
				if (t->op == AS0260_OP_WRITE16)
					put_unaligned_be16(t->val, buf + len);
				else
					buf[len] = t->val;
				len += t->op;
				next += t->op;
				t++;
			}
			ret = as0260_send(as, buf, len);
			break;
		}
	}

	return ret;
}

static int as0260_set_state(struct as0260 *as, u8 state)
{
	int ret;

	ret = as0260_write16(as, AS0260_REG_LOGICAL_ACCESS, AS0260_REG_NEXT_STATE);
	if (!ret)
		ret = as0260_write8(as, AS0260_REG_NEXT_STATE, state);
	if (!ret)
		ret = as0260_write16(as, AS0260_REG_COMMAND,
				     AS0260_COMMAND_OK | AS0260_COMMAND_SET_STATE);

	return ret ?: as0260_wait_done(as, AS0260_COMMAND_SET_STATE);
}

/* It still sends the frame that it is at, wait for the end of that */
static int as0260_suspend(struct as0260 *as)
{
	int val, ret;

	ret = as0260_set_state(as, AS0260_STATE_SUSPEND);
	if (ret)
		return ret;

	/* The current state is in the lower byte, after the next one */
	ret = read_poll_timeout(as0260_read16, val, val < 0 ||
				(val & 0xff) == AS0260_STATE_SUSPENDED,
				5000, 1000000, false, as, AS0260_REG_NEXT_STATE);
	if (val < 0)
		return val;
	if (ret)
		dev_err(&as->client->dev, "does not stop: 0x%04x\n", val);

	return ret;
}

/* The gains of red and blue for three lights, from the table of the vendor */
static const struct {
	u16 temperature, red, blue;
} as0260_lights[] = {
	{ 2500, 1000, 3192 },
	{ 3431, 1064, 2576 },
	{ 6500, 1528, 1768 },
};

/* The controller has only these when the balance is not automatic. All of one if there is one */
static int as0260_set_ratios(struct as0260 *as, u16 red, u16 blue)
{
	u8 buf[2 + 4 * ARRAY_SIZE(as0260_lights)];
	int i;

	put_unaligned_be16(AS0260_REG_AWB_RATIOS, buf);
	for (i = 0; i < ARRAY_SIZE(as0260_lights); i++) {
		put_unaligned_be16((red ?: as0260_lights[i].red) / AS0260_WB_SCALE,
				   &buf[2 + 4 * i]);
		put_unaligned_be16((blue ?: as0260_lights[i].blue) / AS0260_WB_SCALE,
				   &buf[4 + 4 * i]);
	}

	return as0260_send(as, buf, sizeof(buf));
}

/* What the sensor multiplies the colors with */
static int as0260_get_gains(struct as0260 *as, int *red, int *blue)
{
	*red = as0260_read16(as, AS0260_REG_RED_GAIN);
	if (*red < 0)
		return *red;
	*blue = as0260_read16(as, AS0260_REG_BLUE_GAIN);
	if (*blue < 0)
		return *blue;

	*red = clamp_t(s32, *red * AS0260_WB_SCALE, as->red->minimum, as->red->maximum);
	*blue = clamp_t(s32, *blue * AS0260_WB_SCALE, as->blue->minimum, as->blue->maximum);

	return 0;
}

static int as0260_set_wb(struct as0260 *as)
{
	/* The gains for the left and the right end of the color temperatures */
	static const u8 gains[][6] = {
		[V4L2_WHITE_BALANCE_MANUAL] = { 0x80, 0x80, 0x80, 0x80, 0x80, 0x80 },
		[V4L2_WHITE_BALANCE_AUTO] = { 0x80, 0x80, 0x80, 0x80, 0x80, 0x7e },
		[V4L2_WHITE_BALANCE_INCANDESCENT] = { 0x72, 0x80, 0x90, 0x80, 0x80, 0x80 },
		[V4L2_WHITE_BALANCE_FLUORESCENT] = { 0x80, 0x80, 0x80, 0xa9, 0x80, 0x8c },
		[V4L2_WHITE_BALANCE_DAYLIGHT] = { 0x80, 0x80, 0x80, 0xa7, 0x80, 0x7e },
		[V4L2_WHITE_BALANCE_CLOUDY] = { 0x80, 0x80, 0x80, 0xcb, 0x80, 0x6d },
	};
	static const u16 temperatures[] = {
		[V4L2_WHITE_BALANCE_MANUAL] = 6500,
		[V4L2_WHITE_BALANCE_INCANDESCENT] = 2500,
		[V4L2_WHITE_BALANCE_FLUORESCENT] = 4000,
		[V4L2_WHITE_BALANCE_DAYLIGHT] = 6500,
		[V4L2_WHITE_BALANCE_CLOUDY] = 6500,
	};
	s32 val = as->wb->val;
	bool automatic = val == V4L2_WHITE_BALANCE_AUTO;
	bool locked = automatic && as->lock->val & V4L2_LOCK_WHITE_BALANCE;
	int red = 0, blue = 0, temperature, ret;
	u8 buf[2 + sizeof(gains[0])];

	if (!locked) {
		as->locked_red = 0;
		temperature = temperatures[val];
	} else {
		if (!as->locked_red) {
			/* There is nothing to keep before the start */
			if (!as->streaming)
				return 0;
			ret = as0260_read16(as, AS0260_REG_COLOR_TEMPERATURE);
			if (ret < 0)
				return ret;
			as->locked_temperature = ret;
			ret = as0260_get_gains(as, &as->locked_red, &as->locked_blue);
			if (ret)
				return ret;
		}
		red = as->locked_red;
		blue = as->locked_blue;
		temperature = as->locked_temperature;
		val = V4L2_WHITE_BALANCE_MANUAL;
	}
	if (as->wb->val == V4L2_WHITE_BALANCE_MANUAL) {
		red = as->red->val;
		blue = as->blue->val;
	}

	ret = as0260_set_ratios(as, red, blue);
	if (ret)
		return ret;

	put_unaligned_be16(AS0260_REG_AWB_GAINS, buf);
	memcpy(buf + 2, gains[val], sizeof(gains[val]));
	ret = as0260_send(as, buf, sizeof(buf));
	if (!ret)
		ret = as0260_write8(as, AS0260_REG_AWB_MODE, val == V4L2_WHITE_BALANCE_AUTO ?
				    AS0260_AWB_MODE_AUTO : AS0260_AWB_MODE_MANUAL);
	/* The matrix of the colors is the one for it */
	if (ret || val == V4L2_WHITE_BALANCE_AUTO)
		return ret;

	return as0260_write16(as, AS0260_REG_COLOR_TEMPERATURE, temperature);
}

/* Either a longer exposure or more gain in the dark, the rate is in 1/256 */
static int as0260_set_min_rate(struct as0260 *as, bool variable)
{
	int ret = as0260_write16(as, AS0260_REG_AE_MIN_RATE, (variable ? 10 : 30) << 8);

	return ret ?: as0260_write16(as, AS0260_REG_AE_MAX_DIGITAL_GAIN,
				     variable ? 0x00d0 : 0x0200);
}

static int as0260_set_flip(struct as0260 *as)
{
	/* The order of the colours of raw pictures depends on it */
	if (as->code != MEDIA_BUS_FMT_UYVY8_1X16)
		return as0260_write16(as, AS0260_REG_READ_MODE, AS0260_READ_MODE_FLIP);

	/* It is mounted upside down */
	return as0260_write16(as, AS0260_REG_READ_MODE,
			      (as->hflip->val ? AS0260_READ_MODE_MIRROR : 0) |
			      (as->vflip->val ? 0 : AS0260_READ_MODE_FLIP));
}

static const u16 as0260_exposure_regs[] = {
	AS0260_REG_FRAME_LINES, AS0260_REG_EXPOSURE, AS0260_REG_GAIN
};

static int as0260_save_exposure(struct as0260 *as)
{
	int i, val;

	for (i = 0; i < ARRAY_SIZE(as0260_exposure_regs); i++) {
		val = as0260_read16(as, as0260_exposure_regs[i]);
		if (val < 0)
			return val;
		as->automatic[i] = val;
	}
	as->manual = true;

	return 0;
}

/*
 * The controller only writes what is different from what it had before, which
 * is nothing when it is dark and stays dark. The size of the frame can be for
 * another rate by now, the change of the configuration takes care of that.
 */
static int as0260_restore_exposure(struct as0260 *as)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(as0260_exposure_regs); i++) {
		ret = as0260_write16(as, as0260_exposure_regs[i], as->automatic[i]);
		if (ret)
			return ret;
	}
	as->manual = false;

	return as->streaming ? as0260_set_state(as, AS0260_STATE_CHANGE_CONFIG) : 0;
}

/* The registers of the sensor itself, the controller leaves them alone then */
static int as0260_set_exposure(struct as0260 *as)
{
	/* The gains that the controller uses too, in 1/3, and up to where each */
	static const struct {
		u16 most, thirds, bits;
	} stages[] = {
		{ 250, 3, 0 },
		{ 500, 6, FIELD_PREP_CONST(AS0260_GAIN_COLUMN, 2) },
		{ 1000, 12, FIELD_PREP_CONST(AS0260_GAIN_COLUMN, 3) },
		{ 1600, 16, FIELD_PREP_CONST(AS0260_GAIN_COLUMN, 3) |
			    FIELD_PREP_CONST(AS0260_GAIN_THIRDS, 1) },
	};
	bool manual = as->exposure_auto->val == V4L2_EXPOSURE_MANUAL;
	u32 lines, iso, fine;
	int ret = 0, i = 0;

	if (manual && !as->manual)
		ret = as0260_save_exposure(as);
	else if (!manual && as->manual)
		ret = as0260_restore_exposure(as);
	if (ret)
		return ret;

	ret = as0260_write16(as, AS0260_REG_AE_ALGO,
			     manual || as->lock->val & V4L2_LOCK_EXPOSURE ?
			     AS0260_AE_ALGO_LOCKED : AS0260_AE_ALGO_ON);
	if (ret || !manual)
		return ret;

	/* In 100 us, and at most 0.25 s */
	lines = max(as->exposure->val * AS0260_LINES_PER_SECOND / 10000, 1);
	iso = as0260_isos[as->iso->val];
	while (i < ARRAY_SIZE(stages) - 1 && iso > stages[i].most)
		i++;
	fine = DIV_ROUND_CLOSEST(iso * AS0260_GAIN_ONE * 3, 100 * stages[i].thirds);

	ret = as0260_write16(as, AS0260_REG_FRAME_LINES,
			     max(lines + AS0260_EXPOSURE_MARGIN, AS0260_FRAME_LINES_MIN));
	if (!ret)
		ret = as0260_write16(as, AS0260_REG_EXPOSURE, lines);

	return ret ?: as0260_write16(as, AS0260_REG_GAIN,
				     FIELD_PREP(AS0260_GAIN_DIGITAL, 1) | stages[i].bits |
				     FIELD_PREP(AS0260_GAIN_FINE, fine));
}

static int as0260_get_exposure(struct as0260 *as)
{
	/* Both measured, the second one in 1/12 */
	static const u8 columns[] = { 1, 3, 2, 4 }, twelfths[] = { 12, 16, 24, 48 };
	int lines, gain, iso, i, nearest = 0;

	lines = as0260_read16(as, AS0260_REG_EXPOSURE);
	if (lines < 0)
		return lines;
	gain = as0260_read16(as, AS0260_REG_GAIN);
	if (gain < 0)
		return gain;

	as->exposure->val = clamp_t(s32, lines * 10000 / AS0260_LINES_PER_SECOND,
				    as->exposure->minimum, as->exposure->maximum);
	iso = FIELD_GET(AS0260_GAIN_FINE, gain) * max(FIELD_GET(AS0260_GAIN_DIGITAL, gain), 1) *
	      columns[FIELD_GET(AS0260_GAIN_COLUMN, gain)] *
	      twelfths[FIELD_GET(AS0260_GAIN_THIRDS, gain)] * 100 / (AS0260_GAIN_ONE * 12);
	if (gain & AS0260_GAIN_HALF_MORE && !(gain & AS0260_GAIN_COLUMN))
		iso = iso * 3 / 2;
	for (i = 1; i < ARRAY_SIZE(as0260_isos); i++)
		if (abs(iso - (int)as0260_isos[i]) < abs(iso - (int)as0260_isos[nearest]))
			nearest = i;
	as->iso->val = nearest;

	return 0;
}

static int as0260_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct as0260 *as = container_of(ctrl->handler, struct as0260, ctrls);
	int red, blue, ret;

	if (!as->streaming)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE_AUTO:
		return as0260_get_exposure(as);
	case V4L2_CID_AUTO_N_PRESET_WHITE_BALANCE:
		ret = as0260_get_gains(as, &red, &blue);
		if (ret)
			return ret;
		as->red->val = red;
		as->blue->val = blue;
		return 0;
	default:
		return -EINVAL;
	}
}

/* This writes the registers of the exposure again too */
static int as0260_change_config(struct as0260 *as)
{
	int ret = as0260_set_state(as, AS0260_STATE_CHANGE_CONFIG);

	if (ret || as->exposure_auto->cur.val != V4L2_EXPOSURE_MANUAL)
		return ret;

	return as0260_set_exposure(as);
}

static int as0260_s_ctrl(struct v4l2_ctrl *ctrl)
{
	/* From the vendor kernel, for -4 to 4 */
	static const u16 gammas[] = {
		0x0064, 0x0082, 0x00a0, 0x00be, 0x00e3, 0x00f0, 0x0104, 0x0118, 0x012c
	};
	struct as0260 *as = container_of(ctrl->handler, struct as0260, ctrls);
	int ret;

	/* All of them are set before the stream starts */
	if (!as->configured)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_BRIGHTNESS:
		return as0260_write16(as, AS0260_REG_GAMMA, gammas[ctrl->val + 4]);
	case V4L2_CID_AUTO_N_PRESET_WHITE_BALANCE:
		return as0260_set_wb(as);
	case V4L2_CID_3A_LOCK:
		ret = as0260_set_wb(as);
		if (ret)
			return ret;
		return as0260_set_exposure(as);
	case V4L2_CID_EXPOSURE_AUTO:
		return as0260_set_exposure(as);
	case V4L2_CID_EXPOSURE_AUTO_PRIORITY:
		ret = as0260_set_min_rate(as, ctrl->val);
		if (ret || !as->streaming)
			return ret;
		return as0260_change_config(as);
	case V4L2_CID_HFLIP:
		ret = as0260_set_flip(as);
		if (ret || !as->streaming)
			return ret;
		return as0260_change_config(as);
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops as0260_ctrl_ops = {
	.g_volatile_ctrl = as0260_g_volatile_ctrl,
	.s_ctrl = as0260_s_ctrl,
};

static int as0260_init_ctrls(struct as0260 *as)
{
	struct v4l2_ctrl_handler *hdl = &as->ctrls;
	const struct v4l2_ctrl_ops *ops = &as0260_ctrl_ops;
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(hdl, 13);

	ctrl = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				      as0260_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* Double data rate, 16 bits per pixel */
	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, 0,
			  AS0260_LINK_FREQ * 2 / 16 * AS0260_LANES, 1,
			  AS0260_LINK_FREQ * 2 / 16 * AS0260_LANES);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_BRIGHTNESS, -4, 4, 1, 0);
	as->wb = v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_AUTO_N_PRESET_WHITE_BALANCE,
					V4L2_WHITE_BALANCE_CLOUDY,
					~(BIT(V4L2_WHITE_BALANCE_MANUAL) |
					  BIT(V4L2_WHITE_BALANCE_AUTO) |
					  BIT(V4L2_WHITE_BALANCE_INCANDESCENT) |
					  BIT(V4L2_WHITE_BALANCE_FLUORESCENT) |
					  BIT(V4L2_WHITE_BALANCE_DAYLIGHT) |
					  BIT(V4L2_WHITE_BALANCE_CLOUDY)),
					V4L2_WHITE_BALANCE_AUTO);
	as->red = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_RED_BALANCE, AS0260_WB_ONE / 4,
				    AS0260_WB_ONE * 8 - AS0260_WB_SCALE, 1, AS0260_WB_ONE);
	as->blue = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_BLUE_BALANCE, AS0260_WB_ONE / 4,
				     AS0260_WB_ONE * 8 - AS0260_WB_SCALE, 1, AS0260_WB_ONE);
	as->exposure_auto = v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_EXPOSURE_AUTO,
						   V4L2_EXPOSURE_MANUAL, 0,
						   V4L2_EXPOSURE_AUTO);
	as->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE_ABSOLUTE,
					 1, 2500, 1, 333);
	as->iso = v4l2_ctrl_new_int_menu(hdl, ops, V4L2_CID_ISO_SENSITIVITY,
					 ARRAY_SIZE(as0260_isos) - 1, 3, as0260_isos);
	as->lock = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_3A_LOCK, 0,
				     V4L2_LOCK_EXPOSURE | V4L2_LOCK_WHITE_BALANCE, 0, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0, 1, 1, 1);
	as->hflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	as->vflip = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VFLIP, 0, 1, 1, 0);

	if (hdl->error) {
		v4l2_ctrl_handler_free(hdl);
		return hdl->error;
	}

	v4l2_ctrl_auto_cluster(3, &as->wb, V4L2_WHITE_BALANCE_MANUAL, true);
	v4l2_ctrl_auto_cluster(3, &as->exposure_auto, V4L2_EXPOSURE_MANUAL, true);
	v4l2_ctrl_cluster(2, &as->hflip);
	as->sd.ctrl_handler = hdl;

	return 0;
}

/* The raw pixels are 10 bits at the top of 16, there are only all of them */
static const u32 as0260_codes[] = {
	MEDIA_BUS_FMT_UYVY8_1X16,
	MEDIA_BUS_FMT_SBGGR10_2X8_PADLO_LE,
};

static void as0260_fill_format(const struct as0260_mode *mode, u32 code,
			       struct v4l2_mbus_framefmt *fmt)
{
	bool raw = code != MEDIA_BUS_FMT_UYVY8_1X16;

	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = code;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = raw ? V4L2_COLORSPACE_RAW : V4L2_COLORSPACE_SRGB;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = raw ? V4L2_XFER_FUNC_NONE : V4L2_XFER_FUNC_SRGB;
}

static int as0260_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(as0260_codes))
		return -EINVAL;

	code->code = as0260_codes[code->index];

	return 0;
}

static int as0260_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	unsigned int first;

	if (fse->code == as0260_codes[0])
		first = 0;
	else if (fse->code == as0260_codes[1])
		first = ARRAY_SIZE(as0260_modes) - 1;
	else
		return -EINVAL;

	if (fse->index >= ARRAY_SIZE(as0260_modes) - first)
		return -EINVAL;

	fse->min_width = as0260_modes[first + fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = as0260_modes[first + fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int as0260_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	const struct as0260_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && to_as0260(sd)->streaming)
		return -EBUSY;

	mode = v4l2_find_nearest_size(as0260_modes, ARRAY_SIZE(as0260_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);
	if (fmt->format.code == as0260_codes[1])
		mode = &as0260_modes[ARRAY_SIZE(as0260_modes) - 1];
	else
		fmt->format.code = as0260_codes[0];
	as0260_fill_format(mode, fmt->format.code, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int as0260_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	as0260_fill_format(&as0260_modes[0], as0260_codes[0],
			   v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static int as0260_start(struct as0260 *as)
{
	int ret;

	ret = as0260_write_size(as);
	if (!ret)
		ret = as0260_write16(as, AS0260_REG_OUTPUT_FORMAT,
				     as->code == MEDIA_BUS_FMT_UYVY8_1X16 ?
				     AS0260_OUTPUT_YUV : AS0260_OUTPUT_RAW);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&as->ctrls);
	if (!ret)
		ret = as0260_change_config(as);

	return ret ?: as0260_set_state(as, AS0260_STATE_START_STREAMING);
}

static int as0260_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	const struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, 0);
	struct as0260 *as = to_as0260(sd);
	struct device *dev = &as->client->dev;
	int ret;

	as->mode = v4l2_find_nearest_size(as0260_modes, ARRAY_SIZE(as0260_modes),
					  width, height, fmt->width, fmt->height);
	as->code = fmt->code;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	as->configured = true;
	ret = as0260_start(as);
	if (ret) {
		as->configured = false;
		as0260_suspend(as);
		pm_runtime_put_sync(dev);
		return ret;
	}
	as->streaming = true;

	return 0;
}

static int as0260_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct as0260 *as = to_as0260(sd);

	as0260_suspend(as);
	as->streaming = false;
	as->configured = false;

	pm_runtime_mark_last_busy(&as->client->dev);
	pm_runtime_put_autosuspend(&as->client->dev);

	return 0;
}

static const struct v4l2_subdev_video_ops as0260_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops as0260_pad_ops = {
	.enum_mbus_code = as0260_enum_mbus_code,
	.enum_frame_size = as0260_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = as0260_set_fmt,
	.enable_streams = as0260_enable_streams,
	.disable_streams = as0260_disable_streams,
};

static const struct v4l2_subdev_ops as0260_ops = {
	.video = &as0260_video_ops,
	.pad = &as0260_pad_ops,
};

static const struct v4l2_subdev_internal_ops as0260_internal_ops = {
	.init_state = as0260_init_state,
};

static const struct media_entity_operations as0260_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static void as0260_supplies_off(struct as0260 *as, int num)
{
	while (--num >= 0)
		regulator_disable(as->supplies[num]);
}

static int as0260_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct as0260 *as = to_as0260(sd);
	int i, ret;

	ret = clk_prepare_enable(as->mclk);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(as0260_supplies); i++) {
		ret = regulator_enable(as->supplies[i]);
		if (ret)
			goto err_supplies;
		if (as0260_supplies[i].delay_us)
			fsleep(as0260_supplies[i].delay_us);
	}

	gpiod_set_value_cansleep(as->standby, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(as->reset, 0);
	fsleep(30000);

	ret = as0260_read16(as, AS0260_REG_CHIP_ID);
	if (ret != AS0260_CHIP_ID) {
		dev_err(dev, "wrong chip ID: %d\n", ret);
		ret = ret < 0 ? ret : -ENODEV;
		goto err_reset;
	}

	as->manual = false;
	ret = as0260_write_table(as, as0260_init_table, ARRAY_SIZE(as0260_init_table));
	if (!ret)
		ret = as0260_wait_done(as, AS0260_COMMAND_SET_STATE);
	if (!ret)
		ret = as0260_suspend(as);
	if (ret)
		goto err_reset;

	return 0;

err_reset:
	gpiod_set_value_cansleep(as->reset, 1);
err_supplies:
	as0260_supplies_off(as, i);
	clk_disable_unprepare(as->mclk);

	return ret;
}

static int as0260_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct as0260 *as = to_as0260(sd);

	gpiod_set_value_cansleep(as->reset, 1);
	fsleep(1000);
	as0260_supplies_off(as, ARRAY_SIZE(as0260_supplies));
	clk_disable_unprepare(as->mclk);

	return 0;
}

static int as0260_check_endpoint(struct device *dev)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *fwnode;
	int ret;

	fwnode = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!fwnode)
		return dev_err_probe(dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_parse(fwnode, &ep);
	fwnode_handle_put(fwnode);
	if (ret)
		return ret;

	if (ep.bus.mipi_csi2.num_data_lanes != AS0260_LANES)
		return dev_err_probe(dev, -EINVAL, "only %d lanes are supported\n",
				     AS0260_LANES);

	return 0;
}

static int as0260_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct as0260 *as;
	int i, ret;

	as = devm_kzalloc(dev, sizeof(*as), GFP_KERNEL);
	if (!as)
		return -ENOMEM;

	as->client = client;
	as->mode = &as0260_modes[0];
	as->code = as0260_codes[0];

	ret = as0260_check_endpoint(dev);
	if (ret)
		return ret;

	as->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(as->mclk))
		return dev_err_probe(dev, PTR_ERR(as->mclk), "no clock\n");

	as->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(as->reset))
		return dev_err_probe(dev, PTR_ERR(as->reset), "no reset\n");

	as->standby = devm_gpiod_get_optional(dev, "standby", GPIOD_OUT_LOW);
	if (IS_ERR(as->standby))
		return dev_err_probe(dev, PTR_ERR(as->standby), "no standby\n");

	for (i = 0; i < ARRAY_SIZE(as0260_supplies); i++) {
		as->supplies[i] = devm_regulator_get(dev, as0260_supplies[i].name);
		if (IS_ERR(as->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(as->supplies[i]), "no %s\n",
					     as0260_supplies[i].name);
	}

	v4l2_i2c_subdev_init(&as->sd, client, &as0260_ops);
	as->sd.internal_ops = &as0260_internal_ops;
	as->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	as->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	as->sd.entity.ops = &as0260_entity_ops;

	ret = as0260_init_ctrls(as);
	if (ret)
		return ret;

	as->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&as->sd.entity, 1, &as->pad);
	if (ret)
		goto err_ctrls;

	as->sd.state_lock = as->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&as->sd);
	if (ret)
		goto err_entity;

	/* It takes too long to start to do that here */
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&as->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&as->sd);
err_entity:
	media_entity_cleanup(&as->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&as->ctrls);

	return ret;
}

static void as0260_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		as0260_power_off(dev);
	pm_runtime_set_suspended(dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(as0260_pm_ops, as0260_power_off, as0260_power_on, NULL);

static const struct of_device_id as0260_of_match[] = {
	{ .compatible = "aptina,as0260" },
	{ }
};
MODULE_DEVICE_TABLE(of, as0260_of_match);

static struct i2c_driver as0260_driver = {
	.driver = {
		.name = "as0260",
		.pm = pm_ptr(&as0260_pm_ops),
		.of_match_table = as0260_of_match,
	},
	.probe = as0260_probe,
	.remove = as0260_remove,
};
module_i2c_driver(as0260_driver);

MODULE_DESCRIPTION("Aptina AS0260 sensor driver");
MODULE_LICENSE("GPL");
