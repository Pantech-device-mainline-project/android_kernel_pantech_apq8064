// SPDX-License-Identifier: GPL-2.0-only
/*
 * CE1502 image processor with a 13 megapixel sensor and an autofocus lens
 *
 * The chip runs a firmware from a flash of its own that does the exposure,
 * the white balance and the focus. It is told what to do with commands of one
 * byte and their arguments. The ones that write the flash (0xf1 and up) are
 * left out here on purpose.
 *
 * Copyright (c) 2012, PANTECH. All rights reserved.
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/int_log.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define CE1502_CMD_APPLY		0x01
#define CE1502_CMD_APPLY_BUSY		0x02
#define CE1502_CMD_IMAGE		0x04
#define CE1502_IMAGE_METERING			0x00
#define CE1502_IMAGE_BRIGHTNESS			0x02
#define CE1502_IMAGE_WB_PRESET			0x10
#define CE1502_CMD_CONFIG		0x05
#define CE1502_CMD_LOCK			0x11
#define CE1502_LOCK_EXPOSURE			BIT(0)
#define CE1502_LOCK_WB				BIT(4)
#define CE1502_CMD_WB_MODE		0x1a
#define CE1502_CMD_WB_STATE		0x1d
#define CE1502_CMD_LAMP			0x06
#define CE1502_CMD_AF_MODE		0x20
#define CE1502_AF_NORMAL			0x00
#define CE1502_AF_MACRO				0x01
#define CE1502_CMD_AF_START		0x23
#define CE1502_CMD_AF_STATUS		0x24
#define CE1502_AF_BUSY				BIT(0)
#define CE1502_AF_IN_FOCUS			BIT(1)
#define CE1502_CMD_AE_STATE		0x12
#define CE1502_CMD_AE_MANUAL		0x19
#define CE1502_CMD_LENS_MOVE		0x33
#define CE1502_LENS_ABSOLUTE			0x01
#define CE1502_CMD_LENS_POSITION	0x34
#define CE1502_CMD_LENS_STOP		0x35
#define CE1502_CMD_ROTATION		0x40
#define CE1502_CMD_ASSIST_AREA		0x41
#define CE1502_AREA_AF_AE			0x03
#define CE1502_CMD_ASSIST		0x42
#define CE1502_ASSIST_OFF			0x00
#define CE1502_ASSIST_AREA			0x05
#define CE1502_CMD_ASSIST_STATUS	0x43
#define CE1502_CMD_PREVIEW_SIZE		0x54
#define CE1502_CMD_PREVIEW		0x6b
#define CE1502_CMD_STATUS		0x6c
#define CE1502_STATUS_IDLE			0x00
#define CE1502_STATUS_PREVIEW			0x08
#define CE1502_CMD_WB_MANUAL		0xaf
#define CE1502_CMD_SHOT_IMAGE		0x07
#define CE1502_CMD_SHOT_SEND		0x64
#define CE1502_CMD_SHOT_COUNT		0x71
#define CE1502_CMD_SHOT_FORMAT		0x73
#define CE1502_SIZE_STILL			0x31	/* 4160x3120 */
#define CE1502_SHOT_YUV				0x00
#define CE1502_SHOT_RAW10			0x02
#define CE1502_CMD_SHOT			0x74
#define CE1502_CMD_FLASH_MODE		0xb2
#define CE1502_CMD_FLASH_LEVEL		0xb3
#define CE1502_FLASH_LAMP			0x00
#define CE1502_FLASH_SHOT			0x03
#define CE1502_FLASH_BEFORE_SHOT		0x04
#define CE1502_CMD_EVENTS		0xd0
#define CE1502_EVENTS_SENT			BIT(2)
#define CE1502_EVENTS_SEND_ERROR		BIT(7)
#define CE1502_CMD_SERIES		0x7d
#define CE1502_SERIES_STOP			0x00
#define CE1502_SERIES_START			0x03
#define CE1502_STATUS_SERIES			0x19
#define CE1502_CMD_SERIES_SETUP		0xb9
#define CE1502_CMD_SERIES_BUSY		0xba
#define CE1502_CMD_REG_READ		0xee
#define CE1502_CMD_REG_WRITE		0xef
#define CE1502_CMD_BOOT			0xf0

/*
 * Registers of the chip itself. What they do was found by looking at what the
 * firmware writes to them.
 */
#define CE1502_REG_SENSOR_EVENTS	0x40090004
#define CE1502_REG_SENSOR_RUN		0x4009000c
#define CE1502_SENSOR_STOP			1	/* after the picture */
#define CE1502_SENSOR_START			2
#define CE1502_REG_SENSOR_LINE		0x4009002c
#define CE1502_REG_SENSOR_PATH		0x40090034
#define CE1502_SENSOR_TO_MEMORY			1
#define CE1502_REG_SEND			0x401500a0
#define CE1502_SEND_BUSY			BIT(0)

#define CE1502_RAW_STRIDE		5264
#define CE1502_RAW_LINES		3124
/* In the memory of the chip, where the firmware has its own pictures */
#define CE1502_RAW_ADDR			0x30800000

/*
 * The chip sends a picture while the sensor still writes it, and is a bit faster
 * at that. From line 700 it comes too close to the sensor and sends some lines of
 * the picture before, from line 1000 it does not.
 */
#define CE1502_SEND_FIRST_LINE		1300
#define CE1502_SEND_LAST_LINE		2200

/*
 * What the chip really sends at is not known. This is the one that gives the
 * settle time that the downstream driver has.
 */
#define CE1502_LINK_FREQ		200000000
#define CE1502_LANES			4

/* A gain of 1 */
#define CE1502_WB_ONE			1024U

/* Of the converter that drives the lens */
#define CE1502_LENS_MAX			1023

/* What the downstream driver has */
#define CE1502_LEVEL_LAMP		3
#define CE1502_LEVEL_FLASH		21

/* The width of the largest preview, a square of it is for no area */
#define CE1502_AREA_MAX			1920

struct ce1502_mode {
	u32 width;
	u32 height;
	u32 code;
	u8 size;
	bool still;
	u8 shot;
};

/*
 * The still ones are what the sensor gives, one picture after the other. The
 * size is the one of the preview in between.
 */
static const struct ce1502_mode ce1502_modes[] = {
	{ 1280, 960, MEDIA_BUS_FMT_UYVY8_1X16, 0x1c },
	{ 1920, 1088, MEDIA_BUS_FMT_UYVY8_1X16, 0x1f },
	{ 4160, 3120, MEDIA_BUS_FMT_UYVY8_1X16, 0x1c, true, CE1502_SHOT_YUV },
};

static const struct ce1502_mode ce1502_raw_mode = {
	4208, 3124, MEDIA_BUS_FMT_SRGGB10_1X10, 0x1c, true, CE1502_SHOT_RAW10
};

static const s64 ce1502_isos[] = {
	50, 64, 80, 100, 125, 160, 200, 250, 320, 400, 500, 640, 800, 1000,
	1250, 1600,
};

static const s64 ce1502_link_freqs[] = { CE1502_LINK_FREQ };

struct ce1502_reg {
	u32 addr;
	u32 val;
};

/* The pictures of the sensor go to the memory and not to the processor */
static const struct ce1502_reg ce1502_burst_store[] = {
	{ 0x40090048, CE1502_RAW_ADDR },
	{ 0x40090050, CE1502_RAW_STRIDE },
	{ 0x40090054, CE1502_RAW_STRIDE * CE1502_RAW_LINES },
	{ 0x40090018, 0x0d },
	{ 0x40090040, 1 },
	{ CE1502_REG_SENSOR_PATH, CE1502_SENSOR_TO_MEMORY },
	{ CE1502_REG_SENSOR_EVENTS, 0x17 },
};

/* What the firmware has for a raw picture. The chip hangs if it still sends. */
static const struct ce1502_reg ce1502_burst_send[] = {
	{ 0x40150020, CE1502_RAW_ADDR },
	{ 0x4015001c, CE1502_RAW_ADDR },
	{ 0x40150030, CE1502_RAW_STRIDE },
	{ 0x4015002c, CE1502_RAW_STRIDE },
	{ 0x40150038, CE1502_RAW_STRIDE * CE1502_RAW_LINES },
	{ 0x40150034, CE1502_RAW_STRIDE * CE1502_RAW_LINES },
	{ 0x40150068, 0x0c360b60 },
	{ 0x40150064, 0x0c360b60 },
	{ 0x40150070, 0x0c340a48 },
	{ 0x4015006c, 0x0c340a48 },
	{ 0x40150040, 0x40 },
	{ 0x40150044, 0x65 },
	{ 0x401e0058, 0x0c36 },
	{ 0x401e005c, 0x0c34 },
	{ 0x401e0060, CE1502_RAW_STRIDE << 16 | CE1502_RAW_STRIDE },
	{ 0x401e0068, 0x2b },		/* MIPI_CSI2_DT_RAW10 */
	{ 0x401e0040, 0x0c36 },
	{ 0x401e0044, 0x0c34 },
	{ 0x401e0048, CE1502_RAW_STRIDE << 16 | CE1502_RAW_STRIDE },
	{ 0x401e0050, 0x2b },
	{ 0x40150004, 1 },
};

struct ce1502_supply {
	const char *name;
	unsigned int delay_us;
};

/* In the order that they are switched on in, with the delay after each */
static const struct ce1502_supply ce1502_supplies[] = {
	{ "vddcore", 10000 },		/* 1.2 V, processor */
	{ "vddio", 0 },			/* 1.8 V, processor */
	{ "vddram", 0 },		/* 1.8 V, its memory */
	{ "vddsys", 1000 },		/* 2.8 V, processor */
	{ "vana", 0 },			/* 2.8 V, sensor */
	{ "vdig", 0 },			/* 1.2 V, sensor */
	{ "vif", 1000 },		/* 1.8 V, sensor */
};

/* As the chip sends them */
struct ce1502_state {
	u8 exposure[8];
	u8 wb[4];
	u8 lens[2];
};

struct ce1502 {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct gpio_desc *standby;
	struct gpio_desc *ram;
	struct gpio_desc *flash;
	struct regulator *supplies[ARRAY_SIZE(ce1502_supplies)];
	struct regulator *vaf;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *af_range;
	struct v4l2_ctrl *af_area;
	struct v4l2_ctrl *led_mode;
	struct {
		/* Cluster */
		struct v4l2_ctrl *exposure_auto;
		struct v4l2_ctrl *exposure;
		struct v4l2_ctrl *iso;
		struct v4l2_ctrl *iso_fine;
	};
	struct {
		/* Cluster */
		struct v4l2_ctrl *wb;
		struct v4l2_ctrl *red;
		struct v4l2_ctrl *blue;
	};

	/* What is sent again after a change of the locks, which ends it */
	u8 manual_exposure[13];
	u8 manual_wb[5];
	bool exposure_is_manual;
	bool wb_is_manual;
	u8 lock;

	bool lamp;
	/* The next still picture is taken with the flash */
	bool strobe;

	bool starting;
	bool streaming;

	/* Takes one still picture after the other */
	struct work_struct still_work;
	struct mutex still_lock;	/* A picture is taken or sent */
	spinlock_t still_state_lock;	/* For still_state */
	struct ce1502_state still_state;	/* Of the last picture */
	const struct ce1502_mode *still;
	bool still_stop;
	/* The next pictures are a burst */
	bool burst;
	/* Raw ones are taken without the processor, the others are sent by it */
	bool bursting;
	bool series;
};

#define to_ce1502(_sd) container_of(_sd, struct ce1502, sd)

static int ce1502_write(struct ce1502 *ce, const u8 *buf, size_t len)
{
	int ret = i2c_master_send(ce->client, buf, len);

	if (ret == len)
		return 0;

	dev_err(&ce->client->dev, "command 0x%02x failed: %d\n", buf[0], ret);
	return ret < 0 ? ret : -EIO;
}

#define ce1502_cmd(_ce, ...) ({						\
	const u8 _buf[] = { __VA_ARGS__ };				\
	ce1502_write(_ce, _buf, sizeof(_buf));				\
})

static int ce1502_read_buf(struct ce1502 *ce, u8 *cmd, size_t cmd_len, u8 *buf, size_t len)
{
	struct i2c_client *client = ce->client;
	struct i2c_msg msgs[] = {
		{ .addr = client->addr, .len = cmd_len, .buf = cmd },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));

	if (ret == ARRAY_SIZE(msgs))
		return 0;

	return ret < 0 ? ret : -EIO;
}

static int ce1502_read(struct ce1502 *ce, u8 cmd)
{
	u8 val;

	return ce1502_read_buf(ce, &cmd, 1, &val, 1) ?: val;
}

/* Wait until the masked bits of a status are what is wanted */
static int ce1502_wait(struct ce1502 *ce, u8 cmd, u8 mask, u8 want, unsigned int ms)
{
	int val, ret;

	ret = read_poll_timeout(ce1502_read, val, val < 0 || (val & mask) == want,
				5000, ms * 1000, false, ce, cmd);
	if (val < 0)
		return val;
	if (ret)
		dev_err(&ce->client->dev, "status 0x%02x stays 0x%02x\n", cmd, val);

	return ret;
}

static int ce1502_read_reg(struct ce1502 *ce, u32 addr, u32 *val)
{
	u8 cmd[5] = { CE1502_CMD_REG_READ };
	u8 buf[4];
	int ret;

	put_unaligned_le32(addr, &cmd[1]);
	ret = ce1502_read_buf(ce, cmd, sizeof(cmd), buf, sizeof(buf));
	if (!ret)
		*val = get_unaligned_le32(buf);

	return ret;
}

static int ce1502_write_reg(struct ce1502 *ce, u32 addr, u32 val)
{
	u8 cmd[9] = { CE1502_CMD_REG_WRITE };

	put_unaligned_le32(addr, &cmd[1]);
	put_unaligned_le32(val, &cmd[5]);

	return ce1502_write(ce, cmd, sizeof(cmd));
}

static int ce1502_write_regs(struct ce1502 *ce, const struct ce1502_reg *regs, size_t num)
{
	int ret = 0;

	while (num-- && !ret) {
		ret = ce1502_write_reg(ce, regs->addr, regs->val);
		regs++;
	}

	return ret;
}

static int ce1502_apply(struct ce1502 *ce)
{
	int ret = ce1502_cmd(ce, CE1502_CMD_APPLY);

	return ret ?: ce1502_wait(ce, CE1502_CMD_APPLY_BUSY, 0xff, 0, 500);
}

static int ce1502_set_image(struct ce1502 *ce, u8 what, u8 val)
{
	int ret = ce1502_cmd(ce, CE1502_CMD_IMAGE, what, val);

	return ret ?: ce1502_apply(ce);
}

/* The exposure is in hundredths of a stop, 100 * log2(num / den) */
static s32 ce1502_stops(u32 num, u32 den)
{
	s64 diff = (s64)intlog2(num) - intlog2(den);

	return DIV_S64_ROUND_CLOSEST(diff * 100, 1 << 24);
}

/* Of a time in units of 100 us */
static s32 ce1502_time_stops(u32 time)
{
	return ce1502_stops(10000, time);
}

/* Of an ISO sensitivity, 0 is ISO 3.125 */
static s32 ce1502_iso_stops(u32 iso)
{
	return ce1502_stops(iso * 8, 25);
}

static int ce1502_switch_lamp(struct ce1502 *ce, bool on)
{
	int ret = ce1502_cmd(ce, CE1502_CMD_FLASH_LEVEL, CE1502_FLASH_LAMP, 0x01,
			     CE1502_LEVEL_LAMP, 0x00);

	return ret ?: ce1502_cmd(ce, CE1502_CMD_LAMP, 0x00, on);
}

/* This ends the manual exposure, the manual white balance and the lamp as well */
static int ce1502_set_lock(struct ce1502 *ce)
{
	int ret = ce1502_cmd(ce, CE1502_CMD_LOCK, ce->lock);

	if (!ret && ce->lamp)
		ret = ce1502_switch_lamp(ce, true);

	if (!ret && ce->exposure_is_manual)
		ret = ce1502_write(ce, ce->manual_exposure, sizeof(ce->manual_exposure));
	if (!ret && ce->wb_is_manual)
		ret = ce1502_write(ce, ce->manual_wb, sizeof(ce->manual_wb));

	return ret;
}

static int ce1502_set_exposure(struct ce1502 *ce)
{
	u8 *buf = ce->manual_exposure;
	s32 time, iso;
	unsigned int i;

	ce->exposure_is_manual = ce->exposure_auto->val == V4L2_EXPOSURE_MANUAL;
	if (!ce->exposure_is_manual)
		return ce1502_set_lock(ce);

	time = ce1502_time_stops(ce->exposure->val);
	iso = ce1502_iso_stops(ce1502_isos[ce->iso->val]) + ce->iso_fine->val;

	/*
	 * Not used by the downstream driver, it is in the firmware. The same
	 * for both of the modes that it has them for.
	 */
	buf[0] = CE1502_CMD_AE_MANUAL;
	for (i = 1; i < sizeof(ce->manual_exposure); i += 6) {
		put_unaligned_le16(time, &buf[i]);
		put_unaligned_le16(iso, &buf[i + 2]);
	}

	return ce1502_write(ce, buf, sizeof(ce->manual_exposure));
}

static void ce1502_get_exposure(struct ce1502 *ce, const u8 *buf)
{
	s32 lo = ce->exposure->minimum, hi = ce->exposure->maximum;
	s32 time, iso;
	unsigned int i;

	time = (s16)get_unaligned_le16(&buf[0]);
	iso = (s16)get_unaligned_le16(&buf[2]);

	while (lo < hi) {
		s32 mid = (lo + hi) / 2;

		if (ce1502_time_stops(mid) > time)
			lo = mid + 1;
		else
			hi = mid;
	}
	ce->exposure->val = lo;

	for (i = 0; i < ARRAY_SIZE(ce1502_isos) - 1; i++)
		if (iso * 2 < ce1502_iso_stops(ce1502_isos[i]) +
			      ce1502_iso_stops(ce1502_isos[i + 1]))
			break;
	ce->iso->val = i;
	ce->iso_fine->val = clamp_t(s32, iso - ce1502_iso_stops(ce1502_isos[i]),
				    ce->iso_fine->minimum, ce->iso_fine->maximum);
}

/* Not used by the downstream driver either. The chip takes 1024 / gain. */
static u32 ce1502_wb_gain(u32 val)
{
	return DIV_ROUND_CLOSEST(CE1502_WB_ONE * CE1502_WB_ONE, max(val, 1U));
}

static int ce1502_set_wb(struct ce1502 *ce)
{
	int ret;
	u8 preset;

	if (ce->wb->val == V4L2_WHITE_BALANCE_MANUAL) {
		ce->manual_wb[0] = CE1502_CMD_WB_MANUAL;
		put_unaligned_le16(ce1502_wb_gain(ce->red->val), &ce->manual_wb[1]);
		put_unaligned_le16(ce1502_wb_gain(ce->blue->val), &ce->manual_wb[3]);
		ce->wb_is_manual = true;

		return ce1502_write(ce, ce->manual_wb, sizeof(ce->manual_wb));
	}

	if (ce->wb_is_manual) {
		ce->wb_is_manual = false;
		/* Only a change of the lock to off ends it */
		ret = ce1502_cmd(ce, CE1502_CMD_LOCK, ce->lock & ~CE1502_LOCK_WB);
		if (!ret)
			ret = ce1502_set_lock(ce);
		if (ret)
			return ret;
	}

	switch (ce->wb->val) {
	case V4L2_WHITE_BALANCE_AUTO:
		ret = ce1502_cmd(ce, CE1502_CMD_WB_MODE, 0);
		return ret ?: ce1502_apply(ce);
	case V4L2_WHITE_BALANCE_DAYLIGHT:
		preset = 0x01;
		break;
	case V4L2_WHITE_BALANCE_CLOUDY:
		preset = 0x02;
		break;
	case V4L2_WHITE_BALANCE_FLUORESCENT:
		preset = 0x03;
		break;
	case V4L2_WHITE_BALANCE_INCANDESCENT:
		preset = 0x04;
		break;
	default:
		return -EINVAL;
	}

	ret = ce1502_cmd(ce, CE1502_CMD_IMAGE, CE1502_IMAGE_WB_PRESET, preset);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_WB_MODE, 1);

	return ret ?: ce1502_apply(ce);
}

static void ce1502_get_wb(struct ce1502 *ce, const u8 *buf)
{
	ce->red->val = clamp_t(s32, ce1502_wb_gain(get_unaligned_le16(&buf[0])),
			       ce->red->minimum, ce->red->maximum);
	ce->blue->val = clamp_t(s32, ce1502_wb_gain(get_unaligned_le16(&buf[2])),
				ce->blue->minimum, ce->blue->maximum);
}

static int ce1502_lens_stop(struct ce1502 *ce)
{
	int ret = ce1502_cmd(ce, CE1502_CMD_LENS_STOP);

	return ret ?: ce1502_wait(ce, CE1502_CMD_AF_STATUS, CE1502_AF_BUSY, 0, 2000);
}

/* The firmware does not check the position, the control has the limits */
static int ce1502_lens_move(struct ce1502 *ce, u16 pos)
{
	int ret = ce1502_lens_stop(ce);

	return ret ?: ce1502_cmd(ce, CE1502_CMD_LENS_MOVE, CE1502_LENS_ABSOLUTE,
				 pos & 0xff, pos >> 8);
}

/* It answers with nonsense while it takes a picture */
static int ce1502_read_state(struct ce1502 *ce, struct ce1502_state *state)
{
	u8 exposure[] = { CE1502_CMD_AE_STATE, 0, 0 };
	u8 wb[] = { CE1502_CMD_WB_STATE, 0, 0 };
	u8 lens[] = { CE1502_CMD_LENS_POSITION };
	int ret;

	ret = ce1502_read_buf(ce, exposure, sizeof(exposure), state->exposure,
			      sizeof(state->exposure));
	if (!ret)
		ret = ce1502_read_buf(ce, wb, sizeof(wb), state->wb, sizeof(state->wb));

	return ret ?: ce1502_read_buf(ce, lens, sizeof(lens), state->lens, sizeof(state->lens));
}

static bool ce1502_area_is_all(const struct v4l2_rect *area)
{
	return area->width == CE1502_AREA_MAX && area->height == CE1502_AREA_MAX;
}

static int ce1502_set_area(struct ce1502 *ce)
{
	const struct v4l2_rect *area = ce->af_area->p_cur.p_rect;
	int ret;

	ret = ce1502_cmd(ce, CE1502_CMD_ASSIST, CE1502_ASSIST_OFF);
	if (!ret)
		ret = ce1502_wait(ce, CE1502_CMD_ASSIST_STATUS, 0xff, CE1502_ASSIST_OFF, 1000);
	if (ret)
		return ret;

	if (!ce1502_area_is_all(area)) {
		u8 buf[11] = { CE1502_CMD_ASSIST_AREA, CE1502_ASSIST_AREA, CE1502_AREA_AF_AE };

		put_unaligned_le16(area->left, buf + 3);
		put_unaligned_le16(area->top, buf + 5);
		put_unaligned_le16(area->left + area->width - 1, buf + 7);
		put_unaligned_le16(area->top + area->height - 1, buf + 9);
		ret = ce1502_write(ce, buf, sizeof(buf));
		if (!ret)
			ret = ce1502_cmd(ce, CE1502_CMD_ASSIST, CE1502_ASSIST_AREA);
		if (!ret)
			ret = ce1502_wait(ce, CE1502_CMD_ASSIST_STATUS, 0xff,
					  CE1502_ASSIST_AREA, 1000);
	}

	return ret;
}

static int ce1502_focus(struct ce1502 *ce)
{
	u8 mode = ce->af_range->val == V4L2_AUTO_FOCUS_RANGE_MACRO ?
		  CE1502_AF_MACRO : CE1502_AF_NORMAL;
	int ret;

	ret = ce1502_lens_stop(ce);
	if (!ret)
		ret = ce1502_set_area(ce);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_AF_MODE, mode);
	if (!ret)
		ret = ce1502_wait(ce, CE1502_CMD_AF_STATUS, CE1502_AF_BUSY, 0, 2000);

	return ret ?: ce1502_cmd(ce, CE1502_CMD_AF_START);
}

/* The chip goes on with it after it was told not to, but not without the switch */
static int ce1502_set_flash(struct ce1502 *ce, bool on)
{
	int ret;

	gpiod_set_value_cansleep(ce->flash, on);

	ret = ce1502_cmd(ce, CE1502_CMD_FLASH_LEVEL, CE1502_FLASH_SHOT, 0x01,
			 CE1502_LEVEL_FLASH, 0x00);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_FLASH_MODE, CE1502_FLASH_SHOT, on);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_FLASH_LEVEL, CE1502_FLASH_BEFORE_SHOT, 0x00,
				 CE1502_LEVEL_FLASH, 0x00);

	return ret ?: ce1502_cmd(ce, CE1502_CMD_FLASH_MODE, CE1502_FLASH_BEFORE_SHOT, on);
}

/* The lamp needs the chip to be on, but no stream */
static int ce1502_set_lamp(struct ce1502 *ce, bool on)
{
	struct device *dev = &ce->client->dev;
	int ret;

	if (!on && !ce->lamp)
		return 0;

	if (!ce->lamp) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret)
			return ret;
		ce->lamp = true;
	}

	gpiod_set_value_cansleep(ce->flash, on);
	ret = ce1502_switch_lamp(ce, on);

	if (!on || ret) {
		gpiod_set_value_cansleep(ce->flash, 0);
		ce->lamp = false;
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
	}

	return ret;
}

static int ce1502_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ce1502 *ce = container_of(ctrl->handler, struct ce1502, ctrls);

	if (ctrl->id == V4L2_CID_FLASH_STROBE) {
		guard(mutex)(&ce->still_lock);
		ce->strobe = true;
		return 0;
	}

	if (ctrl->id == V4L2_CID_FLASH_LED_MODE) {
		guard(mutex)(&ce->still_lock);
		/* Only without power the chip goes back to the preview */
		if (ce->bursting && ctrl->val == V4L2_FLASH_LED_MODE_TORCH)
			return -EBUSY;
		return ce1502_set_lamp(ce, ctrl->val == V4L2_FLASH_LED_MODE_TORCH);
	}

	/* The rest is set when the stream starts */
	if (!ce->streaming)
		return 0;

	/* In between two still pictures, so that it is for the whole of the next */
	guard(mutex)(&ce->still_lock);

	/* Nothing in the chip looks at the pictures then */
	if (ce->bursting)
		return -EBUSY;

	switch (ctrl->id) {
	case V4L2_CID_CE1502_BURST:
		ce->burst = ctrl->val;
		return 0;
	case V4L2_CID_BRIGHTNESS:
		return ce1502_set_image(ce, CE1502_IMAGE_BRIGHTNESS, ctrl->val + 4);
	case V4L2_CID_EXPOSURE_METERING:
		return ce1502_set_image(ce, CE1502_IMAGE_METERING, ctrl->val);
	case V4L2_CID_AUTO_N_PRESET_WHITE_BALANCE:
		return ce1502_set_wb(ce);
	case V4L2_CID_EXPOSURE_AUTO:
		return ce1502_set_exposure(ce);
	case V4L2_CID_3A_LOCK:
		ce->lock = (ctrl->val & V4L2_LOCK_EXPOSURE ? CE1502_LOCK_EXPOSURE : 0) |
			   (ctrl->val & V4L2_LOCK_WHITE_BALANCE ? CE1502_LOCK_WB : 0);
		return ce1502_set_lock(ce);
	case V4L2_CID_FOCUS_ABSOLUTE:
		/* The lens stays where it is until it is told to move */
		return ce->starting ? 0 : ce1502_lens_move(ce, ctrl->val);
	case V4L2_CID_AUTO_FOCUS_START:
		/* The preview does not last long enough for that */
		return ce->still && !ce->series ? -EBUSY : ce1502_focus(ce);
	case V4L2_CID_AUTO_FOCUS_STOP:
		return ce1502_lens_stop(ce);
	case V4L2_CID_AUTO_FOCUS_RANGE:
		return 0;
	case V4L2_CID_CE1502_FOCUS_AREA:
		/* A new one is for the next focus, which the exposure follows */
		if (ce->starting || !ce1502_area_is_all(ctrl->p_new.p_rect))
			return 0;
		return ce1502_cmd(ce, CE1502_CMD_ASSIST, CE1502_ASSIST_OFF);
	default:
		return -EINVAL;
	}
}

static int ce1502_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ce1502 *ce = container_of(ctrl->handler, struct ce1502, ctrls);
	struct ce1502_state state;
	int val;

	if (!ce->streaming) {
		if (ctrl->id == V4L2_CID_AUTO_FOCUS_STATUS)
			ctrl->val = V4L2_AUTO_FOCUS_STATUS_IDLE;
		return 0;
	}

	if (ctrl->id != V4L2_CID_AUTO_FOCUS_STATUS) {
		if (ce->still && !READ_ONCE(ce->series)) {
			guard(spinlock)(&ce->still_state_lock);
			state = ce->still_state;
		} else {
			val = ce1502_read_state(ce, &state);
			if (val)
				return val;
		}
	}

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE_AUTO:
		ce1502_get_exposure(ce, state.exposure);
		return 0;
	case V4L2_CID_AUTO_N_PRESET_WHITE_BALANCE:
		ce1502_get_wb(ce, state.wb);
		return 0;
	case V4L2_CID_FOCUS_ABSOLUTE:
		ctrl->val = clamp_t(s32, (s16)get_unaligned_le16(state.lens),
				    ctrl->minimum, ctrl->maximum);
		return 0;
	case V4L2_CID_AUTO_FOCUS_STATUS:
		break;
	default:
		return -EINVAL;
	}

	/* There is no focusing in between still pictures */
	if (ce->still && !READ_ONCE(ce->series)) {
		ctrl->val = V4L2_AUTO_FOCUS_STATUS_IDLE;
		return 0;
	}

	val = ce1502_read(ce, CE1502_CMD_AF_STATUS);
	if (val < 0)
		return val;

	if (val & CE1502_AF_BUSY)
		ctrl->val = V4L2_AUTO_FOCUS_STATUS_BUSY;
	else if (val & CE1502_AF_IN_FOCUS)
		ctrl->val = V4L2_AUTO_FOCUS_STATUS_REACHED;
	else
		ctrl->val = V4L2_AUTO_FOCUS_STATUS_FAILED;

	return 0;
}

static int ce1502_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct v4l2_rect *area;

	if (ctrl->id != V4L2_CID_CE1502_FOCUS_AREA)
		return 0;

	area = ctrl->p_new.p_rect;
	if (area->left < 0 || area->top < 0 || area->width > CE1502_AREA_MAX ||
	    area->height > CE1502_AREA_MAX || area->left > CE1502_AREA_MAX - (s32)area->width ||
	    area->top > CE1502_AREA_MAX - (s32)area->height)
		return -EINVAL;

	return 0;
}

static const struct v4l2_ctrl_ops ce1502_ctrl_ops = {
	.try_ctrl = ce1502_try_ctrl,
	.g_volatile_ctrl = ce1502_g_volatile_ctrl,
	.s_ctrl = ce1502_s_ctrl,
};

static const struct v4l2_rect ce1502_area_all = {
	.width = CE1502_AREA_MAX,
	.height = CE1502_AREA_MAX,
};

static const struct v4l2_ctrl_config ce1502_focus_area = {
	.ops = &ce1502_ctrl_ops,
	.id = V4L2_CID_CE1502_FOCUS_AREA,
	.name = "Focus Area",
	.type = V4L2_CTRL_TYPE_RECT,
	.p_def.p_const = &ce1502_area_all,
	.flags = V4L2_CTRL_FLAG_EXECUTE_ON_WRITE,
};

static const struct v4l2_ctrl_config ce1502_burst_ctrl = {
	.ops = &ce1502_ctrl_ops,
	.id = V4L2_CID_CE1502_BURST,
	.name = "Burst",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static const struct v4l2_ctrl_config ce1502_iso_fine_ctrl = {
	.ops = &ce1502_ctrl_ops,
	.id = V4L2_CID_CE1502_ISO_FINE,
	.name = "ISO Sensitivity, Fine",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = -50,
	.max = 50,
	.step = 1,
};

static int ce1502_init_ctrls(struct ce1502 *ce)
{
	struct v4l2_ctrl_handler *hdl = &ce->ctrls;
	const struct v4l2_ctrl_ops *ops = &ce1502_ctrl_ops;
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(hdl, 20);

	ctrl = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				      ce1502_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* Double data rate, 16 bits per pixel */
	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, 0,
			  CE1502_LINK_FREQ * 2 / 16 * CE1502_LANES, 1,
			  CE1502_LINK_FREQ * 2 / 16 * CE1502_LANES);

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_BRIGHTNESS, -4, 4, 1, 0);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_EXPOSURE_METERING,
			       V4L2_EXPOSURE_METERING_SPOT, 0,
			       V4L2_EXPOSURE_METERING_CENTER_WEIGHTED);
	ce->wb = v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_AUTO_N_PRESET_WHITE_BALANCE,
					V4L2_WHITE_BALANCE_CLOUDY,
					~(BIT(V4L2_WHITE_BALANCE_MANUAL) |
					  BIT(V4L2_WHITE_BALANCE_AUTO) |
					  BIT(V4L2_WHITE_BALANCE_INCANDESCENT) |
					  BIT(V4L2_WHITE_BALANCE_FLUORESCENT) |
					  BIT(V4L2_WHITE_BALANCE_DAYLIGHT) |
					  BIT(V4L2_WHITE_BALANCE_CLOUDY)),
					V4L2_WHITE_BALANCE_AUTO);
	ce->red = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_RED_BALANCE,
				    CE1502_WB_ONE / 4, CE1502_WB_ONE * 8, 1,
				    CE1502_WB_ONE);
	ce->blue = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_BLUE_BALANCE,
				     CE1502_WB_ONE / 4, CE1502_WB_ONE * 8, 1,
				     CE1502_WB_ONE);
	ce->exposure_auto = v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_EXPOSURE_AUTO,
						   V4L2_EXPOSURE_MANUAL, 0,
						   V4L2_EXPOSURE_AUTO);
	ce->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE_ABSOLUTE,
					 2, 2500, 1, 333);
	ce->iso = v4l2_ctrl_new_int_menu(hdl, ops, V4L2_CID_ISO_SENSITIVITY,
					 ARRAY_SIZE(ce1502_isos) - 1, 3, ce1502_isos);
	ce->iso_fine = v4l2_ctrl_new_custom(hdl, &ce1502_iso_fine_ctrl, NULL);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_3A_LOCK, 0,
			  V4L2_LOCK_EXPOSURE | V4L2_LOCK_WHITE_BALANCE, 0, 0);
	ctrl = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_FOCUS_ABSOLUTE, 0,
				 CE1502_LENS_MAX, 1, 0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	ce->af_range = v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_AUTO_FOCUS_RANGE,
					      V4L2_AUTO_FOCUS_RANGE_MACRO,
					      BIT(V4L2_AUTO_FOCUS_RANGE_AUTO),
					      V4L2_AUTO_FOCUS_RANGE_NORMAL);
	if (ce->flash) {
		ce->led_mode = v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_FLASH_LED_MODE,
						      V4L2_FLASH_LED_MODE_TORCH, 0,
						      V4L2_FLASH_LED_MODE_NONE);
		v4l2_ctrl_new_std(hdl, ops, V4L2_CID_FLASH_STROBE, 0, 0, 0, 0);
	}
	ce->af_area = v4l2_ctrl_new_custom(hdl, &ce1502_focus_area, NULL);
	v4l2_ctrl_new_custom(hdl, &ce1502_burst_ctrl, NULL);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_AUTO_FOCUS_START, 0, 0, 0, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_AUTO_FOCUS_STOP, 0, 0, 0, 0);
	ctrl = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_AUTO_FOCUS_STATUS, 0,
				 V4L2_AUTO_FOCUS_STATUS_BUSY |
				 V4L2_AUTO_FOCUS_STATUS_REACHED |
				 V4L2_AUTO_FOCUS_STATUS_FAILED, 0, 0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	if (hdl->error) {
		v4l2_ctrl_handler_free(hdl);
		return hdl->error;
	}

	v4l2_ctrl_auto_cluster(4, &ce->exposure_auto, V4L2_EXPOSURE_MANUAL, true);
	v4l2_ctrl_auto_cluster(3, &ce->wb, V4L2_WHITE_BALANCE_MANUAL, true);

	ce->sd.ctrl_handler = hdl;

	return 0;
}

static const struct ce1502_mode *ce1502_find_mode(u32 code, u32 width, u32 height)
{
	if (code == ce1502_raw_mode.code)
		return &ce1502_raw_mode;

	return v4l2_find_nearest_size(ce1502_modes, ARRAY_SIZE(ce1502_modes),
				      width, height, width, height);
}

static void ce1502_fill_format(const struct ce1502_mode *mode,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = mode->code;
	fmt->field = V4L2_FIELD_NONE;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	if (mode == &ce1502_raw_mode) {
		fmt->colorspace = V4L2_COLORSPACE_RAW;
		fmt->xfer_func = V4L2_XFER_FUNC_NONE;
	} else {
		fmt->colorspace = V4L2_COLORSPACE_SRGB;
		fmt->xfer_func = V4L2_XFER_FUNC_SRGB;
	}
}

static int ce1502_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	switch (code->index) {
	case 0:
		code->code = ce1502_modes[0].code;
		return 0;
	case 1:
		code->code = ce1502_raw_mode.code;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ce1502_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	const struct ce1502_mode *mode;

	if (fse->code == ce1502_raw_mode.code && !fse->index)
		mode = &ce1502_raw_mode;
	else if (fse->code == ce1502_modes[0].code && fse->index < ARRAY_SIZE(ce1502_modes))
		mode = &ce1502_modes[fse->index];
	else
		return -EINVAL;

	fse->min_width = mode->width;
	fse->max_width = mode->width;
	fse->min_height = mode->height;
	fse->max_height = mode->height;

	return 0;
}

static int ce1502_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	const struct ce1502_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && to_ce1502(sd)->streaming)
		return -EBUSY;

	mode = ce1502_find_mode(fmt->format.code, fmt->format.width, fmt->format.height);
	ce1502_fill_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int ce1502_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	ce1502_fill_format(&ce1502_modes[0], v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static int ce1502_start(struct ce1502 *ce, const struct ce1502_mode *mode)
{
	int ret;

	/* No embedded data, the other two are for the capture that is not used */
	ret = ce1502_cmd(ce, CE1502_CMD_CONFIG, 0x14, 0x00);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_CONFIG, 0x00, 0x05);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_CONFIG, 0x20, 0x01);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_PREVIEW_SIZE, mode->size, 0x01);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_ROTATION, 0x00);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_LOCK, 0x00);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_PREVIEW, 0x01);

	return ret ?: ce1502_wait(ce, CE1502_CMD_STATUS, 0xff, CE1502_STATUS_PREVIEW, 1000);
}

static int ce1502_stop(struct ce1502 *ce)
{
	int ret = ce1502_cmd(ce, CE1502_CMD_PREVIEW, 0x00);

	return ret ?: ce1502_wait(ce, CE1502_CMD_STATUS, 0xff, CE1502_STATUS_IDLE, 1000);
}

/*
 * The downstream driver only takes the finished pictures, the raw ones are in
 * the firmware. The chip only takes one while the preview runs, and stops that.
 */
static int ce1502_take_still(struct ce1502 *ce)
{
	const struct ce1502_mode *mode = ce->still;
	struct ce1502_state state;
	u8 cmd = CE1502_CMD_EVENTS;
	bool strobe = ce->strobe && ce->led_mode->cur.val == V4L2_FLASH_LED_MODE_FLASH;
	u8 events[8];
	int ret, err;

	ce->strobe = false;

	ret = ce1502_cmd(ce, CE1502_CMD_PREVIEW, 0x01);
	if (!ret)
		ret = ce1502_wait(ce, CE1502_CMD_STATUS, 0xff, CE1502_STATUS_PREVIEW, 1000);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_SHOT_COUNT, 0, 0);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_SHOT_FORMAT, CE1502_SIZE_STILL, 0x05, 0x00,
				 mode->shot);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_SHOT_IMAGE, 0, 0);
	if (!ret && strobe)
		ret = ce1502_set_flash(ce, true);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_SHOT);
	if (!ret)
		ret = ce1502_wait(ce, CE1502_CMD_STATUS, 0xff, CE1502_STATUS_IDLE, 2000);
	if (strobe) {
		err = ce1502_set_flash(ce, false);
		if (!ret)
			ret = err;
	}
	if (!ret)
		ret = ce1502_read_state(ce, &state);
	if (ret)
		return ret;

	scoped_guard(spinlock, &ce->still_state_lock)
		ce->still_state = state;

	/* Reading the events clears them */
	ret = ce1502_read_buf(ce, &cmd, 1, events, sizeof(events));
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_SHOT_SEND, 0, 0, 0, 0, 0, 0,
				 mode->width & 0xff, mode->width >> 8,
				 mode->height & 0xff, mode->height >> 8);
	if (ret)
		return ret;

	ret = read_poll_timeout(ce1502_read_buf, err,
				err || events[5] & (CE1502_EVENTS_SENT |
						    CE1502_EVENTS_SEND_ERROR),
				2000, 500000, true, ce, &cmd, 1, events, sizeof(events));
	if (ret || err)
		return ret ?: err;

	return events[5] & CE1502_EVENTS_SENT ? 0 : -EIO;
}

/* Wait until the sensor is at the first line, or a bit after, of another picture */
static int ce1502_wait_line(struct ce1502 *ce, u32 first)
{
	unsigned long end = jiffies + msecs_to_jiffies(1000);
	bool next = false;
	u32 line, last = 0;
	int ret;

	while (!READ_ONCE(ce->still_stop)) {
		ret = ce1502_read_reg(ce, CE1502_REG_SENSOR_LINE, &line);
		if (ret)
			return ret;
		if (line < last)
			next = true;
		if (next && line >= first && line < CE1502_SEND_LAST_LINE)
			return 0;
		if (time_after(jiffies, end))
			return -ETIMEDOUT;
		last = line;
		usleep_range(1000, 1500);
	}

	return -ECANCELED;
}

static int ce1502_wait_series(struct ce1502 *ce)
{
	u8 cmd = CE1502_CMD_SERIES_BUSY;
	u8 busy[2];
	int ret, err;

	ret = read_poll_timeout(ce1502_read_buf, err, err || !busy[1], 5000, 500000, false,
				ce, &cmd, 1, busy, sizeof(busy));

	return err ?: ret;
}

static int ce1502_wait_sent(struct ce1502 *ce)
{
	unsigned int i;
	u32 val;
	int ret;

	for (i = 0; i < 100; i++) {
		ret = ce1502_read_reg(ce, CE1502_REG_SEND, &val);
		if (ret || !(val & CE1502_SEND_BUSY))
			return ret;
		usleep_range(5000, 6000);
	}

	return -ETIMEDOUT;
}

/* How long the sensor takes for a picture then, a long exposure makes it slower */
static unsigned int ce1502_frame_ms(const struct ce1502_state *state)
{
	s16 stops = get_unaligned_le16(&state->exposure[0]);
	unsigned int ms = 110;

	/* In hundredths of a stop, 0 is a second */
	if (stops < 400)
		ms = max(ms, 1000U >> (max_t(s16, stops, 200) / 100));

	return ms;
}

/*
 * The firmware has a mode that takes finished pictures all the time and sends
 * them from its memory. How the sensor is read is what limits it to 9.4 of them
 * in a second. There is a faster way, but not for all of the pixels.
 */
static int ce1502_start_series(struct ce1502 *ce, u8 size)
{
	int ret;

	/* The preview is on after the start, but not after a still picture */
	ret = ce1502_stop(ce);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_SHOT_FORMAT, size, 0x05, 0x00, CE1502_SHOT_YUV);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_SERIES_SETUP, 0xff);
	if (!ret)
		ret = ce1502_wait_series(ce);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_SERIES, CE1502_SERIES_START);
	if (!ret)
		ret = ce1502_wait(ce, CE1502_CMD_STATUS, 0xff, CE1502_STATUS_SERIES, 1000);

	return ret ?: ce1502_set_lock(ce);
}

static int ce1502_stop_series(struct ce1502 *ce)
{
	int ret;

	/* It does not end while it focuses */
	ret = ce1502_lens_stop(ce);
	if (!ret)
		ret = ce1502_cmd(ce, CE1502_CMD_SERIES, CE1502_SERIES_STOP);

	return ret ?: ce1502_wait(ce, CE1502_CMD_STATUS, 0xff, CE1502_STATUS_IDLE, 1000);
}

/*
 * Here the raw ones go to the memory instead. The processor does not get any
 * then, so the exposure has to be right before that.
 */
static int ce1502_start_burst(struct ce1502 *ce)
{
	struct ce1502_state state;
	int ret;

	ret = ce1502_start_series(ce, 0x1c);
	if (ret)
		return ret;

	/* Two pictures until the sensor has it */
	msleep(250);
	ret = ce1502_read_state(ce, &state);
	if (ret)
		return ret;
	scoped_guard(spinlock, &ce->still_state_lock)
		ce->still_state = state;

	/*
	 * A line that is on its way when this changes stays in there, and all of
	 * the pictures after it are shifted by a part of it. So it has to stop,
	 * but not within a picture, or the chip never ends to send that one.
	 */
	ret = ce1502_write_reg(ce, CE1502_REG_SENSOR_RUN, CE1502_SENSOR_STOP);
	if (ret)
		return ret;
	msleep(ce1502_frame_ms(&state) + 40);
	ret = ce1502_wait_sent(ce);
	if (ret)
		return ret;

	ret = ce1502_write_regs(ce, ce1502_burst_store, ARRAY_SIZE(ce1502_burst_store));
	if (!ret)
		ret = ce1502_write_regs(ce, ce1502_burst_send, ARRAY_SIZE(ce1502_burst_send));

	return ret ?: ce1502_write_reg(ce, CE1502_REG_SENSOR_RUN, CE1502_SENSOR_START);
}

static int ce1502_burst(struct ce1502 *ce)
{
	int ret;

	scoped_guard(mutex, &ce->still_lock) {
		ce->bursting = true;
		ret = ce1502_start_burst(ce);
	}

	while (!ret) {
		ret = ce1502_wait_line(ce, CE1502_SEND_FIRST_LINE);
		/* It still sends if the one before was late */
		if (!ret)
			ret = ce1502_wait_sent(ce);
		if (!ret)
			ret = ce1502_write_reg(ce, CE1502_REG_SEND, 3);
	}

	return ret == -ECANCELED ? 0 : ret;
}

static void ce1502_still_work(struct work_struct *work)
{
	struct ce1502 *ce = container_of(work, struct ce1502, still_work);
	int ret;

	while (!READ_ONCE(ce->still_stop)) {
		/* A raw one takes the power away in the end, and the lamp with it */
		if (ce->still == &ce1502_raw_mode && READ_ONCE(ce->burst) && !READ_ONCE(ce->lamp)) {
			ret = ce1502_burst(ce);
			if (ret)
				dev_err(&ce->client->dev, "no raw pictures: %d\n", ret);
			return;
		}

		/* The chip does the rest, and the controls work as in the preview */
		if (ce->still != &ce1502_raw_mode && READ_ONCE(ce->burst)) {
			guard(mutex)(&ce->still_lock);
			/* The stop ends it, also if it did not start all the way */
			WRITE_ONCE(ce->series, true);
			ret = ce1502_start_series(ce, CE1502_SIZE_STILL);
			if (ret)
				dev_err(&ce->client->dev, "no series of pictures: %d\n", ret);
			return;
		}

		scoped_guard(mutex, &ce->still_lock)
			ret = ce1502_take_still(ce);
		if (ret) {
			dev_err(&ce->client->dev, "no still picture: %d\n", ret);
			return;
		}
		/* Let the controls that wait for it go first */
		fsleep(1000);
	}
}

static int ce1502_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	const struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, 0);
	struct ce1502 *ce = to_ce1502(sd);
	struct device *dev = &ce->client->dev;
	const struct ce1502_mode *mode;
	int ret;

	mode = ce1502_find_mode(fmt->code, fmt->width, fmt->height);

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = ce1502_start(ce, mode);
	if (ret)
		goto err;

	ce->lock = 0;
	ce->exposure_is_manual = false;
	ce->wb_is_manual = false;

	ce->streaming = true;
	ce->starting = true;
	ret = __v4l2_ctrl_handler_setup(&ce->ctrls);
	ce->starting = false;
	if (ret) {
		ce->streaming = false;
		ce1502_stop(ce);
		goto err;
	}

	if (mode->still) {
		ret = ce1502_read_state(ce, &ce->still_state);
		if (ret) {
			ce->streaming = false;
			ce1502_stop(ce);
			goto err;
		}
		ce->still = mode;
		ce->still_stop = false;
		queue_work(system_long_wq, &ce->still_work);
	}

	return 0;

err:
	pm_runtime_put_sync(dev);
	return ret;
}

static int ce1502_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct ce1502 *ce = to_ce1502(sd);

	if (ce->still) {
		WRITE_ONCE(ce->still_stop, true);
		cancel_work_sync(&ce->still_work);
		ce->still = NULL;
	}
	ce->streaming = false;

	/* The processor does not start again after that, but the firmware does */
	if (ce->bursting) {
		ce->bursting = false;
		pm_runtime_put_sync_suspend(&ce->client->dev);
		return 0;
	}

	if (ce->series)
		ce1502_stop_series(ce);
	ce->series = false;
	ce1502_stop(ce);
	pm_runtime_mark_last_busy(&ce->client->dev);
	pm_runtime_put_autosuspend(&ce->client->dev);

	return 0;
}

static const struct v4l2_subdev_video_ops ce1502_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ce1502_pad_ops = {
	.enum_mbus_code = ce1502_enum_mbus_code,
	.enum_frame_size = ce1502_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ce1502_set_fmt,
	.enable_streams = ce1502_enable_streams,
	.disable_streams = ce1502_disable_streams,
};

static const struct v4l2_subdev_ops ce1502_ops = {
	.video = &ce1502_video_ops,
	.pad = &ce1502_pad_ops,
};

static const struct v4l2_subdev_internal_ops ce1502_internal_ops = {
	.init_state = ce1502_init_state,
};

static const struct media_entity_operations ce1502_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static void ce1502_supplies_off(struct ce1502 *ce, int num)
{
	while (--num >= 0)
		regulator_disable(ce->supplies[num]);
}

static int ce1502_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ce1502 *ce = to_ce1502(sd);
	int i, ret, val;

	for (i = 0; i < ARRAY_SIZE(ce1502_supplies); i++) {
		/* The switch of the memory goes with its supply */
		if (!strcmp(ce1502_supplies[i].name, "vddram"))
			gpiod_set_value_cansleep(ce->ram, 1);
		ret = regulator_enable(ce->supplies[i]);
		if (ret)
			goto err_supplies;
		if (ce1502_supplies[i].delay_us)
			fsleep(ce1502_supplies[i].delay_us);
	}

	gpiod_set_value_cansleep(ce->standby, 0);

	ret = clk_prepare_enable(ce->mclk);
	if (ret)
		goto err_supplies;
	fsleep(2000);

	gpiod_set_value_cansleep(ce->reset, 0);
	fsleep(10000);

	ret = regulator_enable(ce->vaf);
	if (ret)
		goto err_clk;

	ret = ce1502_cmd(ce, CE1502_CMD_BOOT);
	if (ret)
		goto err_vaf;

	/* It does not answer until the firmware is loaded, that is 0.5 s */
	msleep(400);
	ret = read_poll_timeout(ce1502_read, val, val == CE1502_STATUS_IDLE,
				10000, 1000000, false, ce, CE1502_CMD_STATUS);
	if (ret) {
		dev_err(dev, "the firmware does not start: %d\n", val);
		goto err_vaf;
	}

	return 0;

err_vaf:
	regulator_disable(ce->vaf);
err_clk:
	gpiod_set_value_cansleep(ce->reset, 1);
	clk_disable_unprepare(ce->mclk);
err_supplies:
	gpiod_set_value_cansleep(ce->standby, 1);
	ce1502_supplies_off(ce, i);
	gpiod_set_value_cansleep(ce->ram, 0);

	return ret;
}

static int ce1502_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ce1502 *ce = to_ce1502(sd);

	clk_disable_unprepare(ce->mclk);
	regulator_disable(ce->vaf);
	gpiod_set_value_cansleep(ce->reset, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(ce->standby, 1);
	ce1502_supplies_off(ce, ARRAY_SIZE(ce1502_supplies));
	gpiod_set_value_cansleep(ce->ram, 0);

	return 0;
}

static int ce1502_check_endpoint(struct device *dev)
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

	if (ep.bus.mipi_csi2.num_data_lanes != CE1502_LANES)
		return dev_err_probe(dev, -EINVAL, "only %d lanes are supported\n",
				     CE1502_LANES);

	return 0;
}

static int ce1502_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ce1502 *ce;
	int i, ret;

	ce = devm_kzalloc(dev, sizeof(*ce), GFP_KERNEL);
	if (!ce)
		return -ENOMEM;

	ce->client = client;
	INIT_WORK(&ce->still_work, ce1502_still_work);
	spin_lock_init(&ce->still_state_lock);
	ret = devm_mutex_init(dev, &ce->still_lock);
	if (ret)
		return ret;

	ret = ce1502_check_endpoint(dev);
	if (ret)
		return ret;

	ce->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(ce->mclk))
		return dev_err_probe(dev, PTR_ERR(ce->mclk), "no clock\n");

	ce->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ce->reset))
		return dev_err_probe(dev, PTR_ERR(ce->reset), "no reset\n");

	ce->standby = devm_gpiod_get(dev, "standby", GPIOD_OUT_HIGH);
	if (IS_ERR(ce->standby))
		return dev_err_probe(dev, PTR_ERR(ce->standby), "no standby\n");

	ce->ram = devm_gpiod_get_optional(dev, "ram-enable", GPIOD_OUT_LOW);
	if (IS_ERR(ce->ram))
		return dev_err_probe(dev, PTR_ERR(ce->ram), "no switch of the memory\n");

	/* Of the driver of the LED, the chip does the rest */
	ce->flash = devm_gpiod_get_optional(dev, "flash", GPIOD_OUT_LOW);
	if (IS_ERR(ce->flash))
		return dev_err_probe(dev, PTR_ERR(ce->flash), "no switch of the flash\n");

	for (i = 0; i < ARRAY_SIZE(ce1502_supplies); i++) {
		ce->supplies[i] = devm_regulator_get(dev, ce1502_supplies[i].name);
		if (IS_ERR(ce->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(ce->supplies[i]), "no %s\n",
					     ce1502_supplies[i].name);
	}

	ce->vaf = devm_regulator_get(dev, "vaf");
	if (IS_ERR(ce->vaf))
		return dev_err_probe(dev, PTR_ERR(ce->vaf), "no vaf\n");

	v4l2_i2c_subdev_init(&ce->sd, client, &ce1502_ops);
	ce->sd.internal_ops = &ce1502_internal_ops;
	ce->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ce->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ce->sd.entity.ops = &ce1502_entity_ops;

	ret = ce1502_init_ctrls(ce);
	if (ret)
		return ret;

	ce->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&ce->sd.entity, 1, &ce->pad);
	if (ret)
		goto err_ctrls;

	ce->sd.state_lock = ce->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&ce->sd);
	if (ret)
		goto err_entity;

	/* It takes too long to start to do that here */
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&ce->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&ce->sd);
err_entity:
	media_entity_cleanup(&ce->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&ce->ctrls);

	return ret;
}

static void ce1502_remove(struct i2c_client *client)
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
		ce1502_power_off(dev);
	pm_runtime_set_suspended(dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ce1502_pm_ops, ce1502_power_off, ce1502_power_on, NULL);

static const struct of_device_id ce1502_of_match[] = {
	{ .compatible = "renesas,ce1502" },
	{ }
};
MODULE_DEVICE_TABLE(of, ce1502_of_match);

static struct i2c_driver ce1502_driver = {
	.driver = {
		.name = "ce1502",
		.pm = pm_ptr(&ce1502_pm_ops),
		.of_match_table = ce1502_of_match,
	},
	.probe = ce1502_probe,
	.remove = ce1502_remove,
};
module_i2c_driver(ce1502_driver);

MODULE_DESCRIPTION("CE1502 image processor driver");
MODULE_LICENSE("GPL");
