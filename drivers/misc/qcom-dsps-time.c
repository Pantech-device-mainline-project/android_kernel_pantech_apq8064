// SPDX-License-Identifier: GPL-2.0-only
/*
 * The time of the sensor processor (DSPS) of the Qualcomm MSM8960 family.
 *
 * The DSPS stamps the samples of the sensors with the counter of the sleep
 * clock (32768 Hz) that the power manager (MPM) keeps. The sensor daemon of
 * the vendor reads the same counter through /dev/msm_dsps, to put the samples
 * on the time base of Android. This is that device, with the ioctls of the
 * driver of the vendor kernel (msm_dsps.c). The remoteproc driver takes care
 * of the rest of that driver, the start of the DSPS.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/uaccess.h>

#define DSPS_IOCTL_MAGIC		'd'
#define DSPS_IOCTL_ON			_IO(DSPS_IOCTL_MAGIC, 1)
#define DSPS_IOCTL_OFF			_IO(DSPS_IOCTL_MAGIC, 2)
#define DSPS_IOCTL_READ_SLOW_TIMER	_IOR(DSPS_IOCTL_MAGIC, 3, unsigned int *)

#define DSPS_TIME_RETRIES		10

static void __iomem *dsps_time_counter;

static int dsps_time_read(u32 *time)
{
	int retries = DSPS_TIME_RETRIES;
	u32 ticks, last;

	/* The counter is in another clock domain: read until it is stable */
	ticks = readl_relaxed(dsps_time_counter);
	do {
		udelay(1);
		last = ticks;
		ticks = readl_relaxed(dsps_time_counter);
	} while (ticks != last && --retries);

	if (!retries)
		return -EIO;

	*time = ticks;

	return 0;
}

static long dsps_time_ioctl(struct file *file, unsigned int cmd,
			    unsigned long arg)
{
	u32 ticks;
	int ret;

	switch (cmd) {
	case DSPS_IOCTL_ON:
	case DSPS_IOCTL_OFF:
		/* The remoteproc driver has the power of the DSPS */
		return 0;
	case DSPS_IOCTL_READ_SLOW_TIMER:
		ret = dsps_time_read(&ticks);
		if (ret)
			return ret;

		return put_user(ticks, (u32 __user *)arg);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations dsps_time_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = dsps_time_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice dsps_time_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "msm_dsps",
	.fops = &dsps_time_fops,
};

static int dsps_time_probe(struct platform_device *pdev)
{
	dsps_time_counter = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dsps_time_counter))
		return PTR_ERR(dsps_time_counter);

	return misc_register(&dsps_time_misc);
}

static void dsps_time_remove(struct platform_device *pdev)
{
	misc_deregister(&dsps_time_misc);
}

static const struct of_device_id dsps_time_of_match[] = {
	{ .compatible = "qcom,apq8064-dsps-time" },
	{ }
};
MODULE_DEVICE_TABLE(of, dsps_time_of_match);

static struct platform_driver dsps_time_driver = {
	.probe = dsps_time_probe,
	.remove = dsps_time_remove,
	.driver = {
		.name = "qcom-dsps-time",
		.of_match_table = dsps_time_of_match,
		/* There is one counter, and one device to reach it by */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(dsps_time_driver);

MODULE_DESCRIPTION("Time of the sensor processor of the Qualcomm MSM8960 family");
MODULE_LICENSE("GPL");
