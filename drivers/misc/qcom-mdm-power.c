// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power control of the external modem (MDM9x15) of the APQ8064 phones
 *
 * The modem hangs off a HSIC port and has no flash of its own. The daemon of
 * the vendor turns it on through /dev/mdm, sends it its images over HSIC and
 * then waits here for the modem to need them again.
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#define CHARM_CODE		0xcc
#define WAKE_CHARM		_IO(CHARM_CODE, 1)
#define CHECK_FOR_BOOT		_IOR(CHARM_CODE, 3, int)
#define NORMAL_BOOT_DONE	_IOW(CHARM_CODE, 5, int)
#define RAM_DUMP_DONE		_IOW(CHARM_CODE, 6, int)
#define WAIT_FOR_RESTART	_IOR(CHARM_CODE, 7, int)
#define GET_DLOAD_STATUS	_IOR(CHARM_CODE, 8, int)

#define CHARM_NORMAL_BOOT	0

#define MDM_PBLRDY_TRIES	30
#define MDM_OFF_TRIES		20
/* Shorter than this, and the reset restarts the modem but leaves it on */
#define MDM_OFF_MS		1500

struct qcom_mdm {
	struct device *dev;
	struct miscdevice misc;
	struct device *usb;

	struct gpio_desc *reset;
	struct gpio_desc *ap_status;
	struct gpio_desc *ap_errfatal;
	struct gpio_desc *ap_wakeup;
	struct gpio_desc *status;
	struct gpio_desc *errfatal;
	struct gpio_desc *pblrdy;

	/* Serializes the power and the binding of the host controller */
	struct mutex lock;
	struct work_struct status_work;
	struct completion needs_reload;
	atomic_t ready;
};

static void qcom_mdm_usb_disconnect(struct qcom_mdm *mdm)
{
	device_release_driver(mdm->usb);
}

static void qcom_mdm_usb_connect(struct qcom_mdm *mdm)
{
	int ret = device_attach(mdm->usb);

	if (ret != 1)
		dev_err(mdm->dev, "no host controller: %d\n", ret);
}

static void qcom_mdm_power_on(struct qcom_mdm *mdm)
{
	int i, up = 0;

	guard(mutex)(&mdm->lock);

	atomic_set(&mdm->ready, 0);
	gpiod_set_value_cansleep(mdm->ap_wakeup, 0);
	gpiod_set_value_cansleep(mdm->ap_errfatal, 0);

	reinit_completion(&mdm->needs_reload);

	qcom_mdm_usb_disconnect(mdm);

	/*
	 * The modem may be on, from before a crash or a reboot of this side.
	 * Turn it off all the way: a mere restart has it offer a dump of its
	 * memory before it takes its images. The boot loader signals its
	 * connect only once, so the host must be gone by now.
	 */
	gpiod_direction_output(mdm->reset, 1);
	msleep(MDM_OFF_MS);
	gpiod_set_value_cansleep(mdm->reset, 0);
	gpiod_set_value_cansleep(mdm->ap_status, 1);

	for (i = 0; i < MDM_PBLRDY_TRIES; i++) {
		/* It glitches while the modem powers up */
		up = gpiod_get_value_cansleep(mdm->pblrdy) ? up + 1 : 0;
		if (up == 2)
			break;
		usleep_range(5000, 6000);
	}
	if (i == MDM_PBLRDY_TRIES)
		dev_warn(mdm->dev, "the boot loader does not get ready\n");

	qcom_mdm_usb_connect(mdm);
	msleep(200);
}

static void qcom_mdm_power_off(struct qcom_mdm *mdm)
{
	int i;

	guard(mutex)(&mdm->lock);

	atomic_set(&mdm->ready, 0);
	gpiod_set_value_cansleep(mdm->ap_status, 0);

	for (i = 0; i < MDM_OFF_TRIES; i++) {
		if (!gpiod_get_value_cansleep(mdm->status))
			break;
		msleep(100);
	}

	gpiod_direction_output(mdm->reset, 1);
}

/* The modem runs its own images now and comes up as another USB device */
static void qcom_mdm_status_work(struct work_struct *work)
{
	struct qcom_mdm *mdm = container_of(work, struct qcom_mdm, status_work);

	guard(mutex)(&mdm->lock);

	if (!atomic_read(&mdm->ready) ||
	    !gpiod_get_value_cansleep(mdm->status))
		return;

	dev_info(mdm->dev, "the modem is up\n");
	qcom_mdm_usb_disconnect(mdm);
	qcom_mdm_usb_connect(mdm);
	gpiod_set_value_cansleep(mdm->ap_wakeup, 1);
}

static irqreturn_t qcom_mdm_status_irq(int irq, void *data)
{
	struct qcom_mdm *mdm = data;

	if (gpiod_get_value_cansleep(mdm->status)) {
		schedule_work(&mdm->status_work);
	} else if (atomic_xchg(&mdm->ready, 0)) {
		dev_err(mdm->dev, "the modem went down\n");
		complete(&mdm->needs_reload);
	}

	return IRQ_HANDLED;
}

static irqreturn_t qcom_mdm_errfatal_irq(int irq, void *data)
{
	struct qcom_mdm *mdm = data;

	if (gpiod_get_value_cansleep(mdm->status) &&
	    atomic_xchg(&mdm->ready, 0)) {
		dev_err(mdm->dev, "the modem crashed\n");
		complete(&mdm->needs_reload);
	}

	return IRQ_HANDLED;
}

static long qcom_mdm_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	struct qcom_mdm *mdm = container_of(file->private_data,
					    struct qcom_mdm, misc);
	/* An int by its number, but a long to the kernel of the vendor */
	unsigned long __user *argp = (unsigned long __user *)arg;
	unsigned long val;
	int ret;

	switch (cmd) {
	case WAKE_CHARM:
		qcom_mdm_power_on(mdm);
		return 0;
	case CHECK_FOR_BOOT:
		return put_user(!gpiod_get_value_cansleep(mdm->status), argp);
	case NORMAL_BOOT_DONE:
		if (get_user(val, argp))
			return -EFAULT;
		if (val) {
			dev_err(mdm->dev, "the modem did not take its images\n");
			return 0;
		}
		atomic_set(&mdm->ready, 1);
		schedule_work(&mdm->status_work);
		return 0;
	case RAM_DUMP_DONE:
		return 0;
	case WAIT_FOR_RESTART:
		ret = wait_for_completion_interruptible(&mdm->needs_reload);
		if (ret)
			return ret;
		return put_user(CHARM_NORMAL_BOOT, argp);
	case GET_DLOAD_STATUS:
		return put_user(gpiod_get_value_cansleep(mdm->errfatal) &&
				!atomic_read(&mdm->ready), argp);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations qcom_mdm_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = qcom_mdm_ioctl,
};

static void qcom_mdm_put_usb(void *data)
{
	put_device(data);
}

static int qcom_mdm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct platform_device *usb;
	struct device_node *np;
	struct qcom_mdm *mdm;
	int ret;

	mdm = devm_kzalloc(dev, sizeof(*mdm), GFP_KERNEL);
	if (!mdm)
		return -ENOMEM;

	mdm->dev = dev;
	init_completion(&mdm->needs_reload);
	platform_set_drvdata(pdev, mdm);

	ret = devm_mutex_init(dev, &mdm->lock);
	if (ret)
		return ret;

	np = of_parse_phandle(dev->of_node, "qcom,usb", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no host controller\n");
	usb = of_find_device_by_node(np);
	of_node_put(np);
	if (!usb)
		return -EPROBE_DEFER;
	mdm->usb = &usb->dev;
	ret = devm_add_action_or_reset(dev, qcom_mdm_put_usb, mdm->usb);
	if (ret)
		return ret;

	/* Left alone until the daemon wants the modem */
	mdm->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(mdm->reset))
		return PTR_ERR(mdm->reset);
	mdm->ap_status = devm_gpiod_get(dev, "ap-status", GPIOD_OUT_LOW);
	if (IS_ERR(mdm->ap_status))
		return PTR_ERR(mdm->ap_status);
	mdm->ap_errfatal = devm_gpiod_get(dev, "ap-errfatal", GPIOD_OUT_LOW);
	if (IS_ERR(mdm->ap_errfatal))
		return PTR_ERR(mdm->ap_errfatal);
	mdm->ap_wakeup = devm_gpiod_get(dev, "ap-wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(mdm->ap_wakeup))
		return PTR_ERR(mdm->ap_wakeup);
	mdm->status = devm_gpiod_get(dev, "status", GPIOD_IN);
	if (IS_ERR(mdm->status))
		return PTR_ERR(mdm->status);
	mdm->errfatal = devm_gpiod_get(dev, "errfatal", GPIOD_IN);
	if (IS_ERR(mdm->errfatal))
		return PTR_ERR(mdm->errfatal);
	mdm->pblrdy = devm_gpiod_get(dev, "pblrdy", GPIOD_IN);
	if (IS_ERR(mdm->pblrdy))
		return PTR_ERR(mdm->pblrdy);

	ret = devm_work_autocancel(dev, &mdm->status_work, qcom_mdm_status_work);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, gpiod_to_irq(mdm->status), NULL,
					qcom_mdm_status_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"mdm-status", mdm);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, gpiod_to_irq(mdm->errfatal), NULL,
					qcom_mdm_errfatal_irq,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"mdm-errfatal", mdm);
	if (ret)
		return ret;

	mdm->misc.minor = MISC_DYNAMIC_MINOR;
	mdm->misc.name = "mdm";
	mdm->misc.fops = &qcom_mdm_fops;
	mdm->misc.parent = dev;

	return misc_register(&mdm->misc);
}

static void qcom_mdm_remove(struct platform_device *pdev)
{
	struct qcom_mdm *mdm = platform_get_drvdata(pdev);

	misc_deregister(&mdm->misc);
	qcom_mdm_power_off(mdm);
	msleep(MDM_OFF_MS);
}

static void qcom_mdm_shutdown(struct platform_device *pdev)
{
	qcom_mdm_power_off(platform_get_drvdata(pdev));
}

static const struct of_device_id qcom_mdm_of_match[] = {
	{ .compatible = "qcom,mdm9615-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_mdm_of_match);

static struct platform_driver qcom_mdm_driver = {
	.probe = qcom_mdm_probe,
	.remove = qcom_mdm_remove,
	.shutdown = qcom_mdm_shutdown,
	.driver = {
		.name = "qcom-mdm-power",
		.of_match_table = qcom_mdm_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(qcom_mdm_driver);

MODULE_DESCRIPTION("Power control of the external Qualcomm modem");
MODULE_LICENSE("GPL");
