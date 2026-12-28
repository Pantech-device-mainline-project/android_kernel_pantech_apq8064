// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bulk pipes to the boot loader and the file system of a Qualcomm modem
 *
 * The modem without a flash of its own takes its images over the Sahara
 * protocol and hands its file system back over another interface. The daemons
 * of the vendor speak both through a character device.
 */

#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/usb.h>
#include <linux/wait.h>

#define KSB_BUF_SIZE		16384
#define KSB_TX_TIMEOUT_MS	10000

struct ksb {
	struct kref kref;
	struct miscdevice misc;
	struct usb_device *udev;
	struct usb_interface *intf;
	unsigned int in_pipe;
	unsigned int out_pipe;
	unsigned long in_use;
	bool gone;

	/* Keeps the interface while a transfer is started */
	struct mutex io_lock;

	/* A read that is interrupted leaves its urb for the next one */
	struct mutex read_lock;
	struct urb *urb;
	u8 *buf;
	bool pending;
	bool done;
	size_t len;
	size_t pos;
	wait_queue_head_t wait;
};

static void ksb_free(struct kref *kref)
{
	struct ksb *ksb = container_of(kref, struct ksb, kref);

	usb_free_urb(ksb->urb);
	kfree(ksb->buf);
	usb_put_dev(ksb->udev);
	kfree(ksb);
}

static void ksb_read_complete(struct urb *urb)
{
	struct ksb *ksb = urb->context;

	smp_store_release(&ksb->done, true);
	wake_up(&ksb->wait);
}

static int ksb_read_start(struct ksb *ksb)
{
	int ret;

	guard(mutex)(&ksb->io_lock);

	if (ksb->gone)
		return -ENODEV;

	ksb->done = false;
	usb_fill_bulk_urb(ksb->urb, ksb->udev, ksb->in_pipe, ksb->buf,
			  KSB_BUF_SIZE, ksb_read_complete, ksb);
	ret = usb_submit_urb(ksb->urb, GFP_KERNEL);
	if (!ret)
		ksb->pending = true;

	return ret;
}

static ssize_t ksb_read(struct file *file, char __user *to, size_t count,
			loff_t *ppos)
{
	struct ksb *ksb = file->private_data;
	int ret;

	if (!count)
		return 0;

	ACQUIRE(mutex_intr, lock)(&ksb->read_lock);
	ret = ACQUIRE_ERR(mutex_intr, &lock);
	if (ret)
		return ret;

	while (ksb->pos == ksb->len) {
		if (!ksb->pending) {
			ret = ksb_read_start(ksb);
			if (ret)
				return ret;
		}

		ret = wait_event_interruptible(ksb->wait,
					       smp_load_acquire(&ksb->done));
		if (ret)
			return ret;

		ksb->pending = false;
		if (READ_ONCE(ksb->gone) && ksb->urb->status)
			return -ENODEV;
		/* A suspend stops the transfer, go on with a new one */
		if (ksb->urb->status && ksb->urb->status != -ENOENT)
			return ksb->urb->status;
		ksb->pos = 0;
		ksb->len = ksb->urb->actual_length;
	}

	count = min(count, ksb->len - ksb->pos);
	if (copy_to_user(to, ksb->buf + ksb->pos, count))
		return -EFAULT;
	ksb->pos += count;

	return count;
}

static ssize_t ksb_write(struct file *file, const char __user *from,
			 size_t count, loff_t *ppos)
{
	struct ksb *ksb = file->private_data;
	int sent = 0;
	int ret;

	count = min_t(size_t, count, KSB_BUF_SIZE);
	if (!count)
		return 0;

	u8 *buf __free(kfree) = memdup_user(from, count);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	guard(mutex)(&ksb->io_lock);

	if (ksb->gone)
		return -ENODEV;

	ret = usb_bulk_msg(ksb->udev, ksb->out_pipe, buf, count, &sent,
			   KSB_TX_TIMEOUT_MS);

	return ret ? ret : sent;
}

static int ksb_open(struct inode *inode, struct file *file)
{
	/* misc_open() holds off the deregistration */
	struct ksb *ksb = container_of(file->private_data, struct ksb, misc);

	if (test_and_set_bit(0, &ksb->in_use))
		return -EBUSY;

	kref_get(&ksb->kref);
	file->private_data = ksb;

	return nonseekable_open(inode, file);
}

static int ksb_release(struct inode *inode, struct file *file)
{
	struct ksb *ksb = file->private_data;

	usb_kill_urb(ksb->urb);
	ksb->pending = false;
	ksb->pos = 0;
	ksb->len = 0;
	clear_bit(0, &ksb->in_use);
	kref_put(&ksb->kref, ksb_free);

	return 0;
}

static const struct file_operations ksb_fops = {
	.owner = THIS_MODULE,
	.open = ksb_open,
	.release = ksb_release,
	.read = ksb_read,
	.write = ksb_write,
};

static int ksb_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
	struct usb_endpoint_descriptor *in, *out;
	struct ksb *ksb;
	int ret;

	ret = usb_find_common_endpoints(intf->cur_altsetting, &in, &out, NULL,
					NULL);
	if (ret)
		return ret;

	ksb = kzalloc_obj(*ksb);
	if (!ksb)
		return -ENOMEM;

	kref_init(&ksb->kref);
	mutex_init(&ksb->io_lock);
	mutex_init(&ksb->read_lock);
	init_waitqueue_head(&ksb->wait);
	ksb->intf = intf;
	ksb->udev = usb_get_dev(interface_to_usbdev(intf));
	ksb->in_pipe = usb_rcvbulkpipe(ksb->udev, in->bEndpointAddress);
	ksb->out_pipe = usb_sndbulkpipe(ksb->udev, out->bEndpointAddress);

	ksb->urb = usb_alloc_urb(0, GFP_KERNEL);
	ksb->buf = kmalloc(KSB_BUF_SIZE, GFP_KERNEL);
	if (!ksb->urb || !ksb->buf) {
		ret = -ENOMEM;
		goto err_put;
	}

	usb_set_intfdata(intf, ksb);

	ksb->misc.minor = MISC_DYNAMIC_MINOR;
	ksb->misc.name = (const char *)id->driver_info;
	ksb->misc.fops = &ksb_fops;
	ksb->misc.parent = &intf->dev;
	ret = misc_register(&ksb->misc);
	if (ret)
		goto err_put;

	return 0;

err_put:
	kref_put(&ksb->kref, ksb_free);
	return ret;
}

static void ksb_disconnect(struct usb_interface *intf)
{
	struct ksb *ksb = usb_get_intfdata(intf);

	misc_deregister(&ksb->misc);

	scoped_guard(mutex, &ksb->io_lock)
		ksb->gone = true;

	usb_kill_urb(ksb->urb);
	kref_put(&ksb->kref, ksb_free);
}

/*
 * Without these the core unbinds the driver on a suspend of the system, and
 * the event of the removed device aborts the suspend.
 */
static int ksb_suspend(struct usb_interface *intf, pm_message_t message)
{
	struct ksb *ksb = usb_get_intfdata(intf);

	guard(mutex)(&ksb->io_lock);
	usb_kill_urb(ksb->urb);

	return 0;
}

static int ksb_resume(struct usb_interface *intf)
{
	/* The next read starts the transfer again */
	return 0;
}

#define KSB_BOOT(pid) \
	USB_DEVICE_INTERFACE_NUMBER(0x05c6, pid, 0), \
	.driver_info = (kernel_ulong_t)"ks_hsic_bridge"
#define KSB_EFS(pid) \
	USB_DEVICE_INTERFACE_NUMBER(0x05c6, pid, 2), \
	.driver_info = (kernel_ulong_t)"efs_hsic_bridge"

static const struct usb_device_id ksb_ids[] = {
	{ KSB_BOOT(0x9008) },
	{ KSB_EFS(0x9048) },
	{ KSB_EFS(0x904c) },
	{ KSB_EFS(0x9075) },
	{ KSB_EFS(0x908a) },
	{ }
};
MODULE_DEVICE_TABLE(usb, ksb_ids);

static struct usb_driver ksb_driver = {
	.name = "qcom_ks_bridge",
	.probe = ksb_probe,
	.disconnect = ksb_disconnect,
	.suspend = ksb_suspend,
	.resume = ksb_resume,
	.reset_resume = ksb_resume,
	.id_table = ksb_ids,
};
module_usb_driver(ksb_driver);

MODULE_DESCRIPTION("Bulk pipes to the boot loader of a Qualcomm modem");
MODULE_LICENSE("GPL");
