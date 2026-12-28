// SPDX-License-Identifier: GPL-2.0-only
/*
 * The control ports of the modem as the character devices of the vendor
 * kernels (smd_pkt): /dev/smdcntl0 for the SMD channel DATA5_CNTL and so on.
 *
 * The QMI multiplexer of the vendor user space (qmuxd) opens these by name
 * and speaks QMUX over them, one packet per read and per write. rpmsg_char
 * has the same channels, but under names that are numbered as they come and
 * only after an ioctl that qmuxd does not know.
 *
 * As in the vendor kernels, a channel is open for as long as its device is.
 * The remote processor waits for that: the sensor processor asks for its
 * settings once, as soon as the channel opens, and without an answer it does
 * not find all of its sensors.
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/pm_wakeup.h>
#include <linux/rpmsg.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/termios.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define SMD_PKT_IOCTL_BLOCKING_WRITE	_IOR(0xc2, 0, unsigned int)

/* What a port may hold for a reader that does not keep up */
#define SMD_PKT_MAX_QUEUE		128
#define SMD_PKT_MAX_WRITE		SZ_64K
/* The time that a packet keeps the system awake for its reader */
#define SMD_PKT_WAKEUP_MS		2000

struct smd_pkt_dev {
	struct miscdevice misc;
	struct kref ref;

	/* The channel; NULL once the remote is gone. Under @lock. */
	struct rpmsg_device *rpdev;
	/* Its endpoint, while there are @users. Under @lock. */
	struct rpmsg_endpoint *ept;
	unsigned int users;
	struct mutex lock;

	struct sk_buff_head queue;
	wait_queue_head_t readq;

	/* Wakes the system up for a packet and keeps it up for its reader */
	struct wakeup_source *ws;
};

static void smd_pkt_free(struct kref *ref)
{
	struct smd_pkt_dev *pkt = container_of(ref, struct smd_pkt_dev, ref);

	skb_queue_purge(&pkt->queue);
	wakeup_source_unregister(pkt->ws);
	kfree(pkt);
}

static int smd_pkt_cb(struct rpmsg_device *rpdev, void *buf, int len,
		      void *priv, u32 addr)
{
	struct smd_pkt_dev *pkt = priv;
	struct sk_buff *skb;

	dev_dbg(&rpdev->dev, "rx %d bytes: %*ph\n", len, min(len, 24), buf);

	if (skb_queue_len(&pkt->queue) >= SMD_PKT_MAX_QUEUE) {
		dev_warn_ratelimited(&rpdev->dev, "reader too slow, dropped %d bytes\n",
				     len);
		return 0;
	}

	skb = alloc_skb(len, GFP_ATOMIC);
	if (!skb)
		return -ENOMEM;

	skb_put_data(skb, buf, len);
	skb_queue_tail(&pkt->queue, skb);

	/*
	 * The interrupt of the edge is not suspended, so that a packet gets
	 * here while the system is in suspend to idle, but nothing else says
	 * that it is to wake up: it would go straight back to sleep with, for
	 * example, the incoming call that the modem reports waiting in the
	 * queue until something else wakes it up. As smd_pkt.c of the vendor
	 * kernels does, wake up and stay so for long enough for the reader,
	 * which takes a wake lock of its own once it has the packet, to run.
	 */
	pm_wakeup_ws_event(pkt->ws, SMD_PKT_WAKEUP_MS, true);

	wake_up_interruptible(&pkt->readq);

	return 0;
}

/* Under the lock of @pkt */
static void smd_pkt_close_channel(struct smd_pkt_dev *pkt)
{
	if (pkt->ept)
		rpmsg_destroy_ept(pkt->ept);
	pkt->ept = NULL;
}

static int smd_pkt_open(struct inode *inode, struct file *file)
{
	/* misc_open() left the miscdevice here */
	struct smd_pkt_dev *pkt = container_of(file->private_data,
					       struct smd_pkt_dev, misc);
	struct rpmsg_channel_info chinfo = {};
	int ret;

	ret = mutex_lock_interruptible(&pkt->lock);
	if (ret)
		return ret;

	if (!pkt->rpdev) {
		ret = -ENODEV;
		goto unlock;
	}

	if (!pkt->users) {
		strscpy(chinfo.name, pkt->rpdev->id.name, sizeof(chinfo.name));
		chinfo.src = pkt->rpdev->src;
		chinfo.dst = RPMSG_ADDR_ANY;

		pkt->ept = rpmsg_create_ept(pkt->rpdev, smd_pkt_cb, pkt, chinfo);
		if (!pkt->ept) {
			ret = -ETIMEDOUT;
			goto unlock;
		}
	}

	pkt->users++;
	kref_get(&pkt->ref);
	file->private_data = pkt;
	nonseekable_open(inode, file);

unlock:
	mutex_unlock(&pkt->lock);

	return ret;
}

static int smd_pkt_release(struct inode *inode, struct file *file)
{
	struct smd_pkt_dev *pkt = file->private_data;

	mutex_lock(&pkt->lock);
	if (!--pkt->users) {
		smd_pkt_close_channel(pkt);
		skb_queue_purge(&pkt->queue);
	}
	mutex_unlock(&pkt->lock);
	kref_put(&pkt->ref, smd_pkt_free);

	return 0;
}

static ssize_t smd_pkt_read(struct file *file, char __user *buf, size_t count,
			    loff_t *ppos)
{
	struct smd_pkt_dev *pkt = file->private_data;
	struct sk_buff *skb;
	ssize_t ret;

	for (;;) {
		skb = skb_dequeue(&pkt->queue);
		if (skb)
			break;

		if (!READ_ONCE(pkt->rpdev))
			return -ENETRESET;

		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;

		ret = wait_event_interruptible(pkt->readq,
					       !skb_queue_empty(&pkt->queue) ||
					       !READ_ONCE(pkt->rpdev));
		if (ret)
			return ret;
	}

	/* One packet per read; what does not fit is lost, as in smd_pkt */
	ret = min_t(size_t, count, skb->len);
	if (copy_to_user(buf, skb->data, ret))
		ret = -EFAULT;

	kfree_skb(skb);

	return ret;
}

static ssize_t smd_pkt_write(struct file *file, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	struct smd_pkt_dev *pkt = file->private_data;
	void *data;
	ssize_t ret;

	if (!count || count > SMD_PKT_MAX_WRITE)
		return -EINVAL;

	data = memdup_user(buf, count);
	if (IS_ERR(data))
		return PTR_ERR(data);

	ret = mutex_lock_interruptible(&pkt->lock);
	if (ret)
		goto free;

	if (!pkt->rpdev)
		ret = -ENETRESET;
	else if (file->f_flags & O_NONBLOCK)
		ret = rpmsg_trysend(pkt->ept, data, count);
	else
		ret = rpmsg_send(pkt->ept, data, count);

	mutex_unlock(&pkt->lock);

	dev_dbg(pkt->misc.this_device, "tx %zu bytes: %*ph: %zd\n", count,
		(int)min_t(size_t, count, 24), data, ret);
free:
	kfree(data);

	return ret ? ret : count;
}

static __poll_t smd_pkt_poll(struct file *file, poll_table *wait)
{
	struct smd_pkt_dev *pkt = file->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(file, &pkt->readq, wait);

	if (!skb_queue_empty(&pkt->queue))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (!READ_ONCE(pkt->rpdev))
		mask |= EPOLLERR | EPOLLHUP;

	return mask;
}

static long smd_pkt_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	switch (cmd) {
	case TIOCMGET:
		/*
		 * smd_pkt returns the signals as the result. The SMD driver
		 * has both sides of an open channel ready and no way to ask.
		 */
		return TIOCM_DTR | TIOCM_RTS | TIOCM_DSR | TIOCM_CTS | TIOCM_CD;
	case TIOCMSET:
	case TIOCMBIS:
	case TIOCMBIC:
	case SMD_PKT_IOCTL_BLOCKING_WRITE:
		return 0;
	default:
		return -ENOIOCTLCMD;
	}
}

static const struct file_operations smd_pkt_fops = {
	.owner = THIS_MODULE,
	.open = smd_pkt_open,
	.release = smd_pkt_release,
	.read = smd_pkt_read,
	.write = smd_pkt_write,
	.poll = smd_pkt_poll,
	.unlocked_ioctl = smd_pkt_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int smd_pkt_probe(struct rpmsg_device *rpdev)
{
	const char *name = (const char *)rpdev->id.driver_data;
	struct smd_pkt_dev *pkt;
	int ret;

	pkt = kzalloc_obj(*pkt);
	if (!pkt)
		return -ENOMEM;

	kref_init(&pkt->ref);
	mutex_init(&pkt->lock);
	skb_queue_head_init(&pkt->queue);
	init_waitqueue_head(&pkt->readq);
	pkt->rpdev = rpdev;

	pkt->misc.minor = MISC_DYNAMIC_MINOR;
	pkt->misc.name = name;
	pkt->misc.fops = &smd_pkt_fops;
	pkt->misc.parent = &rpdev->dev;

	/* Without one the port still works, but does not wake the system */
	pkt->ws = wakeup_source_register(&rpdev->dev, name);

	dev_set_drvdata(&rpdev->dev, pkt);

	ret = misc_register(&pkt->misc);
	if (ret) {
		dev_set_drvdata(&rpdev->dev, NULL);
		kref_put(&pkt->ref, smd_pkt_free);
		return dev_err_probe(&rpdev->dev, ret, "failed to register %s\n",
				     name);
	}

	return 0;
}

static void smd_pkt_remove(struct rpmsg_device *rpdev)
{
	struct smd_pkt_dev *pkt = dev_get_drvdata(&rpdev->dev);

	misc_deregister(&pkt->misc);

	/* Those that have the port open find out that the remote is gone */
	mutex_lock(&pkt->lock);
	smd_pkt_close_channel(pkt);
	WRITE_ONCE(pkt->rpdev, NULL);
	mutex_unlock(&pkt->lock);
	wake_up_interruptible(&pkt->readq);

	dev_set_drvdata(&rpdev->dev, NULL);
	kref_put(&pkt->ref, smd_pkt_free);
}

/* The names of smd_pkt.c of the vendor kernel for the channels of the modem */
static const struct rpmsg_device_id smd_pkt_id_table[] = {
	{ .name = "DATA5_CNTL", .driver_data = (kernel_ulong_t)"smdcntl0" },
	{ .name = "DATA6_CNTL", .driver_data = (kernel_ulong_t)"smdcntl1" },
	{ .name = "DATA7_CNTL", .driver_data = (kernel_ulong_t)"smdcntl2" },
	{ .name = "DATA8_CNTL", .driver_data = (kernel_ulong_t)"smdcntl3" },
	{ .name = "DATA9_CNTL", .driver_data = (kernel_ulong_t)"smdcntl4" },
	{ .name = "DATA12_CNTL", .driver_data = (kernel_ulong_t)"smdcntl5" },
	{ .name = "DATA13_CNTL", .driver_data = (kernel_ulong_t)"smdcntl6" },
	{ .name = "DATA14_CNTL", .driver_data = (kernel_ulong_t)"smdcntl7" },
	{ .name = "DATA40_CNTL", .driver_data = (kernel_ulong_t)"smdcntl8" },
	{ .name = "DATA15_CNTL", .driver_data = (kernel_ulong_t)"smdcntl9" },
	{ .name = "DATA16_CNTL", .driver_data = (kernel_ulong_t)"smdcntl10" },
	{ .name = "DATA17_CNTL", .driver_data = (kernel_ulong_t)"smdcntl11" },
	{ .name = "DATA22", .driver_data = (kernel_ulong_t)"smd22" },
	{ .name = "DATA23_CNTL", .driver_data = (kernel_ulong_t)"smdcnt_rev0" },
	{ .name = "DATA24_CNTL", .driver_data = (kernel_ulong_t)"smdcnt_rev1" },
	{ .name = "DATA25_CNTL", .driver_data = (kernel_ulong_t)"smdcnt_rev2" },
	{ .name = "DATA26_CNTL", .driver_data = (kernel_ulong_t)"smdcnt_rev3" },
	{ .name = "DATA27_CNTL", .driver_data = (kernel_ulong_t)"smdcnt_rev4" },
	{ .name = "DATA28_CNTL", .driver_data = (kernel_ulong_t)"smdcnt_rev5" },
	{ .name = "DATA29_CNTL", .driver_data = (kernel_ulong_t)"smdcnt_rev6" },
	{ .name = "DATA30_CNTL", .driver_data = (kernel_ulong_t)"smdcnt_rev7" },
	{ .name = "DATA31_CNTL", .driver_data = (kernel_ulong_t)"smdcnt_rev8" },
	{ .name = "SENSOR", .driver_data = (kernel_ulong_t)"smd_sns_dsps" },
	{ }
};
MODULE_DEVICE_TABLE(rpmsg, smd_pkt_id_table);

static struct rpmsg_driver smd_pkt_driver = {
	.drv.name = "qcom_smd_pkt",
	.id_table = smd_pkt_id_table,
	.probe = smd_pkt_probe,
	.remove = smd_pkt_remove,
};
module_rpmsg_driver(smd_pkt_driver);

MODULE_DESCRIPTION("Qualcomm SMD packet devices of the vendor kernels");
MODULE_LICENSE("GPL");
