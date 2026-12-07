// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) Atmosphère-NX
 *
 * What thermosphere gives us to talk to Horizon:
 *
 * /dev/thmsbridge: the mailbox it keeps between Horizon and us (see thermosphere's hvisor_guest_mailbox.hpp).
 * One message per read or write, at most THMSBRIDGE_MAX_MESSAGE bytes; read buffers have to be able to hold
 * that much. Without O_NONBLOCK, reads wait for a message and writes for room in the mailbox: nothing tells
 * us about either, we look again every millisecond.
 *
 * /dev/thmsfb: a screen Horizon shows (see thermosphere's hvisor_guest_display.hpp), whose frame buffer is
 * where the device tree says ("atmosphere,thermosphere-display": reg, width, height, stride; 32-bit xRGB
 * pixels). Writes go to the frame buffer, at the file offset; one which reaches the end of the frame shows it.
 *
 * /dev/thmskbd: key events from Horizon, 32-bit values (what they mean is between the reader and Horizon).
 * Reads return those there are, up to 6 (read buffers have to be able to hold that many), waiting for one
 * without O_NONBLOCK.
 */

#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gfp.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sched/signal.h>
#include <linux/uaccess.h>

#define THMSBRIDGE_SEND             0xC6000001
#define THMSBRIDGE_RECEIVE          0xC6000002
#define THMSBRIDGE_DISPLAY_SET      0xC6000003
#define THMSBRIDGE_DISPLAY_PRESENT  0xC6000006
#define THMSBRIDGE_INPUT_RECEIVE    0xC6000008
#define THMSBRIDGE_MAX_MESSAGE      PAGE_SIZE

enum {
	THMSBRIDGE_SUCCESS          = 0,
	THMSBRIDGE_FULL             = 1,
	THMSBRIDGE_INVALID_ARGUMENT = 2,
	THMSBRIDGE_NOT_PRESENT      = 3,
};

/* One page each way: the hypervisor wants buffers within a page */
static void *rx_page, *tx_page;
static DEFINE_MUTEX(rx_lock);
static DEFINE_MUTEX(tx_lock);

static int thmsbridge_wait(struct file *file)
{
	if (file->f_flags & O_NONBLOCK)
		return -EAGAIN;
	if (signal_pending(current))
		return -ERESTARTSYS;
	usleep_range(1000, 2000);
	return 0;
}

static ssize_t thmsbridge_read(struct file *file, char __user *buf, size_t len, loff_t *off)
{
	struct arm_smccc_res res;
	ssize_t ret;

	if (len < THMSBRIDGE_MAX_MESSAGE)
		return -EINVAL;
	if (mutex_lock_interruptible(&rx_lock))
		return -ERESTARTSYS;

	for (;;) {
		arm_smccc_1_1_hvc(THMSBRIDGE_RECEIVE, virt_to_phys(rx_page), THMSBRIDGE_MAX_MESSAGE, &res);
		if (res.a0 != THMSBRIDGE_SUCCESS) {
			ret = res.a0 == THMSBRIDGE_NOT_PRESENT ? -ENODEV : -EIO;
			break;
		}
		if (res.a1 != 0) {
			ret = copy_to_user(buf, rx_page, res.a1) ? -EFAULT : res.a1;
			break;
		}
		ret = thmsbridge_wait(file);
		if (ret != 0)
			break;
	}

	mutex_unlock(&rx_lock);
	return ret;
}

static ssize_t thmsbridge_write(struct file *file, const char __user *buf, size_t len, loff_t *off)
{
	struct arm_smccc_res res;
	ssize_t ret;

	if (len == 0 || len > THMSBRIDGE_MAX_MESSAGE)
		return -EINVAL;
	if (mutex_lock_interruptible(&tx_lock))
		return -ERESTARTSYS;

	if (copy_from_user(tx_page, buf, len)) {
		ret = -EFAULT;
		goto out;
	}

	for (;;) {
		arm_smccc_1_1_hvc(THMSBRIDGE_SEND, virt_to_phys(tx_page), len, &res);
		if (res.a0 == THMSBRIDGE_SUCCESS) {
			ret = len;
			break;
		} else if (res.a0 != THMSBRIDGE_FULL) {
			ret = res.a0 == THMSBRIDGE_NOT_PRESENT ? -ENODEV : -EIO;
			break;
		}
		ret = thmsbridge_wait(file);
		if (ret != 0)
			break;
	}

out:
	mutex_unlock(&tx_lock);
	return ret;
}

static const struct file_operations thmsbridge_fops = {
	.owner  = THIS_MODULE,
	.read   = thmsbridge_read,
	.write  = thmsbridge_write,
	.llseek = noop_llseek,
};

static struct miscdevice thmsbridge_device = {
	.minor  = MISC_DYNAMIC_MINOR,
	.name   = "thmsbridge",
	.fops   = &thmsbridge_fops,
	.mode   = 0600,
};

/* Screen */

static void *fb;
static size_t fb_size, fb_frame_size;

static ssize_t thmsfb_write(struct file *file, const char __user *buf, size_t len, loff_t *off)
{
	struct arm_smccc_res res;

	if (*off < 0 || *off >= fb_size)
		return -ENOSPC;
	len = min_t(size_t, len, fb_size - *off);
	if (copy_from_user(fb + *off, buf, len))
		return -EFAULT;

	*off += len;
	if (*off >= fb_frame_size)
		arm_smccc_1_1_hvc(THMSBRIDGE_DISPLAY_PRESENT, &res);
	return len;
}

static const struct file_operations thmsfb_fops = {
	.owner  = THIS_MODULE,
	.write  = thmsfb_write,
	.llseek = default_llseek,
};

static struct miscdevice thmsfb_device = {
	.minor  = MISC_DYNAMIC_MINOR,
	.name   = "thmsfb",
	.fops   = &thmsfb_fops,
	.mode   = 0600,
};

static int __init thmsfb_init(void)
{
	struct device_node *np;
	struct resource r;
	struct arm_smccc_res res;
	u32 width, height, stride;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "atmosphere,thermosphere-display");
	if (!np)
		return 0;

	ret = of_address_to_resource(np, 0, &r);
	if (!ret && (of_property_read_u32(np, "width", &width) || of_property_read_u32(np, "height", &height) ||
		     of_property_read_u32(np, "stride", &stride)))
		ret = -EINVAL;
	of_node_put(np);
	if (ret)
		return ret;

	fb_size = resource_size(&r);
	fb_frame_size = (size_t)stride * height;
	if (fb_frame_size > fb_size)
		return -EINVAL;
	fb = memremap(r.start, fb_size, MEMREMAP_WB);
	if (!fb)
		return -ENOMEM;

	arm_smccc_1_1_hvc(THMSBRIDGE_DISPLAY_SET, r.start, fb_size, width | (height << 16), stride, &res);
	if (res.a0 != THMSBRIDGE_SUCCESS)
		return -ENODEV;

	return misc_register(&thmsfb_device);
}

/* Keyboard */

static DEFINE_MUTEX(kbd_lock);

static ssize_t thmskbd_read(struct file *file, char __user *buf, size_t len, loff_t *off)
{
	struct arm_smccc_1_2_regs args = { .a0 = THMSBRIDGE_INPUT_RECEIVE }, res;
	u32 events[6];
	ssize_t ret;
	size_t i;

	if (len < sizeof(events))
		return -EINVAL;
	if (mutex_lock_interruptible(&kbd_lock))
		return -ERESTARTSYS;

	for (;;) {
		arm_smccc_1_2_hvc(&args, &res);
		if (res.a0 != THMSBRIDGE_SUCCESS) {
			ret = -EIO;
			break;
		}
		if (res.a1 != 0) {
			const u64 values[6] = { res.a2, res.a3, res.a4, res.a5, res.a6, res.a7 };
			const size_t count = min_t(size_t, res.a1, ARRAY_SIZE(events));

			for (i = 0; i < count; i++)
				events[i] = values[i];
			ret = copy_to_user(buf, events, count * sizeof(u32)) ? -EFAULT : count * sizeof(u32);
			break;
		}
		ret = thmsbridge_wait(file);
		if (ret != 0)
			break;
	}

	mutex_unlock(&kbd_lock);
	return ret;
}

static const struct file_operations thmskbd_fops = {
	.owner  = THIS_MODULE,
	.read   = thmskbd_read,
	.llseek = noop_llseek,
};

static struct miscdevice thmskbd_device = {
	.minor  = MISC_DYNAMIC_MINOR,
	.name   = "thmskbd",
	.fops   = &thmskbd_fops,
	.mode   = 0600,
};

static int __init thmsbridge_init(void)
{
	int ret;

	rx_page = (void *)get_zeroed_page(GFP_KERNEL);
	tx_page = (void *)get_zeroed_page(GFP_KERNEL);
	if (!rx_page || !tx_page)
		return -ENOMEM;

	ret = misc_register(&thmsbridge_device);
	if (!ret)
		ret = misc_register(&thmskbd_device);
	if (!ret)
		ret = thmsfb_init();
	return ret;
}
device_initcall(thmsbridge_init);
