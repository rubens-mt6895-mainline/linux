// SPDX-License-Identifier: GPL-2.0
/*
 * Goodix gf_spi fingerprint sensor SPI driver (rubens, MT6895).
 *
 * The sensor is a Goodix capacitive fingerprint chip on the MTK SPI3_A pads
 * (CLK=GPIO217, CS=GPIO218, MI=GPIO219, MO=GPIO220), powered from the 3.3 V
 * mt6368_vfp rail with a hardware reset GPIO and a finger-detect IRQ GPIO.
 *
 * Userspace owns enrollment and matching. The /dev/goodix_fp transport
 * provides raw SPI transfers, power control, reset and finger IRQ waits.
 */

#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include <linux/goodix_fp.h>

#define GOODIX_FP_DRV_NAME      "goodix_fp"

struct goodix_fp {
	struct device *dev;
	struct spi_device *spi;
	struct mutex lock;

	struct regulator *vdd;
	struct gpio_desc *reset;
	struct gpio_desc *irq;
	struct kref refs;
	bool powered;
	bool disconnected;

	struct miscdevice misc;

	/* finger-detect state + wait queue */
	atomic_t finger;
	atomic_t irq_seq;
	wait_queue_head_t finger_wq;
};

/* ------------------------------------------------------------------------- */
/* power / reset                                                             */
/* ------------------------------------------------------------------------- */

static void goodix_fp_reset_pulse(struct goodix_fp *f)
{
	/*
	 * Reset is asserted LOW on this part and the sensor runs with the line
	 * left HIGH, the same convention the fpc1540 driver uses on these very
	 * pads (assert low, release high, then idle high).
	 */
	gpiod_set_value_cansleep(f->reset, 1);
	udelay(100);
	gpiod_set_value_cansleep(f->reset, 0);
	usleep_range(1000, 1200);
	gpiod_set_value_cansleep(f->reset, 1);
	usleep_range(1250, 1500);
}

static int goodix_fp_power_on(struct goodix_fp *f)
{
	int ret;

	if (f->powered)
		return 0;

	/*
	 * xaga/xagapro ship an FPC or a Goodix sensor on the same SPI3_A
	 * footprint; the FPC one is fed from mt6368_vibr at 1.8 V, the Goodix
	 * one from mt6368_vfp at 3.3 V.
	 */
	ret = regulator_set_voltage(f->vdd, 3300000, 3300000);
	if (ret)
		return ret;

	ret = regulator_enable(f->vdd);
	if (ret)
		return ret;
	msleep(20);

	goodix_fp_reset_pulse(f);

	usleep_range(10000, 11000);
	f->powered = true;
	return 0;
}

static int goodix_fp_power_off(struct goodix_fp *f)
{
	int ret;

	if (!f->powered)
		return 0;

	/* assert reset (drive the line low) before dropping the rail */
	gpiod_set_value_cansleep(f->reset, 0);
	ret = regulator_disable(f->vdd);
	if (ret) {
		gpiod_set_value_cansleep(f->reset, 1);
		return ret;
	}
	f->powered = false;
	msleep(20);
	return 0;
}

/* ------------------------------------------------------------------------- */
/* finger IRQ                                                                */
/* ------------------------------------------------------------------------- */

static irqreturn_t goodix_fp_irq_thread(int irq, void *data)
{
	struct goodix_fp *f = data;

	atomic_set(&f->finger, 1);
	atomic_inc(&f->irq_seq);
	wake_up_interruptible(&f->finger_wq);
	return IRQ_HANDLED;
}

static int goodix_fp_request_irq(struct goodix_fp *f)
{
	unsigned long flags = IRQF_ONESHOT;
	int irq;

	if (f->irq) {
		/* dedicated irq-gpios property */
		irq = gpiod_to_irq(f->irq);
		if (irq < 0)
			return irq;
		flags |= IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING;
	} else if (f->spi->irq > 0) {
		/* The interrupts property supplies the trigger type. */
		irq = f->spi->irq;
	} else {
		return -ENXIO;
	}

	return devm_request_threaded_irq(f->dev, irq, NULL, goodix_fp_irq_thread,
					 flags, dev_name(f->dev), f);
}

/* ------------------------------------------------------------------------- */
/* raw SPI transfer                                                          */
/* ------------------------------------------------------------------------- */

static int goodix_fp_raw_transfer(struct goodix_fp *f, const u8 *tx, u32 tx_len,
				  u8 *rx, u32 rx_len)
{
	struct spi_transfer t[2];
	int n = 0;

	guard(mutex)(&f->lock);
	if (f->disconnected)
		return -ENODEV;

	/*
	 * The trustlet's platform primitive (ut_pf_spi_send_and_receive) is full
	 * duplex: it clocks the same number of bytes out of TX and into RX in one
	 * transfer.  That matters, because the sensor's answer stays byte aligned
	 * with the command (rx[0] is the byte clocked while the command byte went
	 * out).  Driving TX and RX as two separate phases instead makes the reply
	 * arrive late by however many bytes we pushed out first, which slides it
	 * around the capture window.
	 */
	if (tx_len && tx_len == rx_len) {
		struct spi_transfer full = {
			.tx_buf = tx,
			.rx_buf = rx,
			.len = tx_len,
		};

		return spi_sync_transfer(f->spi, &full, 1);
	}

	memset(t, 0, sizeof(t));
	if (tx_len) {
		t[n].tx_buf = tx;
		t[n].len = tx_len;
		/* Match the vendor delay between TX and RX with CS held. */
		t[n].delay.value = 2;
		t[n].delay.unit = SPI_DELAY_UNIT_USECS;
		n++;
	}
	if (rx_len) {
		t[n].rx_buf = rx;
		t[n].len = rx_len;
		n++;
	}
	if (!n)
		return 0;

	return spi_sync_transfer(f->spi, t, n);
}

/* ------------------------------------------------------------------------- */
/* ioctl                                                                     */
/* ------------------------------------------------------------------------- */

static long goodix_fp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct goodix_fp *f = file->private_data;
	void __user *uarg = (void __user *)arg;
	int ret = 0;

	if (READ_ONCE(f->disconnected))
		return -ENODEV;

	switch (cmd) {
	case GOODIX_FP_IOC_POWER: {
		u32 mode;

		if (get_user(mode, (u32 __user *)arg))
			return -EFAULT;
		guard(mutex)(&f->lock);
		if (f->disconnected)
			return -ENODEV;
		switch (mode) {
		case GOODIX_FP_POWER_OFF:
			ret = goodix_fp_power_off(f);
			break;
		case GOODIX_FP_POWER_ON:
			ret = goodix_fp_power_on(f);
			break;
		case GOODIX_FP_POWER_CYCLE:
			ret = goodix_fp_power_off(f);
			if (!ret)
				ret = goodix_fp_power_on(f);
			break;
		default:
			ret = -EINVAL;
			break;
		}
		return ret;
	}

	case GOODIX_FP_IOC_RESET: {
		guard(mutex)(&f->lock);
		if (f->disconnected)
			return -ENODEV;
		goodix_fp_reset_pulse(f);
		return 0;
	}

	case GOODIX_FP_IOC_WAIT_FINGER: {
		u32 timeout;
		long left;
		int seq;

		if (get_user(timeout, (u32 __user *)arg))
			return -EFAULT;
		seq = atomic_read(&f->irq_seq);
		atomic_set(&f->finger, 0);

		left = wait_event_interruptible_timeout(f->finger_wq,
				atomic_read(&f->irq_seq) != seq || READ_ONCE(f->disconnected),
				msecs_to_jiffies(timeout));
		if (READ_ONCE(f->disconnected))
			return -ENODEV;
		if (left <= 0)
			return left ? left : -ETIMEDOUT;
		return put_user(1U, (u32 __user *)arg);
	}

	case GOODIX_FP_IOC_FINGER_STATE:
		return put_user((u32)atomic_read(&f->finger), (u32 __user *)arg);

	case GOODIX_FP_IOC_RAW_XFER: {
		u8 *tx __free(kfree) = NULL;
		u8 *rx __free(kfree) = NULL;
		struct goodix_fp_raw_xfer x;

		if (copy_from_user(&x, uarg, sizeof(x)))
			return -EFAULT;
		if (x.tx_len > GOODIX_FP_RAW_MAX || x.rx_len > GOODIX_FP_RAW_MAX)
			return -EINVAL;
		if (x.tx_len) {
			tx = memdup_user(u64_to_user_ptr(x.tx), x.tx_len);
			if (IS_ERR(tx))
				return PTR_ERR(tx);
		}
		if (x.rx_len) {
			rx = kzalloc(x.rx_len, GFP_KERNEL);
			if (!rx)
				return -ENOMEM;
		}
		ret = goodix_fp_raw_transfer(f, tx, x.tx_len, rx, x.rx_len);
		if (!ret && x.rx_len && copy_to_user(u64_to_user_ptr(x.rx), rx, x.rx_len))
			return -EFAULT;
		return ret;
	}
	}

	return -ENOTTY;
}

static void goodix_fp_free(struct kref *ref)
{
	kfree(container_of(ref, struct goodix_fp, refs));
}

static void goodix_fp_put(void *data)
{
	struct goodix_fp *f = data;

	kref_put(&f->refs, goodix_fp_free);
}

static int goodix_fp_release(struct inode *inode, struct file *file)
{
	goodix_fp_put(file->private_data);
	return 0;
}

static int goodix_fp_open(struct inode *inode, struct file *file)
{
	struct goodix_fp *f = container_of(file->private_data,
					   struct goodix_fp, misc);

	kref_get(&f->refs);
	file->private_data = f;
	return 0;
}

static const struct file_operations goodix_fp_fops = {
	.owner		= THIS_MODULE,
	.open		= goodix_fp_open,
	.release	= goodix_fp_release,
	.unlocked_ioctl = goodix_fp_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
	.llseek		= noop_llseek,
};

/* ------------------------------------------------------------------------- */
/* sysfs                                                                     */
/* ------------------------------------------------------------------------- */

static ssize_t finger_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct goodix_fp *f = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&f->finger));
}
static DEVICE_ATTR_RO(finger);

static ssize_t powered_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct goodix_fp *f = dev_get_drvdata(dev);
	int ret = regulator_is_enabled(f->vdd);

	return ret < 0 ? ret : sysfs_emit(buf, "%d\n", ret);
}

static ssize_t powered_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct goodix_fp *f = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	mutex_lock(&f->lock);
	ret = on ? goodix_fp_power_on(f) : goodix_fp_power_off(f);
	mutex_unlock(&f->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(powered);

/* Board constraints bound the voltage available through sysfs. */
static ssize_t reset_level_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct goodix_fp *f = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&f->lock);
	ret = gpiod_get_value_cansleep(f->reset);

	return ret < 0 ? ret : sysfs_emit(buf, "%d\n", ret);
}

static ssize_t reset_level_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct goodix_fp *f = dev_get_drvdata(dev);
	int v, ret;

	ret = kstrtoint(buf, 10, &v);
	if (ret)
		return ret;
	guard(mutex)(&f->lock);
	gpiod_set_value_cansleep(f->reset, !!v);
	return count;
}
static DEVICE_ATTR_RW(reset_level);

static ssize_t vdd_microvolts_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct goodix_fp *f = dev_get_drvdata(dev);
	int ret;

	ret = regulator_get_voltage(f->vdd);
	return ret < 0 ? ret : sysfs_emit(buf, "%d\n", ret);
}

static ssize_t vdd_microvolts_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct goodix_fp *f = dev_get_drvdata(dev);
	int v, ret;

	ret = kstrtoint(buf, 10, &v);
	if (ret)
		return ret;
	guard(mutex)(&f->lock);
	ret = regulator_set_voltage(f->vdd, v, v);
	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_RW(vdd_microvolts);

static ssize_t spi_mode_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct goodix_fp *f = dev_get_drvdata(dev);

	guard(mutex)(&f->lock);
	return sysfs_emit(buf, "%u\n", (u32)(f->spi->mode & SPI_MODE_X_MASK));
}

static ssize_t spi_mode_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct goodix_fp *f = dev_get_drvdata(dev);
	u32 previous, v;
	int ret;

	if (kstrtou32(buf, 10, &v) || v > SPI_MODE_X_MASK)
		return -EINVAL;

	guard(mutex)(&f->lock);
	previous = f->spi->mode;
	f->spi->mode = (previous & ~SPI_MODE_X_MASK) | v;
	ret = spi_setup(f->spi);
	if (ret)
		f->spi->mode = previous;

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(spi_mode);

static ssize_t speed_hz_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct goodix_fp *f = dev_get_drvdata(dev);

	guard(mutex)(&f->lock);
	return sysfs_emit(buf, "%u\n", f->spi->max_speed_hz);
}

static ssize_t speed_hz_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct goodix_fp *f = dev_get_drvdata(dev);
	u32 previous, v;
	int ret;

	if (kstrtou32(buf, 10, &v) || !v)
		return -EINVAL;

	guard(mutex)(&f->lock);
	previous = f->spi->max_speed_hz;
	f->spi->max_speed_hz = v;
	ret = spi_setup(f->spi);
	if (ret)
		f->spi->max_speed_hz = previous;

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(speed_hz);

static struct attribute *goodix_fp_attrs[] = {
	&dev_attr_finger.attr,
	&dev_attr_powered.attr,
	&dev_attr_reset_level.attr,
	&dev_attr_vdd_microvolts.attr,
	&dev_attr_spi_mode.attr,
	&dev_attr_speed_hz.attr,
	NULL,
};

ATTRIBUTE_GROUPS(goodix_fp);

/* ------------------------------------------------------------------------- */
/* probe / remove                                                            */
/* ------------------------------------------------------------------------- */

static int goodix_fp_probe(struct spi_device *spi)
{
	struct goodix_fp *f;
	int ret;

	f = kzalloc_obj(*f);
	if (!f)
		return -ENOMEM;

	kref_init(&f->refs);
	ret = devm_add_action_or_reset(&spi->dev, goodix_fp_put, f);
	if (ret)
		return ret;

	f->dev = &spi->dev;
	f->spi = spi;
	spi_set_drvdata(spi, f);

	mutex_init(&f->lock);
	init_waitqueue_head(&f->finger_wq);
	atomic_set(&f->finger, 0);
	atomic_set(&f->irq_seq, 0);

	spi->bits_per_word = 8;
	if (!spi->max_speed_hz)
		spi->max_speed_hz = 1000000;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(f->dev, ret, "spi_setup failed\n");

	f->vdd = devm_regulator_get(f->dev, "vdd");
	if (IS_ERR(f->vdd))
		return dev_err_probe(f->dev, PTR_ERR(f->vdd), "no vdd\n");

	f->reset = devm_gpiod_get(f->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(f->reset))
		return dev_err_probe(f->dev, PTR_ERR(f->reset), "reset gpio\n");

	f->irq = devm_gpiod_get_optional(f->dev, "irq", GPIOD_IN);
	if (IS_ERR(f->irq))
		return dev_err_probe(f->dev, PTR_ERR(f->irq), "irq gpio\n");

	ret = goodix_fp_request_irq(f);
	if (ret)
		return dev_err_probe(f->dev, ret, "finger IRQ unavailable\n");

	ret = goodix_fp_power_on(f);
	if (ret)
		return dev_err_probe(f->dev, ret, "power on failed\n");

	f->misc.name = GOODIX_FP_DRV_NAME;
	f->misc.minor = MISC_DYNAMIC_MINOR;
	f->misc.fops = &goodix_fp_fops;
	f->misc.parent = f->dev;
	ret = misc_register(&f->misc);
	if (ret) {
		goodix_fp_power_off(f);
		return dev_err_probe(f->dev, ret, "misc_register failed\n");
	}

	dev_info(f->dev, "Goodix gf_spi fingerprint sensor ready\n");
	return 0;
}

static void goodix_fp_remove(struct spi_device *spi)
{
	struct goodix_fp *f = spi_get_drvdata(spi);

	misc_deregister(&f->misc);
	guard(mutex)(&f->lock);
	WRITE_ONCE(f->disconnected, true);
	wake_up_interruptible_all(&f->finger_wq);
	if (goodix_fp_power_off(f))
		dev_err(f->dev, "failed to disable vdd\n");
}

static const struct spi_device_id goodix_fp_id[] = {
	{ "gf-spi", 0 },
	{},
};
MODULE_DEVICE_TABLE(spi, goodix_fp_id);

static const struct of_device_id goodix_fp_of_match[] = {
	{ .compatible = "goodix,gf-spi" },
	{},
};
MODULE_DEVICE_TABLE(of, goodix_fp_of_match);

static struct spi_driver goodix_fp_driver = {
	.driver = {
		.name = GOODIX_FP_DRV_NAME,
		.of_match_table = goodix_fp_of_match,
		.dev_groups = goodix_fp_groups,
	},
	.id_table = goodix_fp_id,
	.probe = goodix_fp_probe,
	.remove = goodix_fp_remove,
};
module_spi_driver(goodix_fp_driver);

MODULE_DESCRIPTION("Goodix gf_spi fingerprint sensor SPI driver");
MODULE_AUTHOR("rubens bring-up");
MODULE_LICENSE("GPL");
