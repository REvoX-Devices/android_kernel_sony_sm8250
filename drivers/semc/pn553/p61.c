/*
 * Copyright (C) 2012-2014 NXP Semiconductors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * SPI interface to the eSE behind the PN553/PN557 NFC controller (/dev/p73).
 *
 * Based on p61.c from NXPNFCProject/NXPESE_SPIDriver (pn6xT), changed to behave
 * like p73.ko of the stock SO-51A firmware, which the stock secure element HAL
 * expects: read() and write() are raw SPI transfers (framing is done in
 * userspace), there are no GPIOs here (power and chip select are handled by the
 * SPI controller driver) and power requests are forwarded to the NFC driver.
 */

#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>

#include "pn553.h"

long pn544_dev_ioctl(struct file *filp, unsigned int cmd, unsigned long arg);

#define P61_MAGIC 0xEA
#define P61_SET_PWR		_IOW(P61_MAGIC, 0x01, long)
#define P61_SET_DBG		_IOW(P61_MAGIC, 0x02, long)
#define P61_SET_POLL		_IOW(P61_MAGIC, 0x03, long)
#define P61_SET_SPM_PWR		_IOW(P61_MAGIC, 0x04, long)
#define P61_GET_SPM_STATUS	_IOR(P61_MAGIC, 0x05, long)
#define P61_SET_THROUGHPUT	_IOW(P61_MAGIC, 0x06, long)
#define P61_GET_ESE_ACCESS	_IOW(P61_MAGIC, 0x07, long)
#define P61_SET_POWER_SCHEME	_IOW(P61_MAGIC, 0x08, long)
#define P61_SET_DWNLD_STATUS	_IOW(P61_MAGIC, 0x09, long)
#define P61_INHIBIT_PWR_CNTRL	_IOW(P61_MAGIC, 0x0A, long)

#define P61_SPI_CLOCK		8000000
#define P61_BUFFER_SIZE		258

struct p61_dev {
	struct mutex read_mutex;
	struct mutex write_mutex;
	struct spi_device *spi;
	struct miscdevice misc;
	u8 *rx_buf;
	u8 *tx_buf;
};

static int p61_dev_open(struct inode *inode, struct file *filp)
{
	filp->private_data = container_of(filp->private_data,
					  struct p61_dev, misc);
	return 0;
}

static long p61_dev_ioctl(struct file *filp, unsigned int cmd,
			  unsigned long arg)
{
	/* The NFC driver owns the eSE power state; it takes the same values */
	switch (cmd) {
	case P61_SET_PWR:
	case P61_SET_DBG:
	case P61_SET_POLL:
	case P61_SET_THROUGHPUT:
		return 0;
	case P61_SET_SPM_PWR:
		return pn544_dev_ioctl(filp, P61_SET_SPI_PWR, arg);
	case P61_GET_SPM_STATUS:
		return pn544_dev_ioctl(filp, P61_GET_PWR_STATUS, arg);
	case P61_GET_ESE_ACCESS:
		return pn544_dev_ioctl(filp, P544_GET_ESE_ACCESS, arg);
	case P61_SET_POWER_SCHEME:
		return pn544_dev_ioctl(filp, P544_SET_POWER_SCHEME, arg);
	case P61_SET_DWNLD_STATUS:
		return pn544_dev_ioctl(filp, PN544_SET_DWNLD_STATUS, arg);
	case P61_INHIBIT_PWR_CNTRL:
		return pn544_dev_ioctl(filp, P544_SECURE_TIMER_SESSION, arg);
	default:
		return -EINVAL;
	}
}

static ssize_t p61_dev_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *offset)
{
	struct p61_dev *p61 = filp->private_data;
	ssize_t ret;

	if (count > P61_BUFFER_SIZE)
		count = P61_BUFFER_SIZE;

	mutex_lock(&p61->write_mutex);
	if (copy_from_user(p61->tx_buf, buf, count))
		ret = -EFAULT;
	else if (spi_write(p61->spi, p61->tx_buf, count) < 0)
		ret = -EIO;
	else
		ret = count;
	mutex_unlock(&p61->write_mutex);

	return ret;
}

static ssize_t p61_dev_read(struct file *filp, char __user *buf, size_t count,
			    loff_t *offset)
{
	struct p61_dev *p61 = filp->private_data;
	ssize_t ret;

	if (count > P61_BUFFER_SIZE)
		count = P61_BUFFER_SIZE;

	mutex_lock(&p61->read_mutex);
	if (spi_read(p61->spi, p61->rx_buf, count) < 0)
		ret = -EIO;
	else if (copy_to_user(buf, p61->rx_buf, count))
		ret = -EFAULT;
	else
		ret = count;
	mutex_unlock(&p61->read_mutex);

	return ret;
}

static const struct file_operations p61_dev_fops = {
	.owner = THIS_MODULE,
	.open = p61_dev_open,
	.read = p61_dev_read,
	.write = p61_dev_write,
	.unlocked_ioctl = p61_dev_ioctl,
};

static int p61_probe(struct spi_device *spi)
{
	struct p61_dev *p61;
	int ret;

	spi->bits_per_word = 8;
	spi->max_speed_hz = P61_SPI_CLOCK;
	ret = spi_setup(spi);
	if (ret < 0)
		return ret;

	p61 = devm_kzalloc(&spi->dev, sizeof(*p61), GFP_KERNEL);
	if (!p61)
		return -ENOMEM;
	p61->rx_buf = devm_kzalloc(&spi->dev, P61_BUFFER_SIZE,
				   GFP_KERNEL | GFP_DMA);
	p61->tx_buf = devm_kzalloc(&spi->dev, P61_BUFFER_SIZE,
				   GFP_KERNEL | GFP_DMA);
	if (!p61->rx_buf || !p61->tx_buf)
		return -ENOMEM;

	mutex_init(&p61->read_mutex);
	mutex_init(&p61->write_mutex);
	p61->spi = spi;
	p61->misc.minor = MISC_DYNAMIC_MINOR;
	p61->misc.name = "p73";
	p61->misc.fops = &p61_dev_fops;
	p61->misc.parent = &spi->dev;
	spi_set_drvdata(spi, p61);

	return misc_register(&p61->misc);
}

static int p61_remove(struct spi_device *spi)
{
	struct p61_dev *p61 = spi_get_drvdata(spi);

	misc_deregister(&p61->misc);
	return 0;
}

static const struct of_device_id p61_dt_match[] = {
	{ .compatible = "nxp,p61" },
	{ }
};

static struct spi_driver p61_driver = {
	.driver = {
		.name = "p61",
		.of_match_table = p61_dt_match,
	},
	.probe = p61_probe,
	.remove = p61_remove,
};
module_spi_driver(p61_driver);

MODULE_AUTHOR("BHUPENDRA PAWAR");
MODULE_DESCRIPTION("NXP P61 SPI driver");
MODULE_LICENSE("GPL");
