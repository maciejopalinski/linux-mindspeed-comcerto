// SPDX-License-Identifier: GPL-2.0
/*
 * Silicon Labs Si3226x dual-channel ProSLIC (telephone line interface)
 *
 * Only the control interface for now: take the chip out of reset, check that
 * both channels answer and report the chip ID. The line drivers stay off.
 *
 * Register access is a control byte, the register number and the data byte,
 * with chip select released after every byte. The chip's RAM (coefficients,
 * line settings) is reached through registers 4-10, but only completes an
 * access while PCLK and FSYNC are running.
 */

#include <linux/bitrev.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/spi/spi.h>

#define SI3226X_CHANNELS	2

/* Control byte; the channel number goes in bits 4-0, bit-reversed */
#define SI3226X_CTRL_REG	BIT(5)
#define SI3226X_CTRL_READ	BIT(6)

#define SI3226X_ID		0
#define SI3226X_ID_REV		GENMASK(2, 0)
#define SI3226X_MSTRSTAT	3
#define SI3226X_MSTRSTAT_OK	0x1f	/* clocks present, PLL locked */
#define SI3226X_SCRATCH		14	/* used by the vendor API for this check */

struct si3226x {
	struct spi_device *spi;
	struct gpio_desc *reset;
	u8 buf[3] ____cacheline_aligned;
};

static int si3226x_xfer(struct si3226x *slic, u8 ctrl, unsigned int chan,
			u8 reg, u8 *val)
{
	struct spi_transfer xfer[3] = {};
	int i, ret;

	slic->buf[0] = SI3226X_CTRL_REG | ctrl | (bitrev8(chan) >> 3);
	slic->buf[1] = reg;
	slic->buf[2] = *val;

	for (i = 0; i < ARRAY_SIZE(xfer); i++) {
		xfer[i].len = 1;
		xfer[i].tx_buf = &slic->buf[i];
		xfer[i].cs_change = i < ARRAY_SIZE(xfer) - 1;
	}
	if (ctrl & SI3226X_CTRL_READ) {
		xfer[2].tx_buf = NULL;
		xfer[2].rx_buf = &slic->buf[2];
	}

	ret = spi_sync_transfer(slic->spi, xfer, ARRAY_SIZE(xfer));
	if (!ret)
		*val = slic->buf[2];
	return ret;
}

static int si3226x_read(struct si3226x *slic, unsigned int chan, u8 reg, u8 *val)
{
	*val = 0;
	return si3226x_xfer(slic, SI3226X_CTRL_READ, chan, reg, val);
}

static int si3226x_write(struct si3226x *slic, unsigned int chan, u8 reg, u8 val)
{
	return si3226x_xfer(slic, 0, chan, reg, &val);
}

static int si3226x_check_channel(struct si3226x *slic, unsigned int chan)
{
	static const u8 patterns[] = { 0x5a, 0xa5, 0x00 };
	struct device *dev = &slic->spi->dev;
	u8 id, status, val;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(patterns); i++) {
		ret = si3226x_write(slic, chan, SI3226X_SCRATCH, patterns[i]);
		if (!ret)
			ret = si3226x_read(slic, chan, SI3226X_SCRATCH, &val);
		if (ret)
			return ret;
		if (val != patterns[i])
			return dev_err_probe(dev, -ENODEV,
					     "channel %u: wrote %#04x, read %#04x\n",
					     chan, patterns[i], val);
	}

	ret = si3226x_read(slic, chan, SI3226X_ID, &id);
	if (!ret)
		ret = si3226x_read(slic, chan, SI3226X_MSTRSTAT, &status);
	if (ret)
		return ret;

	dev_info(dev, "channel %u: ID %#04x (revision %lu), PCM clock %s\n",
		 chan, id, id & SI3226X_ID_REV,
		 status == SI3226X_MSTRSTAT_OK ? "running" : "missing");
	return 0;
}

static int si3226x_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct si3226x *slic;
	unsigned int chan;
	int ret;

	slic = devm_kzalloc(dev, sizeof(*slic), GFP_KERNEL);
	if (!slic)
		return -ENOMEM;
	slic->spi = spi;
	spi_set_drvdata(spi, slic);

	slic->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(slic->reset))
		return dev_err_probe(dev, PTR_ERR(slic->reset),
				     "cannot get reset GPIO\n");
	fsleep(1000);
	gpiod_set_value_cansleep(slic->reset, 0);
	msleep(250);

	for (chan = 0; chan < SI3226X_CHANNELS; chan++) {
		ret = si3226x_check_channel(slic, chan);
		if (ret) {
			gpiod_set_value_cansleep(slic->reset, 1);
			return ret;
		}
	}

	return 0;
}

static void si3226x_remove(struct spi_device *spi)
{
	struct si3226x *slic = spi_get_drvdata(spi);

	gpiod_set_value_cansleep(slic->reset, 1);
}

static const struct of_device_id si3226x_of_match[] = {
	{ .compatible = "silabs,si3226x" },
	{ }
};
MODULE_DEVICE_TABLE(of, si3226x_of_match);

static const struct spi_device_id si3226x_id[] = {
	{ "si3226x" },
	{ }
};
MODULE_DEVICE_TABLE(spi, si3226x_id);

static struct spi_driver si3226x_driver = {
	.probe		= si3226x_probe,
	.remove		= si3226x_remove,
	.id_table	= si3226x_id,
	.driver		= {
		.name		= "si3226x",
		.of_match_table	= si3226x_of_match,
		.probe_type	= PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_spi_driver(si3226x_driver);

MODULE_DESCRIPTION("Silicon Labs Si3226x ProSLIC control interface");
MODULE_LICENSE("GPL");
