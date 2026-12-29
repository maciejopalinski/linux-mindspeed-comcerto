// SPDX-License-Identifier: GPL-2.0
/*
 * Silicon Labs Si3226x dual-channel ProSLIC (telephone line interface)
 *
 * Take the chip out of reset, check that both channels answer, then load the
 * chip patch and the board's line settings from a firmware file. The converter
 * that makes the line voltage is never started, so the lines stay unpowered.
 *
 * Register access is a control byte, the register number and the data byte,
 * with chip select released after every byte. The chip's RAM (coefficients,
 * line settings) is reached through registers 4-10, but only completes an
 * access while PCLK and FSYNC are running.
 */

#include <linux/bitrev.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/iopoll.h>
#include <linux/math.h>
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
#define SI3226X_RAMSTAT		4
#define SI3226X_RAMSTAT_BUSY	BIT(0)
#define SI3226X_RAM_ADDR_HI	5	/* address bits 10-8 in bits 7-5 */
#define SI3226X_RAM_DATA	6	/* 4 registers, value shifted left by 3 */
#define SI3226X_RAM_ADDR_LO	10	/* writing it starts the access */

/* Locations the vendor API uses to check the control interface */
#define SI3226X_SCRATCH		14
#define SI3226X_RAM_SCRATCH	449
#define SI3226X_RAM_MASK	GENMASK(28, 0)

#define SI3226X_PCLK_HZ		2048000

#define SI3226X_PCMMODE		11	/* first of the PCM registers, 11-15 */
#define SI3226X_CALR0		26	/* calibration, 26-29 */
#define SI3226X_LINEFEED	30	/* line state, 0 is open */
#define SI3226X_JMPEN		81	/* patch enable */
#define SI3226X_JMP_LO		82	/* patch entry points, 8 x 16 bits */
#define SI3226X_USERMODE	126	/* bit 0: protected locations unlocked */

#define SI3226X_RAM_VBAT	3	/* measured line voltage */
#define SI3226X_VBAT_PER_MV	1074
#define SI3226X_VBAT_OFF_MV	10000	/* uncalibrated, so allow some offset */
#define SI3226X_RAM_PATCHID	448
#define SI3226X_RAM_PATCH_ADDR	1358	/* patch word number << 19 */
#define SI3226X_RAM_PATCH_DATA	1359	/* patch word << 9, then next word */
#define SI3226X_RAM_JMP_HI	1597	/* patch entry points, 8 x 13 bits */
/* The stock firmware starts the converter through these */
#define SI3226X_RAM_PD_DCDC	1538	/* converter power-down */
#define SI3226X_RAM_DCDC_1	1548
#define SI3226X_RAM_DCDC_2	1551
#define SI3226X_RAM_DCDC_3	1555

#define SI3226X_REV_C		3
#define SI3226X_FIRMWARE	"silabs/si3226x-revc.bin"
#define SI3226X_FW_MAGIC	"SI3226X1"
#define SI3226X_FW_JUMPS	16
#define SI3226X_PATCH_WORDS	1024

/*
 * The header is followed by the patch words (__le32), the entry points
 * (__le16, the first 8 go to registers and the rest to RAM), then the RAM
 * values that belong to the patch and the line settings (si3226x_fw_value).
 */
struct si3226x_fw_header {
	char magic[8];
	__le32 patch_id;
	__le16 words;
	__le16 patch_values;
	__le16 settings;
	u8 revision;
	u8 reserved;
	__le32 crc;		/* of everything after the header */
} __packed;

struct si3226x_fw_value {
	__le16 addr;
	u8 chan;
	u8 ram;			/* 0: register, 1: RAM */
	__le32 val;
} __packed;

struct si3226x_fw {
	const struct si3226x_fw_header *hdr;
	const __le32 *words;
	const __le16 *jumps;
	const struct si3226x_fw_value *patch_values;
	const struct si3226x_fw_value *settings;
};

struct si3226x {
	struct spi_device *spi;
	struct gpio_desc *reset;
	struct clk *pclk;
	u8 revision;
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

static int si3226x_ram_wait(struct si3226x *slic, unsigned int chan)
{
	int ret, err;
	u8 status;

	ret = read_poll_timeout(si3226x_read, err,
				err || !(status & SI3226X_RAMSTAT_BUSY),
				10, 20000, false, slic, chan, SI3226X_RAMSTAT,
				&status);
	return err ?: ret;
}

static int si3226x_ram_start(struct si3226x *slic, unsigned int chan, u16 addr)
{
	int ret;

	ret = si3226x_write(slic, chan, SI3226X_RAM_ADDR_HI, (addr >> 3) & 0xe0);
	if (!ret)
		ret = si3226x_write(slic, chan, SI3226X_RAM_ADDR_LO, addr & 0xff);
	if (!ret)
		ret = si3226x_ram_wait(slic, chan);
	return ret;
}

static int si3226x_ram_read(struct si3226x *slic, unsigned int chan, u16 addr,
			    u32 *val)
{
	u32 raw = 0;
	int i, ret;
	u8 byte;

	ret = si3226x_ram_wait(slic, chan);
	if (!ret)
		ret = si3226x_ram_start(slic, chan, addr);
	for (i = 0; !ret && i < 4; i++) {
		ret = si3226x_read(slic, chan, SI3226X_RAM_DATA + i, &byte);
		raw |= (u32)byte << (8 * i);
	}
	*val = raw >> 3;
	return ret;
}

static int si3226x_ram_write(struct si3226x *slic, unsigned int chan, u16 addr,
			     u32 val)
{
	int i, ret;

	ret = si3226x_ram_wait(slic, chan);
	for (i = 0; !ret && i < 4; i++)
		ret = si3226x_write(slic, chan, SI3226X_RAM_DATA + i,
				    (val << 3) >> (8 * i));
	if (!ret)
		ret = si3226x_ram_start(slic, chan, addr);
	return ret;
}

static int si3226x_check_ram(struct si3226x *slic, unsigned int chan)
{
	static const u32 patterns[] = { 0x12345678, 0x0dcba987 };
	struct device *dev = &slic->spi->dev;
	u32 val, other;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(patterns); i++) {
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_SCRATCH,
					patterns[i]);
		/* Read elsewhere first, the data registers still hold ours. */
		if (!ret)
			ret = si3226x_ram_read(slic, chan,
					       SI3226X_RAM_SCRATCH - 1, &other);
		if (!ret)
			ret = si3226x_ram_read(slic, chan, SI3226X_RAM_SCRATCH,
					       &val);
		if (ret)
			return dev_err_probe(dev, ret,
					     "channel %u: RAM access failed\n",
					     chan);
		if (val != (patterns[i] & SI3226X_RAM_MASK))
			return dev_err_probe(dev, -EIO,
					     "channel %u: RAM: wrote %#010x, read %#010x\n",
					     chan, patterns[i], val);
		dev_dbg(dev, "channel %u: RAM %#010x, neighbour %#010x\n",
			chan, val, other);
	}

	return 0;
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

	slic->revision = id & SI3226X_ID_REV;
	dev_info(dev, "channel %u: ID %#04x (revision %lu), PCM clock %s\n",
		 chan, id, id & SI3226X_ID_REV,
		 status == SI3226X_MSTRSTAT_OK ? "running" : "missing");

	return slic->pclk ? si3226x_check_ram(slic, chan) : 0;
}

/* Writing 2, 8, 0xe, 0 toggles access to the protected locations. */
static int si3226x_unlock(struct si3226x *slic, unsigned int chan, bool unlock)
{
	static const u8 toggle[] = { 0x02, 0x08, 0x0e, 0x00 };
	int i, ret;
	u8 val;

	ret = si3226x_read(slic, chan, SI3226X_USERMODE, &val);
	if (ret || (val & 1) == unlock)
		return ret;

	for (i = 0; !ret && i < ARRAY_SIZE(toggle); i++)
		ret = si3226x_write(slic, chan, SI3226X_USERMODE, toggle[i]);
	if (!ret)
		ret = si3226x_read(slic, chan, SI3226X_USERMODE, &val);
	if (!ret && (val & 1) != unlock)
		ret = -EIO;
	return ret;
}

static int si3226x_load_patch(struct si3226x *slic, unsigned int chan,
			      const struct si3226x_fw *fw)
{
	unsigned int words = le16_to_cpu(fw->hdr->words);
	struct device *dev = &slic->spi->dev;
	int i, ret;
	u8 lo, hi;
	u32 val;

	/* Disable the old patch and clear its entry points. */
	ret = si3226x_write(slic, chan, SI3226X_JMPEN, 0);
	for (i = 0; !ret && i < SI3226X_FW_JUMPS; i++)
		ret = si3226x_write(slic, chan, SI3226X_JMP_LO + i, 0);
	for (i = 0; !ret && i < SI3226X_FW_JUMPS / 2; i++)
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_JMP_HI + i, 0);

	if (!ret)
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_PATCH_ADDR, 0);
	for (i = 0; !ret && i < words; i++)
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_PATCH_DATA,
					le32_to_cpu(fw->words[i]) << 9);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	for (i = 0; !ret && i < SI3226X_FW_JUMPS / 2; i++) {
		u16 entry = le16_to_cpu(fw->jumps[i]);

		ret = si3226x_write(slic, chan, SI3226X_JMP_LO + 2 * i, entry);
		if (!ret)
			ret = si3226x_write(slic, chan,
					    SI3226X_JMP_LO + 2 * i + 1,
					    entry >> 8);
	}
	for (i = 0; !ret && i < SI3226X_FW_JUMPS / 2; i++)
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_JMP_HI + i,
					le16_to_cpu(fw->jumps[i + 8]) & 0x1fff);
	if (!ret)
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_PATCHID,
					le32_to_cpu(fw->hdr->patch_id));
	for (i = 0; !ret && i < le16_to_cpu(fw->hdr->patch_values); i++)
		ret = si3226x_ram_write(slic, chan,
					le16_to_cpu(fw->patch_values[i].addr),
					le32_to_cpu(fw->patch_values[i].val));

	/* Check it all before the chip starts running it. */
	if (!ret)
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_PATCH_ADDR, 0);
	for (i = 0; !ret && i < words; i++) {
		ret = si3226x_ram_read(slic, chan, SI3226X_RAM_PATCH_DATA, &val);
		if (!ret && val != (le32_to_cpu(fw->words[i]) << 9 &
				    SI3226X_RAM_MASK)) {
			dev_err(dev, "channel %u: patch word %d: wrote %#010x, read %#010x\n",
				chan, i, le32_to_cpu(fw->words[i]) << 9, val);
			return -EIO;
		}
	}
	for (i = 0; !ret && i < SI3226X_FW_JUMPS / 2; i++) {
		ret = si3226x_read(slic, chan, SI3226X_JMP_LO + 2 * i, &lo);
		if (!ret)
			ret = si3226x_read(slic, chan,
					   SI3226X_JMP_LO + 2 * i + 1, &hi);
		if (!ret && (hi << 8 | lo) != le16_to_cpu(fw->jumps[i])) {
			dev_err(dev, "channel %u: patch entry %d: read %#04x%02x\n",
				chan, i, hi, lo);
			return -EIO;
		}
	}
	if (!ret)
		ret = si3226x_ram_read(slic, chan, SI3226X_RAM_PATCHID, &val);
	if (!ret && val != le32_to_cpu(fw->hdr->patch_id))
		ret = -EIO;
	if (!ret)
		ret = si3226x_write(slic, chan, SI3226X_JMPEN, 1);
	return ret;
}

/* Some locations do not read back as written, the chip changes them itself. */
static u32 si3226x_readback_mask(const struct si3226x_fw_value *set)
{
	u16 addr = le16_to_cpu(set->addr);

	if (!set->ram)
		return addr == 68 ? 0x7f : 0xff;

	switch (addr) {
	case 1007:
	case 1546:
		return 0;
	case 1541:
	case 1592:
		return SI3226X_RAM_MASK & ~BIT(22);
	default:
		return SI3226X_RAM_MASK;
	}
}

static int si3226x_load_settings(struct si3226x *slic, unsigned int chan,
				 const struct si3226x_fw *fw)
{
	unsigned int count = le16_to_cpu(fw->hdr->settings);
	struct device *dev = &slic->spi->dev;
	const struct si3226x_fw_value *set;
	unsigned int i, bad = 0;
	int ret = 0;
	u32 val;
	u8 byte;

	for (i = 0, set = fw->settings; !ret && i < count; i++, set++) {
		if (set->chan != chan)
			continue;
		if (set->ram)
			ret = si3226x_ram_write(slic, chan,
						le16_to_cpu(set->addr),
						le32_to_cpu(set->val));
		else
			ret = si3226x_write(slic, chan, le16_to_cpu(set->addr),
					    le32_to_cpu(set->val));
	}

	for (i = 0, set = fw->settings; !ret && i < count; i++, set++) {
		if (set->chan != chan)
			continue;
		if (set->ram) {
			ret = si3226x_ram_read(slic, chan,
					       le16_to_cpu(set->addr), &val);
		} else {
			ret = si3226x_read(slic, chan, le16_to_cpu(set->addr),
					   &byte);
			val = byte;
		}
		if (!ret && (val ^ le32_to_cpu(set->val)) &
			    si3226x_readback_mask(set)) {
			dev_warn(dev, "channel %u: %s %u: wrote %#x, read %#x\n",
				 chan, set->ram ? "RAM" : "register",
				 le16_to_cpu(set->addr), le32_to_cpu(set->val),
				 val);
			bad++;
		}
	}

	return ret ?: bad ? -EIO : 0;
}

/* The file must not be able to power the lines. */
static bool si3226x_value_ok(const struct si3226x_fw_value *set)
{
	u16 addr = le16_to_cpu(set->addr);

	if (set->chan >= SI3226X_CHANNELS || set->ram > 1)
		return false;

	if (!set->ram)
		return addr >= SI3226X_PCMMODE && addr < SI3226X_USERMODE &&
		       (addr < SI3226X_CALR0 || addr > SI3226X_LINEFEED) &&
		       (addr < SI3226X_JMPEN ||
			addr >= SI3226X_JMP_LO + SI3226X_FW_JUMPS) &&
		       le32_to_cpu(set->val) <= 0xff;

	switch (addr) {
	case SI3226X_RAM_PATCH_ADDR:
	case SI3226X_RAM_PATCH_DATA:
	case SI3226X_RAM_PD_DCDC:
	case SI3226X_RAM_DCDC_1:
	case SI3226X_RAM_DCDC_2:
	case SI3226X_RAM_DCDC_3:
		return false;
	}
	return addr < 2048 && le32_to_cpu(set->val) <= SI3226X_RAM_MASK;
}

static int si3226x_parse_fw(const struct firmware *file, struct si3226x_fw *fw)
{
	const struct si3226x_fw_header *hdr = (const void *)file->data;
	unsigned int words, patch_values, settings, i;

	if (file->size < sizeof(*hdr) ||
	    memcmp(hdr->magic, SI3226X_FW_MAGIC, sizeof(hdr->magic)) ||
	    hdr->revision != SI3226X_REV_C)
		return -EINVAL;

	words = le16_to_cpu(hdr->words);
	patch_values = le16_to_cpu(hdr->patch_values);
	settings = le16_to_cpu(hdr->settings);
	if (words > SI3226X_PATCH_WORDS ||
	    file->size != sizeof(*hdr) + words * sizeof(*fw->words) +
			  SI3226X_FW_JUMPS * sizeof(*fw->jumps) +
			  (patch_values + settings) * sizeof(*fw->settings) ||
	    (crc32_le(~0, file->data + sizeof(*hdr),
		      file->size - sizeof(*hdr)) ^ ~0) != le32_to_cpu(hdr->crc))
		return -EINVAL;

	fw->hdr = hdr;
	fw->words = (const void *)(hdr + 1);
	fw->jumps = (const void *)(fw->words + words);
	fw->patch_values = (const void *)(fw->jumps + SI3226X_FW_JUMPS);
	fw->settings = fw->patch_values + patch_values;

	for (i = 0; i < patch_values + settings; i++)
		if (!si3226x_value_ok(&fw->patch_values[i]))
			return -EINVAL;

	return 0;
}

static int si3226x_check_unpowered(struct si3226x *slic, unsigned int chan,
				   u32 pd_dcdc, u32 patch_id)
{
	struct device *dev = &slic->spi->dev;
	u8 linefeed;
	int ret, mv;
	u32 val, raw;

	ret = si3226x_read(slic, chan, SI3226X_LINEFEED, &linefeed);
	if (!ret)
		ret = si3226x_ram_read(slic, chan, SI3226X_RAM_PD_DCDC, &val);
	if (!ret)
		ret = si3226x_ram_read(slic, chan, SI3226X_RAM_VBAT, &raw);
	if (ret)
		return ret;

	mv = sign_extend32(raw, 28) / SI3226X_VBAT_PER_MV;
	if (linefeed || val != pd_dcdc || abs(mv) > SI3226X_VBAT_OFF_MV) {
		dev_err(dev, "channel %u: line is not off (state %#04x, converter %#x, %d mV)\n",
			chan, linefeed, val, mv);
		return -EIO;
	}

	dev_info(dev, "channel %u: patch %#010x and settings loaded, line off (%d mV)\n",
		 chan, patch_id, mv);
	return 0;
}

static int si3226x_setup(struct si3226x *slic)
{
	struct device *dev = &slic->spi->dev;
	const struct firmware *file;
	struct si3226x_fw fw;
	unsigned int chan;
	u32 pd_dcdc;
	int ret, err;

	if (!slic->pclk || slic->revision != SI3226X_REV_C)
		return 0;

	ret = firmware_request_nowarn(&file, SI3226X_FIRMWARE, dev);
	if (ret == -ENOENT) {
		dev_info(dev, "no %s, lines not set up\n", SI3226X_FIRMWARE);
		return 0;
	}
	if (ret)
		return ret;

	ret = si3226x_parse_fw(file, &fw);
	if (ret)
		dev_err(dev, "%s is not valid\n", SI3226X_FIRMWARE);

	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++) {
		ret = si3226x_unlock(slic, chan, true);
		if (!ret)
			ret = si3226x_ram_read(slic, chan, SI3226X_RAM_PD_DCDC,
					       &pd_dcdc);
		if (!ret)
			ret = si3226x_load_patch(slic, chan, &fw);
		if (!ret)
			ret = si3226x_load_settings(slic, chan, &fw);
		if (!ret)
			ret = si3226x_check_unpowered(slic, chan, pd_dcdc,
						      le32_to_cpu(fw.hdr->patch_id));
		err = si3226x_unlock(slic, chan, false);
		ret = ret ?: err;
		if (ret)
			dev_err(dev, "channel %u: setup failed: %d\n", chan, ret);
	}

	release_firmware(file);
	return ret;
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

	slic->pclk = devm_clk_get_optional_enabled_with_rate(dev, "pclk",
							     SI3226X_PCLK_HZ);
	if (IS_ERR(slic->pclk))
		return dev_err_probe(dev, PTR_ERR(slic->pclk),
				     "cannot start PCM clock\n");

	fsleep(1000);
	gpiod_set_value_cansleep(slic->reset, 0);
	msleep(250);

	for (chan = 0; chan < SI3226X_CHANNELS; chan++) {
		ret = si3226x_check_channel(slic, chan);
		if (ret)
			goto err_reset;
	}

	ret = si3226x_setup(slic);
	if (ret)
		goto err_reset;

	return 0;

err_reset:
	gpiod_set_value_cansleep(slic->reset, 1);
	return ret;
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
MODULE_FIRMWARE(SI3226X_FIRMWARE);
MODULE_LICENSE("GPL");
