// SPDX-License-Identifier: GPL-2.0
/*
 * Silicon Labs Si3226x dual-channel ProSLIC (telephone line interface)
 *
 * Take the chip out of reset, check that both channels answer, then load the
 * chip patch and the board's line settings from a firmware file. The lines stay
 * unpowered until line_power is written: that starts the supplies of both lines
 * through channel 1 (about 60 V each), calibrates and activates the lines.
 *
 * Register access is a control byte, the register number and the data byte,
 * with chip select released after every byte. The chip's RAM (coefficients,
 * line settings) is reached through registers 4-10, but only completes an
 * access while PCLK and FSYNC are running.
 */

#include <linux/bitfield.h>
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
#include <linux/mutex.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#define SI3226X_CHANNELS	2

/* Control byte; the channel number goes in bits 4-0, bit-reversed */
#define SI3226X_CTRL_REG	BIT(5)
#define SI3226X_CTRL_READ	BIT(6)
#define SI3226X_CTRL_ALL	BIT(7)	/* write to all channels */

#define SI3226X_ID		0
#define SI3226X_ID_REV		GENMASK(2, 0)
#define SI3226X_RESET		1
#define SI3226X_RESET_ALL	0x03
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
#define SI3226X_PCMMODE_ENABLE	BIT(4)
#define SI3226X_CALR0		26	/* calibration, 26-29 */
#define SI3226X_CALR3_START	BIT(7)	/* clears when done */
#define SI3226X_LINEFEED	30	/* requested state in 2-0, actual in 6-4 */
#define SI3226X_LINEFEED_OPEN	0
#define SI3226X_LINEFEED_ACTIVE	1
#define SI3226X_LINEFEED_ONHOOK_TX 2	/* audio also while on-hook */
#define SI3226X_LINEFEED_RINGING 4
#define SI3226X_LINEFEED_ACTUAL	GENMASK(6, 4)
#define SI3226X_LCRRTP		34
#define SI3226X_LCRRTP_OFFHOOK	BIT(1)
#define SI3226X_LOOPBACK	43
#define SI3226X_LOOPBACK_A	BIT(0)	/* the two modes the stock driver has */
#define SI3226X_LOOPBACK_B	BIT(4)
#define SI3226X_ENHANCE		47
#define SI3226X_JMPEN		81	/* patch enable */
#define SI3226X_JMP_LO		82	/* patch entry points, 8 x 16 bits */
#define SI3226X_USERMODE	126	/* bit 0: protected locations unlocked */

#define SI3226X_RAM_VBAT	3	/* measured line voltage */
#define SI3226X_RAM_VTR		11	/* measured between the two wires */
#define SI3226X_VBAT_PER_MV	1074
#define SI3226X_VBAT_SHORT_MV	30000	/* less than this after 500 ms: short */
#define SI3226X_VBAT_MIN_MV	54000
#define SI3226X_VBAT_MAX_MV	66000
/* While ringing the supply follows the wave, 23 to 81 V with these settings. */
#define SI3226X_VBAT_RING_MAX_MV 95000
#define SI3226X_VBAT_RING_MIN_MV 15000
#define SI3226X_VBAT_RING_LOW_MS 80	/* below SHORT_MV for two waves */
#define SI3226X_VBAT_OFF_MV	10000	/* uncalibrated, so allow some offset */
#define SI3226X_RAM_PATCHID	448
#define SI3226X_RAM_PATCH_ADDR	1358	/* patch word number << 19 */
#define SI3226X_RAM_PATCH_DATA	1359	/* patch word << 9, then next word */
#define SI3226X_RAM_JMP_HI	1597	/* patch entry points, 8 x 13 bits */
/* The stock firmware starts the converter through these */
#define SI3226X_RAM_PD_DCDC	1538	/* converter power-down */
#define SI3226X_PD_DCDC_OFF	0x900000	/* also the reset value */
#define SI3226X_PD_DCDC_PREPARE	0x700000
#define SI3226X_PD_DCDC_ON	0x600000
#define SI3226X_RAM_DCDC_1	1548
#define SI3226X_RAM_DCDC_2	1551
#define SI3226X_RAM_DCDC_3	1555

#define SI3226X_CONVERTER_CHAN	1
#define SI3226X_POLL_MS		50
#define SI3226X_RING_SAMPLES	16	/* per poll, about 10 ms */
#define SI3226X_RING_MAX_MS	2500
#define SI3226X_RING_SETTLE_MS	2000	/* for the supply to fall back */

#define SI3226X_REV_C		3
#define SI3226X_FIRMWARE	"silabs/si3226x-revc.bin"
#define SI3226X_FW_MAGIC	"SI3226X2"
#define SI3226X_FW_JUMPS	16
#define SI3226X_PATCH_WORDS	1024

/*
 * The header is followed by the patch words (__le32), the entry points
 * (__le16, the first 8 go to registers and the rest to RAM), then the RAM
 * values that belong to the patch, the general settings and the line settings
 * (si3226x_fw_value). The line settings must wait until after calibration.
 */
struct si3226x_fw_header {
	char magic[8];
	__le32 patch_id;
	__le16 words;
	__le16 patch_values;
	__le16 settings;
	__le16 line_settings;
	u8 revision;
	u8 reserved[3];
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
	const struct si3226x_fw_value *line_settings;
};

struct si3226x {
	struct spi_device *spi;
	struct gpio_desc *reset;
	struct clk *pclk;
	u8 revision;
	struct mutex lock;		/* chip access after probe, and below */
	struct delayed_work poll;
	struct si3226x_fw_value *line_settings;
	unsigned int num_line_settings;
	bool ready;			/* patch and settings loaded */
	bool powered;
	bool onhook_audio;
	bool offhook[SI3226X_CHANNELS];
	int ring_chan;			/* channel that is ringing, or -1 */
	unsigned long ring_start;
	unsigned long ring_end;
	unsigned long settle_end;
	unsigned long supply_ok[SI3226X_CHANNELS]; /* last time it was not low */
	bool settling;
	int ring_min, ring_max, ring_vbat;	/* mV, seen while ringing */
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
				 const struct si3226x_fw_value *settings,
				 unsigned int count)
{
	struct device *dev = &slic->spi->dev;
	const struct si3226x_fw_value *set;
	unsigned int i, bad = 0;
	int ret = 0;
	u32 val;
	u8 byte;

	for (i = 0, set = settings; !ret && i < count; i++, set++) {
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

	for (i = 0, set = settings; !ret && i < count; i++, set++) {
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
	unsigned int words, patch_values, settings, line_settings, i;

	if (file->size < sizeof(*hdr) ||
	    memcmp(hdr->magic, SI3226X_FW_MAGIC, sizeof(hdr->magic)) ||
	    hdr->revision != SI3226X_REV_C)
		return -EINVAL;

	words = le16_to_cpu(hdr->words);
	patch_values = le16_to_cpu(hdr->patch_values);
	settings = le16_to_cpu(hdr->settings);
	line_settings = le16_to_cpu(hdr->line_settings);
	if (words > SI3226X_PATCH_WORDS ||
	    file->size != sizeof(*hdr) + words * sizeof(*fw->words) +
			  SI3226X_FW_JUMPS * sizeof(*fw->jumps) +
			  (patch_values + settings + line_settings) *
			  sizeof(*fw->settings) ||
	    (crc32_le(~0, file->data + sizeof(*hdr),
		      file->size - sizeof(*hdr)) ^ ~0) != le32_to_cpu(hdr->crc))
		return -EINVAL;

	fw->hdr = hdr;
	fw->words = (const void *)(hdr + 1);
	fw->jumps = (const void *)(fw->words + words);
	fw->patch_values = (const void *)(fw->jumps + SI3226X_FW_JUMPS);
	fw->settings = fw->patch_values + patch_values;
	fw->line_settings = fw->settings + settings;

	for (i = 0; i < patch_values + settings + line_settings; i++)
		if (!si3226x_value_ok(&fw->patch_values[i]))
			return -EINVAL;

	return 0;
}

static int si3226x_read_mv(struct si3226x *slic, unsigned int chan, u16 addr,
			   int *mv)
{
	u32 raw = 0;
	int ret;

	ret = si3226x_ram_read(slic, chan, addr, &raw);
	*mv = sign_extend32(raw, 28) / SI3226X_VBAT_PER_MV;
	return ret;
}

static int si3226x_read_vbat(struct si3226x *slic, unsigned int chan, int *mv)
{
	return si3226x_read_mv(slic, chan, SI3226X_RAM_VBAT, mv);
}

static int si3226x_check_unpowered(struct si3226x *slic, unsigned int chan,
				   u32 pd_dcdc, u32 patch_id)
{
	struct device *dev = &slic->spi->dev;
	u8 linefeed;
	int ret, mv;
	u32 val;

	ret = si3226x_read(slic, chan, SI3226X_LINEFEED, &linefeed);
	if (!ret)
		ret = si3226x_ram_read(slic, chan, SI3226X_RAM_PD_DCDC, &val);
	if (!ret)
		ret = si3226x_read_vbat(slic, chan, &mv);
	if (ret)
		return ret;

	if (linefeed || val != pd_dcdc || abs(mv) > SI3226X_VBAT_OFF_MV) {
		dev_err(dev, "channel %u: line is not off (state %#04x, converter %#x, %d mV)\n",
			chan, linefeed, val, mv);
		return -EIO;
	}

	dev_info(dev, "channel %u: patch %#010x and settings loaded, line off (%d mV)\n",
		 chan, patch_id, mv);
	return 0;
}

/* Send and receive audio in the channel's slot, also while the line is off. */
static int si3226x_pcm_on(struct si3226x *slic, unsigned int chan)
{
	int ret;
	u8 val;

	ret = si3226x_read(slic, chan, SI3226X_PCMMODE, &val);
	return ret ?: si3226x_write(slic, chan, SI3226X_PCMMODE,
				    val | SI3226X_PCMMODE_ENABLE);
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

	if (!ret) {
		slic->num_line_settings = le16_to_cpu(fw.hdr->line_settings);
		slic->line_settings = devm_kmemdup_array(dev, fw.line_settings,
							 slic->num_line_settings,
							 sizeof(*fw.line_settings),
							 GFP_KERNEL);
		if (!slic->line_settings)
			ret = -ENOMEM;
	}

	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++) {
		ret = si3226x_unlock(slic, chan, true);
		if (!ret)
			ret = si3226x_ram_read(slic, chan, SI3226X_RAM_PD_DCDC,
					       &pd_dcdc);
		if (!ret)
			ret = si3226x_load_patch(slic, chan, &fw);
		if (!ret)
			ret = si3226x_load_settings(slic, chan, fw.settings,
						    le16_to_cpu(fw.hdr->settings));
		if (!ret)
			ret = si3226x_check_unpowered(slic, chan, pd_dcdc,
						      le32_to_cpu(fw.hdr->patch_id));
		if (!ret)
			ret = si3226x_pcm_on(slic, chan);
		err = si3226x_unlock(slic, chan, false);
		ret = ret ?: err;
		if (ret)
			dev_err(dev, "channel %u: setup failed: %d\n", chan, ret);
	}

	release_firmware(file);
	slic->ready = !ret;
	return ret;
}

static int si3226x_unlock_all(struct si3226x *slic, bool unlock)
{
	int ret = 0, err;
	unsigned int chan;

	for (chan = 0; chan < SI3226X_CHANNELS; chan++) {
		err = si3226x_unlock(slic, chan, unlock);
		ret = ret ?: err;
	}
	return ret;
}

static int si3226x_cal_start(struct si3226x *slic, unsigned int chan,
			     u8 cal0, u8 cal1, u8 cal2)
{
	int ret;

	ret = si3226x_write(slic, chan, SI3226X_CALR0, cal0);
	if (!ret)
		ret = si3226x_write(slic, chan, SI3226X_CALR0 + 1, cal1);
	if (!ret)
		ret = si3226x_write(slic, chan, SI3226X_CALR0 + 2, cal2);
	if (!ret)
		ret = si3226x_write(slic, chan, SI3226X_CALR0 + 3,
				    SI3226X_CALR3_START);
	return ret;
}

static int si3226x_cal_wait(struct si3226x *slic, unsigned int chan)
{
	int ret, err;
	u8 val;

	ret = read_poll_timeout(si3226x_read, err,
				err || !(val & SI3226X_CALR3_START),
				10000, 3000000, true, slic, chan,
				SI3226X_CALR0 + 3, &val);
	if (ret)
		dev_err(&slic->spi->dev, "channel %u: calibration timed out\n",
			chan);
	return err ?: ret;
}

static int si3226x_calibrate_all(struct si3226x *slic, u8 cal1, u8 cal2)
{
	unsigned int chan;
	int ret = 0;

	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++)
		ret = si3226x_cal_start(slic, chan, 0, cal1, cal2);
	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++)
		ret = si3226x_cal_wait(slic, chan);
	return ret;
}

static int si3226x_converter_on(struct si3226x *slic)
{
	const unsigned int chan = SI3226X_CONVERTER_CHAN;
	struct device *dev = &slic->spi->dev;
	int i, ret, mv = 0;

	ret = si3226x_ram_write(slic, chan, SI3226X_RAM_DCDC_1, 0x800000);
	if (!ret)
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_PD_DCDC,
					SI3226X_PD_DCDC_PREPARE);
	if (!ret)
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_DCDC_3, 0x100000);
	if (ret)
		return ret;
	usleep_range(10000, 11000);
	ret = si3226x_ram_write(slic, chan, SI3226X_RAM_PD_DCDC,
				SI3226X_PD_DCDC_ON);

	for (i = 0; !ret && i < 50; i++) {
		usleep_range(10000, 11000);
		ret = si3226x_read_vbat(slic, chan, &mv);
		if (!ret && mv > SI3226X_VBAT_MAX_MV)
			break;
	}
	if (!ret && mv >= SI3226X_VBAT_SHORT_MV && mv <= SI3226X_VBAT_MAX_MV) {
		ret = si3226x_ram_write(slic, chan, SI3226X_RAM_DCDC_2, 0);
		msleep(50);
		for (i = 0; !ret && i < 50; i++) {
			ret = si3226x_read_vbat(slic, chan, &mv);
			if (!ret && mv >= SI3226X_VBAT_MIN_MV)
				break;
			usleep_range(10000, 11000);
		}
	}
	if (ret)
		return ret;
	if (mv < SI3226X_VBAT_MIN_MV || mv > SI3226X_VBAT_MAX_MV) {
		dev_err(dev, "line voltage is wrong: %d mV\n", mv);
		return -EIO;
	}

	dev_info(dev, "line voltage %d mV\n", mv);
	return 0;
}

static int si3226x_power_off(struct si3226x *slic)
{
	const unsigned int conv = SI3226X_CONVERTER_CHAN;
	int ret, err, mv = 0;
	unsigned int chan;
	u32 val = 0;

	slic->powered = false;
	slic->ring_chan = -1;
	slic->settling = false;

	/* Go on after an error, the converter is what matters. */
	for (chan = 0; chan < SI3226X_CHANNELS; chan++) {
		si3226x_write(slic, chan, SI3226X_LINEFEED,
			      SI3226X_LINEFEED_OPEN);
		slic->offhook[chan] = false;
	}
	si3226x_unlock(slic, conv, true);
	ret = si3226x_ram_write(slic, conv, SI3226X_RAM_PD_DCDC,
				SI3226X_PD_DCDC_OFF);
	if (!ret)
		ret = si3226x_ram_read(slic, conv, SI3226X_RAM_PD_DCDC, &val);
	if (!ret && val != SI3226X_PD_DCDC_OFF)
		ret = -EIO;
	err = si3226x_unlock_all(slic, false);
	if (!ret)
		ret = err;

	if (ret) {
		/* Reset stops the converter for certain, but loses the setup. */
		gpiod_set_value_cansleep(slic->reset, 1);
		slic->ready = false;
		dev_err(&slic->spi->dev, "power-off failed (%d), chip put in reset\n",
			ret);
		return ret;
	}

	msleep(100);
	for (chan = 0; chan < SI3226X_CHANNELS; chan++) {
		si3226x_read_vbat(slic, chan, &mv);
		dev_info(&slic->spi->dev, "channel %u: line off (%d mV)\n",
			 chan, mv);
	}
	return 0;
}

static u8 si3226x_linefeed(const struct si3226x *slic)
{
	return slic->onhook_audio ? SI3226X_LINEFEED_ONHOOK_TX :
				    SI3226X_LINEFEED_ACTIVE;
}

static int si3226x_power_on(struct si3226x *slic)
{
	unsigned int chan;
	int ret;

	if (!slic->ready)
		return -ENODEV;

	/*
	 * Same order as the stock firmware. The protected locations have to be
	 * locked again before anything is calibrated or activated.
	 */
	ret = si3226x_unlock_all(slic, true);
	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++) {
		ret = si3226x_write(slic, chan, SI3226X_LINEFEED,
				    SI3226X_LINEFEED_OPEN);
		if (!ret)
			ret = si3226x_write(slic, chan, SI3226X_ENHANCE, 0);
	}
	if (!ret)
		ret = si3226x_unlock_all(slic, false);
	if (!ret)
		ret = si3226x_calibrate_all(slic, 0, 0x01);
	if (!ret)
		ret = si3226x_unlock(slic, SI3226X_CONVERTER_CHAN, true);
	if (!ret)
		ret = si3226x_converter_on(slic);
	if (!ret)
		ret = si3226x_unlock(slic, SI3226X_CONVERTER_CHAN, false);
	if (!ret)
		ret = si3226x_calibrate_all(slic, 0xc0, 0x18);
	if (!ret)
		ret = si3226x_unlock_all(slic, true);
	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++) {
		ret = si3226x_write(slic, chan, SI3226X_ENHANCE, 0x10);
		if (!ret)
			ret = si3226x_write(slic, chan, 46, 0x04);
	}
	if (!ret)
		ret = si3226x_unlock_all(slic, false);

	/*
	 * The stock firmware calibrates the longitudinal balance here, with
	 * the line active. That resets the Titanium-52, and only hum rejection
	 * depends on it, so leave the balance at its default.
	 */
	if (!ret)
		ret = si3226x_unlock_all(slic, true);
	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++)
		ret = si3226x_load_settings(slic, chan, slic->line_settings,
					    slic->num_line_settings);
	if (!ret)
		ret = si3226x_unlock_all(slic, false);
	if (!ret)
		ret = si3226x_calibrate_all(slic, 0x40, 0);

	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++)
		ret = si3226x_write(slic, chan, SI3226X_LINEFEED,
				    si3226x_linefeed(slic));
	if (ret) {
		dev_err(&slic->spi->dev, "power-on failed: %d\n", ret);
		si3226x_power_off(slic);
		return ret;
	}

	for (chan = 0; chan < SI3226X_CHANNELS; chan++)
		slic->supply_ok[chan] = jiffies;
	slic->powered = true;
	schedule_delayed_work(&slic->poll, msecs_to_jiffies(SI3226X_POLL_MS));
	return 0;
}

/* Each line has its own supply. It is only allowed to move while ringing. */
static int si3226x_check_supply(struct si3226x *slic, unsigned int chan, int *mv)
{
	bool ring = slic->ring_chan >= 0 || slic->settling;
	unsigned long low_end;
	int ret;

	ret = si3226x_read_vbat(slic, chan, mv);
	if (ret)
		return ret;
	if (*mv > (ring ? SI3226X_VBAT_RING_MAX_MV : SI3226X_VBAT_MAX_MV))
		return -ERANGE;
	if (*mv >= SI3226X_VBAT_SHORT_MV) {
		slic->supply_ok[chan] = jiffies;
		return 0;
	}
	low_end = slic->supply_ok[chan] + msecs_to_jiffies(SI3226X_VBAT_RING_LOW_MS);
	if (ring && *mv >= SI3226X_VBAT_RING_MIN_MV && time_before(jiffies, low_end))
		return 0;
	return -ERANGE;
}

/*
 * One step of a ring: measure the wave, and stop when the time is up or the
 * chip has seen the handset being lifted. In that case it leaves the ringing
 * state by itself.
 */
static int si3226x_ring_poll(struct si3226x *slic, int *vbat)
{
	unsigned int chan = slic->ring_chan;
	bool lifted, done;
	int i, ret, mv;
	u8 val;

	for (i = 0; i < SI3226X_RING_SAMPLES; i++) {
		ret = si3226x_check_supply(slic, chan, vbat);
		if (!ret)
			ret = si3226x_read_mv(slic, chan, SI3226X_RAM_VTR, &mv);
		if (ret)
			return ret;
		slic->ring_min = min(slic->ring_min, mv);
		slic->ring_max = max(slic->ring_max, mv);
		slic->ring_vbat = max(slic->ring_vbat, *vbat);
	}

	ret = si3226x_read(slic, chan, SI3226X_LINEFEED, &val);
	if (ret)
		return ret;
	done = time_after_eq(jiffies, slic->ring_end);
	lifted = FIELD_GET(SI3226X_LINEFEED_ACTUAL, val) != SI3226X_LINEFEED_RINGING &&
		 time_after(jiffies, slic->ring_start + msecs_to_jiffies(100));
	if (!done && !lifted)
		return 0;

	ret = si3226x_write(slic, chan, SI3226X_LINEFEED, si3226x_linefeed(slic));
	slic->ring_chan = -1;
	slic->settling = true;
	slic->settle_end = jiffies + msecs_to_jiffies(SI3226X_RING_SETTLE_MS);
	dev_info(&slic->spi->dev,
		 "channel %u: rang for %u ms, %d to %d mV, supply up to %d mV%s\n",
		 chan, jiffies_to_msecs(jiffies - slic->ring_start),
		 slic->ring_min, slic->ring_max, slic->ring_vbat,
		 lifted ? ", answered" : "");
	return ret;
}

/* Watch the supplies and the hook state while the lines are powered. */
static void si3226x_poll(struct work_struct *work)
{
	struct si3226x *slic = container_of(work, struct si3226x, poll.work);
	static const char * const names[] = { "offhook0", "offhook1" };
	struct device *dev = &slic->spi->dev;
	bool calm = true;
	unsigned int chan;
	int ret = 0, mv = 0;
	u8 val;

	guard(mutex)(&slic->lock);
	if (!slic->powered)
		return;

	if (slic->ring_chan >= 0)
		ret = si3226x_ring_poll(slic, &mv);

	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++) {
		bool offhook;

		ret = si3226x_check_supply(slic, chan, &mv);
		if (mv > SI3226X_VBAT_MAX_MV || mv < SI3226X_VBAT_SHORT_MV)
			calm = false;
		if (ret || chan == slic->ring_chan)
			continue;

		ret = si3226x_read(slic, chan, SI3226X_LCRRTP, &val);
		offhook = val & SI3226X_LCRRTP_OFFHOOK;
		if (ret || offhook == slic->offhook[chan])
			continue;
		slic->offhook[chan] = offhook;
		dev_dbg(dev, "channel %u: %s-hook\n", chan,
			offhook ? "off" : "on");
		sysfs_notify(&dev->kobj, NULL, names[chan]);
	}

	if (ret) {
		dev_err(dev, "line fault (%d mV, error %d), turning off\n",
			mv, ret);
		si3226x_power_off(slic);
		sysfs_notify(&dev->kobj, NULL, "line_power");
		return;
	}
	if (slic->settling && (calm || time_after(jiffies, slic->settle_end)))
		slic->settling = false;

	schedule_delayed_work(&slic->poll, slic->ring_chan >= 0 ? 1 :
			      msecs_to_jiffies(SI3226X_POLL_MS));
}

static ssize_t line_power_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct si3226x *slic = dev_get_drvdata(dev);

	guard(mutex)(&slic->lock);
	return sysfs_emit(buf, "%d\n", slic->powered);
}

static ssize_t line_power_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct si3226x *slic = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	guard(mutex)(&slic->lock);
	if (on != slic->powered)
		ret = on ? si3226x_power_on(slic) : si3226x_power_off(slic);
	return ret ?: count;
}
static DEVICE_ATTR_RW(line_power);

static ssize_t line_voltage_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct si3226x *slic = dev_get_drvdata(dev);
	int ret, mv;

	guard(mutex)(&slic->lock);
	if (!slic->ready)
		return -ENODEV;
	ret = si3226x_read_vbat(slic, SI3226X_CONVERTER_CHAN, &mv);
	return ret ?: sysfs_emit(buf, "%d\n", mv);
}
static DEVICE_ATTR_RO(line_voltage);

static ssize_t offhook0_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct si3226x *slic = dev_get_drvdata(dev);

	guard(mutex)(&slic->lock);
	return sysfs_emit(buf, "%d\n", slic->offhook[0]);
}
static DEVICE_ATTR_RO(offhook0);

static ssize_t offhook1_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct si3226x *slic = dev_get_drvdata(dev);

	guard(mutex)(&slic->lock);
	return sysfs_emit(buf, "%d\n", slic->offhook[1]);
}
static DEVICE_ATTR_RO(offhook1);

/* For testing the audio path: the chip returns the audio it receives. */
static ssize_t loopback_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct si3226x *slic = dev_get_drvdata(dev);
	int ret;
	u8 val;

	guard(mutex)(&slic->lock);
	ret = si3226x_read(slic, 0, SI3226X_LOOPBACK, &val);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d\n", val & SI3226X_LOOPBACK_A ? 1 :
				       val & SI3226X_LOOPBACK_B ? 2 : 0);
}

static ssize_t loopback_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	static const u8 modes[] = { 0, SI3226X_LOOPBACK_A, SI3226X_LOOPBACK_B };
	struct si3226x *slic = dev_get_drvdata(dev);
	unsigned int chan, mode;
	int ret;
	u8 val;

	ret = kstrtouint(buf, 0, &mode);
	if (ret)
		return ret;
	if (mode >= ARRAY_SIZE(modes))
		return -EINVAL;

	guard(mutex)(&slic->lock);
	if (!slic->ready)
		return -ENODEV;
	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++) {
		ret = si3226x_read(slic, chan, SI3226X_LOOPBACK, &val);
		val &= ~(SI3226X_LOOPBACK_A | SI3226X_LOOPBACK_B);
		if (!ret)
			ret = si3226x_write(slic, chan, SI3226X_LOOPBACK,
					    val | modes[mode]);
	}
	return ret ?: count;
}
static DEVICE_ATTR_RW(loopback);

/* The chip cuts the audio of an on-hook line unless told otherwise. */
static ssize_t onhook_audio_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct si3226x *slic = dev_get_drvdata(dev);

	guard(mutex)(&slic->lock);
	return sysfs_emit(buf, "%d\n", slic->onhook_audio);
}

static ssize_t onhook_audio_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct si3226x *slic = dev_get_drvdata(dev);
	unsigned int chan;
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	guard(mutex)(&slic->lock);
	slic->onhook_audio = on;
	if (!slic->powered)
		return count;
	for (chan = 0; !ret && chan < SI3226X_CHANNELS; chan++) {
		if (chan != slic->ring_chan)
			ret = si3226x_write(slic, chan, SI3226X_LINEFEED,
					    si3226x_linefeed(slic));
	}
	return ret ?: count;
}
static DEVICE_ATTR_RW(onhook_audio);

/*
 * Ring a phone for the given number of milliseconds. The driver ends it, so
 * that high voltage is not left on the line if the caller dies. Only one line
 * at a time, to keep the load on the board's 12 V supply low.
 */
static ssize_t si3226x_ring(struct device *dev, unsigned int chan,
			    const char *buf, size_t count)
{
	struct si3226x *slic = dev_get_drvdata(dev);
	unsigned int ms;
	int ret;

	ret = kstrtouint(buf, 0, &ms);
	if (ret)
		return ret;
	if (ms > SI3226X_RING_MAX_MS)
		return -EINVAL;

	guard(mutex)(&slic->lock);
	if (!slic->powered)
		return -ENOTCONN;
	if (!ms) {
		if (slic->ring_chan == chan)
			slic->ring_end = jiffies;
		return count;
	}
	if (slic->ring_chan >= 0 || slic->settling || slic->offhook[chan])
		return -EBUSY;

	slic->ring_min = INT_MAX;
	slic->ring_max = INT_MIN;
	slic->ring_vbat = 0;
	slic->ring_start = jiffies;
	slic->ring_end = jiffies + msecs_to_jiffies(ms);
	slic->ring_chan = chan;
	mod_delayed_work(system_percpu_wq, &slic->poll, 1);
	ret = si3226x_write(slic, chan, SI3226X_LINEFEED,
			    SI3226X_LINEFEED_RINGING);
	if (ret) {
		si3226x_power_off(slic);
		return ret;
	}
	return count;
}

static ssize_t ring0_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	return si3226x_ring(dev, 0, buf, count);
}
static DEVICE_ATTR_WO(ring0);

static ssize_t ring1_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	return si3226x_ring(dev, 1, buf, count);
}
static DEVICE_ATTR_WO(ring1);

static struct attribute *si3226x_attrs[] = {
	&dev_attr_line_power.attr,
	&dev_attr_line_voltage.attr,
	&dev_attr_offhook0.attr,
	&dev_attr_offhook1.attr,
	&dev_attr_loopback.attr,
	&dev_attr_onhook_audio.attr,
	&dev_attr_ring0.attr,
	&dev_attr_ring1.attr,
	NULL
};
ATTRIBUTE_GROUPS(si3226x);

static int si3226x_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct si3226x *slic;
	unsigned int chan;
	int ret;
	u8 val;

	slic = devm_kzalloc(dev, sizeof(*slic), GFP_KERNEL);
	if (!slic)
		return -ENOMEM;
	slic->spi = spi;
	spi_set_drvdata(spi, slic);
	INIT_DELAYED_WORK(&slic->poll, si3226x_poll);
	slic->ring_chan = -1;
	ret = devm_mutex_init(dev, &slic->lock);
	if (ret)
		return ret;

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

	val = SI3226X_RESET_ALL;
	ret = si3226x_xfer(slic, SI3226X_CTRL_ALL, 0, SI3226X_RESET, &val);
	if (ret)
		goto err_reset;
	msleep(500);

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

	scoped_guard(mutex, &slic->lock) {
		if (slic->powered)
			si3226x_power_off(slic);
		slic->ready = false;
	}
	cancel_delayed_work_sync(&slic->poll);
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
	.shutdown	= si3226x_remove,
	.id_table	= si3226x_id,
	.driver		= {
		.name		= "si3226x",
		.of_match_table	= si3226x_of_match,
		.dev_groups	= si3226x_groups,
		.probe_type	= PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_spi_driver(si3226x_driver);

MODULE_DESCRIPTION("Silicon Labs Si3226x ProSLIC telephone line interface");
MODULE_FIRMWARE(SI3226X_FIRMWARE);
MODULE_LICENSE("GPL");
