// SPDX-License-Identifier: GPL-2.0
/*
 * Mindspeed Comcerto 1000 TDM bus clock
 *
 * A 32-bit accumulator divides the AHB clock down to the TDM bit clock, and a
 * counter on that clock produces the 8 kHz frame sync. Both go out on the TDM
 * pins, where telephony chips need them even for register-level setup.
 *
 * Sequence and register names are from the vendor's sysfstdm.c.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

/* clock and reset block */
#define CLK_TDM_CNTRL		0x1c
#define TDM_CNTRL_MODE		GENMASK(31, 30)
#define TDM_CNTRL_MODE_ON	2	/* the only value the vendor code uses */
#define TDM_CNTRL_INC		GENMASK(29, 0)
#define CLK_FSYNC_CNTRL		0x24
#define FSYNC_CNTRL_ENABLE	BIT(29)
#define FSYNC_CNTRL_FALLING	BIT(28)
#define FSYNC_CNTRL_LOW		GENMASK(26, 16)	/* bit clocks */
#define FSYNC_CNTRL_HIGH	GENMASK(10, 0)
#define CLK_PWR_DWN		0x40
#define PWR_DWN_TDM		(BIT(22) | BIT(16))
#define BLOCK_RESET		0x100		/* 0 = in reset */
#define BLOCK_RESET_TDM		(BIT(13) | BIT(12))

/* GPIO and pad control block */
#define GPIO_PAD_CTRL		0x34
#define PAD_CTRL_FSYNC_OUT	BIT(2)
#define GPIO_LOCK		0x38
#define GPIO_LOCK_KEY		0x55555555
#define GPIO_IOCTRL		0x44
#define IOCTRL_TDM_CLK		GENMASK(21, 20)
#define IOCTRL_TDM_CLK_IN	2
#define IOCTRL_TDM_CLK_OUT	3

#define FSYNC_HZ		8000
#define TDM_MIN_FRAME_BITS	64
#define TDM_MAX_FRAME_BITS	2048	/* limited by FSYNC_CNTRL_LOW */

struct c1k_tdm_clk {
	struct clk_hw hw;
	struct regmap *clk;
	struct regmap *gpio;
};

static struct c1k_tdm_clk *to_c1k_tdm_clk(struct clk_hw *hw)
{
	return container_of(hw, struct c1k_tdm_clk, hw);
}

static int c1k_tdm_clk_set_output(struct c1k_tdm_clk *tdm, u32 mode)
{
	int ret;

	ret = regmap_write(tdm->gpio, GPIO_LOCK, GPIO_LOCK_KEY);
	if (ret)
		return ret;
	return regmap_update_bits(tdm->gpio, GPIO_IOCTRL, IOCTRL_TDM_CLK,
				  FIELD_PREP(IOCTRL_TDM_CLK, mode));
}

static void c1k_tdm_clk_disable(struct clk_hw *hw)
{
	struct c1k_tdm_clk *tdm = to_c1k_tdm_clk(hw);

	regmap_clear_bits(tdm->gpio, GPIO_PAD_CTRL, PAD_CTRL_FSYNC_OUT);
	c1k_tdm_clk_set_output(tdm, IOCTRL_TDM_CLK_IN);
	regmap_clear_bits(tdm->clk, BLOCK_RESET, BLOCK_RESET_TDM);
}

static int c1k_tdm_clk_enable(struct clk_hw *hw)
{
	struct c1k_tdm_clk *tdm = to_c1k_tdm_clk(hw);
	int ret;

	ret = regmap_clear_bits(tdm->clk, CLK_PWR_DWN, PWR_DWN_TDM);
	if (!ret)
		ret = regmap_set_bits(tdm->clk, BLOCK_RESET, BLOCK_RESET_TDM);
	if (!ret)
		ret = regmap_update_bits(tdm->clk, CLK_TDM_CNTRL, TDM_CNTRL_MODE,
					 FIELD_PREP(TDM_CNTRL_MODE,
						    TDM_CNTRL_MODE_ON));
	if (!ret)
		ret = regmap_set_bits(tdm->clk, CLK_FSYNC_CNTRL,
				      FSYNC_CNTRL_ENABLE);
	if (!ret)
		ret = c1k_tdm_clk_set_output(tdm, IOCTRL_TDM_CLK_OUT);
	if (!ret)
		ret = regmap_set_bits(tdm->gpio, GPIO_PAD_CTRL,
				      PAD_CTRL_FSYNC_OUT);
	if (ret)
		c1k_tdm_clk_disable(hw);
	return ret;
}

static int c1k_tdm_clk_is_enabled(struct clk_hw *hw)
{
	struct c1k_tdm_clk *tdm = to_c1k_tdm_clk(hw);
	u32 reset, ioctrl;

	if (regmap_read(tdm->clk, BLOCK_RESET, &reset) ||
	    regmap_read(tdm->gpio, GPIO_IOCTRL, &ioctrl))
		return 0;

	return (reset & BLOCK_RESET_TDM) == BLOCK_RESET_TDM &&
	       FIELD_GET(IOCTRL_TDM_CLK, ioctrl) == IOCTRL_TDM_CLK_OUT;
}

static unsigned long c1k_tdm_clk_recalc_rate(struct clk_hw *hw,
					     unsigned long parent_rate)
{
	struct c1k_tdm_clk *tdm = to_c1k_tdm_clk(hw);
	u32 val;

	if (regmap_read(tdm->clk, CLK_TDM_CNTRL, &val))
		return 0;

	return mul_u64_u32_shr(parent_rate, FIELD_GET(TDM_CNTRL_INC, val), 32) +
	       !!(lower_32_bits((u64)parent_rate * FIELD_GET(TDM_CNTRL_INC, val)) &
		  BIT(31));
}

/* Whole number of bits per frame that the accumulator can still produce */
static int c1k_tdm_clk_determine_rate(struct clk_hw *hw,
				      struct clk_rate_request *req)
{
	unsigned long bits = DIV_ROUND_CLOSEST(req->rate, FSYNC_HZ);
	unsigned long max = min(req->best_parent_rate / 4 / FSYNC_HZ,
				TDM_MAX_FRAME_BITS);

	if (max < TDM_MIN_FRAME_BITS)
		return -EINVAL;

	req->rate = clamp(bits, TDM_MIN_FRAME_BITS, max) * FSYNC_HZ;
	return 0;
}

static int c1k_tdm_clk_set_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long parent_rate)
{
	struct c1k_tdm_clk *tdm = to_c1k_tdm_clk(hw);
	u32 inc = DIV_U64_ROUND_CLOSEST((u64)rate << 32, parent_rate);
	int ret;

	/* one bit clock high, the rest of the frame low */
	ret = regmap_update_bits(tdm->clk, CLK_FSYNC_CNTRL,
				 FSYNC_CNTRL_FALLING | FSYNC_CNTRL_LOW |
				 FSYNC_CNTRL_HIGH,
				 FIELD_PREP(FSYNC_CNTRL_LOW, rate / FSYNC_HZ - 1) |
				 FIELD_PREP(FSYNC_CNTRL_HIGH, 1));
	if (ret)
		return ret;

	return regmap_update_bits(tdm->clk, CLK_TDM_CNTRL, TDM_CNTRL_INC,
				  FIELD_PREP(TDM_CNTRL_INC, inc));
}

static const struct clk_ops c1k_tdm_clk_ops = {
	.enable		= c1k_tdm_clk_enable,
	.disable	= c1k_tdm_clk_disable,
	.is_enabled	= c1k_tdm_clk_is_enabled,
	.recalc_rate	= c1k_tdm_clk_recalc_rate,
	.determine_rate	= c1k_tdm_clk_determine_rate,
	.set_rate	= c1k_tdm_clk_set_rate,
};

static int c1k_tdm_clk_probe(struct platform_device *pdev)
{
	static const struct clk_parent_data parent = { .index = 0 };
	struct clk_init_data init = {
		.name		= "tdm",
		.ops		= &c1k_tdm_clk_ops,
		.parent_data	= &parent,
		.num_parents	= 1,
		.flags		= CLK_SET_RATE_GATE,
	};
	struct device *dev = &pdev->dev;
	struct c1k_tdm_clk *tdm;
	int ret;

	tdm = devm_kzalloc(dev, sizeof(*tdm), GFP_KERNEL);
	if (!tdm)
		return -ENOMEM;

	tdm->clk = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "mindspeed,clock-syscon");
	if (IS_ERR(tdm->clk))
		return dev_err_probe(dev, PTR_ERR(tdm->clk), "no clock syscon\n");

	tdm->gpio = syscon_regmap_lookup_by_phandle(dev->of_node,
						    "mindspeed,gpio-syscon");
	if (IS_ERR(tdm->gpio))
		return dev_err_probe(dev, PTR_ERR(tdm->gpio), "no GPIO syscon\n");

	tdm->hw.init = &init;
	ret = devm_clk_hw_register(dev, &tdm->hw);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register clock\n");

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &tdm->hw);
}

static const struct of_device_id c1k_tdm_clk_match[] = {
	{ .compatible = "mindspeed,comcerto1000-tdm-clock" },
	{ }
};
MODULE_DEVICE_TABLE(of, c1k_tdm_clk_match);

static struct platform_driver c1k_tdm_clk_driver = {
	.probe	= c1k_tdm_clk_probe,
	.driver	= {
		.name		= "comcerto1000-tdm-clock",
		.of_match_table	= c1k_tdm_clk_match,
	},
};
module_platform_driver(c1k_tdm_clk_driver);

MODULE_DESCRIPTION("Mindspeed Comcerto 1000 TDM bus clock");
MODULE_LICENSE("GPL");
