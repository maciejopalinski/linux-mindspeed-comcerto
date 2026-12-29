// SPDX-License-Identifier: GPL-2.0

#include <linux/bits.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define COMCERTO_CLK_DDR_PCIE_CTRL	0x18
#define COMCERTO_CLK_POWER_DOWN		0x40
#define COMCERTO_BLOCK_RESET		0x100
#define COMCERTO_GPIO_GENERAL_CONTROL	0x4c

#define USB_DIV_BYPASS			BIT(30)
#define USB_DIV_VAL_MASK		GENMASK(25, 20)
#define USB_MUX_SEL			BIT(3)
#define USB_REFCLK_POWER_DOWN		BIT(24)
#define USB_AHBCLK_POWER_DOWN		BIT(19)
#define USB_REF_RESET_N			BIT(20)
#define USB_AHB_RESET_N			BIT(14)
#define USB_FORCE_SUSPEND		BIT(1)

struct comcerto1000_usb_phy {
	struct regmap *clock_regs;
	struct regmap *gpio_regs;
};

static int comcerto1000_usb_phy_init(struct phy *phy)
{
	struct comcerto1000_usb_phy *usb = phy_get_drvdata(phy);
	u32 divider = 2 << 20;
	int ret;

	ret = regmap_update_bits(usb->clock_regs, COMCERTO_CLK_DDR_PCIE_CTRL,
				 USB_MUX_SEL | USB_DIV_VAL_MASK |
				 USB_DIV_BYPASS, divider);
	if (ret)
		return ret;

	return regmap_update_bits(usb->clock_regs, COMCERTO_CLK_POWER_DOWN,
				  USB_REFCLK_POWER_DOWN |
				  USB_AHBCLK_POWER_DOWN, 0);
}

static int comcerto1000_usb_phy_power_on(struct phy *phy)
{
	struct comcerto1000_usb_phy *usb = phy_get_drvdata(phy);
	int ret;

	ret = regmap_update_bits(usb->clock_regs, COMCERTO_BLOCK_RESET,
				 USB_REF_RESET_N | USB_AHB_RESET_N,
				 USB_REF_RESET_N | USB_AHB_RESET_N);
	if (ret)
		return ret;

	ret = regmap_update_bits(usb->gpio_regs, COMCERTO_GPIO_GENERAL_CONTROL,
				 USB_FORCE_SUSPEND, 0);
	if (ret) {
		int reset_ret;

		reset_ret = regmap_update_bits(usb->clock_regs,
					       COMCERTO_BLOCK_RESET,
					       USB_REF_RESET_N |
					       USB_AHB_RESET_N, 0);
		if (reset_ret)
			dev_err(&phy->dev,
				"failed to reassert USB block reset: %d\n",
				reset_ret);
	}

	return ret;
}

static int comcerto1000_usb_phy_power_off(struct phy *phy)
{
	struct comcerto1000_usb_phy *usb = phy_get_drvdata(phy);
	int ret;

	ret = regmap_update_bits(usb->gpio_regs, COMCERTO_GPIO_GENERAL_CONTROL,
				 USB_FORCE_SUSPEND, USB_FORCE_SUSPEND);
	if (ret)
		return ret;

	ret = regmap_update_bits(usb->clock_regs, COMCERTO_BLOCK_RESET,
				 USB_REF_RESET_N | USB_AHB_RESET_N, 0);
	if (ret)
		return ret;

	return regmap_update_bits(usb->clock_regs, COMCERTO_CLK_POWER_DOWN,
				  USB_REFCLK_POWER_DOWN |
				  USB_AHBCLK_POWER_DOWN,
				  USB_REFCLK_POWER_DOWN |
				  USB_AHBCLK_POWER_DOWN);
}

static const struct phy_ops comcerto1000_usb_phy_ops = {
	.init = comcerto1000_usb_phy_init,
	.power_on = comcerto1000_usb_phy_power_on,
	.power_off = comcerto1000_usb_phy_power_off,
	.owner = THIS_MODULE,
};

static int comcerto1000_usb_phy_probe(struct platform_device *pdev)
{
	struct comcerto1000_usb_phy *usb;
	struct phy_provider *provider;
	struct phy *phy;

	usb = devm_kzalloc_obj(&pdev->dev, *usb);
	if (!usb)
		return -ENOMEM;

	usb->clock_regs = syscon_regmap_lookup_by_phandle(
		pdev->dev.of_node, "mindspeed,clock-syscon");
	if (IS_ERR(usb->clock_regs))
		return dev_err_probe(&pdev->dev, PTR_ERR(usb->clock_regs),
				     "failed to get clock register map\n");

	usb->gpio_regs = syscon_regmap_lookup_by_phandle(
		pdev->dev.of_node, "mindspeed,gpio-syscon");
	if (IS_ERR(usb->gpio_regs))
		return dev_err_probe(&pdev->dev, PTR_ERR(usb->gpio_regs),
				     "failed to get GPIO register map\n");

	phy = devm_phy_create(&pdev->dev, NULL, &comcerto1000_usb_phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(&pdev->dev, PTR_ERR(phy),
				     "failed to create USB PHY\n");

	phy_set_drvdata(phy, usb);

	provider = devm_of_phy_provider_register(&pdev->dev,
						 of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id comcerto1000_usb_phy_of_match[] = {
	{ .compatible = "mindspeed,comcerto1000-usb-phy" },
	{}
};
MODULE_DEVICE_TABLE(of, comcerto1000_usb_phy_of_match);

static struct platform_driver comcerto1000_usb_phy_driver = {
	.probe = comcerto1000_usb_phy_probe,
	.driver = {
		.name = "comcerto1000-usb-phy",
		.of_match_table = comcerto1000_usb_phy_of_match,
	},
};
module_platform_driver(comcerto1000_usb_phy_driver);

MODULE_DESCRIPTION("Mindspeed Comcerto 1000 USB PHY driver");
MODULE_LICENSE("GPL");
