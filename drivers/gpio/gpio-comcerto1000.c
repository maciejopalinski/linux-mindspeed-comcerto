// SPDX-License-Identifier: GPL-2.0

#include <linux/gpio/driver.h>
#include <linux/gpio/generic.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define COMCERTO_GPIO_OUTPUT	0x00
#define COMCERTO_GPIO_OE	0x04
#define COMCERTO_GPIO_INPUT	0x10
#define COMCERTO_GPIO_NGPIO	32

static int comcerto_gpio_probe(struct platform_device *pdev)
{
	struct gpio_generic_chip_config config;
	struct gpio_generic_chip *chip;
	struct device *dev = &pdev->dev;
	void __iomem *base;
	int ret;

	chip = devm_kzalloc_obj(dev, *chip);
	if (!chip)
		return -ENOMEM;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	config = (struct gpio_generic_chip_config) {
		.dev = dev,
		.sz = sizeof(u32),
		.dat = base + COMCERTO_GPIO_INPUT,
		.set = base + COMCERTO_GPIO_OUTPUT,
		.dirout = base + COMCERTO_GPIO_OE,
	};

	ret = gpio_generic_chip_init(chip, &config);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize GPIO chip\n");

	chip->gc.owner = THIS_MODULE;
	chip->gc.ngpio = COMCERTO_GPIO_NGPIO;

	ret = devm_gpiochip_add_data(dev, &chip->gc, chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register GPIO chip\n");

	return 0;
}

static const struct of_device_id comcerto_gpio_of_match[] = {
	{ .compatible = "mindspeed,comcerto1000-gpio" },
	{}
};
MODULE_DEVICE_TABLE(of, comcerto_gpio_of_match);

static struct platform_driver comcerto_gpio_driver = {
	.probe = comcerto_gpio_probe,
	.driver = {
		.name = "comcerto1000-gpio",
		.of_match_table = comcerto_gpio_of_match,
	},
};
module_platform_driver(comcerto_gpio_driver);

MODULE_DESCRIPTION("Mindspeed Comcerto 1000 GPIO driver");
MODULE_LICENSE("GPL");
