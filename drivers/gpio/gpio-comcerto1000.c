// SPDX-License-Identifier: GPL-2.0

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/container_of.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/generic.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define COMCERTO_GPIO_OUTPUT	0x00
#define COMCERTO_GPIO_OE	0x04
#define COMCERTO_GPIO_INPUT	0x10
#define COMCERTO_GPIO_PIN_SELECT	0x58	/* 1 = GPIO, 0 = peripheral */
#define COMCERTO_GPIO_NGPIO	32

struct comcerto_gpio {
	struct gpio_generic_chip chip;
	void __iomem *base;
	int (*generic_request)(struct gpio_chip *gc, unsigned int offset);
};

/*
 * Most lines share their pad with a peripheral (I2C, SPI chip selects, UART1,
 * expansion bus). Switch the pad to GPIO only once somebody asks for the line.
 */
static int comcerto_gpio_request(struct gpio_chip *gc, unsigned int offset)
{
	struct gpio_generic_chip *chip = to_gpio_generic_chip(gc);
	struct comcerto_gpio *priv = container_of(chip, struct comcerto_gpio, chip);
	void __iomem *reg = priv->base + COMCERTO_GPIO_PIN_SELECT;
	int ret;

	ret = priv->generic_request(gc, offset);
	if (ret)
		return ret;

	guard(gpio_generic_lock_irqsave)(chip);
	writel(readl(reg) | BIT(offset), reg);

	return 0;
}

static int comcerto_gpio_probe(struct platform_device *pdev)
{
	struct gpio_generic_chip_config config;
	struct gpio_generic_chip *chip;
	struct device *dev = &pdev->dev;
	struct comcerto_gpio *priv;
	void __iomem *base;
	int ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;
	chip = &priv->chip;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);
	priv->base = base;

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
	priv->generic_request = chip->gc.request;
	chip->gc.request = comcerto_gpio_request;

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
