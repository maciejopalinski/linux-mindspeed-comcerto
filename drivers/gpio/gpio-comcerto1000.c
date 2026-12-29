// SPDX-License-Identifier: GPL-2.0

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/generic.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#define COMCERTO_GPIO_OUTPUT	0x00
#define COMCERTO_GPIO_OE	0x04
#define COMCERTO_GPIO_INPUT	0x10
#define COMCERTO_GPIO_PIN_SELECT	0x58	/* 1 = GPIO, 0 = peripheral */
#define COMCERTO_GPIO_NGPIO	32

struct comcerto_gpio {
	struct gpio_generic_chip chip;
	void __iomem *base;
	raw_spinlock_t mux_lock;	/* protects PIN_SELECT */
};

/*
 * Most lines share their pad with a peripheral (I2C, SPI, UART1, expansion
 * bus). Requesting a line as a GPIO, or selecting a function from a pinctrl
 * state, switches the pad.
 */
#define COMCERTO_PIN(n)		PINCTRL_PIN(n, "gpio" #n)

static const struct pinctrl_pin_desc comcerto_pins[] = {
	COMCERTO_PIN(0), COMCERTO_PIN(1), COMCERTO_PIN(2), COMCERTO_PIN(3),
	COMCERTO_PIN(4), COMCERTO_PIN(5), COMCERTO_PIN(6), COMCERTO_PIN(7),
	COMCERTO_PIN(8), COMCERTO_PIN(9), COMCERTO_PIN(10), COMCERTO_PIN(11),
	COMCERTO_PIN(12), COMCERTO_PIN(13), COMCERTO_PIN(14), COMCERTO_PIN(15),
	COMCERTO_PIN(16), COMCERTO_PIN(17), COMCERTO_PIN(18), COMCERTO_PIN(19),
	COMCERTO_PIN(20), COMCERTO_PIN(21), COMCERTO_PIN(22), COMCERTO_PIN(23),
	COMCERTO_PIN(24), COMCERTO_PIN(25), COMCERTO_PIN(26), COMCERTO_PIN(27),
	COMCERTO_PIN(28), COMCERTO_PIN(29), COMCERTO_PIN(30), COMCERTO_PIN(31),
};
static_assert(ARRAY_SIZE(comcerto_pins) == COMCERTO_GPIO_NGPIO);

static const unsigned int comcerto_spi_pins[] = { 12, 24, 25 };	/* RXD, SCLK, TXD */
static const unsigned int comcerto_spi_ss0_pins[] = { 13 };
static const unsigned int comcerto_spi_ss1_pins[] = { 26 };
static const unsigned int comcerto_spi_ss2_pins[] = { 27 };
static const unsigned int comcerto_spi_ss3_pins[] = { 28 };

#define COMCERTO_GROUP(_name) \
	PINCTRL_PINGROUP(#_name, comcerto_##_name##_pins, \
			 ARRAY_SIZE(comcerto_##_name##_pins))

static const struct pingroup comcerto_groups[] = {
	COMCERTO_GROUP(spi),
	COMCERTO_GROUP(spi_ss0),
	COMCERTO_GROUP(spi_ss1),
	COMCERTO_GROUP(spi_ss2),
	COMCERTO_GROUP(spi_ss3),
};

static const char * const comcerto_spi_groups[] = {
	"spi", "spi_ss0", "spi_ss1", "spi_ss2", "spi_ss3",
};

static const struct pinfunction comcerto_functions[] = {
	PINCTRL_PINFUNCTION("spi", comcerto_spi_groups,
			    ARRAY_SIZE(comcerto_spi_groups)),
};

static int comcerto_get_groups_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(comcerto_groups);
}

static const char *comcerto_get_group_name(struct pinctrl_dev *pctldev,
					   unsigned int group)
{
	return comcerto_groups[group].name;
}

static int comcerto_get_group_pins(struct pinctrl_dev *pctldev,
				   unsigned int group,
				   const unsigned int **pins,
				   unsigned int *npins)
{
	*pins = comcerto_groups[group].pins;
	*npins = comcerto_groups[group].npins;
	return 0;
}

static const struct pinctrl_ops comcerto_pinctrl_ops = {
	.get_groups_count	= comcerto_get_groups_count,
	.get_group_name		= comcerto_get_group_name,
	.get_group_pins		= comcerto_get_group_pins,
	.dt_node_to_map		= pinconf_generic_dt_node_to_map_all,
	.dt_free_map		= pinconf_generic_dt_free_map,
};

static int comcerto_get_functions_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(comcerto_functions);
}

static const char *comcerto_get_function_name(struct pinctrl_dev *pctldev,
					      unsigned int function)
{
	return comcerto_functions[function].name;
}

static int comcerto_get_function_groups(struct pinctrl_dev *pctldev,
					unsigned int function,
					const char * const **groups,
					unsigned int *ngroups)
{
	*groups = comcerto_functions[function].groups;
	*ngroups = comcerto_functions[function].ngroups;
	return 0;
}

static void comcerto_pin_select(struct comcerto_gpio *priv, u32 mask, u32 val)
{
	void __iomem *reg = priv->base + COMCERTO_GPIO_PIN_SELECT;

	guard(raw_spinlock_irqsave)(&priv->mux_lock);
	writel((readl(reg) & ~mask) | val, reg);
}

static int comcerto_set_mux(struct pinctrl_dev *pctldev, unsigned int function,
			    unsigned int group)
{
	const struct pingroup *grp = &comcerto_groups[group];
	u32 mask = 0;
	size_t i;

	for (i = 0; i < grp->npins; i++)
		mask |= BIT(grp->pins[i]);

	comcerto_pin_select(pinctrl_dev_get_drvdata(pctldev), mask, 0);
	return 0;
}

static int comcerto_gpio_request_enable(struct pinctrl_dev *pctldev,
					struct pinctrl_gpio_range *range,
					unsigned int pin)
{
	comcerto_pin_select(pinctrl_dev_get_drvdata(pctldev), BIT(pin), BIT(pin));
	return 0;
}

static const struct pinmux_ops comcerto_pinmux_ops = {
	.get_functions_count	= comcerto_get_functions_count,
	.get_function_name	= comcerto_get_function_name,
	.get_function_groups	= comcerto_get_function_groups,
	.set_mux		= comcerto_set_mux,
	.gpio_request_enable	= comcerto_gpio_request_enable,
	.strict			= true,
};

static const struct pinctrl_desc comcerto_pinctrl_desc = {
	.name		= "comcerto1000-pinctrl",
	.pins		= comcerto_pins,
	.npins		= ARRAY_SIZE(comcerto_pins),
	.pctlops	= &comcerto_pinctrl_ops,
	.pmxops		= &comcerto_pinmux_ops,
	.owner		= THIS_MODULE,
};

static int comcerto_gpio_probe(struct platform_device *pdev)
{
	struct gpio_generic_chip_config config;
	struct gpio_generic_chip *chip;
	struct device *dev = &pdev->dev;
	struct pinctrl_dev *pctldev;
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
	raw_spin_lock_init(&priv->mux_lock);

	pctldev = devm_pinctrl_register(dev, &comcerto_pinctrl_desc, priv);
	if (IS_ERR(pctldev))
		return dev_err_probe(dev, PTR_ERR(pctldev),
				     "failed to register pin controller\n");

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
	chip->gc.request = gpiochip_generic_request;
	chip->gc.free = gpiochip_generic_free;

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
