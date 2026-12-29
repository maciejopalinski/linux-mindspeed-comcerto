// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host controller for the Mindspeed Comcerto 1000.
 *
 * This first-generation driver supports enumeration and outbound MMIO. It
 * intentionally does not expose inbound DMA until the board's address
 * translations can be validated.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_pci.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>

#include "../pci.h"

#define C1000_CLK_DDR_PCIE_CTRL		0x18
#define C1000_CLK_PWR_DOWN		0x40
#define C1000_BLOCK_RESET		0x100
#define C1000_GPIO_SYSTEM_CONFIG	0x1c

#define C1000_PCIE_CLK_DIV_BYPASS	BIT(27)
#define C1000_PCIE_CLK_DIV_MASK		GENMASK(11, 8)
#define C1000_PCIE_CLK_MUX_SEL		BIT(1)
#define C1000_PCIE_REFCLK_NP_PD		BIT(6)
#define C1000_PCIE1_AHBCLK_PD		BIT(15)
#define C1000_PCIE0_AHBCLK_PD		BIT(14)
#define C1000_PCIE1_REF_RST		BIT(9)
#define C1000_PCIE0_REF_RST		BIT(8)
#define C1000_PCIE1_AHB_RST		BIT(7)
#define C1000_PCIE0_AHB_RST		BIT(6)
#define C1000_PCIE_REFCLK_SRC		BIT(12)

#define C1000_PCIE_SUBSYS_CTRL		0x00
#define C1000_PCIE_INT_RAW_STATUS	0x08
#define C1000_PCIE_CH0_DMA_CTRL		0x90
#define C1000_PCIE_CH1_DMA_CTRL		0xc0
#define C1000_PCIE_DMA_CTRL		0x8c
#define C1000_PCIE_PEX_CFG1		0xd8
#define C1000_PCIE_PEX_CFG3		0xe0
#define C1000_PCIE_PEX_ERROR_STATUS	0xe4
#define C1000_PCIE_PEX_IP_BASE		0x1000
#define C1000_PCIE_PEX_IP_COMMAND_STATUS	(C1000_PCIE_PEX_IP_BASE + 0x04)

#define C1000_PCIE_CH0_REMOTE_LOW	0x00
#define C1000_PCIE_CH0_REMOTE_HIGH	0x04
#define C1000_PCIE_CH0_START		0x0c
#define C1000_PCIE_CH0_WRITE		0x10
#define C1000_PCIE_CH0_READ		0x14
#define C1000_PCIE_CH0_STATUS		0x18
#define C1000_PCIE_CH1_REMOTE_LOW	0x20
#define C1000_PCIE_CH1_REMOTE_HIGH	0x24
#define C1000_PCIE_CH1_START		0x2c

#define C1000_PCIE_CTL_ENDPOINT_MODE	BIT(0)
#define C1000_PCIE_CTL_RW1C		BIT(1)
#define C1000_PCIE_IRQ_LINK_UP		BIT(8)
#define C1000_PCIE_IRQ_LINK_DOWN	BIT(9)
#define C1000_PCIE_DMA_REQUESTER_ENABLE	BIT(0)
#define C1000_PCIE_DMA_COMPLETER_ENABLE	BIT(1)
#define C1000_PCIE_PEX_CFG1_BAR_MATCH	BIT(31)
#define C1000_PCIE_PEX_ERR_LTSSM(v)	FIELD_GET(GENMASK(31, 24), (v))
#define C1000_PCIE_CH_START		BIT(20)
#define C1000_PCIE_CH_TYPE(v)		(((v) & 0xf) << 5)
#define C1000_PCIE_CH_WRITE		BIT(4)
#define C1000_PCIE_CH_SIMPLE		BIT(0)
#define C1000_PCIE_CH_TYPE_MEM32	0
#define C1000_PCIE_CH_TYPE_CFG0		3
#define C1000_PCIE_CH_TYPE_CFG1		4
#define C1000_PCIE_CH_STATUS_BUSY	BIT(0)
#define C1000_PCIE_CH_STATUS_CODE(v)	FIELD_GET(GENMASK(3, 1), (v))
#define C1000_PCIE_CH_WEIGHT(v)		(((v) & 0xf) << 8)
#define C1000_PCIE_CH_QUEUE_FLUSH	BIT(0)

#define C1000_PCIE_PHY_MPLL_CTRL	0x0c
#define C1000_PCIE_PHY_TX_LEVEL		0x14
#define C1000_PCIE_PHY_LANE0_TX		0x18
#define C1000_PCIE_PHY_LANE1_TX		0x1c
#define C1000_PCIE_PHY_TECH_CTRL	0x2c
#define C1000_PCIE_PHY_PCS_CTRL		0x38

#define C1000_PCIE_MEM_SIZE		SZ_256M
#define C1000_PCIE_CONFIG_TIMEOUT_US	1000
#define C1000_PCIE_LINK_TIMEOUT_US	100000

struct c1000_pcie {
	struct device *dev;
	void __iomem *ctrl;
	void __iomem *cmd;
	struct regmap *clock_map;
	struct regmap *gpio_map;
	struct regmap *phy_map;
	struct resource mem;
	struct resource busn;
	spinlock_t config_lock;
	u32 port;
	u32 bus_start;
	u32 bus_end;
	bool link_up;
};

static DEFINE_MUTEX(c1000_pcie_clock_lock);
static bool c1000_pcie_phy_initialized;

static int c1000_pcie_config_xfer(struct c1000_pcie *pcie,
				  struct pci_bus *bus, unsigned int devfn,
				  int where, int size, u32 *value, bool write)
{
	u32 status, byte_enables, start;
	unsigned long flags;
	unsigned int offset = where & 3;
	int ret;

	if (where < 0 || where > PCI_CFG_SPACE_EXP_SIZE - sizeof(u32) ||
	    (size != 1 && size != 2 && size != 4) || offset + size > 4)
		return PCIBIOS_BAD_REGISTER_NUMBER;

	if (!pcie->link_up || (bus->number == pcie->bus_start &&
			       PCI_SLOT(devfn) != 0)) {
		if (!write)
			*value = U32_MAX;
		return PCIBIOS_DEVICE_NOT_FOUND;
	}

	if (write && where == PCI_COMMAND)
		*value &= ~PCI_COMMAND_MASTER;

	byte_enables = ((1U << size) - 1) << offset;
	start = C1000_PCIE_CH_START |
		((bus->number == pcie->bus_start) ?
		 C1000_PCIE_CH_TYPE(C1000_PCIE_CH_TYPE_CFG0) :
		 C1000_PCIE_CH_TYPE(C1000_PCIE_CH_TYPE_CFG1)) |
		(byte_enables << 12) | C1000_PCIE_CH_SIMPLE;
	if (write)
		start |= C1000_PCIE_CH_WRITE;

	spin_lock_irqsave(&pcie->config_lock, flags);
	writel((bus->number << 24) | (devfn << 16) | (where & 0xffc),
	       pcie->cmd + C1000_PCIE_CH0_REMOTE_LOW);
	writel(0, pcie->cmd + C1000_PCIE_CH0_REMOTE_HIGH);
	if (write)
		writel(*value << (offset * 8), pcie->cmd + C1000_PCIE_CH0_WRITE);
	writel(start, pcie->cmd + C1000_PCIE_CH0_START);

	ret = readl_poll_timeout_atomic(pcie->cmd + C1000_PCIE_CH0_STATUS,
					status,
					!(status & C1000_PCIE_CH_STATUS_BUSY),
					1, C1000_PCIE_CONFIG_TIMEOUT_US);
	if (!ret && C1000_PCIE_CH_STATUS_CODE(status))
		ret = -ENODEV;
	if (!ret && !write) {
		u32 mask = size == 4 ? U32_MAX : (1U << (size * 8)) - 1;

		*value = (readl(pcie->cmd + C1000_PCIE_CH0_READ) >>
			  (offset * 8)) & mask;
	}
	spin_unlock_irqrestore(&pcie->config_lock, flags);

	if (ret) {
		if (!write)
			*value = U32_MAX;
		if (ret == -ETIMEDOUT)
			dev_err_ratelimited(pcie->dev,
					    "port %u config transaction timed out\n",
					    pcie->port);
		return PCIBIOS_DEVICE_NOT_FOUND;
	}

	return PCIBIOS_SUCCESSFUL;
}

static int c1000_pcie_read_config(struct pci_bus *bus, unsigned int devfn,
				  int where, int size, u32 *value)
{
	struct c1000_pcie *pcie = bus->sysdata;

	return c1000_pcie_config_xfer(pcie, bus, devfn, where, size, value,
				      false);
}

static int c1000_pcie_write_config(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 value)
{
	struct c1000_pcie *pcie = bus->sysdata;

	return c1000_pcie_config_xfer(pcie, bus, devfn, where, size, &value,
				      true);
}

static struct pci_ops c1000_pcie_ops = {
	.read = c1000_pcie_read_config,
	.write = c1000_pcie_write_config,
};

static int c1000_pcie_phy_init(struct c1000_pcie *pcie, bool external_refclk)
{
	u32 mpll;
	int ret;

	if (external_refclk)
		mpll = (2 << 1) | (1 << 3) | (5 << 5);
	else
		mpll = 4 << 5;

	ret = regmap_write(pcie->phy_map, C1000_PCIE_PHY_MPLL_CTRL, mpll);
	if (ret)
		return ret;
	ret = regmap_write(pcie->phy_map, C1000_PCIE_PHY_TECH_CTRL, BIT(2));
	if (ret)
		return ret;
	ret = regmap_write(pcie->phy_map, C1000_PCIE_PHY_TX_LEVEL, 0xa);
	if (ret)
		return ret;
	ret = regmap_write(pcie->phy_map, C1000_PCIE_PHY_LANE0_TX, 0xb << 2);
	if (ret)
		return ret;
	ret = regmap_write(pcie->phy_map, C1000_PCIE_PHY_LANE1_TX, 0xb << 2);
	if (ret)
		return ret;

	return regmap_write(pcie->phy_map, C1000_PCIE_PHY_PCS_CTRL, 0);
}

static int c1000_pcie_clock_init(struct c1000_pcie *pcie)
{
	u32 reset_mask, clock_mask, gpio_config;
	bool external_refclk;
	int ret;

	reset_mask = pcie->port ? C1000_PCIE1_REF_RST | C1000_PCIE1_AHB_RST :
		C1000_PCIE0_REF_RST | C1000_PCIE0_AHB_RST;
	clock_mask = pcie->port ? C1000_PCIE1_AHBCLK_PD :
		C1000_PCIE0_AHBCLK_PD;

	ret = regmap_read(pcie->gpio_map, C1000_GPIO_SYSTEM_CONFIG,
			  &gpio_config);
	if (ret)
		return ret;
	external_refclk = !!(gpio_config & C1000_PCIE_REFCLK_SRC);

	ret = regmap_update_bits(pcie->clock_map, C1000_BLOCK_RESET,
				 reset_mask, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(pcie->clock_map, C1000_CLK_PWR_DOWN,
				 clock_mask, 0);
	if (ret)
		return ret;
	if (external_refclk) {
		ret = regmap_update_bits(pcie->clock_map, C1000_CLK_PWR_DOWN,
					 C1000_PCIE_REFCLK_NP_PD,
					 C1000_PCIE_REFCLK_NP_PD);
		if (ret)
			return ret;
	} else {
		ret = regmap_update_bits(pcie->clock_map, C1000_CLK_PWR_DOWN,
					 C1000_PCIE_REFCLK_NP_PD, 0);
		if (ret)
			return ret;
	}

	if (!external_refclk) {
		ret = regmap_update_bits(pcie->clock_map,
					 C1000_CLK_DDR_PCIE_CTRL,
					 C1000_PCIE_CLK_DIV_MASK |
					 C1000_PCIE_CLK_DIV_BYPASS |
					 C1000_PCIE_CLK_MUX_SEL,
					 4 << 8);
		if (ret)
			return ret;
	}

	ret = regmap_update_bits(pcie->clock_map, C1000_BLOCK_RESET,
				 reset_mask, reset_mask);
	if (ret)
		return ret;

	usleep_range(1000, 2000);
	mutex_lock(&c1000_pcie_clock_lock);
	ret = 0;
	if (!c1000_pcie_phy_initialized) {
		ret = c1000_pcie_phy_init(pcie, external_refclk);
		if (!ret)
			c1000_pcie_phy_initialized = true;
	}
	mutex_unlock(&c1000_pcie_clock_lock);

	return ret;
}

static int c1000_pcie_setup_controller(struct c1000_pcie *pcie)
{
	u32 value, ltssm;
	int ret;

	value = readl(pcie->ctrl + C1000_PCIE_SUBSYS_CTRL);
	if (value & C1000_PCIE_CTL_ENDPOINT_MODE) {
		dev_info(pcie->dev, "port %u is configured for endpoint mode\n",
			 pcie->port);
		return -ENODEV;
	}

	writel(value | C1000_PCIE_CTL_RW1C,
	       pcie->ctrl + C1000_PCIE_SUBSYS_CTRL);
	writel(0, pcie->ctrl + C1000_PCIE_PEX_CFG3);
	value = readl(pcie->ctrl + C1000_PCIE_PEX_IP_COMMAND_STATUS);
	value |= PCI_COMMAND_MASTER | PCI_COMMAND_MEMORY;
	writel(value, pcie->ctrl + C1000_PCIE_PEX_IP_COMMAND_STATUS);
	value = readl(pcie->ctrl + C1000_PCIE_PEX_CFG1);
	writel(value & ~C1000_PCIE_PEX_CFG1_BAR_MATCH,
	       pcie->ctrl + C1000_PCIE_PEX_CFG1);

	writel(C1000_PCIE_CH_WEIGHT(4) | C1000_PCIE_CH_QUEUE_FLUSH,
	       pcie->ctrl + C1000_PCIE_CH0_DMA_CTRL);
	writel(C1000_PCIE_CH_WEIGHT(4) | C1000_PCIE_CH_QUEUE_FLUSH,
	       pcie->ctrl + C1000_PCIE_CH1_DMA_CTRL);
	writel(pcie->mem.start & 0xf0000000,
	       pcie->cmd + C1000_PCIE_CH1_REMOTE_LOW);
	writel(0, pcie->cmd + C1000_PCIE_CH1_REMOTE_HIGH);
	writel(C1000_PCIE_CH_START |
	       C1000_PCIE_CH_TYPE(C1000_PCIE_CH_TYPE_MEM32),
	       pcie->cmd + C1000_PCIE_CH1_START);

	value = readl(pcie->ctrl + C1000_PCIE_DMA_CTRL);
	value &= ~C1000_PCIE_DMA_COMPLETER_ENABLE;
	writel(value | C1000_PCIE_DMA_REQUESTER_ENABLE,
	       pcie->ctrl + C1000_PCIE_DMA_CTRL);

	writel(C1000_PCIE_IRQ_LINK_UP | C1000_PCIE_IRQ_LINK_DOWN,
	       pcie->ctrl + C1000_PCIE_INT_RAW_STATUS);
	ret = readl_poll_timeout(pcie->ctrl + C1000_PCIE_PEX_ERROR_STATUS,
				 value,
				 ((readl(pcie->ctrl +
					 C1000_PCIE_INT_RAW_STATUS) &
				   C1000_PCIE_IRQ_LINK_UP) ||
				  C1000_PCIE_PEX_ERR_LTSSM(value) >= 0x16),
				 1000, C1000_PCIE_LINK_TIMEOUT_US);
	ltssm = C1000_PCIE_PEX_ERR_LTSSM(value);
	pcie->link_up = !ret;
	if (pcie->link_up)
		dev_info(pcie->dev, "port %u link up (LTSSM 0x%02x)\n",
			 pcie->port, ltssm);
	else
		dev_info(pcie->dev, "port %u has no link (LTSSM 0x%02x)\n",
			 pcie->port, ltssm);

	return 0;
}

static int c1000_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pci_host_bridge *bridge;
	struct c1000_pcie *pcie;
	u32 bus_range[2];
	int domain, ret;

	bridge = devm_pci_alloc_host_bridge(dev, sizeof(*pcie));
	if (!bridge)
		return -ENOMEM;

	pcie = pci_host_bridge_priv(bridge);
	pcie->dev = dev;
	spin_lock_init(&pcie->config_lock);

	ret = of_property_read_u32(dev->of_node, "mindspeed,port-id",
				   &pcie->port);
	if (ret)
		return ret;
	if (pcie->port > 1)
		return dev_err_probe(dev, -EINVAL, "invalid port id\n");

	ret = of_property_read_u32_array(dev->of_node, "bus-range",
					 bus_range, ARRAY_SIZE(bus_range));
	if (ret)
		return dev_err_probe(dev, ret, "missing or invalid bus-range\n");
	if (bus_range[0] > bus_range[1] || bus_range[1] > 0xff)
		return dev_err_probe(dev, -EINVAL, "invalid bus-range\n");
	pcie->bus_start = bus_range[0];
	pcie->bus_end = bus_range[1];

	pcie->ctrl = devm_platform_ioremap_resource_byname(pdev, "control");
	if (IS_ERR(pcie->ctrl))
		return PTR_ERR(pcie->ctrl);
	pcie->cmd = devm_platform_ioremap_resource_byname(pdev, "command");
	if (IS_ERR(pcie->cmd))
		return PTR_ERR(pcie->cmd);

	pcie->clock_map = syscon_regmap_lookup_by_phandle(dev->of_node,
							 "mindspeed,clock-syscon");
	if (IS_ERR(pcie->clock_map))
		return dev_err_probe(dev, PTR_ERR(pcie->clock_map),
				     "failed to get clock syscon\n");
	pcie->gpio_map = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mindspeed,gpio-syscon");
	if (IS_ERR(pcie->gpio_map))
		return dev_err_probe(dev, PTR_ERR(pcie->gpio_map),
				     "failed to get GPIO syscon\n");
	pcie->phy_map = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "mindspeed,phy-syscon");
	if (IS_ERR(pcie->phy_map))
		return dev_err_probe(dev, PTR_ERR(pcie->phy_map),
				     "failed to get PCIe PHY syscon\n");

	pcie->mem.start = pcie->port ? 0x50000000 : 0x40000000;
	pcie->mem.end = pcie->mem.start + C1000_PCIE_MEM_SIZE - 1;
	pcie->mem.flags = IORESOURCE_MEM;
	pcie->mem.name = dev_name(dev);
	ret = devm_request_resource(dev, &iomem_resource, &pcie->mem);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reserve PCIe memory window\n");

	pcie->busn.start = pcie->bus_start;
	pcie->busn.end = pcie->bus_end;
	pcie->busn.flags = IORESOURCE_BUS;
	pcie->busn.name = dev_name(dev);
	pci_add_resource(&bridge->windows, &pcie->mem);
	pci_add_resource(&bridge->windows, &pcie->busn);

	ret = c1000_pcie_clock_init(pcie);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize PCIe clocks/PHY\n");
	ret = c1000_pcie_setup_controller(pcie);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize PCIe controller\n");

	domain = of_get_pci_domain_nr(dev->of_node);
	bridge->domain_nr = domain < 0 ? 0 : domain;
	bridge->busnr = pcie->bus_start;
	bridge->ops = &c1000_pcie_ops;
	bridge->sysdata = pcie;
	bridge->no_ext_tags = true;
	bridge->msi_domain = false;

	dev_info(dev, "PCIe port %u host bridge, domain %d, buses %02x-%02x\n",
		 pcie->port, bridge->domain_nr, pcie->bus_start, pcie->bus_end);
	return pci_host_probe(bridge);
}

static const struct of_device_id c1000_pcie_of_match[] = {
	{ .compatible = "mindspeed,comcerto1000-pcie" },
	{ }
};
MODULE_DEVICE_TABLE(of, c1000_pcie_of_match);

static struct platform_driver c1000_pcie_driver = {
	.probe = c1000_pcie_probe,
	.driver = {
		.name = "comcerto1000-pcie",
		.of_match_table = c1000_pcie_of_match,
	},
};
builtin_platform_driver(c1000_pcie_driver);

MODULE_DESCRIPTION("Mindspeed Comcerto 1000 PCIe host controller");
MODULE_LICENSE("GPL");
