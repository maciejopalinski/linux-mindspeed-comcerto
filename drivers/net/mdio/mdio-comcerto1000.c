// SPDX-License-Identifier: GPL-2.0
/*
 * MDIO bus driver for the Mindspeed Comcerto 1000 Ethernet MAC.
 *
 * The MAC is a Cadence GEM core, so the MDIO block is bog-standard Cadence
 * (confirmed against the Zyxel/Mindspeed 2.6.33 source). Register window is
 * the GEM control block inside the EMAC (0x100de000 for EMAC0), which the DT
 * exposes as mdio@100de000:
 *
 *   NET_CONTROL (NCR)   +0x00  bit4 = MPE (management port enable)
 *   NET_CONFIG  (NCFGR) +0x04  bits18-20 = MDC clock divisor
 *   NET_STATUS  (NSR)   +0x08  bit2 = IDLE (op complete)
 *   PHY_MAN     (MAN)   +0x34  clause-22 MDIO frame
 *
 * Standalone (not folded into the MAC driver yet) so it can come up before
 * the gemac datapath exists — the AR8328 switch talks over this bus. It maps
 * the window non-exclusively (devm_ioremap, no request_mem_region) because
 * the GEM core registers are shared with the future datapath driver.
 */

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mii.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_mdio.h>
#include <linux/phy.h>
#include <linux/platform_device.h>

#define GEM_NCR			0x00
#define GEM_NCFGR		0x04
#define GEM_NSR			0x08
#define GEM_MAN			0x34

#define GEM_NCR_MPE		BIT(4)		/* management port enable */
#define GEM_NCFGR_MDC_MASK	(0x7 << 18)
#define GEM_NCFGR_MDC_DIV224	(7 << 18)	/* pclk/224 -> MDC <= 2.5 MHz */
#define GEM_NSR_IDLE		BIT(2)

/* clause-22 PHY maintenance frame */
#define GEM_MAN_SOF		(0x1 << 30)
#define GEM_MAN_RW_READ		(0x2 << 28)
#define GEM_MAN_RW_WRITE	(0x1 << 28)
#define GEM_MAN_PHY(a)		(((a) & 0x1f) << 23)
#define GEM_MAN_REG(r)		(((r) & 0x1f) << 18)
#define GEM_MAN_CODE		(0x2 << 16)
#define GEM_MAN_DATA(d)		((d) & 0xffff)

struct c1k_mdio {
	void __iomem *regs;
};

static int c1k_mdio_wait_idle(struct c1k_mdio *m)
{
	u32 v;

	return readl_poll_timeout(m->regs + GEM_NSR, v, v & GEM_NSR_IDLE,
				  10, 10000);
}

static int c1k_mdio_read(struct mii_bus *bus, int phy, int reg)
{
	struct c1k_mdio *m = bus->priv;
	int ret;

	ret = c1k_mdio_wait_idle(m);
	if (ret)
		return ret;

	writel(GEM_MAN_SOF | GEM_MAN_RW_READ | GEM_MAN_PHY(phy) |
	       GEM_MAN_REG(reg) | GEM_MAN_CODE, m->regs + GEM_MAN);

	ret = c1k_mdio_wait_idle(m);
	if (ret)
		return ret;

	return readl(m->regs + GEM_MAN) & 0xffff;
}

static int c1k_mdio_write(struct mii_bus *bus, int phy, int reg, u16 val)
{
	struct c1k_mdio *m = bus->priv;
	int ret;

	ret = c1k_mdio_wait_idle(m);
	if (ret)
		return ret;

	writel(GEM_MAN_SOF | GEM_MAN_RW_WRITE | GEM_MAN_PHY(phy) |
	       GEM_MAN_REG(reg) | GEM_MAN_CODE | GEM_MAN_DATA(val),
	       m->regs + GEM_MAN);

	return c1k_mdio_wait_idle(m);
}

/*
 * The Titanium-52 bootloader puts every AR8328 port into 802.1Q "secure" mode
 * and only undoes that on the way to its interactive prompt. After a flash
 * autoboot the switch therefore drops all traffic, and qca8k does not reset
 * the mode itself. Do it here, before the bus (and so qca8k) is registered.
 */
#define AR8328_PORTS			7
#define AR8328_PAGE_PHY			0x18
#define AR8328_PORT_LOOKUP_CTRL(p)	(0x660 + (p) * 0xc)
#define AR8328_LOOKUP_VLAN_MODE		GENMASK(9, 8)

static int c1k_mdio_ar8328_clear_vlan_mode(struct mii_bus *bus)
{
	int port, ret;

	/* 32-bit registers are paged and accessed as two 16-bit halves */
	ret = c1k_mdio_write(bus, AR8328_PAGE_PHY, 0,
			     AR8328_PORT_LOOKUP_CTRL(0) >> 9);
	if (ret)
		return ret;

	for (port = 0; port < AR8328_PORTS; port++) {
		u32 addr = AR8328_PORT_LOOKUP_CTRL(port);
		int phy = 0x10 | ((addr >> 6) & 0x7);
		int reg = (addr >> 1) & 0x1e;
		int lo, hi;

		lo = c1k_mdio_read(bus, phy, reg);
		if (lo < 0)
			return lo;
		hi = c1k_mdio_read(bus, phy, reg + 1);
		if (hi < 0)
			return hi;

		/* the switch latches the value on the high-half write */
		ret = c1k_mdio_write(bus, phy, reg,
				     lo & ~AR8328_LOOKUP_VLAN_MODE);
		if (ret)
			return ret;
		ret = c1k_mdio_write(bus, phy, reg + 1, hi);
		if (ret)
			return ret;
	}

	return 0;
}

static int c1k_mdio_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct device_node *sw;
	struct c1k_mdio *m;
	struct mii_bus *bus;
	struct resource *res;
	u32 ncfgr;
	int ret, i;

	bus = devm_mdiobus_alloc_size(&pdev->dev, sizeof(*m));
	if (!bus)
		return -ENOMEM;
	m = bus->priv;

	/* non-exclusive: the GEM core regs are shared with the datapath */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	m->regs = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!m->regs)
		return -ENOMEM;

	/* enable the management port, set a safe MDC divisor */
	writel(readl(m->regs + GEM_NCR) | GEM_NCR_MPE, m->regs + GEM_NCR);
	ncfgr = readl(m->regs + GEM_NCFGR);
	ncfgr = (ncfgr & ~GEM_NCFGR_MDC_MASK) | GEM_NCFGR_MDC_DIV224;
	writel(ncfgr, m->regs + GEM_NCFGR);

	bus->name = "comcerto1000-mdio";
	bus->priv = m;
	bus->read = c1k_mdio_read;
	bus->write = c1k_mdio_write;
	bus->parent = &pdev->dev;
	snprintf(bus->id, MII_BUS_ID_SIZE, "%s", dev_name(&pdev->dev));

	sw = of_get_compatible_child(np, "qca,qca8328");
	if (sw) {
		of_node_put(sw);
		ret = c1k_mdio_ar8328_clear_vlan_mode(bus);
		if (ret)
			dev_warn(&pdev->dev,
				 "failed to clear switch VLAN mode: %d\n", ret);
	}

	ret = of_mdiobus_register(bus, np);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, bus);

	/* bring-up aid: the AR8328's five ports answer as clause-22 PHYs, so
	 * a non-0xffff ID here proves MDIO + switch are alive. Delete later. */
	for (i = 0; i < 5; i++) {
		int id = c1k_mdio_read(bus, i, MII_PHYSID1);

		if (id > 0 && id != 0xffff)
			dev_info(&pdev->dev, "PHY@%d PHYID1=0x%04x\n", i, id);
	}

	return 0;
}

static void c1k_mdio_remove(struct platform_device *pdev)
{
	mdiobus_unregister(platform_get_drvdata(pdev));
}

static const struct of_device_id c1k_mdio_of_match[] = {
	{ .compatible = "mindspeed,comcerto1000-mdio" },
	{ }
};
MODULE_DEVICE_TABLE(of, c1k_mdio_of_match);

static struct platform_driver c1k_mdio_driver = {
	.probe	= c1k_mdio_probe,
	.remove	= c1k_mdio_remove,
	.driver	= {
		.name		= "comcerto1000-mdio",
		.of_match_table	= c1k_mdio_of_match,
	},
};
module_platform_driver(c1k_mdio_driver);

MODULE_DESCRIPTION("Mindspeed Comcerto 1000 MDIO bus");
MODULE_LICENSE("GPL");