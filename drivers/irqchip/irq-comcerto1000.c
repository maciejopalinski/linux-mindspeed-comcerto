// SPDX-License-Identifier: GPL-2.0
/*
 * Mindspeed Comcerto 1000 interrupt controller driver
 *
 * Register map (from the Zyxel/Mindspeed 2.6.33 source, base 0x100A0000):
 *   bank 0: STATUS/CLEAR +0x00, ARM0 IRQ enable mask +0x08
 *   bank 1: STATUS/CLEAR +0x20, ARM0 IRQ enable mask +0x28
 *
 * Semantics confirmed from the vendor mask/unmask code:
 *   enable  : mask |=  bit        (a SET bit = enabled)
 *   disable : mask &= ~bit
 *   ack     : write bit to STATUS (write-1-to-clear)
 *
 * One hardware controller, two 32-bit banks, one output to the Linux core
 * (ARM0). hwirq is flat: 0..31 = bank0, 32..63 = bank1. (The second core
 * ARM1 has its own mask registers at +0x10/+0x30 which we never touch.)
 */

#include <linux/bitops.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdomain.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <asm/exception.h>	/* __exception_irq_entry */
#include <asm/irq.h>

#define C1K_NR_BANKS		2
#define C1K_IRQS		(C1K_NR_BANKS * 32)

/* per-bank register offsets, indexed [bank] */
static const u8 C1K_STATUS[C1K_NR_BANKS] = { 0x00, 0x20 };
static const u8 C1K_MASK[C1K_NR_BANKS]   = { 0x08, 0x28 };

struct c1k_intc {
	void __iomem		*base;
	struct irq_domain	*domain;
	raw_spinlock_t		lock;
};

static struct c1k_intc *c1k;

static inline u32 bank_of(irq_hw_number_t hw) { return hw >> 5; }
static inline u32 bit_of(irq_hw_number_t hw)  { return BIT(hw & 0x1f); }

static void c1k_irq_mask(struct irq_data *d)
{
	irq_hw_number_t hw = irqd_to_hwirq(d);
	void __iomem *m = c1k->base + C1K_MASK[bank_of(hw)];
	unsigned long flags;

	raw_spin_lock_irqsave(&c1k->lock, flags);
	writel_relaxed(readl_relaxed(m) & ~bit_of(hw), m);	/* clear = disable */
	raw_spin_unlock_irqrestore(&c1k->lock, flags);
}

static void c1k_irq_unmask(struct irq_data *d)
{
	irq_hw_number_t hw = irqd_to_hwirq(d);
	void __iomem *m = c1k->base + C1K_MASK[bank_of(hw)];
	unsigned long flags;

	raw_spin_lock_irqsave(&c1k->lock, flags);
	writel_relaxed(readl_relaxed(m) | bit_of(hw), m);	/* set = enable */
	raw_spin_unlock_irqrestore(&c1k->lock, flags);
}

static void c1k_irq_ack(struct irq_data *d)
{
	irq_hw_number_t hw = irqd_to_hwirq(d);

	/* write-1-to-clear the latched status bit */
	writel_relaxed(bit_of(hw), c1k->base + C1K_STATUS[bank_of(hw)]);
}

static struct irq_chip c1k_irq_chip = {
	.name		= "comcerto-intc",
	.irq_mask	= c1k_irq_mask,
	.irq_unmask	= c1k_irq_unmask,
	.irq_ack	= c1k_irq_ack,
};

static int c1k_irq_map(struct irq_domain *dom, unsigned int virq,
		       irq_hw_number_t hw)
{
	irq_set_chip_and_handler(virq, &c1k_irq_chip, handle_level_irq);
	irq_set_chip_data(virq, c1k);
	irq_set_probe(virq);
	return 0;
}

static const struct irq_domain_ops c1k_irq_domain_ops = {
	.xlate	= irq_domain_xlate_onecell,	/* #interrupt-cells = <1> */
	.map	= c1k_irq_map,
};

static void __exception_irq_entry c1k_handle(struct pt_regs *regs)
{
	int bank;

	for (bank = 0; bank < C1K_NR_BANKS; bank++) {
		u32 stat = readl_relaxed(c1k->base + C1K_STATUS[bank]) &
			   readl_relaxed(c1k->base + C1K_MASK[bank]);

		while (stat) {
			u32 bit = __ffs(stat);

			stat &= ~BIT(bit);
			generic_handle_domain_irq(c1k->domain, bank * 32 + bit);
		}
	}
}

static int __init c1k_intc_init(struct device_node *node,
				struct device_node *parent)
{
	int b;

	c1k = kzalloc(sizeof(*c1k), GFP_KERNEL);
	if (!c1k)
		return -ENOMEM;
	raw_spin_lock_init(&c1k->lock);

	c1k->base = of_iomap(node, 0);
	if (!c1k->base) {
		pr_err("comcerto-intc: cannot map registers\n");
		return -ENXIO;
	}

	/* disable every line, clear every stale status bit */
	for (b = 0; b < C1K_NR_BANKS; b++) {
		writel_relaxed(0x0, c1k->base + C1K_MASK[b]);
		writel_relaxed(~0x0, c1k->base + C1K_STATUS[b]);
	}

	c1k->domain = irq_domain_create_linear(of_fwnode_handle(node), C1K_IRQS,
					       &c1k_irq_domain_ops, c1k);
	if (!c1k->domain) {
		iounmap(c1k->base);
		return -ENOMEM;
	}

	set_handle_irq(c1k_handle);
	pr_info("comcerto-intc: %d IRQs, 2 banks @ %pOF\n", C1K_IRQS, node);
	return 0;
}

IRQCHIP_DECLARE(comcerto1000_intc, "mindspeed,comcerto1000-intc",
		c1k_intc_init);