/*
 *  arch/arm/mach-comcerto/include/mach/irq.h
 *
 *  Copyright (C) 2004,2008 Mindspeed Technologies, Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */
#ifndef __ASM_ARCH_IRQ_H
#define __ASM_ARCH_IRQ_H

#include <linux/irq.h>
#include <asm/io.h>

extern spinlock_t comcerto_irq_lock;
extern int noirqdebug;

struct comcerto_irq_desc {
	char num;
	irq_flow_handler_t handler;
	unsigned int prio;
};

void comcerto_handle_secondary_level_irq(unsigned int irq, struct irq_desc *);
void __init comcerto_irq_init(struct comcerto_irq_desc *irq_table, int size);

/* For all devices with priority support we provide a call to change STATUS1
 * priority from the EVM-specific code. Priority value should be in [0..31]
 * range.
 */
void __init comcerto_irq_status1_priority_set(unsigned char priority);

static inline u32 comcerto_irq_to_mask(unsigned int irq)
{
	return 1 << ((irq) & 0x1f);
}

static inline void comcerto_irq_mask_0(unsigned int irq)
{
	unsigned long flags;
	unsigned long mask;

	spin_lock_irqsave(&comcerto_irq_lock, flags);
	mask = __raw_readl(COMCERTO_INTC_CSP_IRQMASK_0);
	mask &= ~comcerto_irq_to_mask(irq);
	__raw_writel(mask, COMCERTO_INTC_CSP_IRQMASK_0);
	spin_unlock_irqrestore(&comcerto_irq_lock, flags);
}

static inline void comcerto_irq_mask_1(unsigned int irq)
{
	unsigned long flags;
	unsigned long mask;

	spin_lock_irqsave(&comcerto_irq_lock, flags);
	mask = __raw_readl(COMCERTO_INTC_CSP_IRQMASK_1);
	mask &= ~comcerto_irq_to_mask(irq);
	__raw_writel(mask, COMCERTO_INTC_CSP_IRQMASK_1);
	spin_unlock_irqrestore(&comcerto_irq_lock, flags);
}

static inline void comcerto_irq_mask(unsigned int irq)
{
	if (irq < 32)
		comcerto_irq_mask_0(irq);
	else
		comcerto_irq_mask_1(irq);
}

static inline void comcerto_irq_ack_0(unsigned int irq)
{
	__raw_writel(comcerto_irq_to_mask(irq), COMCERTO_INTC_STATUS_REG_0);
}

static inline void comcerto_irq_ack_1(unsigned int irq)
{
	__raw_writel(comcerto_irq_to_mask(irq), COMCERTO_INTC_STATUS_REG_1);
}

static inline void comcerto_irq_ack(unsigned int irq)
{
	if (irq < 32)
		comcerto_irq_ack_0(irq);
	else
		comcerto_irq_ack_1(irq);
}

static inline void comcerto_irq_unmask_0(unsigned int irq)
{
	unsigned long flags;
	unsigned long mask;

	spin_lock_irqsave(&comcerto_irq_lock, flags);
	mask = __raw_readl(COMCERTO_INTC_CSP_IRQMASK_0);
	mask |= comcerto_irq_to_mask(irq);
	__raw_writel(mask, COMCERTO_INTC_CSP_IRQMASK_0);
	spin_unlock_irqrestore(&comcerto_irq_lock, flags);
}

static inline void comcerto_irq_unmask_1(unsigned int irq)
{
	unsigned long flags;
	unsigned long mask;

	spin_lock_irqsave(&comcerto_irq_lock, flags);
	mask = __raw_readl(COMCERTO_INTC_CSP_IRQMASK_1);
	mask |= comcerto_irq_to_mask(irq);
	__raw_writel(mask, COMCERTO_INTC_CSP_IRQMASK_1);
	spin_unlock_irqrestore(&comcerto_irq_lock, flags);
}

static inline void comcerto_irq_unmask(unsigned int irq)
{
	if (irq < 32)
		comcerto_irq_unmask_0(irq);
	else
		comcerto_irq_unmask_1(irq);
}

static inline void comcerto_softirq_set(unsigned int irq)
{
	void *reg;

	if (irq < 32)
		reg = (void *)COMCERTO_INTC_SET_STATUS_REG_0;
	else
		reg = (void *)COMCERTO_INTC_SET_STATUS_REG_1;

	__raw_writel(comcerto_irq_to_mask(irq), reg);
}

static inline int comcerto_softirq_check(unsigned int irq)
{
	void *reg;

	if (irq < 32)
		reg = (void *)COMCERTO_INTC_STATUS_REG_0;
	else
		reg = (void *)COMCERTO_INTC_STATUS_REG_1;

	return __raw_readl(reg) & comcerto_irq_to_mask(irq) ? 1 : 0;
}

#endif /* __ASM_ARCH_IRQ_H */
