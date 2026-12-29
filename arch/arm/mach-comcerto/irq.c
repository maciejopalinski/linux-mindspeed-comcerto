/*
 *  linux/arch/arm/mach-comcerto/irq.c
 *
 *  Copyright (C) 2004-2008 Mindspeed Technologies, Inc.
 *  Copyright (c) 2010 Wind River Systems, Inc.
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

#include <linux/ptrace.h>
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/init.h>
#include <linux/kernel_stat.h>

#include <asm/irq.h>
#include <linux/io.h>
#include <asm/mach/irq.h>
#include <mach/hardware.h>

#include <mach/irq.h>
#include <mach/irqs.h>

spinlock_t comcerto_irq_lock;

static void comcerto_irq_mask_ack_0(unsigned int irq)
{
	comcerto_irq_mask_0(irq);
	comcerto_irq_ack_0(irq);
}

static void comcerto_irq_mask_ack_1(unsigned int irq)
{
	comcerto_irq_mask_1(irq);
	comcerto_irq_ack_1(irq);
}

static int comcerto_set_irq_type_0(unsigned int irq, unsigned int type)
{
	return 0;
}

static int comcerto_set_irq_type_1(unsigned int irq, unsigned int type)
{
	return 0;
}

static struct irq_chip comcerto_irq_chip_0 = {
	.name		= "Comcerto INTC0",
	.disable	= comcerto_irq_mask_0,
	.ack		= comcerto_irq_ack_0,
	.mask		= comcerto_irq_mask_0,
	.unmask		= comcerto_irq_unmask_0,
	.set_type	= comcerto_set_irq_type_0,
	.mask_ack	= comcerto_irq_mask_ack_0,
};

static struct irq_chip comcerto_irq_chip_1 = {
	.name		= "Comcerto INTC1",
	.disable	= comcerto_irq_mask_1,
	.ack		= comcerto_irq_ack_1,
	.mask		= comcerto_irq_mask_1,
	.unmask		= comcerto_irq_unmask_1,
	.set_type	= comcerto_set_irq_type_1,
	.mask_ack	= comcerto_irq_mask_ack_1,
};

void comcerto_handle_secondary_level_irq(unsigned int irq,
						struct irq_desc *desc)
{
	struct irqaction *action;
	irqreturn_t action_ret;

	raw_spin_lock(&desc->lock);
	desc->chip->mask(irq);

	if (unlikely(desc->status & IRQ_INPROGRESS))
		goto out_unlock;
	desc->status &= ~(IRQ_REPLAY | IRQ_WAITING);
	kstat_incr_irqs_this_cpu(irq, desc);
	/*
	 * If its disabled or no action available
	 * keep it masked and get out of here
	 */
	action = desc->action;
	if (unlikely(!action || (desc->status & IRQ_DISABLED))) {
		desc->status |= IRQ_PENDING;
		goto out_unlock;
	}

	desc->status |= IRQ_INPROGRESS;
	desc->status &= ~IRQ_PENDING;
	raw_spin_unlock(&desc->lock);

	action_ret = handle_IRQ_event(irq, action);
	if (!noirqdebug)
		note_interrupt(irq, desc, action_ret);

	raw_spin_lock(&desc->lock);
	desc->status &= ~IRQ_INPROGRESS;

	desc->chip->ack(irq);

	if (unlikely(desc->status & IRQ_ONESHOT))
		desc->status |= IRQ_MASKED;
	else if (!(desc->status & IRQ_DISABLED) && desc->chip->unmask)
		desc->chip->unmask(irq);
out_unlock:
	raw_spin_unlock(&desc->lock);
}

static u8 comcerto_status0_priorities[32] __initdata = {0, };

static __init void comcerto_irq_priority_set(unsigned int irq, unsigned int prio)
{
	unsigned int prio_reg, prio_shift, prio_mask, tmp;

	/* we store +1 priority to reserve zero for non-used slots */
	comcerto_status0_priorities[irq] = prio + 1;
	prio_reg = COMCERTO_INTC_CSP_PRTY_0 + 4 * (prio / 4);
	prio_shift = ((prio % 4) << 3);
	prio_mask = 0x1f << prio_shift;
	tmp = __raw_readl(prio_reg) & ~prio_mask;
	tmp |= irq << prio_shift;
	__raw_writel(tmp, prio_reg);
}

void __init comcerto_irq_status1_priority_set(unsigned char priority)
{
	int i;
	unsigned long flags;

	if ((priority & ~31) != 0)
		BUG();

	priority++;	/*  */

	spin_lock_irqsave(&comcerto_irq_lock, flags);

	/* look at all interrupts except STATUS1 and
	 * fix all priorities >= specified */
	for (i = 1; i < 32; i++)
		if (comcerto_status0_priorities[i] >= priority \
				&& comcerto_status0_priorities[i] > 0)
			comcerto_status0_priorities[i]++;

	comcerto_status0_priorities[0] = priority;

	/* program all non-zero priorities,
	 * don't forget to decrement priority value taken from array */
	for (i = 0; i < 32; i++)
		if (comcerto_status0_priorities[i] > 0)
			comcerto_irq_priority_set(i, comcerto_status0_priorities[i] - 1);

	spin_unlock_irqrestore(&comcerto_irq_lock, flags);
}

void __init comcerto_irq_init(struct comcerto_irq_desc *irq_table, int size)
{
	unsigned int irq;
	int i;

	spin_lock_init(&comcerto_irq_lock);

	/* mask all interrupts */
	__raw_writel(0, COMCERTO_INTC_CSP_IRQMASK_0);
	__raw_writel(0, COMCERTO_INTC_CSP_IRQMASK_1);

	for (i = 0; i < size; i++) {
		irq = irq_table[i].num;

		/* setup interrupt handler and priority */
		if (irq < 32) {
			/* All STATUS0 interrupts must be setup from
			 * the single table declared in comcerto-xxx.c
			 * file. Use description index as a priority.
			 */
			comcerto_irq_priority_set(irq, irq_table[i].prio);
			set_irq_chip(irq, &comcerto_irq_chip_0);
		} else
			set_irq_chip(irq, &comcerto_irq_chip_1);

		if (irq_table[i].handler != NULL) {
			set_irq_handler(irq, irq_table[i].handler);
			set_irq_flags(irq, IRQF_VALID);
		}
	}
}
