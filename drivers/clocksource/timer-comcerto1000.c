// SPDX-License-Identifier: GPL-2.0
/*
 * Mindspeed Comcerto 1000 timer driver
 *
 * Register map (from the Zyxel/Mindspeed 2.6.33 source, base 0x10050000):
 *   timer1 HIGH_BOUND   +0x08   timer1 CURRENT_COUNT +0x0C   (the tick)
 *   timer3 LOW_BOUND    +0x20   timer3 HIGH_BOUND    +0x24
 *   timer3 CTRL         +0x28   timer3 CURRENT_COUNT +0x2C   (clocksource)
 *   TIMER_IRQ_MASK      +0x48   (set bit t to enable timer t's IRQ)
 *   TIMER_STATUS/CLR    +0x50   (read status; write-1-to-clear)
 *
 * Counters are 30-bit (0x3FFFFFFF). timer1 counts up to HIGH_BOUND, fires
 * hwirq 30, and auto-restarts (so it's naturally periodic); oneshot is
 * emulated by masking its IRQ after one event, exactly as the vendor did.
 * Clock = AHB clock, 187.5 MHz nominal.
 */

#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/reboot.h>
#include <linux/sched_clock.h>

#define T1_HIGH_BOUND		0x08
#define T3_LOW_BOUND		0x20
#define T3_HIGH_BOUND		0x24
#define T3_CTRL			0x28
#define T3_CURRENT_COUNT	0x2c
#define TIMER_IRQ_MASK		0x48
#define TIMER_STATUS		0x50

/* watchdog, in the same block — used to reset the SoC (vendor arch_reset) */
#define WDT_HIGH_BOUND		0xd0
#define WDT_CONTROL		0xd4

#define T1_BIT			BIT(1)		/* COMCERTO_TIMER1 */
#define COUNTER_MASK		0x3fffffff	/* 30-bit */

static void __iomem *base;
static u32 tmr_rate;

/* ---------- clocksource: timer3, free-running ---------- */
static u64 notrace c1k_sched_read(void)
{
	return readl_relaxed(base + T3_CURRENT_COUNT) & COUNTER_MASK;
}

static int __init c1k_clocksource_init(void)
{
	/* CTRL = 0 is timer3's free-running mode (the vendor value). Writing
	 * bit0 was the bug: it stopped the clocksource from advancing, which
	 * froze ktime/sched_clock (sleep, printk timestamps) while the tick
	 * kept the box alive. Order: CTRL, LOW_BOUND = 0, HIGH_BOUND = full. */
	writel_relaxed(0, base + T3_CTRL);
	writel_relaxed(0, base + T3_LOW_BOUND);
	writel_relaxed(COUNTER_MASK, base + T3_HIGH_BOUND);

	sched_clock_register(c1k_sched_read, 30, tmr_rate);
	return clocksource_mmio_init(base + T3_CURRENT_COUNT, "comcerto-timer3",
				     tmr_rate, 300, 30, clocksource_mmio_readl_up);
}

/* ---------- clockevent: timer1 ---------- */
static inline void t1_irq_enable(bool on)
{
	u32 m = readl_relaxed(base + TIMER_IRQ_MASK);

	writel_relaxed(on ? (m | T1_BIT) : (m & ~T1_BIT), base + TIMER_IRQ_MASK);
}

static int c1k_set_next(unsigned long evt, struct clock_event_device *dev)
{
	writel_relaxed(evt & COUNTER_MASK, base + T1_HIGH_BOUND);
	t1_irq_enable(true);
	return 0;
}

static int c1k_set_periodic(struct clock_event_device *dev)
{
	writel_relaxed((tmr_rate / HZ) & COUNTER_MASK, base + T1_HIGH_BOUND);
	t1_irq_enable(true);
	return 0;
}

static int c1k_shutdown(struct clock_event_device *dev)
{
	t1_irq_enable(false);
	return 0;
}

static struct clock_event_device c1k_clockevent = {
	.name			= "comcerto-timer1",
	.features		= CLOCK_EVT_FEAT_PERIODIC | CLOCK_EVT_FEAT_ONESHOT,
	.rating			= 300,
	.set_next_event		= c1k_set_next,
	.set_state_periodic	= c1k_set_periodic,
	.set_state_oneshot	= c1k_shutdown,	/* armed later by set_next_event */
	.set_state_shutdown	= c1k_shutdown,
};

static irqreturn_t c1k_timer_isr(int irq, void *dev_id)
{
	struct clock_event_device *evt = dev_id;

	/* ack timer1's latched status */
	writel_relaxed(T1_BIT, base + TIMER_STATUS);

	/* emulate oneshot: silence it until the core reprograms */
	if (!clockevent_state_periodic(evt))
		t1_irq_enable(false);

	evt->event_handler(evt);
	return IRQ_HANDLED;
}

/* ---------- restart: kick the watchdog with an immediate timeout ---------- */
static int c1k_restart(struct notifier_block *nb, unsigned long mode, void *cmd)
{
	/* vendor arch_reset(): enable the WDT, then set its bound to 1 so it
	 * expires at once and resets the board. */
	writel_relaxed(0x1, base + WDT_CONTROL);
	writel_relaxed(0x1, base + WDT_HIGH_BOUND);
	mdelay(50);
	return NOTIFY_DONE;
}

static struct notifier_block c1k_restart_nb = {
	.notifier_call = c1k_restart,
	.priority = 128,
};

static int __init c1k_timer_init(struct device_node *node)
{
	struct clk *clk;
	int irq, ret;

	base = of_iomap(node, 0);
	if (!base)
		return -ENXIO;

	clk = of_clk_get(node, 0);
	if (!IS_ERR(clk)) {
		clk_prepare_enable(clk);
		tmr_rate = clk_get_rate(clk);
	} else {
		tmr_rate = 187500000;		/* AHB clock default */
	}

	/* Timer 0 belongs to the MSP; initialize only Linux's timer 1. */
	t1_irq_enable(false);
	writel_relaxed(T1_BIT, base + TIMER_STATUS);

	irq = irq_of_parse_and_map(node, 0);	/* IRQ_TIMER1 = hwirq 30 */
	if (!irq)
		return -EINVAL;

	ret = c1k_clocksource_init();
	if (ret)
		return ret;

	ret = request_irq(irq, c1k_timer_isr, IRQF_TIMER | IRQF_IRQPOLL,
			  "comcerto-timer1", &c1k_clockevent);
	if (ret)
		return ret;

	c1k_clockevent.cpumask = cpumask_of(0);
	c1k_clockevent.irq = irq;
	clockevents_config_and_register(&c1k_clockevent, tmr_rate, 1, COUNTER_MASK);

	if (register_restart_handler(&c1k_restart_nb))
		pr_warn("comcerto-timer: could not register restart handler\n");

	pr_info("comcerto-timer: %u Hz, tick on hwirq %d\n", tmr_rate, irq);
	return 0;
}

TIMER_OF_DECLARE(comcerto1000_timer, "mindspeed,comcerto1000-timer",
		 c1k_timer_init);