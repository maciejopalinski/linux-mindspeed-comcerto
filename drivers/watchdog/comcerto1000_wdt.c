// SPDX-License-Identifier: GPL-2.0
/*
 * Mindspeed Comcerto 1000 watchdog driver
 *
 * The watchdog is an up-counter in the timer block. Reaching HIGH_BOUND while
 * it is enabled resets the SoC. Writing HIGH_BOUND restarts the count from 0,
 * so that is also how it is pinged. The counter itself never stops; CONTROL
 * only gates the reset.
 *
 * Restarting the board through the watchdog is left to timer-comcerto1000.c,
 * which has to work without this driver.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/watchdog.h>

#define WDT_HIGH_BOUND		0x00
#define WDT_CONTROL		0x04
#define WDT_CONTROL_ENABLE	BIT(0)
#define WDT_CURRENT_COUNT	0x08

#define WDT_DEFAULT_TIMEOUT	20	/* seconds, as the stock firmware */

struct c1k_wdt {
	struct watchdog_device wdd;
	void __iomem *base;
	unsigned long rate;
};

static unsigned int timeout;
module_param(timeout, uint, 0);
MODULE_PARM_DESC(timeout, "Watchdog timeout in seconds (default="
		 __MODULE_STRING(WDT_DEFAULT_TIMEOUT) ")");

static bool nowayout = WATCHDOG_NOWAYOUT;
module_param(nowayout, bool, 0);
MODULE_PARM_DESC(nowayout, "Watchdog cannot be stopped once started (default="
		 __MODULE_STRING(WATCHDOG_NOWAYOUT) ")");

static int c1k_wdt_ping(struct watchdog_device *wdd)
{
	struct c1k_wdt *wdt = watchdog_get_drvdata(wdd);
	u64 ticks = (u64)wdd->timeout * wdt->rate;

	/* The core pings for us if the timeout is longer than the counter. */
	writel(min_t(u64, ticks, U32_MAX), wdt->base + WDT_HIGH_BOUND);
	return 0;
}

static int c1k_wdt_start(struct watchdog_device *wdd)
{
	struct c1k_wdt *wdt = watchdog_get_drvdata(wdd);

	/* Restart the count first, it may already be past the new bound. */
	c1k_wdt_ping(wdd);
	writel(WDT_CONTROL_ENABLE, wdt->base + WDT_CONTROL);
	return 0;
}

static int c1k_wdt_stop(struct watchdog_device *wdd)
{
	struct c1k_wdt *wdt = watchdog_get_drvdata(wdd);

	writel(0, wdt->base + WDT_CONTROL);
	return 0;
}

static int c1k_wdt_set_timeout(struct watchdog_device *wdd, unsigned int t)
{
	wdd->timeout = t;
	if (watchdog_active(wdd))
		c1k_wdt_ping(wdd);
	return 0;
}

static unsigned int c1k_wdt_get_timeleft(struct watchdog_device *wdd)
{
	struct c1k_wdt *wdt = watchdog_get_drvdata(wdd);
	u32 bound = readl(wdt->base + WDT_HIGH_BOUND);
	u32 count = readl(wdt->base + WDT_CURRENT_COUNT);

	return count < bound ? (bound - count) / wdt->rate : 0;
}

static const struct watchdog_info c1k_wdt_info = {
	.identity	= "comcerto1000-wdt",
	.options	= WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING |
			  WDIOF_MAGICCLOSE,
};

static const struct watchdog_ops c1k_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= c1k_wdt_start,
	.stop		= c1k_wdt_stop,
	.ping		= c1k_wdt_ping,
	.set_timeout	= c1k_wdt_set_timeout,
	.get_timeleft	= c1k_wdt_get_timeleft,
};

static int c1k_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct watchdog_device *wdd;
	struct c1k_wdt *wdt;
	struct clk *clk;

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;

	wdt->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wdt->base))
		return PTR_ERR(wdt->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot get clock\n");

	wdt->rate = clk_get_rate(clk);
	if (!wdt->rate)
		return dev_err_probe(dev, -EINVAL, "clock rate is zero\n");

	wdd = &wdt->wdd;
	wdd->info = &c1k_wdt_info;
	wdd->ops = &c1k_wdt_ops;
	wdd->parent = dev;
	wdd->min_timeout = 1;
	wdd->max_hw_heartbeat_ms = div_u64((u64)U32_MAX * MSEC_PER_SEC,
					   wdt->rate);
	wdd->timeout = WDT_DEFAULT_TIMEOUT;
	watchdog_init_timeout(wdd, timeout, dev);
	watchdog_set_nowayout(wdd, nowayout);
	watchdog_set_drvdata(wdd, wdt);
	watchdog_stop_on_unregister(wdd);

	/* If the bootloader started it, keep it fed until userspace takes over. */
	if (readl(wdt->base + WDT_CONTROL) & WDT_CONTROL_ENABLE) {
		c1k_wdt_ping(wdd);
		set_bit(WDOG_HW_RUNNING, &wdd->status);
	}

	return devm_watchdog_register_device(dev, wdd);
}

static const struct of_device_id c1k_wdt_match[] = {
	{ .compatible = "mindspeed,comcerto1000-wdt" },
	{ }
};
MODULE_DEVICE_TABLE(of, c1k_wdt_match);

static struct platform_driver c1k_wdt_driver = {
	.probe	= c1k_wdt_probe,
	.driver	= {
		.name		= "comcerto1000-wdt",
		.of_match_table	= c1k_wdt_match,
	},
};
module_platform_driver(c1k_wdt_driver);

MODULE_DESCRIPTION("Mindspeed Comcerto 1000 watchdog");
MODULE_LICENSE("GPL");
