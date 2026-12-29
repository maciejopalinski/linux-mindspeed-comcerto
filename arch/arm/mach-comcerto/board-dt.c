// SPDX-License-Identifier: GPL-2.0-only

#include <linux/init.h>
#include <linux/sizes.h>

#include <asm/mach/arch.h>
#include <asm/mach/map.h>

#ifdef CONFIG_DEBUG_LL
static struct map_desc comcerto_debug_io_desc[] __initdata = {
	{
		.virtual = CONFIG_DEBUG_UART_VIRT,
		.pfn = __phys_to_pfn(CONFIG_DEBUG_UART_PHYS),
		.length = SZ_4K,
		.type = MT_DEVICE,
	},
};

static void __init comcerto_map_io(void)
{
	iotable_init(comcerto_debug_io_desc, ARRAY_SIZE(comcerto_debug_io_desc));
}
#else
#define comcerto_map_io NULL
#endif

static const char *const comcerto_dt_compat[] = {
	"mindspeed,comcerto-1000",
	NULL,
};

DT_MACHINE_START(COMCERTO_DT, "Mindspeed Comcerto 1000")
	.map_io = comcerto_map_io,
	.dt_compat = comcerto_dt_compat,
MACHINE_END
