/*
 * linux/arch/arm/mach-comcerto/board-c1kmfcn_evm.c
 *
 *  Copyright (C) 2004,2008 Mindspeed Technologies, Inc.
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
#include <linux/sched.h>
#include <linux/device.h>
#include <linux/serial_8250.h>
#include <asm/sizes.h>
#include <asm/setup.h>
#include <asm/mach-types.h>
#include <asm/io.h>
#include <asm/mach/arch.h>
#include <mach/hardware.h>

/* --------------------------------------------------------------------
 *  Serial interface
 * -------------------------------------------------------------------- */
static struct plat_serial8250_port comcerto_uart_data[] = {
	{
		.mapbase	= COMCERTO_APB_UART0_BASE,
		.membase	= (void *)APB_VADDR(COMCERTO_APB_UART0_BASE),
		.irq		= IRQ_UART0,
		.flags		= UPF_BOOT_AUTOCONF | UPF_SKIP_TEST,
		.iotype		= UPIO_MEM,
		.regshift	= 2,
		.uartclk	= COMCERTO_DEFAULTAHBCLK * 1000000,
	},
	{
		.flags		= 0,
	},
};

static struct platform_device comcerto_uart = {
	.name	= "serial8250",
	.id	= PLAT8250_DEV_PLATFORM,
	.dev	= {
		.platform_data	= comcerto_uart_data,
	},
};

static struct platform_device *comcerto_devices[] __initdata = {
	&comcerto_uart,
};

/************************************************************************
 *  Machine definition
 *
 ************************************************************************/
static void __init platform_map_io(void)
{
	device_map_io();
}

static void __init platform_irq_init(void)
{
	device_irq_init();
}

static void __init platform_init(void)
{
	platform_add_devices(comcerto_devices, ARRAY_SIZE(comcerto_devices));
}

MACHINE_START(COMCERTO, "Comcerto 1000 (Multifunction EVM)")
	/* Mindspeed Technologies Inc. */
	.phys_io	= COMCERTO_AHB_APB_BASE,
	.io_pg_offst	= ((COMCERTO_AHB_APB_BASE) >> 18) & 0xfffc,
	.boot_params	= COMCERTO_SDRAM_BASE + 0x100,
	.map_io		= platform_map_io,
	.init_irq	= platform_irq_init,
	.init_machine	= platform_init,
	.timer		= &comcerto_timer,
MACHINE_END
