/*
 *  linux/arch/arm/mach-comcerto/comcerto-1000.c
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
#include <linux/mm.h>
#include <linux/init.h>
#include <asm/setup.h>
#include <asm/mach-types.h>
#include <asm/io.h>
#include <asm/sizes.h>
#include <asm/mach/arch.h>
#include <asm/mach/map.h>
#include <mach/hardware.h>
#include <mach/irq.h>
#include <mach/irqs.h>

/***********************************************************
 *   Virtual address Mapping                               *
 *                                                         *
 ***********************************************************/

static struct map_desc comcerto_io_desc[] __initdata = {
	{
		.virtual    = SDRAM_MSP_MEMORY_VADDR,
		.pfn        = __phys_to_pfn(SDRAM_MSP_MEMORY_PHY),
		.length     = SDRAM_MSP_MEMORY_SIZE,
		.type       = MT_DEVICE
	},
	{
		.virtual    = ARAM_MEMORY_VADDR,
		.pfn        = __phys_to_pfn(COMCERTO_AHB_ARAM_BASE),
		.length     = ARAM_MEMORY_SIZE,
		.type       = MT_DEVICE
	},
	{
		.virtual    = (ARAM_MEMORY_VADDR + 0x100000),
		.pfn        = __phys_to_pfn(COMCERTO_AHB_ARAM_BASE + 0x100000),
		.length     = ARAM_MEMORY_SIZE,
		.type       = MT_DEVICE
	},
	{
		.virtual    = ARAM_MEMORY_VADDR + 0x100000,
		.pfn        = __phys_to_pfn(COMCERTO_AHB_ARAM_BASE + 0x100000),
		.length     = ARAM_MEMORY_SIZE,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_TIMER_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_TIMER_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_GPIO_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_GPIO_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_UART0_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_UART0_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_UART1_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_UART1_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_SPI_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_SPI_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_I2C_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_I2C_BASE),
		.length     = SZ_16K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_INTC_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_INTC_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_CLK_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_CLK_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_EMAC0_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_EMAC0_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_EMAC1_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_EMAC1_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_ARAM_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_ARAM_BASE),
		.length     = SZ_4K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = APB_VADDR(COMCERTO_APB_EXPBUS_BASE),
		.pfn        = __phys_to_pfn(COMCERTO_APB_EXPBUS_BASE),
		.length     = SZ_64K,
		.type       = MT_DEVICE
	},
	{
		.virtual    = COMCERTO_IPSEC_VADDR_BASE,
		.pfn        = __phys_to_pfn(COMCERTO_AHB_IPSEC_BASE),
		.length     = SZ_1M,
		.type       = MT_DEVICE
	},
};

void __init device_map_io(void)
{
	iotable_init(comcerto_io_desc, ARRAY_SIZE(comcerto_io_desc));
}

/* IRQ configuration table */
static struct comcerto_irq_desc comcerto_irq_table[] __initdata = {
	{IRQ_EMAC0_BATCH,		handle_level_irq,			1},
	{IRQ_EMAC1_BATCH,		handle_level_irq,			2},
	{IRQ_ARAM,			comcerto_handle_secondary_level_irq,	3},
	{IRQ_PCIe0_EXT,			handle_level_irq,			4},
	{IRQ_PCIe1_EXT,			handle_level_irq,			5},
	{IRQ_PCIe0_INT,			comcerto_handle_secondary_level_irq,	6},
	{IRQ_PCIe1_INT,			comcerto_handle_secondary_level_irq,	7},
	{IRQ_USB0,			comcerto_handle_secondary_level_irq,	8},
	{STATUS_REG_1,			NULL,					9},
	{IRQ_PTP0,			handle_level_irq,			10},
	{IRQ_TIMER1,			comcerto_handle_secondary_level_irq,	11},
	{IRQ_TIMER3,			comcerto_handle_secondary_level_irq,	12},
	{IRQ_TIMER4,			comcerto_handle_secondary_level_irq,	13},
	{IRQ_TIMER5,			comcerto_handle_secondary_level_irq,	14},
	{IRQ_SPI,			comcerto_handle_secondary_level_irq,	15},
	{IRQ_EMAC0,			comcerto_handle_secondary_level_irq,	16},
	{IRQ_EMAC1,			comcerto_handle_secondary_level_irq,	17},
	{IRQ_IPSEC_WRAP,		handle_level_irq,			18},
	{IRQ_I2C,			comcerto_handle_secondary_level_irq,	19},
	{IRQ_CSP_PMU,			handle_level_irq,			-1},
	{IRQ_UART1,			comcerto_handle_secondary_level_irq,	-1},
	{IRQ_UART0,			comcerto_handle_secondary_level_irq,	-1},
	{IRQ_G2,			handle_level_irq,			-1},
	{IRQ_G1,			handle_level_irq,			-1},
	{IRQ_G0,			handle_level_irq,			-1},
	{IRQ_FPP,			handle_level_irq,			-1},
	{IRQ_CSPVED1RX,			handle_level_irq,			-1},
	{IRQ_CSPVED0RX,			handle_level_irq,			-1},
	{IRQ_SPDRV_ACP_REQ,		handle_level_irq,			-1},
	{IRQ_SPDRV_ACP_WORK_DONE,	handle_level_irq,			-1}
};

void __init device_irq_init(void)
{
	comcerto_irq_init(comcerto_irq_table, ARRAY_SIZE(comcerto_irq_table));
}

