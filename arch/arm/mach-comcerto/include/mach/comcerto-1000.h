/*
 *  arch/arm/mach-comcerto/include/mach/comcerto-1000.h
 *
 *  Copyright (C) 2008 Mindspeed Technologies, Inc.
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

#ifndef __ASM_ARCH_COMCERTO1000_H__
#define __ASM_ARCH_COMCERTO1000_H__

#define COMCERTO_DEFAULTAHBCLK          187 /* MHz */
#define COMCERTO_PHYCLK			250 /* MHz */
#define COMCERTO_ARMCLK			650 /* MHz */

/***** Physical address of IO on APB Bus *****/

/*	0x001F0000 Reserved*/
#define COMCERTO_APB_MDMA_BASE			0x101E0000
#define COMCERTO_APB_TDMA2_BASE			0x101D0000
/*	0x101B0000 --> 0x101C0000 Reserved*/
#define COMCERTO_APB_EXPBUS_BASE		0x101A0000
#define COMCERTO_APB_EMAC1_BASE			0x10190000
/*	0x10100000 --> 0x00180000 Reserved*/
#define COMCERTO_APB_ARAM_BASE			0x100F0000
/*	0x100E0000 Reserved*/
#define COMCERTO_APB_EMAC0_BASE			0x100D0000
/*	0x100C0000 Reserved*/
#define COMCERTO_APB_CLK_BASE			0x100B0000
#define COMCERTO_APB_INTC_BASE			0x100A0000
#define COMCERTO_APB_I2C_BASE			0x1009C000
#define COMCERTO_APB_SPI_BASE			0x10098000
#define COMCERTO_APB_UART1_BASE			0x10094000
#define COMCERTO_APB_UART0_BASE			0x10090000
/*	0x10080000 Reserved*/
#define COMCERTO_APB_GPIO_BASE			0x10070000
#define COMCERTO_APB_PCIePHY_BASE		0x10060000
#define COMCERTO_APB_TIMER_BASE			0x10050000
#define COMCERTO_APB_AHB_BASE			0x10040000
#define COMCERTO_APB_PCIe1_BASE			0x10030000
#define COMCERTO_APB_TDMA_BASE			0x10020000
#define COMCERTO_APB_PCIe0_BASE			0x10010000
#define COMCERTO_APB_TDM_BASE			0x10000000

/***** Physical address on AHB Bus *****/
#define COMCERTO_AHB_HIGHMEMDDR_BASE		0xFFFF0000
#define COMCERTO_AHB_DDR_BASE			0x80000000
#define COMCERTO_AHB_PCIe1_BASE			0x50000000
#define COMCERTO_AHB_PCIe0_BASE			0x40000000
#define COMCERTO_AHB_EXP_BASE			0x20000000
#define COMCERTO_AHB_PCIe1CMD_BASE		0x11410000
#define COMCERTO_AHB_PCIe0CMD_BASE		0x11400000
#define COMCERTO_AHB_IBR_BASE			0x11000000
#define COMCERTO_AHB_APB_BASE			0x10000000
#define COMCERTO_AHB_USB0_BASE			0x0F000000
#define COMCERTO_AHB_IPSEC_BASE			0x0E000000
#define COMCERTO_AHB_DDRCONFIG_BASE		0x0D000000
#define COMCERTO_AHB_ARAM_BASE			0x0A000000

/* Physical addresses of memories */
#define COMCERTO_SDRAM_BASE                     (COMCERTO_AHB_DDR_BASE + SZ_8M)
#define ARAM_MEMORY_SIZE                        SZ_128K
#define SDRAM_MSP_MEMORY_PHY                    COMCERTO_AHB_DDR_BASE
#define SDRAM_MSP_MEMORY_SIZE                   SZ_8M

#define IO_SPACE_LIMIT                          0

/*
 * Virtual address mapping
 */
#define SDRAM_MSP_MEMORY_VADDR		0xf0000000
#define ARAM_MEMORY_VADDR		0xfa000000
#define COMCERTO_PCIe0CMD_VADDR_BASE	0xfa020000
#define COMCERTO_PCIe1CMD_VADDR_BASE	0xfa030000
#define COMCERTO_IPSEC_VADDR_BASE	0xfb000000
#define APB_VADDR_BASE			0xfc000000	/* VA of IO on APB bus */

#define APB_VADDR(x)            ((x) - COMCERTO_AHB_APB_BASE + APB_VADDR_BASE)

#include <mach/comcerto-1000/timer.h>
#include <mach/comcerto-1000/intr.h>

#endif
