/*
 *  arch/arm/mach-comcerto/include/mach/comcerto-1000/irqs.h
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
#ifndef __COMCERTO_IRQS_H__
#define __COMCERTO_IRQS_H__

/* INTC0 32 First IRQs*/
#define IRQ_TIMER0			31
#define IRQ_TIMER1			30
#define IRQ_TIMER2			29
#define IRQ_TIMER3			28
#define IRQ_TIMER4			27
#define IRQ_TIMER5			26
/*	#define IRQ_Reserved		25*/
#define IRQ_EMAC1_BATCH			24
#define IRQ_EMAC0_BATCH			23
#define IRQ_ARAM			22
#define IRQ_I2C				21
#define IRQ_THERMAL			20
#define IRQ_HWFAULT			19
#define IRQ_DDRC			18
#define IRQ_PCIe1_INT			17
#define IRQ_PCIe1_EXT			16
#define IRQ_PCIe0_INT			15
#define IRQ_PCIe0_EXT			14
#define IRQ_MDMA1			13
#define IRQ_MDMA0			12
#define IRQ_SPI				11
#define IRQ_IPSEC_CORE			10
#define IRQ_IPSEC_WRAP			9
#define IRQ_TDMA			8
#define IRQ_EMAC1			7
#define IRQ_EMAC0			6
#define IRQ_USB0			5
#define IRQ_TDM_TIMER			4
#define IRQ_PTP2			3
#define IRQ_PTP1			2
#define IRQ_PTP0			1
#define STATUS_REG_1			0

/* INTC1 32 next IRQs*/
/*	#define IRQ_Reserved		31*/
/*	#define IRQ_Reserved		30*/
/*	#define IRQ_Reserved		29*/
#define IRQ_TDMA_TxAHBErr		(28 + 32)
#define IRQ_TDMA_RxAHBErr		(27 + 32)
#define IRQ_UART1			(26 + 32)
#define IRQ_CSP_HIDRV			(25 + 32)
#define IRQ_CSPVED1TX			(24 + 32)
#define IRQ_CSPVED1RX			(23 + 32)
#define IRQ_CSPVED0TX			(22 + 32)
#define IRQ_CSPVED0RX			(21 + 32)
#define IRQ_TOHOST			(20 + 32)
#define IRQ_FROMHOST			(19 + 32)
#define IRQ_MSP_PMU			(18 + 32)
#define IRQ_CSP_PMU			(17 + 32)
/*	#define IRQ_Reserved		16*/
/*	#define IRQ_Reserved		15*/
/*	#define IRQ_Reserved		14*/
#define IRQ_SPDRV_ACP_REQ		(13 + 32)
#define IRQ_SPDRV_ACP_WORK_DONE		(12 + 32)
#define IRQ_VED				(11 + 32)
#define IRQ_TDMA_IND			(10 + 32)
#define IRQ_UART0			(9 + 32)
#define IRQ_G7				(8 + 32)
#define IRQ_G6				(7 + 32)
#define IRQ_G5				(6 + 32)
#define IRQ_G4				(5 + 32)
#define IRQ_G3				(4 + 32)
#define IRQ_G2				(3 + 32)
#define IRQ_G1				(2 + 32)
#define IRQ_G0				(1 + 32)
#define STATUS_REG_0			(0 + 32)

/* Software decoded interrupts used by PCIE */
#define IRQ_PCIE0_MSI0			64
#define IRQ_PCIE0_MSI1			65
#define IRQ_PCIE0_MSI2			66
#define IRQ_PCIE0_MSI3			67

#define IRQ_PCIE0_INTA			68
#define IRQ_PCIE0_INTB			69
#define IRQ_PCIE0_INTC			70
#define IRQ_PCIE0_INTD			71

#define IRQ_PCIE1_MSI0			72
#define IRQ_PCIE1_MSI1			73
#define IRQ_PCIE1_MSI2			74
#define IRQ_PCIE1_MSI3			75

#define IRQ_PCIE1_INTA			76
#define IRQ_PCIE1_INTB			77
#define IRQ_PCIE1_INTC			78
#define IRQ_PCIE1_INTD			79


#define NR_IRQS				80

#define IRQ_TIMERB		IRQ_TIMER1
#define IRQ_FPP			IRQ_CSP_HIDRV

#define FPP_IRQ_FROMHOST	IRQ_FROMHOST
#define FPP_IRQ_TOHOST		IRQ_TOHOST
#define FPP_IRQ_EVENT		IRQ_FPP
#endif
