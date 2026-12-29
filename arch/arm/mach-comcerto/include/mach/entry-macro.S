/*
 *  arch/arm/mach-comcerto/include/mach/entry-macro.S
 *
 *  Copyright (C) 2004,2005 Mindspeed Technologies, Inc.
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
#include <mach/hardware.h>

#if defined(CONFIG_ARCH_COMCERTO)
		.macro	disable_fiq
		.endm

		.macro  get_irqnr_preamble, base, tmp
		.endm

		.macro  arch_ret_to_user, tmp1, tmp2
		.endm

		.macro get_irqnr_and_base, irqnr, irqstat, base, tmp

		mov	\irqnr, #0
		ldr	\base, =COMCERTO_INTC_CSP_IRQ_WNR
		ldr	\tmp, [\base]
		cmp	\tmp, #0
		beq	10011f
		cmp	\tmp, #32
		movne	\irqnr, \tmp
		bne	1004f


10011:
		mov	\irqnr, #0
		ldr	\base, =COMCERTO_INTC_STATUS_REG_1
		ldr	\tmp, =COMCERTO_INTC_CSP_IRQMASK_1
		ldr	\irqstat, [\base]
		ldr	\tmp, [\tmp]
		ands	\irqstat, \irqstat, \tmp
		beq	1004f

		tst 	\irqstat, #0x2000
		movne	\irqnr,#13
		bne	1003f

1001:	tst	\irqstat, #1
		bne	1003f
		add	\irqnr, \irqnr, #1
		mov	\irqstat, \irqstat, lsr #1
		cmp	\irqnr, #32
		bcc	1001b
1003:		add	\irqnr, \irqnr, #32

1004:
		.endm

                .macro  irq_prio_table
                .endm
#endif
