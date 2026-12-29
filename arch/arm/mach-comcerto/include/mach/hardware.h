/*
 *  arch/arm/mach-comcerto/include/mach/hardware.h
 *
 *  Copyright (C) 2006 Mindspeed Technologies, Inc.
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

#ifndef __ASM_ARCH_HARDWARE_H
#define __ASM_ARCH_HARDWARE_H

/***** Device *****/
#if defined(CONFIG_ARCH_M83XXX)
	#include <mach/comcerto-1000.h>
#else
	#error "mach/hardware.h :  Unknown architecture"
#endif

#ifndef __ASSEMBLY__
struct sys_timer;
extern struct sys_timer comcerto_timer;
extern void device_map_io(void);
extern void device_irq_init(void);
#endif

#endif
