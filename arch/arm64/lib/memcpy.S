/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2013-2020 ARM Ltd.
 */

#include <linux/linkage.h>
#include <asm/assembler.h>
#include <asm/cache.h>

/*
 * Copy a buffer from src to dest (alignment handled by the hardware)
 *
 * Parameters:
 *	x0 - dest
 *	x1 - src
 *	x2 - n
 * Returns:
 *	x0 - dest
 */
	.macro ldrb_off reg, addr, off
	ldrb	\reg, [\addr, #\off]
	.endm

	.macro strb_off reg, addr, off
	strb	\reg, [\addr, #\off]
	.endm

	.macro ldrw_off reg, addr, off
	ldr	\reg, [\addr, #\off]
	.endm

	.macro strw_off reg, addr, off
	str	\reg, [\addr, #\off]
	.endm

	.macro ldr_off reg, addr, off
	ldr	\reg, [\addr, #\off]
	.endm

	.macro str_off reg, addr, off
	str	\reg, [\addr, #\off]
	.endm

	.macro ldp_off reg1, reg2, addr, off
	ldp	\reg1, \reg2, [\addr, #\off]
	.endm

	.macro stp_off reg1, reg2, addr, off
	stp	\reg1, \reg2, [\addr, #\off]
	.endm

ENTRY(__memcpy)
WEAK(memcpy)
#include "copy_template.S"
	ret
ENDPIPROC(memcpy)
ENDPROC(__memcpy)
