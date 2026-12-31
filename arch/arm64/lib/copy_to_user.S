/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2012-2020 ARM Ltd.
 */

#include <linux/linkage.h>
#include <asm/cache.h>
#include <asm/asm-uaccess.h>

/*
 * Copy to user space from a kernel buffer (alignment handled by the hardware)
 *
 * Parameters:
 *	x0 - to
 *	x1 - from
 *	x2 - n
 * Returns:
 *	x0 - bytes not copied
 */
	.macro ldrb_off reg, addr, off
	ldrb	\reg, [\addr, #\off]
	.endm

	.macro strb_off reg, addr, off
	uao_user_off 9998f, strb, sttrb, \reg, \addr, \off
	.endm

	.macro ldrw_off reg, addr, off
	ldr	\reg, [\addr, #\off]
	.endm

	.macro strw_off reg, addr, off
	uao_user_off 9998f, str, sttr, \reg, \addr, \off
	.endm

	.macro ldr_off reg, addr, off
	ldr	\reg, [\addr, #\off]
	.endm

	.macro str_off reg, addr, off
	uao_user_off 9998f, str, sttr, \reg, \addr, \off
	.endm

	.macro ldp_off reg1, reg2, addr, off
	ldp	\reg1, \reg2, [\addr, #\off]
	.endm

	.macro stp_off reg1, reg2, addr, off
	uao_stp_off 9998f, \reg1, \reg2, \addr, \off
	.endm

srcin	.req	x16
end	.req	x17

ENTRY(__arch_copy_to_user)
	uaccess_enable_not_uao x3, x4, x5
	mov	x3, x0		/* dst = dstin for O(1) .fixup resume */
	mov	srcin, x1
	add	end, x0, x2
#include "copy_template.S"
	uaccess_disable_not_uao x3, x4
	mov	x0, #0
	ret
ENDPROC(__arch_copy_to_user)

	.section .fixup,"ax"
	.align	2
9998:
	/* Exact byte-by-byte fallback from last completed chunk (<= 128 B) */
	sub	tmp1, dst, dstin
	add	src, srcin, tmp1
9997:
	cmp	dst, end
	b.hs	9996f
	ldrb	A_lw, [src], #1
USER(9996f, sttrb A_lw, [dst])
	add	dst, dst, #1
	b	9997b
9996:
	sub	x0, end, dst
	uaccess_disable_not_uao x3, x4
	ret
	.previous
