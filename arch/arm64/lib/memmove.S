/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2013-2020 ARM Ltd.
 * Based on Arm Optimized Routines memmove.
 */

#include <linux/linkage.h>
#include <asm/assembler.h>
#include <asm/cache.h>

/*
 * Move a buffer from src to dest (alignment handled by the hardware).
 *
 * Parameters:
 *	x0 - dest
 *	x1 - src
 *	x2 - n
 * Returns:
 *	x0 - dest
 */
dstin	.req	x0
src	.req	x1
count	.req	x2
dst	.req	x3
srcend	.req	x4
dstend	.req	x5

A_l	.req	x6
A_lw	.req	w6
A_h	.req	x7
B_l	.req	x8
B_lw	.req	w8
B_h	.req	x9
C_l	.req	x10
C_lw	.req	w10
C_h	.req	x11
D_l	.req	x12
D_lw	.req	w12
D_h	.req	x13
tmp1	.req	x14
tmp2	.req	x15

ENTRY(__memmove)
WEAK(memmove)
	/* Non-overlapping fastpath: delegate directly to __memcpy */
	add	srcend, src, count
	add	dstend, dstin, count
	cmp	dstin, srcend
	b.hs	__memcpy
	cmp	src, dstend
	b.hs	__memcpy

	/* Exact same buffer: nothing to do */
	cmp	dstin, src
	b.eq	.Lmv_exit

	/* Overlap with count <= 64: load everything before storing anything */
	cmp	count, #64
	b.hi	.Lmv_over64
	cmp	count, #32
	b.hi	.Lmv_33_64
	cmp	count, #16
	b.lo	.Lmv_under16
	ldp	A_l, A_h, [src]
	ldp	D_l, D_h, [srcend, #-16]
	stp	A_l, A_h, [dstin]
	stp	D_l, D_h, [dstend, #-16]
	ret

.Lmv_under16:
	cmp	count, #8
	b.lo	.Lmv_under8
	ldr	A_l, [src]
	ldr	D_l, [srcend, #-8]
	str	A_l, [dstin]
	str	D_l, [dstend, #-8]
	ret

.Lmv_under8:
	cmp	count, #4
	b.lo	.Lmv_under4
	ldr	A_lw, [src]
	ldr	D_lw, [srcend, #-4]
	str	A_lw, [dstin]
	str	D_lw, [dstend, #-4]
	ret

.Lmv_under4:
	cbz	count, .Lmv_exit
	lsr	tmp1, count, #1
	ldrb	A_lw, [src]
	ldrb	C_lw, [srcend, #-1]
	ldrb	B_lw, [src, tmp1]
	strb	A_lw, [dstin]
	strb	B_lw, [dstin, tmp1]
	strb	C_lw, [dstend, #-1]
.Lmv_exit:
	ret

.Lmv_33_64:
	ldp	A_l, A_h, [src]
	ldp	B_l, B_h, [src, #16]
	ldp	C_l, C_h, [srcend, #-32]
	ldp	D_l, D_h, [srcend, #-16]
	stp	A_l, A_h, [dstin]
	stp	B_l, B_h, [dstin, #16]
	stp	C_l, C_h, [dstend, #-32]
	stp	D_l, D_h, [dstend, #-16]
	ret

	/* Overlapping move > 64 bytes */
.Lmv_over64:
	cmp	dstin, src
	b.hi	.Lmv_backwards

	/* Forward overlapping move: dstin < src < dstend */
	sub	tmp1, src, dstin
	cmp	tmp1, #64
	b.lo	.Lmv_fwd_small_gap

	/* Gap >= 64: safe to stream 64 bytes at a time forward */
	mov	dst, dstin
	.p2align L1_CACHE_SHIFT
1:
	ldp	A_l, A_h, [src], #16
	ldp	B_l, B_h, [src], #16
	ldp	C_l, C_h, [src], #16
	ldp	D_l, D_h, [src], #16
	stp	A_l, A_h, [dst], #16
	stp	B_l, B_h, [dst], #16
	stp	C_l, C_h, [dst], #16
	stp	D_l, D_h, [dst], #16
	subs	count, count, #64
	cmp	count, #64
	b.hi	1b
	/* Final 1..64 bytes: load all before storing */
	ldp	A_l, A_h, [srcend, #-64]
	ldp	B_l, B_h, [srcend, #-48]
	ldp	C_l, C_h, [srcend, #-32]
	ldp	D_l, D_h, [srcend, #-16]
	stp	A_l, A_h, [dstend, #-64]
	stp	B_l, B_h, [dstend, #-48]
	stp	C_l, C_h, [dstend, #-32]
	stp	D_l, D_h, [dstend, #-16]
	ret

.Lmv_fwd_small_gap:
	/* Forward overlap with 1 <= (src - dstin) < 64 */
	mov	dst, dstin
	cmp	tmp1, #16
	b.lo	.Lmv_fwd_bytes
2:
	ldp	A_l, A_h, [src], #16
	stp	A_l, A_h, [dst], #16
	sub	count, count, #16
	cmp	count, #16
	b.hi	2b
	/* Last 1..16 bytes */
	ldp	A_l, A_h, [srcend, #-16]
	stp	A_l, A_h, [dstend, #-16]
	ret

.Lmv_fwd_bytes:
	ldrb	A_lw, [src], #1
	strb	A_lw, [dst], #1
	subs	count, count, #1
	b.ne	.Lmv_fwd_bytes
	ret

	/* Backward overlapping move: src < dstin < srcend */
.Lmv_backwards:
	sub	tmp1, dstin, src
	cmp	tmp1, #64
	b.lo	.Lmv_bwd_small_gap

	/* Gap >= 64: stream 64 bytes backward */
	.p2align L1_CACHE_SHIFT
3:
	ldp	A_l, A_h, [srcend, #-16]
	ldp	B_l, B_h, [srcend, #-32]
	ldp	C_l, C_h, [srcend, #-48]
	ldp	D_l, D_h, [srcend, #-64]!
	stp	A_l, A_h, [dstend, #-16]
	stp	B_l, B_h, [dstend, #-32]
	stp	C_l, C_h, [dstend, #-48]
	stp	D_l, D_h, [dstend, #-64]!
	sub	count, count, #64
	cmp	count, #64
	b.hi	3b
	/* Final 1..64 bytes at head: load all before storing */
	ldp	A_l, A_h, [src]
	ldp	B_l, B_h, [src, #16]
	ldp	C_l, C_h, [src, #32]
	ldp	D_l, D_h, [src, #48]
	stp	A_l, A_h, [dstin]
	stp	B_l, B_h, [dstin, #16]
	stp	C_l, C_h, [dstin, #32]
	stp	D_l, D_h, [dstin, #48]
	ret

.Lmv_bwd_small_gap:
	cmp	tmp1, #16
	b.lo	.Lmv_bwd_bytes
4:
	ldp	A_l, A_h, [srcend, #-16]!
	stp	A_l, A_h, [dstend, #-16]!
	sub	count, count, #16
	cmp	count, #16
	b.hi	4b
	ldp	A_l, A_h, [src]
	stp	A_l, A_h, [dstin]
	ret

.Lmv_bwd_bytes:
	ldrb	A_lw, [srcend, #-1]!
	strb	A_lw, [dstend, #-1]!
	subs	count, count, #1
	b.ne	.Lmv_bwd_bytes
	ret
ENDPIPROC(memmove)
ENDPROC(__memmove)
