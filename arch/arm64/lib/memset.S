/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2013-2020 ARM Ltd.
 * Based on Arm Optimized Routines memset (Linux 5.14+).
 */

#include <linux/linkage.h>
#include <asm/assembler.h>
#include <asm/cache.h>

/*
 * Fill in the buffer with character c (alignment handled by the hardware)
 *
 * Parameters:
 *	x0 - buf
 *	x1 - c
 *	x2 - n
 * Returns:
 *	x0 - buf
 */
dstin		.req	x0
val		.req	x1
valw		.req	w1
count		.req	x2
dst		.req	x3
dstend		.req	x4
zva_val		.req	x5
tmp1		.req	x6
tmp2		.req	x7

ENTRY(__memset)
WEAK(memset)
	/* Replicate low byte across all 8 bytes of val */
	and	valw, valw, #255
	bfi	valw, valw, #8, #8
	bfi	valw, valw, #16, #16
	bfi	val, val, #32, #32

	add	dstend, dstin, count
	cmp	count, #96
	b.hi	.Lset_long
	cmp	count, #16
	b.hs	.Lset_medium

	/* Set 0..15 bytes */
	tbz	count, #3, 1f
	str	val, [dstin]
	str	val, [dstend, #-8]
	ret
1:
	tbz	count, #2, 2f
	str	valw, [dstin]
	str	valw, [dstend, #-4]
	ret
2:
	cbz	count, 3f
	strb	valw, [dstin]
	tbz	count, #1, 3f
	strh	valw, [dstend, #-2]
3:
	ret

	/* Set 16..96 bytes */
.Lset_medium:
	stp	val, val, [dstin]
	stp	val, val, [dstend, #-16]
	cmp	count, #32
	b.ls	.Lset_exit
	stp	val, val, [dstin, #16]
	stp	val, val, [dstend, #-32]
	cmp	count, #64
	b.ls	.Lset_exit
	stp	val, val, [dstin, #32]
	stp	val, val, [dstend, #-48]
.Lset_exit:
	ret

	/* Set > 96 bytes */
.Lset_long:
	bic	dst, dstin, #15
	stp	val, val, [dstin]	/* store unaligned head */
	cbz	val, .Lzero_long

.Lno_zva:
	add	dst, dst, #16		/* dst aligned up to 16 bytes (dstin + 1..16) */
	sub	count, dstend, dst	/* remaining >= 81 bytes */
	sub	count, count, #64	/* pre-subtract 64-byte tail (>= 17) */

	.p2align L1_CACHE_SHIFT
1:
	stp	val, val, [dst]
	stp	val, val, [dst, #16]
	stp	val, val, [dst, #32]
	stp	val, val, [dst, #48]
	add	dst, dst, #64
	subs	count, count, #64
	b.gt	1b

	/* Write the last 64 bytes (covers remaining 1..64 bytes) */
	stp	val, val, [dstend, #-64]
	stp	val, val, [dstend, #-48]
	stp	val, val, [dstend, #-32]
	stp	val, val, [dstend, #-16]
	ret

.Lzero_long:
	mrs	zva_val, dczid_el0
	tbnz	zva_val, #4, .Lno_zva	/* ZVA prohibited */
	and	zva_val, zva_val, #15
	mov	tmp1, #4
	lsl	zva_val, tmp1, zva_val	/* zva_val = block size in bytes */
	cmp	zva_val, #64
	b.ne	.Lno_zva		/* fastpath specialized for 64-byte line */

	/* Cover [dstin, (dstin & ~63) + 64) before cache-line ZVA loop */
	stp	xzr, xzr, [dst, #16]
	stp	xzr, xzr, [dst, #32]
	stp	xzr, xzr, [dst, #48]
	bic	dst, dstin, #63
	add	dst, dst, #64
	sub	count, dstend, dst
	subs	count, count, #64
	b.le	.Lzva_tail

	.p2align L1_CACHE_SHIFT
2:
	dc	zva, dst
	add	dst, dst, #64
	subs	count, count, #64
	b.gt	2b

.Lzva_tail:
	stp	xzr, xzr, [dstend, #-64]
	stp	xzr, xzr, [dstend, #-48]
	stp	xzr, xzr, [dstend, #-32]
	stp	xzr, xzr, [dstend, #-16]
	ret
ENDPIPROC(memset)
ENDPROC(__memset)
