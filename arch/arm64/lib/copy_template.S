/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2013-2020 ARM Ltd.
 * Based on Arm Optimized Routines memcpy/copy_template (Linux 5.14+).
 *
 * Non-overlapping fast copy template using offset-based load/store macros
 * (ldrb_off, strb_off, ldrw_off, strw_off, ldr_off, str_off, ldp_off, stp_off).
 *
 * Parameters:
 *	x0 - dest (preserved)
 *	x1 - src
 *	x2 - n
 * Caller-reserved registers untouched by this template:
 *	x0  (dstin)
 *	x16 (srcin for uaccess fixup)
 *	x17 (end for uaccess fixup)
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

	add	srcend, src, count
	add	dstend, dstin, count
	cmp	count, #128
	b.hi	.Lcopy_long
	cmp	count, #32
	b.hi	.Lcopy32_128

	/* Small copies: 0..32 bytes */
	cmp	count, #16
	b.lo	.Lcopy16
	ldp_off	A_l, A_h, src, 0
	ldp_off	D_l, D_h, srcend, -16
	stp_off	A_l, A_h, dstin, 0
	stp_off	D_l, D_h, dstend, -16
	b	.Lexitfunc

	/* Copy 8..15 bytes */
.Lcopy16:
	cmp	count, #8
	b.lo	.Lcopy8
	ldr_off	A_l, src, 0
	ldr_off	D_l, srcend, -8
	str_off	A_l, dstin, 0
	str_off	D_l, dstend, -8
	b	.Lexitfunc

	/* Copy 4..7 bytes */
.Lcopy8:
	cmp	count, #4
	b.lo	.Lcopy4
	ldrw_off A_lw, src, 0
	ldrw_off D_lw, srcend, -4
	strw_off A_lw, dstin, 0
	strw_off D_lw, dstend, -4
	b	.Lexitfunc

	/* Copy 0..3 bytes */
.Lcopy4:
	cbz	count, .Lexitfunc
	lsr	tmp1, count, #1
	add	tmp2, src, tmp1
	ldrb_off A_lw, src, 0
	ldrb_off C_lw, srcend, -1
	ldrb_off B_lw, tmp2, 0
	add	tmp2, dstin, tmp1
	strb_off A_lw, dstin, 0
	strb_off B_lw, tmp2, 0
	strb_off C_lw, dstend, -1
	b	.Lexitfunc

	/* Copy 33..128 bytes */
.Lcopy32_128:
	ldp_off	A_l, A_h, src, 0
	ldp_off	B_l, B_h, src, 16
	ldp_off	C_l, C_h, srcend, -32
	ldp_off	D_l, D_h, srcend, -16
	cmp	count, #64
	b.hi	.Lcopy128
	stp_off	A_l, A_h, dstin, 0
	stp_off	B_l, B_h, dstin, 16
	stp_off	C_l, C_h, dstend, -32
	stp_off	D_l, D_h, dstend, -16
	b	.Lexitfunc

	/* Copy 65..128 bytes */
.Lcopy128:
	stp_off	A_l, A_h, dstin, 0
	stp_off	B_l, B_h, dstin, 16
	ldp_off	A_l, A_h, src, 32
	ldp_off	B_l, B_h, src, 48
	stp_off	A_l, A_h, dstin, 32
	stp_off	B_l, B_h, dstin, 48
	ldp_off	A_l, A_h, srcend, -64
	ldp_off	B_l, B_h, srcend, -48
	stp_off	A_l, A_h, dstend, -64
	stp_off	B_l, B_h, dstend, -48
	stp_off	C_l, C_h, dstend, -32
	stp_off	D_l, D_h, dstend, -16
	b	.Lexitfunc

	/*
	 * Copy > 128 bytes: write leading 16 bytes, align dst up to a 16-byte
	 * boundary, run 64-byte unrolled loop, then write trailing 64 bytes.
	 */
.Lcopy_long:
	ldp_off	A_l, A_h, src, 0
	stp_off	A_l, A_h, dstin, 0
	bic	dst, dstin, #15
	add	dst, dst, #16
	sub	tmp1, dst, dstin		/* 1..16 bytes already covered */
	add	src, src, tmp1
	sub	count, count, tmp1		/* remaining >= 113 bytes */
	sub	count, count, #64		/* pre-subtract 64-byte tail */

	.p2align L1_CACHE_SHIFT
.Lloop64:
	ldp_off	A_l, A_h, src, 0
	ldp_off	B_l, B_h, src, 16
	ldp_off	C_l, C_h, src, 32
	ldp_off	D_l, D_h, src, 48
	stp_off	A_l, A_h, dst, 0
	stp_off	B_l, B_h, dst, 16
	stp_off	C_l, C_h, dst, 32
	stp_off	D_l, D_h, dst, 48
	add	src, src, #64
	add	dst, dst, #64
	subs	count, count, #64
	b.gt	.Lloop64

	/* Write the last full 64 bytes (covers remaining 1..64 bytes) */
	ldp_off	A_l, A_h, srcend, -64
	ldp_off	B_l, B_h, srcend, -48
	ldp_off	C_l, C_h, srcend, -32
	ldp_off	D_l, D_h, srcend, -16
	stp_off	A_l, A_h, dstend, -64
	stp_off	B_l, B_h, dstend, -48
	stp_off	C_l, C_h, dstend, -32
	stp_off	D_l, D_h, dstend, -16

.Lexitfunc:
