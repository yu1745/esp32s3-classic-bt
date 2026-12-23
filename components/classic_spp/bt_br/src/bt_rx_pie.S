/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* PIE front end for the BR RX scan: 16 MS/s packed RX words (I 19:10, Q 9:0) to
 * boxcar-4 I/Q sums in 32-bit arrays (4 groups of 4 raw samples per iteration).
 *
 * void bt_rx_decimate_pie(const uint32_t *words, int nblocks, int32_t *out_i, int32_t *out_q);
 *   nblocks = groups/4; words and outputs 16-byte aligned. For each block of 16 raw
 *   words (4 groups), out_i/out_q receive 4 int32 sums (one per group), in group order.
 */
	.section .text.bt_rx_decimate_pie, "ax"
	.align 4
	.global bt_rx_decimate_pie
	.type bt_rx_decimate_pie, @function
bt_rx_decimate_pie:
	entry	a1, 32
	beqz	a3, .Ldone
	loopnez	a3, .Ldone
	/* Load 16 raw words (4 groups of 4 samples) into q4..q7. */
	ee.vld.128.ip	q4, a2, 16
	ee.vld.128.ip	q5, a2, 16
	ee.vld.128.ip	q6, a2, 16
	ee.vld.128.ip	q7, a2, 16
	/* I (bits 19:10) sign-extended to 32-bit lanes into q0..q3. */
	ssai	12
	ee.vsl.32	q0, q4
	ee.vsl.32	q1, q5
	ee.vsl.32	q2, q6
	ee.vsl.32	q3, q7
	ssai	22
	ee.vsr.32	q0, q0
	ee.vsr.32	q1, q1
	ee.vsr.32	q2, q2
	ee.vsr.32	q3, q3
	/* Q (bits 9:0) sign-extended to 32-bit lanes in place in q4..q7. */
	ssai	22
	ee.vsl.32	q4, q4
	ee.vsl.32	q5, q5
	ee.vsl.32	q6, q6
	ee.vsl.32	q7, q7
	ssai	22
	ee.vsr.32	q4, q4
	ee.vsr.32	q5, q5
	ee.vsr.32	q6, q6
	ee.vsr.32	q7, q7
	/* 4x4 transpose of I lanes: q0..q3 become sample positions 0..3 across groups. */
	ee.vunzip.32	q0, q1
	ee.vunzip.32	q2, q3
	ee.vunzip.32	q0, q2
	ee.vunzip.32	q1, q3
	ee.vadds.s32	q0, q0, q1
	ee.vadds.s32	q2, q2, q3
	ee.vadds.s32	q0, q0, q2
	ee.vst.128.ip	q0, a4, 16
	/* 4x4 transpose of Q lanes and boxcar sum. */
	ee.vunzip.32	q4, q5
	ee.vunzip.32	q6, q7
	ee.vunzip.32	q4, q6
	ee.vunzip.32	q5, q7
	ee.vadds.s32	q4, q4, q5
	ee.vadds.s32	q6, q6, q7
	ee.vadds.s32	q4, q4, q6
	ee.vst.128.ip	q4, a5, 16
.Ldone:
	retw.n
	.size	bt_rx_decimate_pie, . - bt_rx_decimate_pie

/* void bt_rx_slice_pack(const int16_t *f, size_t kmain, int32_t thr, uint64_t bits[4][17]);
 * Full-symbol hard-slice + bit packing for the Xtensa fast path. Processes kmain
 * symbols (<= 1024) into zeroed bits[][]; bits are packed LSB first per 32-bit word.
 * Register use: a0 outptr (saved), a2 f ptr, a3..a7 state (a,b,c,d,w),
 * a8..a11 phase accumulators, a12 thr, a13 mask, a14 loop count, a15 temp. */
	.section .text.bt_rx_slice_pack, "ax"
	.align 4
	.global bt_rx_slice_pack
	.type bt_rx_slice_pack, @function
bt_rx_slice_pack:
	entry	a1, 32
	s32i	a0, a1, 0
	s32i	a3, a1, 8		/* remaining symbols */
	mov.n	a12, a4		/* thr */
	mov.n	a0, a5		/* output word pointer */
	l16si	a3, a2, 0
	l16si	a4, a2, 2
	l16si	a5, a2, 4
	l16si	a6, a2, 6
	add.n	a7, a3, a4
	add.n	a7, a7, a5
	add.n	a7, a7, a6
	addi.n	a2, a2, 8		/* f + 4 */
.Lslice_chunk:
	l32i	a14, a1, 8
	bnez	a14, .Lslice_go
	j	.Lslice_done
.Lslice_go:
	movi.n	a15, 32
	minu	a14, a14, a15		/* n = min(32, remaining) */
	l32i	a15, a1, 8
	sub	a15, a15, a14
	s32i	a15, a1, 8
	movi.n	a8, 0
	movi.n	a9, 0
	movi.n	a10, 0
	movi.n	a11, 0
	movi.n	a13, 1		/* bit mask */
	loop	a14, .Lslice_symbol
	salt	a15, a12, a7		/* phase 0: w0 > thr */
	mull	a15, a15, a13
	sub	a7, a7, a3
	l16si	a3, a2, 0
	or	a8, a8, a15
	add.n	a7, a7, a3
	salt	a15, a12, a7		/* phase 1 */
	mull	a15, a15, a13
	sub	a7, a7, a4
	l16si	a4, a2, 2
	or	a9, a9, a15
	add.n	a7, a7, a4
	salt	a15, a12, a7		/* phase 2 */
	mull	a15, a15, a13
	sub	a7, a7, a5
	l16si	a5, a2, 4
	or	a10, a10, a15
	add.n	a7, a7, a5
	salt	a15, a12, a7		/* phase 3 */
	mull	a15, a15, a13
	sub	a7, a7, a6
	l16si	a6, a2, 6
	or	a11, a11, a15
	add.n	a7, a7, a6
	addi.n	a2, a2, 8
	slli	a13, a13, 1
.Lslice_symbol:
	s32i	a8, a0, 0
	s32i	a9, a0, 136
	s32i	a10, a0, 272
	s32i	a11, a0, 408
	addi.n	a0, a0, 4
	j	.Lslice_chunk
.Lslice_done:
	l32i	a0, a1, 0
	retw.n
	.size	bt_rx_slice_pack, . - bt_rx_slice_pack

/* void bt_rx_cross_chunk(const int32_t *sip, const int32_t *sqp, int16_t *fp,
 *                        size_t cg, struct pie_chunk_ctx *ctx);
 * Scalar discriminator + per-16-group block amp/f sums for PIE boxcar outputs.
 * ctx layout: { int32_t pi; int32_t pq; uint32_t *amp; int32_t *fs; }
 * cg is a multiple of 4 (<= 256). Registers: a2/a3/a4 running pointers,
 * a5/a6 prev I/Q, a7/a8 block amp/fs, a9..a12 pair samples, a13/a14 temps,
 * a15 loop count. */
	.section .text.bt_rx_cross_chunk, "ax"
	.align 4
	.global bt_rx_cross_chunk
	.type bt_rx_cross_chunk, @function
bt_rx_cross_chunk:
	entry	a1, 48
	s32i	a0, a1, 0
	s32i	a6, a1, 4		/* ctx */
	s32i	a5, a1, 16		/* cg */
	srli	a13, a5, 4
	s32i	a13, a1, 16		/* full blocks (16 groups each) */
	extui	a13, a5, 0, 4
	s32i	a13, a1, 20		/* remainder groups (multiple of 4) */
	l32i	a5, a6, 0		/* pi */
	l32i	a6, a6, 4		/* pq */
	l32i	a13, a1, 4
	l32i	a14, a13, 8
	s32i	a14, a1, 8		/* running uint32_t *amp */
	l32i	a14, a13, 12
	s32i	a14, a1, 12		/* running int32_t *fs */
.Lcross_block:
	l32i	a15, a1, 16
	bnez	a15, .Lcross_block_go
	j	.Lcross_rem
.Lcross_block_go:
	movi.n	a7, 0
	movi.n	a8, 0
	movi.n	a15, 8		/* 8 pairs = 16 groups */
	loop	a15, .Lcross_pair_done
	l32i.n	a9, a2, 0		/* si0 */
	l32i.n	a10, a3, 0		/* sq0 */
	l32i.n	a11, a2, 4		/* si1 */
	l32i.n	a12, a3, 4		/* sq1 */
	mull	a13, a10, a5		/* sq0*pi */
	mull	a14, a9, a6		/* si0*pq */
	mull	a0, a12, a9		/* sq1*si0 */
	mull	a5, a11, a10		/* si1*sq0 */
	sub	a6, a13, a14		/* v0; pq dead */
	srai	a6, a6, 8
	s16i	a6, a4, 0
	add.n	a8, a8, a6
	abs	a13, a9
	abs	a14, a10
	add.n	a13, a13, a14
	abs	a14, a11
	add.n	a13, a13, a14
	abs	a14, a12
	add.n	a13, a13, a14
	sub	a0, a0, a5		/* v1 */
	srai	a0, a0, 8
	s16i	a0, a4, 2
	add.n	a8, a8, a0
	add.n	a7, a7, a13
	mov.n	a5, a11
	mov.n	a6, a12
	addi.n	a2, a2, 8
	addi.n	a3, a3, 8
	addi.n	a4, a4, 4
.Lcross_pair_done:
	l32i	a15, a1, 16
	addi.n	a15, a15, -1
	s32i	a15, a1, 16
	l32i	a13, a1, 8
	l32i	a14, a13, 0
	add.n	a14, a14, a7
	s32i	a14, a13, 0
	addi.n	a13, a13, 4
	s32i	a13, a1, 8
	l32i	a13, a1, 12
	l32i	a14, a13, 0
	add.n	a14, a14, a8
	s32i	a14, a13, 0
	addi.n	a13, a13, 4
	s32i	a13, a1, 12
	j	.Lcross_block
.Lcross_rem:
	l32i	a15, a1, 20
	bnez	a15, .Lcross_rem_go
	j	.Lcross_done
.Lcross_rem_go:
	movi.n	a7, 0
	movi.n	a8, 0
	loop	a15, .Lcross_rem_done
	l32i	a9, a2, 0
	l32i	a10, a3, 0
	mull	a13, a10, a5
	mull	a14, a9, a6
	sub	a13, a13, a14
	srai	a13, a13, 8
	s16i	a13, a4, 0
	add.n	a8, a8, a13
	abs	a13, a9
	abs	a14, a10
	add.n	a13, a13, a14
	add.n	a7, a7, a13
	mov.n	a5, a9
	mov.n	a6, a10
	addi.n	a2, a2, 4
	addi.n	a3, a3, 4
	addi.n	a4, a4, 2
.Lcross_rem_done:
	l32i	a13, a1, 8
	l32i	a14, a13, 0
	add.n	a14, a14, a7
	s32i	a14, a13, 0
	addi.n	a13, a13, 4
	s32i	a13, a1, 8
	l32i	a13, a1, 12
	l32i	a14, a13, 0
	add.n	a14, a14, a8
	s32i	a14, a13, 0
	addi.n	a13, a13, 4
	s32i	a13, a1, 12
.Lcross_done:
	l32i	a13, a1, 4
	s32i	a5, a13, 0
	s32i	a6, a13, 4
	l32i	a0, a1, 0
	retw.n
	.size	bt_rx_cross_chunk, . - bt_rx_cross_chunk

/* Copy one aligned 40 MS/s symbol per table pointer. */
	.section .iram1.bt_tx_copy, "ax"
	.align 4
	.global bt_tx_copy_symbols
	.type bt_tx_copy_symbols, @function
bt_tx_copy_symbols:
	entry a1, 32
	loopnez a4, .Lsymend
	l32i.n a5, a3, 0
	addi.n a3, a3, 4
	.rept 2
	ee.vld.128.ip q0, a5, 16
	ee.vld.128.ip q1, a5, 16
	ee.vld.128.ip q2, a5, 16
	ee.vld.128.ip q3, a5, 16
	ee.vld.128.ip q4, a5, 16
	ee.vst.128.ip q0, a2, 16
	ee.vst.128.ip q1, a2, 16
	ee.vst.128.ip q2, a2, 16
	ee.vst.128.ip q3, a2, 16
	ee.vst.128.ip q4, a2, 16
	.endr
.Lsymend:
	retw.n
	.size bt_tx_copy_symbols, . - bt_tx_copy_symbols

/* void bt_timed_soft(const uint32_t *p, int32_t *out, size_t n)
 * One frequency discriminator value per symbol of 16 IQ words: the cross product of the
 * sums over the first and the last eight. p is 16 byte aligned. About 45 cycles per symbol. */
	.section .rodata.bt_timed_soft, "a"
	.align 4
.Lsoft_const:
	.word	0x80200, 0x003ff, 0xffc00	/* to offset binary, Q field, I field */
	.section .iram1.bt_timed_soft, "ax"
	.literal_position
	.align 4
	.global bt_timed_soft
	.type bt_timed_soft, @function
bt_timed_soft:
	entry	a1, 32
	movi	a5, .Lsoft_const
	ee.vldbc.32	q5, a5
	addi	a6, a5, 4
	ee.vldbc.32	q6, a6
	addi	a6, a5, 8
	ee.vldbc.32	q7, a6
	loopnez	a4, .Lsoftend
	ee.vld.128.ip	q0, a2, 16
	ee.xorq	q0, q0, q5
	ee.andq	q1, q0, q6
	ee.andq	q0, q0, q7
	ee.vld.128.ip	q2, a2, 16
	ee.xorq	q2, q2, q5
	ee.andq	q3, q2, q6
	ee.andq	q2, q2, q7
	ee.vadds.s32	q1, q1, q3
	ee.vadds.s32	q0, q0, q2
	ee.vunzip.32	q0, q1
	ee.vadds.s32	q0, q0, q1	/* I, I, Q, Q of the first half */
	ee.vld.128.ip	q2, a2, 16
	ee.xorq	q2, q2, q5
	ee.andq	q3, q2, q6
	ee.andq	q2, q2, q7
	ee.vld.128.ip	q4, a2, 16
	ee.xorq	q4, q4, q5
	ee.andq	q1, q4, q6
	ee.andq	q4, q4, q7
	ee.vadds.s32	q3, q3, q1
	ee.vadds.s32	q2, q2, q4
	ee.vunzip.32	q2, q3
	ee.vadds.s32	q2, q2, q3
	ee.vunzip.32	q0, q2
	ee.vadds.s32	q0, q0, q2	/* I0, Q0, I1, Q1 */
	ee.movi.32.a	q0, a8, 0
	ee.movi.32.a	q0, a9, 1
	ee.movi.32.a	q0, a10, 2
	ee.movi.32.a	q0, a11, 3
	srai	a8, a8, 10
	srai	a10, a10, 10
	addmi	a8, a8, -4096		/* 8 * 512 */
	addmi	a9, a9, -4096
	addmi	a10, a10, -4096
	addmi	a11, a11, -4096
	mull	a8, a8, a11
	mull	a9, a9, a10
	sub	a8, a8, a9
	s32i	a8, a3, 0
	addi	a3, a3, 4
.Lsoftend:
	retw.n
	.size bt_timed_soft, . - bt_timed_soft
