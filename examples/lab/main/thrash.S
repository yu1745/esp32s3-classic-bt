/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 64 KiB of code that touches every line of the instruction cache: load for the timing tests. */
	.section .text.lab_thrash, "ax"
	.align 32
	.global lab_thrash
	.type lab_thrash, @function
lab_thrash:
	entry	a1, 32
	.rept 2047
	j	1f
	.align 32
1:
	.endr
	retw.n
	.size	lab_thrash, . - lab_thrash
