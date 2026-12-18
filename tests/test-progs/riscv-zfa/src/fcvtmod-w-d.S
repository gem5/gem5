/*
 * Copyright (c) 2026 Donmakino LLC
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/* Rebuild from the repository root:
 * riscv64-unknown-elf-gcc -march=rv64gc_zfa -mabi=lp64d -nostdlib -static \
 *     -Wl,--build-id=none,-s -o \
 *     tests/test-progs/riscv-zfa/bin/riscv/linux/fcvtmod-w-d \
 *     tests/test-progs/riscv-zfa/src/fcvtmod-w-d.S
 */

.option norelax
.text
.globl _start

/* Exit with the failing case number, or zero if every result and flag
 * matches. */
.macro TEST_CASE num, input, expected, flags
    li a0, \num
    li t0, \input
    fmv.d.x ft0, t0
    csrwi fflags, 0
    fcvtmod.w.d t1, ft0, rtz
    li t0, \expected
    bne t1, t0, exit
    csrr t1, fflags
    li t0, \flags
    bne t1, t0, exit
.endm

_start:
    /* Values with nonzero upper bits and bit 31 clear must wrap. */
    TEST_CASE 1, 0x41f0000000000000, 0, 16            /* 2^32 */
    TEST_CASE 2, 0x41f0000000100000, 1, 16            /* 2^32 + 1 */
    TEST_CASE 3, 0xc1f0000000000000, 0, 16            /* -2^32 */

    /* Sign extension and the signed 32-bit range boundaries. */
    TEST_CASE 4, 0x41e0000000000000, -2147483648, 16  /* 2^31 */
    TEST_CASE 5, 0x41dfffffffc00000, 2147483647, 0    /* 2^31 - 1 */
    TEST_CASE 6, 0xc1e0000000000000, -2147483648, 0   /* -2^31 */
    li a0, 0
exit:
    li a7, 93
    ecall
