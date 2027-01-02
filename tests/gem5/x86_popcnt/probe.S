/*
 * Copyright (c) 2026 The gem5 Contributors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met: redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer;
 * redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution;
 * neither the name of the copyright holders nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

.global _start
_start:
    mov $7, %esi
    stc
    mov $-1, %rax
    # Repeat straight-line operations so false source lookups dominate
    # the fixed cost of initialization and exit. No timing assumptions.
    .rept 512
    .ifdef pop32
    popcnt %esi, %eax
    .endif
    .ifdef pop64
    popcnt %rsi, %rax
    .endif
    .endr
    jo fail
    jc fail
    cmp $3, %rax
    jne fail
    # A narrow write must preserve the high destination bits.
    mov $-1, %rax
    popcnt %si, %ax
    cmp $-65533, %rax
    jne fail
    # A zero low dword must set ZF even when the high dword is nonzero.
    movabs $0xffffffff00000000, %rsi
    popcnt %esi, %eax
    jnz fail
    test %rax, %rax
    jne fail
    # Exercise the RIP-relative and base-register memory forms.
    lea value(%rip), %rdi
    popcntl (%rdi), %eax
    cmp $2, %rax
    jne fail
    popcntq value(%rip), %rax
    cmp $34, %rax
    jne fail
    xor %edi, %edi
    mov $60, %eax
    syscall

fail:
    mov $1, %edi
    mov $60, %eax
    syscall

.data
value: .quad 0xffffffff00000003
