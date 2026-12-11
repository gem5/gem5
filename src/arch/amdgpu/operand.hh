/*
 * Copyright (c) 2015-2021 Advanced Micro Devices, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived from this
 * software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef __ARCH_AMDGPU_OPERAND_HH__
#define __ARCH_AMDGPU_OPERAND_HH__

#include "arch/amdgpu/vega/operand.hh"
#include "base/bitfield.hh"
#include "config/the_gpu_isa.hh"

namespace gem5
{

namespace AMDGPU
{

// Operand typedefs aliased from the configured GPU ISA so that ISA-common
// instruction implementations can refer to them without an ISA qualifier.
using ConstScalarOperandF32 = TheGpuISA::ConstScalarOperandF32;
using ConstScalarOperandF64 = TheGpuISA::ConstScalarOperandF64;
using ConstScalarOperandI16 = TheGpuISA::ConstScalarOperandI16;
using ConstScalarOperandI32 = TheGpuISA::ConstScalarOperandI32;
using ConstScalarOperandI64 = TheGpuISA::ConstScalarOperandI64;
using ConstScalarOperandI8 = TheGpuISA::ConstScalarOperandI8;
using ConstScalarOperandU128 = TheGpuISA::ConstScalarOperandU128;
using ConstScalarOperandU16 = TheGpuISA::ConstScalarOperandU16;
using ConstScalarOperandU256 = TheGpuISA::ConstScalarOperandU256;
using ConstScalarOperandU32 = TheGpuISA::ConstScalarOperandU32;
using ConstScalarOperandU512 = TheGpuISA::ConstScalarOperandU512;
using ConstScalarOperandU64 = TheGpuISA::ConstScalarOperandU64;
using ConstScalarOperandU8 = TheGpuISA::ConstScalarOperandU8;
using ConstVecOperandF32 = TheGpuISA::ConstVecOperandF32;
using ConstVecOperandF64 = TheGpuISA::ConstVecOperandF64;
using ConstVecOperandI16 = TheGpuISA::ConstVecOperandI16;
using ConstVecOperandI32 = TheGpuISA::ConstVecOperandI32;
using ConstVecOperandI64 = TheGpuISA::ConstVecOperandI64;
using ConstVecOperandI8 = TheGpuISA::ConstVecOperandI8;
using ConstVecOperandU128 = TheGpuISA::ConstVecOperandU128;
using ConstVecOperandU16 = TheGpuISA::ConstVecOperandU16;
using ConstVecOperandU256 = TheGpuISA::ConstVecOperandU256;
using ConstVecOperandU32 = TheGpuISA::ConstVecOperandU32;
using ConstVecOperandU512 = TheGpuISA::ConstVecOperandU512;
using ConstVecOperandU64 = TheGpuISA::ConstVecOperandU64;
using ConstVecOperandU8 = TheGpuISA::ConstVecOperandU8;
using ConstVecOperandU96 = TheGpuISA::ConstVecOperandU96;
using ScalarOperandF32 = TheGpuISA::ScalarOperandF32;
using ScalarOperandF64 = TheGpuISA::ScalarOperandF64;
using ScalarOperandI16 = TheGpuISA::ScalarOperandI16;
using ScalarOperandI32 = TheGpuISA::ScalarOperandI32;
using ScalarOperandI64 = TheGpuISA::ScalarOperandI64;
using ScalarOperandI8 = TheGpuISA::ScalarOperandI8;
using ScalarOperandU128 = TheGpuISA::ScalarOperandU128;
using ScalarOperandU16 = TheGpuISA::ScalarOperandU16;
using ScalarOperandU256 = TheGpuISA::ScalarOperandU256;
using ScalarOperandU32 = TheGpuISA::ScalarOperandU32;
using ScalarOperandU512 = TheGpuISA::ScalarOperandU512;
using ScalarOperandU64 = TheGpuISA::ScalarOperandU64;
using ScalarOperandU8 = TheGpuISA::ScalarOperandU8;
using VecOperandF32 = TheGpuISA::VecOperandF32;
using VecOperandF64 = TheGpuISA::VecOperandF64;
using VecOperandI16 = TheGpuISA::VecOperandI16;
using VecOperandI32 = TheGpuISA::VecOperandI32;
using VecOperandI64 = TheGpuISA::VecOperandI64;
using VecOperandI8 = TheGpuISA::VecOperandI8;
using VecOperandU128 = TheGpuISA::VecOperandU128;
using VecOperandU16 = TheGpuISA::VecOperandU16;
using VecOperandU256 = TheGpuISA::VecOperandU256;
using VecOperandU32 = TheGpuISA::VecOperandU32;
using VecOperandU512 = TheGpuISA::VecOperandU512;
using VecOperandU64 = TheGpuISA::VecOperandU64;
using VecOperandU8 = TheGpuISA::VecOperandU8;
using VecOperandU96 = TheGpuISA::VecOperandU96;

// Helper class for using multiple VecElemU32 to represent data types which
// do not divide a dword evenly.
template <int BITS, int ELEM_SIZE> class PackedReg
{
    // Logical view is:
    // dword N, dword N - 1, ..., dword 1, dword 0.
    // Within each dword, the element starts at [ELEM_SIZE:0]. For example,
    // for ELEM_SIZE = 6 for fp6 types, [5:0] is the first value, [11:6] is
    // the second, and so forth. For 6 bits specifically, the 6th element
    // spans dword 0 and dword 1.
    static_assert(BITS % 32 == 0);
    static_assert(BITS % ELEM_SIZE == 0);
    static_assert(ELEM_SIZE <= 32);

    static constexpr int NumDwords = BITS / 32;
    uint32_t dwords[NumDwords] = {};

  public:
    PackedReg() = default;

    void
    setDword(int dw, uint32_t value)
    {
        assert(dw < NumDwords);
        dwords[dw] = value;
    }

    uint32_t
    getDword(int dw)
    {
        assert(dw < NumDwords);
        return dwords[dw];
    }

    uint32_t
    getElem(int elem)
    {
        assert(elem < (BITS / ELEM_SIZE));

        // Get the upper/lower *bit* location of the element.
        int ubit, lbit;
        ubit = elem * ELEM_SIZE + (ELEM_SIZE - 1);
        lbit = elem * ELEM_SIZE;

        // Convert the bit locations to upper/lower dwords. It is possible
        // to span two dwords but this does not have to support spanning
        // more than two dwords.
        int udw, ldw;
        udw = ubit / 32;
        ldw = lbit / 32;
        assert(udw == ldw || udw == ldw + 1);

        if (udw == ldw) {
            // Easy case, just shift the dword value and mask to get value.
            int dw_lbit = lbit % 32;

            uint32_t elem_mask = (1UL << ELEM_SIZE) - 1;
            uint32_t rv = (dwords[ldw] >> dw_lbit) & elem_mask;

            return rv;
        }

        // Harder case. To make it easier put into a quad word and shift
        // that variable instead of trying to work with two.
        uint64_t qword = uint64_t(dwords[udw]) << 32 | uint64_t(dwords[ldw]);

        int qw_lbit = lbit % 32;

        uint64_t elem_mask = (1ULL << ELEM_SIZE) - 1;
        uint32_t rv = uint32_t((qword >> qw_lbit) & elem_mask);

        return rv;
    }

    void
    setElem(int elem, uint32_t value)
    {
        assert(elem < (BITS / ELEM_SIZE));

        // Get the upper/lower *bit* location of the element.
        int ubit, lbit;
        ubit = elem * ELEM_SIZE + (ELEM_SIZE - 1);
        lbit = elem * ELEM_SIZE;

        // Convert the bit locations to upper/lower dwords. It is possible
        // to span two dwords but this does not have to support spanning
        // more than two dwords.
        int udw, ldw;
        udw = ubit / 32;
        ldw = lbit / 32;
        assert(udw == ldw || udw == ldw + 1);

        if (udw == ldw) {
            // Easy case, just shift the dword value and mask to get value.
            int dw_lbit = lbit % 32;

            // Make sure the value is not going to clobber another element.
            uint32_t elem_mask = (1UL << ELEM_SIZE) - 1;
            value &= elem_mask;

            // Clear the bits we are setting.
            elem_mask <<= dw_lbit;
            dwords[ldw] &= ~elem_mask;

            value <<= dw_lbit;
            dwords[ldw] |= value;

            return;
        }

        // Harder case. Put the two dwords in a quad word and manipulate that.
        // Then place the two new dwords back into the storage.
        uint64_t qword = uint64_t(dwords[udw]) << 32 | uint64_t(dwords[ldw]);

        int qw_lbit = lbit % 32;

        // Make sure the value is not going to clobber another element.
        uint64_t elem_mask = (1ULL << ELEM_SIZE) - 1;
        value &= elem_mask;

        // Clear the bits where the value goes so that operator| can be used.
        elem_mask <<= qw_lbit;
        qword &= ~elem_mask;

        // Promote to 64-bit to prevent shifting out of range
        uint64_t value64 = value;
        value64 <<= qw_lbit;
        qword |= value64;

        dwords[udw] = uint32_t(qword >> 32);
        dwords[ldw] = uint32_t(qword & mask(32));
    }
};

} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_OPERAND_HH__
