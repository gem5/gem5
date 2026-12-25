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

#ifndef __ARCH_AMDGPU_COMMON_INSTS_INST_UTIL_HH__
#define __ARCH_AMDGPU_COMMON_INSTS_INST_UTIL_HH__

#include <cmath>
#include <limits>

#include "arch/amdgpu/register_types.hh"
#include "base/bitfield.hh"

namespace gem5
{

namespace AMDGPU
{

template <typename T>
inline T
wholeQuadMode(T val)
{
    T wqm = 0;
    T mask = 0xF;

    for (T bits = val; mask != 0; mask <<= 4) {
        if ((bits & mask) != 0) {
            wqm |= mask;
        }
    }

    return wqm;
}

template <typename T>
inline T
quadMask(T val)
{
    T qmsk = 0;
    T mask = 0xF;
    T qbit = 0x1;

    for (T bits = val; mask != 0; mask <<= 4, qbit <<= 1) {
        if (bits & mask) {
            qmsk |= qbit;
        }
    }

    return qmsk;
}

template <typename T>
inline ScalarRegI32
countZeroBits(T val)
{
    ScalarRegI32 num_zeros = std::numeric_limits<T>::digits - popCount(val);

    return num_zeros;
}

template <typename T>
inline ScalarRegI32
findFirstZero(T val)
{
    if (val == ~T(0)) {
        return -1;
    }

    return findLsbSet(~val);
}

template <typename T>
inline ScalarRegI32
findFirstOne(T val)
{
    if (!val) {
        return -1;
    }

    return findLsbSet(val);
}

template <typename T>
inline ScalarRegI32
findFirstOneMsb(T val)
{
    if (!val) {
        return -1;
    }

    return findMsbSet(val);
}

template <typename T>
inline ScalarRegI32
countZeroBitsMsb(T val)
{
    if (!val) {
        return -1;
    }

    return std::numeric_limits<T>::digits - 1 - findMsbSet(val);
}

inline ScalarRegI32
firstOppositeSignBit(ScalarRegI32 val)
{
    bool found(false);
    bool sign_bit = (val & 0x80000000) != 0;
    ScalarRegU32 tmp_val(0);
    int count(0);

    if (!val || val == -1) {
        return -1;
    }

    for (int i = 0; i < std::numeric_limits<ScalarRegU32>::digits; ++i) {
        tmp_val = val & (0x80000000 >> i);

        if (!sign_bit) {
            if (tmp_val) {
                found = true;
                break;
            }
        } else {
            if (!tmp_val) {
                found = true;
                break;
            }
        }
        ++count;
    }

    if (found) {
        return count;
    } else {
        return -1;
    }
}

inline ScalarRegI32
firstOppositeSignBit(ScalarRegI64 val)
{
    bool found(false);
    bool sign_bit = (val & 0x8000000000000000ULL) != 0;
    ScalarRegU64 tmp_val(0);
    int count(0);

    if (!val || val == -1) {
        return -1;
    }

    for (int i = 0; i < std::numeric_limits<ScalarRegU64>::digits; ++i) {
        tmp_val = val & (0x8000000000000000ULL >> i);

        if (!sign_bit) {
            if (tmp_val) {
                found = true;
                break;
            }
        } else {
            if (!tmp_val) {
                found = true;
                break;
            }
        }
        ++count;
    }

    if (found) {
        return count;
    } else {
        return -1;
    }
}

template <typename T>
inline T
median(T val_0, T val_1, T val_2)
{
    if (std::is_floating_point_v<T>) {
        return std::fmax(std::fmin(val_0, val_1),
                         std::fmin(std::fmax(val_0, val_1), val_2));
    } else {
        return std::max(std::min(val_0, val_1),
                        std::min(std::max(val_0, val_1), val_2));
    }
}

template <typename T>
inline T
roundNearestEven(T val)
{
    T int_part = 0;
    T nearest_round = std::floor(val + 0.5);
    if ((int)std::floor(val) % 2 == 0 &&
        std::modf(std::abs(val), &int_part) == 0.5) {
        nearest_round = nearest_round - 1;
    }

    return nearest_round;
}

inline VecElemU32
muladd(VecElemU64 &dst, VecElemU32 val_0, VecElemU32 val_1, VecElemU64 val_2)
{
    __uint128_t u0 = (__uint128_t)val_0;
    __uint128_t u1 = (__uint128_t)val_1;
    __uint128_t u2 = (__uint128_t)val_2;
    __uint128_t result = u0 * u1 + u2;

    dst = (VecElemU64)result;

    return (VecElemU32)(result >> 64) ? 1 : 0;
}

inline VecElemU32
muladd(VecElemI64 &dst, VecElemI32 val_0, VecElemI32 val_1, VecElemI64 val_2)
{
    __int128_t u0 = (__int128_t)val_0;
    __int128_t u1 = (__int128_t)val_1;
    __int128_t u2 = (__int128_t)val_2;
    __int128_t result = u0 * u1 + u2;

    dst = (VecElemI64)result;

    return (VecElemU32)(result >> 64) ? 1 : 0;
}

/**
 * Unpack MXFP values from a register based on opsel value and type size
 */
template <typename T>
std::pair<T, T>
unpackMXOperands(uint32_t src, int opsel)
{
    // Specific to packed 2-component operands.
    constexpr int pack_count = 2;
    int pack_size = T::size() * pack_count;

    int upper_bit = opsel * pack_size + pack_size - 1;
    int lower_bit = opsel * pack_size;

    uint32_t opdata = bits(src, upper_bit, lower_bit);

    uint32_t first = bits(opdata, T::size() - 1, 0);
    uint32_t second = bits(opdata, 2 * T::size() - 1, T::size());

    return std::make_pair(T(second), T(first));
}

/**
 * Pack two MXFP values into one dword
 */
template <typename T>
uint32_t
packMXOperands32(T &upper_operand, T &lower_operand)
{
    assert(upper_operand.size() <= 16);
    assert(lower_operand.size() == upper_operand.size());

    uint16_t upper_value =
        bits(upper_operand.data, 31, 32 - upper_operand.size());
    uint16_t lower_value =
        bits(lower_operand.data, 31, 32 - lower_operand.size());

    uint32_t result = upper_value;
    result <<= upper_operand.size();
    result |= lower_value;

    return result;
}

/**
 * Pack two MXFP values into one qword
 */
template <typename T>
uint64_t
packMXOperands64(T &lower_operand, T &upper_operand)
{
    assert(upper_operand.size() <= 32);
    assert(lower_operand.size() == upper_operand.size());

    uint32_t upper_value =
        bits(upper_operand.data, 31, 32 - upper_operand.size());
    uint32_t lower_value =
        bits(lower_operand.data, 31, 32 - lower_operand.size());

    uint64_t result = upper_value;
    result <<= upper_operand.size();
    result |= lower_value;

    return result;
}

} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_COMMON_INSTS_INST_UTIL_HH__
