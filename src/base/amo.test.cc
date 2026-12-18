/*
 * Copyright (c) 2020 The Regents of the University of California
 * Copyright 2026 Google LLC
 * All rights reserved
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

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <string>

#include "base/amo.hh"

using namespace gem5;

void
multiply2Op(int *b, int a)
{
    *b *= a;
}

void
multiply3Op(int *b, int a, int c)
{
    *b *= a * c;
}

void
addSubColumns(int *b, const std::array<int, 2>& a, const std::array<int, 2>& c)
{
    *b += a[0] + c[0];
    *b -= a[1] + c[1];
}

TEST(AmoTest, AtomicOpMin)
{
    // test with ints and strings
    int test_int_smaller = 5;
    int test_int_bigger = 15;
    std::string test_string_smaller = "apple";
    std::string test_string_bigger = "cat";

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpMin<int>>(10);
    std::unique_ptr<TypedAtomicOpFunctor<std::string>> amo_op_string =
        std::make_unique<AtomicOpMin<std::string>>("base");
    amo_op_int->execute(&test_int_smaller);
    amo_op_int->execute(&test_int_bigger);
    amo_op_string->execute(&test_string_smaller);
    amo_op_string->execute(&test_string_bigger);

    EXPECT_EQ(test_int_smaller, 5);
    EXPECT_EQ(test_int_bigger, 10);
    EXPECT_EQ(test_string_smaller, "apple");
    EXPECT_EQ(test_string_bigger, "base");
}

TEST(AmoTest, AtomicOpMax)
{
    int test_int_smaller = 5;
    int test_int_bigger = 15;
    std::string test_string_smaller = "apple";
    std::string test_string_bigger = "cat";

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpMax<int>>(10);
    std::unique_ptr<TypedAtomicOpFunctor<std::string>> amo_op_string =
        std::make_unique<AtomicOpMax<std::string>>("base");
    amo_op_int->execute(&test_int_smaller);
    amo_op_int->execute(&test_int_bigger);
    amo_op_string->execute(&test_string_smaller);
    amo_op_string->execute(&test_string_bigger);

    EXPECT_EQ(test_int_smaller, 10);
    EXPECT_EQ(test_int_bigger, 15);
    EXPECT_EQ(test_string_smaller, "base");
    EXPECT_EQ(test_string_bigger, "cat");
}

TEST(AmoTest, AtomicOpDec)
{
    int test_int = 10;
    char test_char = 'c';

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpDec<int>>();
    std::unique_ptr<TypedAtomicOpFunctor<char>> amo_op_char =
        std::make_unique<AtomicOpDec<char>>();
    amo_op_int->execute(&test_int);
    amo_op_char->execute(&test_char);

    EXPECT_EQ(test_int, 9);
    EXPECT_EQ(test_char, 'b');
}

TEST(AmoTest, AtomicOpInc)
{
    int test_int = 10;
    char test_char = 'c';

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpInc<int>>();
    std::unique_ptr<TypedAtomicOpFunctor<char>> amo_op_char =
        std::make_unique<AtomicOpInc<char>>();
    amo_op_int->execute(&test_int);
    amo_op_char->execute(&test_char);

    EXPECT_EQ(test_int, 11);
    EXPECT_EQ(test_char, 'd');
}

TEST(AmoTest, AtomicOpSub)
{
    int test_int = 10;
    char test_char = 'c';

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpSub<int>>(2);
    std::unique_ptr<TypedAtomicOpFunctor<char>> amo_op_char =
        std::make_unique<AtomicOpSub<char>>('a');
    amo_op_int->execute(&test_int);
    amo_op_char->execute(&test_char);

    EXPECT_EQ(test_int, 8);
    EXPECT_EQ(test_char, 2);
}

TEST(AmoTest, AtomicOpAdd)
{
    int test_int = 10;
    char test_char = 'c';

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpAdd<int>>(2);
    std::unique_ptr<TypedAtomicOpFunctor<char>> amo_op_char =
        std::make_unique<AtomicOpAdd<char>>(2);
    amo_op_int->execute(&test_int);
    amo_op_char->execute(&test_char);

    EXPECT_EQ(test_int, 12);
    EXPECT_EQ(test_char, 'e');
}

TEST(AmoTest, AtomicOpExch)
{
    int test_int = 10;
    char test_char = 'c';

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpExch<int>>(2);
    std::unique_ptr<TypedAtomicOpFunctor<char>> amo_op_char =
        std::make_unique<AtomicOpExch<char>>('a');
    amo_op_int->execute(&test_int);
    amo_op_char->execute(&test_char);

    EXPECT_EQ(test_int, 2);
    EXPECT_EQ(test_char, 'a');
}

TEST(AmoTest, AtomicOpXor)
{
    int test_int = 10;
    char test_char = 'c';

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpXor<int>>(2);
    std::unique_ptr<TypedAtomicOpFunctor<char>> amo_op_char =
        std::make_unique<AtomicOpXor<char>>('a');
    amo_op_int->execute(&test_int);
    amo_op_char->execute(&test_char);

    EXPECT_EQ(test_int, 8); // 1010 ^ 0010 = 1000
    EXPECT_EQ(test_char, 2); // 99 ^ 97 = 2
}

TEST(AmoTest, AtomicOpOr)
{
    int test_int = 8;
    bool test_bool = true;

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpOr<int>>(2);
    std::unique_ptr<TypedAtomicOpFunctor<bool>> amo_op_bool =
        std::make_unique<AtomicOpOr<bool>>(false);
    amo_op_int->execute(&test_int);
    amo_op_bool->execute(&test_bool);

    EXPECT_EQ(test_int, 10);
    EXPECT_EQ(test_bool, true);
}

TEST(AmoTest, AtomicOpAnd)
{
    int test_int = 10;
    char test_char = 'c';

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicOpAnd<int>>(6);
    std::unique_ptr<TypedAtomicOpFunctor<char>> amo_op_char =
        std::make_unique<AtomicOpAnd<char>>('a');
    amo_op_int->execute(&test_int);
    amo_op_char->execute(&test_char);

    EXPECT_EQ(test_int, 2);
    EXPECT_EQ(test_char, 'a');
}

TEST(AmoTest, AtomicGeneric2Op)
{
    int test_int = 9;

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicGeneric2Op<int>>(9, multiply2Op);
    amo_op_int->execute(&test_int);

    EXPECT_EQ(test_int, 81);
}

TEST(AmoTest, AtomicGeneric3Op)
{
    int test_int = 2;

    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
        std::make_unique<AtomicGeneric3Op<int>>(4, 3, multiply3Op);
    amo_op_int->execute(&test_int);

    EXPECT_EQ(test_int, 24);
}

TEST(AmoTest, AtomicGenericPair3Op)
{
    int test_int = 5;

    std::array<int, 2> a = {6, 3};
    std::array<int, 2> c = {10, 8};
    std::unique_ptr<TypedAtomicOpFunctor<int>> amo_op_int =
            std::make_unique<AtomicGenericPair3Op<int>>(a, c, addSubColumns);
    amo_op_int->execute(&test_int);

    EXPECT_EQ(test_int, 10);
}

TEST(AmoTest, UnalignedByteBufferAccess)
{
    alignas(16) uint8_t buf[32] = {};
    uint64_t init = 0x1122334455667788ULL;
    std::memcpy(buf + 2, &init, sizeof(init));

    AtomicOpAdd<uint64_t> add_op(0x10);
    add_op(buf + 2);

    uint64_t out = 0;
    std::memcpy(&out, buf + 2, sizeof(out));
    EXPECT_EQ(out, 0x1122334455667798ULL);

    uint32_t pair_init[2] = {0x12345678U, 0x9abcdef0U};
    std::memcpy(buf + 3, pair_init, sizeof(pair_init));
    std::array<uint32_t, 2> expected = {0x12345678U, 0x9abcdef0U};
    std::array<uint32_t, 2> desired = {0xdeadbeefU, 0xcafebabeU};
    AtomicGenericPair3Op<uint32_t> cas_pair(
        expected, desired,
        [](uint32_t *b, std::array<uint32_t, 2> &a,
           std::array<uint32_t, 2> c) {
            if (b[0] == a[0] && b[1] == a[1]) {
                b[0] = c[0];
                b[1] = c[1];
            }
        });
    cas_pair(buf + 3);

    uint32_t pair_out[2] = {};
    std::memcpy(pair_out, buf + 3, sizeof(pair_out));
    EXPECT_EQ(pair_out[0], 0xdeadbeefU);
    EXPECT_EQ(pair_out[1], 0xcafebabeU);

    uint64_t pair64_init[2] = {
        0x0123456789abcdefULL,
        0xfedcba9876543210ULL,
    };
    std::memcpy(buf + 5, pair64_init, sizeof(pair64_init));
    std::array<uint64_t, 2> expected64 = {
        0x0123456789abcdefULL,
        0xfedcba9876543210ULL,
    };
    std::array<uint64_t, 2> desired64 = {
        0x1111222233334444ULL,
        0x5555666677778888ULL,
    };
    AtomicGenericPair3Op<uint64_t> cas_pair64(
        expected64, desired64,
        [](uint64_t *b, std::array<uint64_t, 2> &a,
           std::array<uint64_t, 2> c) {
            if (b[0] == a[0] && b[1] == a[1]) {
                b[0] = c[0];
                b[1] = c[1];
            }
        });
    cas_pair64(buf + 5);

    uint64_t pair64_out[2] = {};
    std::memcpy(pair64_out, buf + 5, sizeof(pair64_out));
    EXPECT_EQ(pair64_out[0], 0x1111222233334444ULL);
    EXPECT_EQ(pair64_out[1], 0x5555666677778888ULL);
}
