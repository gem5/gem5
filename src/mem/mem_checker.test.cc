/*
 * Copyright (c) 2026 The Regents of the University of California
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
 * HOLDERS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include <cstdint>

#include "mem/mem_checker.hh"
#include "params/MemChecker.hh"
#include "sim/eventq.hh"

namespace gem5
{
namespace
{

class MemCheckerTest : public ::testing::Test
{
  protected:
    EventQueue queue{"MemCheckerTest"};
    EventQueue *previousQueue = curEventQueue();
    MemCheckerParams params;

    void
    SetUp() override
    {
        curEventQueue(&queue);
        params.name = "checker";
        params.eventq_index = 0;
    }

    void
    TearDown() override
    {
        curEventQueue(previousQueue);
    }
};

TEST_F(MemCheckerTest, AcceptsCompletedWriteAndReportsWrongByte)
{
    MemChecker checker(params);
    const uint8_t written = 0xab;
    const auto write = checker.startWrite(1, 0x100, 1, &written);
    checker.completeWrite(write, 2, 0x100, 1);

    const auto correctRead = checker.startRead(3, 0x100, 1);
    uint8_t observed = written;
    EXPECT_TRUE(checker.completeRead(correctRead, 4, 0x100, 1, &observed));

    const auto wrongRead = checker.startRead(5, 0x100, 1);
    observed = 0xcd;
    EXPECT_FALSE(checker.completeRead(wrongRead, 6, 0x100, 1, &observed));
    EXPECT_NE(checker.getErrorMessage().find("address 0x100"),
              std::string::npos);
    EXPECT_NE(checker.getErrorMessage().find("0xab"), std::string::npos);
}

TEST_F(MemCheckerTest, AbortedWriteDoesNotReplaceCompletedValue)
{
    MemChecker checker(params);
    const uint8_t original = 0x11;
    const auto first = checker.startWrite(1, 0x200, 1, &original);
    checker.completeWrite(first, 2, 0x200, 1);

    const uint8_t aborted = 0x22;
    const auto second = checker.startWrite(3, 0x200, 1, &aborted);
    checker.abortWrite(second, 0x200, 1);

    const auto read = checker.startRead(4, 0x200, 1);
    uint8_t observed = original;
    EXPECT_TRUE(checker.completeRead(read, 5, 0x200, 1, &observed));
}

TEST_F(MemCheckerTest, OverlappingWritesPermitEitherValueButNotOlderData)
{
    for (const uint8_t expected : {uint8_t{0x22}, uint8_t{0x33}}) {
        MemChecker checker(params);
        const uint8_t old_value = 0x11;
        const auto initial = checker.startWrite(1, 0x300, 1, &old_value);
        checker.completeWrite(initial, 2, 0x300, 1);

        const uint8_t first_value = 0x22;
        const uint8_t second_value = 0x33;
        const auto first = checker.startWrite(3, 0x300, 1, &first_value);
        const auto second = checker.startWrite(4, 0x300, 1, &second_value);
        const auto overlapping_read = checker.startRead(5, 0x300, 1);
        checker.completeWrite(first, 6, 0x300, 1);
        checker.completeWrite(second, 7, 0x300, 1);

        uint8_t observed = expected;
        EXPECT_TRUE(
            checker.completeRead(overlapping_read, 8, 0x300, 1, &observed));

        const auto stale_read = checker.startRead(9, 0x300, 1);
        observed = old_value;
        EXPECT_FALSE(
            checker.completeRead(stale_read, 10, 0x300, 1, &observed));
    }
}

TEST_F(MemCheckerTest, ChecksEachByteOfAMultiByteRead)
{
    MemChecker checker(params);
    const uint8_t written[] = {0x12, 0x34};
    const auto write = checker.startWrite(1, 0x400, 2, written);
    checker.completeWrite(write, 2, 0x400, 2);

    const auto correct_read = checker.startRead(3, 0x400, 2);
    uint8_t observed[] = {0x12, 0x34};
    EXPECT_TRUE(checker.completeRead(correct_read, 4, 0x400, 2, observed));

    const auto wrong_read = checker.startRead(5, 0x400, 2);
    observed[1] = 0x35;
    EXPECT_FALSE(checker.completeRead(wrong_read, 6, 0x400, 2, observed));
    EXPECT_NE(checker.getErrorMessage().find("address 0x401"),
              std::string::npos);
}

} // anonymous namespace
} // namespace gem5
