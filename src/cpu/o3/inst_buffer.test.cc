/*
 * Copyright (c) 2026 Google LLC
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

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "base/gtest/logging.hh"
#include "base/types.hh"
#include "cpu/o3/inst_buffer.hh"

namespace gem5
{

namespace o3
{

namespace
{

using Entry = InstructionBuffer::Entry;

constexpr unsigned kNumThreads = 2;
constexpr unsigned kBlockSize = 64;

constexpr Addr kBlockA = 0x1000;
constexpr Addr kBlockB = 0x2000;
constexpr Addr kBlockC = 0x3000;
constexpr Addr kHighPC = 0x100001000ULL;
constexpr Addr kLowAlias = 0x00001000ULL;
constexpr Addr kTopPC = ~static_cast<Addr>(kBlockSize - 1);

InstructionBuffer
makeBuffer(unsigned block_size = kBlockSize,
           unsigned num_threads = kNumThreads)
{
    return InstructionBuffer("inst_buffer", num_threads, block_size);
}

std::vector<uint8_t>
makeBlock(uint8_t seed)
{
    std::vector<uint8_t> block_bytes(kBlockSize);
    for (unsigned i = 0; i < kBlockSize; ++i) {
        block_bytes[i] = static_cast<uint8_t>(seed + i);
    }
    return block_bytes;
}

TEST(InstructionBufferTest, RejectsNonPowerOfTwoOrZeroBlockSize)
{
    gtestLogOutput.str("");
    EXPECT_THROW(makeBuffer(/*block_size=*/48), gem5::GTestException);
    EXPECT_THAT(gtestLogOutput.str(),
                ::testing::HasSubstr("must be a power of 2"));

    gtestLogOutput.str("");
    EXPECT_THROW(makeBuffer(/*block_size=*/0), gem5::GTestException);
    EXPECT_THAT(gtestLogOutput.str(),
                ::testing::HasSubstr("must be a power of 2"));
}

TEST(InstructionBufferTest, RejectsZeroThreads)
{
    gtestLogOutput.str("");
    EXPECT_THROW(makeBuffer(kBlockSize, /*num_threads=*/0),
                 gem5::GTestException);
    EXPECT_THAT(gtestLogOutput.str(),
                ::testing::HasSubstr("numThreads must be > 0"));
}

TEST(InstructionBufferTest, StartsEmpty)
{
    InstructionBuffer buffer = makeBuffer();
    for (ThreadID tid = 0; tid < kNumThreads; ++tid) {
        EXPECT_EQ(buffer.lookup(tid, kBlockA), nullptr);
        EXPECT_FALSE(buffer.contains(tid, kBlockA));
        EXPECT_FALSE(buffer.contains(tid, 0));
    }
}

TEST(InstructionBufferTest, InsertThenLookupReturnsSameEntry)
{
    InstructionBuffer buffer = makeBuffer();
    const std::vector<uint8_t> block_bytes = makeBlock(0x10);

    Entry *inserted = buffer.insert(0, kBlockA + 8, block_bytes.data());
    ASSERT_NE(inserted, nullptr);
    EXPECT_TRUE(inserted->valid);
    EXPECT_EQ(inserted->pc, kBlockA);
    EXPECT_EQ(inserted->data, block_bytes);

    EXPECT_EQ(buffer.lookup(0, kBlockA), inserted);
    EXPECT_EQ(buffer.lookup(0, kBlockA + kBlockSize - 4), inserted);
    EXPECT_TRUE(buffer.contains(0, kBlockA + 4));

    EXPECT_EQ(buffer.lookup(0, kBlockA + kBlockSize), nullptr);
    EXPECT_EQ(buffer.lookup(0, kBlockA - 4), nullptr);
    EXPECT_FALSE(buffer.contains(0, kBlockA + kBlockSize));
}

TEST(InstructionBufferTest, ThreadsHaveIndependentStorage)
{
    InstructionBuffer buffer = makeBuffer();
    const std::vector<uint8_t> block_t0 = makeBlock(0x10);
    const std::vector<uint8_t> block_t1 = makeBlock(0x20);

    buffer.insert(0, kBlockA, block_t0.data());
    EXPECT_FALSE(buffer.contains(1, kBlockA));
    EXPECT_EQ(buffer.lookup(1, kBlockA), nullptr);

    buffer.insert(1, kBlockA, block_t1.data());
    Entry *entry0 = buffer.lookup(0, kBlockA);
    Entry *entry1 = buffer.lookup(1, kBlockA);
    ASSERT_NE(entry0, nullptr);
    ASSERT_NE(entry1, nullptr);
    EXPECT_NE(entry0, entry1);
    EXPECT_EQ(entry0->data, block_t0);
    EXPECT_EQ(entry1->data, block_t1);
}

TEST(InstructionBufferTest, HandlesAddressesAboveFourGiBAndTopOfSpace)
{
    InstructionBuffer buffer = makeBuffer();
    const std::vector<uint8_t> block_bytes = makeBlock(0x10);

    Entry *high_entry = buffer.insert(0, kHighPC + 12, block_bytes.data());
    ASSERT_NE(high_entry, nullptr);
    EXPECT_EQ(high_entry->pc, kHighPC);
    EXPECT_TRUE(buffer.contains(0, kHighPC));
    EXPECT_EQ(buffer.lookup(0, kHighPC + kBlockSize - 1), high_entry);
    EXPECT_FALSE(buffer.contains(0, kLowAlias));

    Entry *top_entry =
        buffer.insert(1, kTopPC + kBlockSize - 4, block_bytes.data());
    ASSERT_NE(top_entry, nullptr);
    EXPECT_EQ(top_entry->pc, kTopPC);
    EXPECT_EQ(buffer.lookup(1, kTopPC + kBlockSize - 1), top_entry);
    EXPECT_FALSE(buffer.contains(1, kTopPC - kBlockSize));
}

TEST(InstructionBufferTest, InvalidateAllAndFlushAllClearEntriesCleanly)
{
    InstructionBuffer buffer = makeBuffer();
    const std::vector<uint8_t> first = makeBlock(0x10);
    const std::vector<uint8_t> second = makeBlock(0x20);

    buffer.insert(0, kBlockA, first.data());
    buffer.insert(1, kBlockB, first.data());

    buffer.invalidateAll(1);
    EXPECT_TRUE(buffer.contains(0, kBlockA));
    EXPECT_FALSE(buffer.contains(1, kBlockB));

    buffer.insert(1, kBlockC, first.data());
    buffer.flushAll();
    EXPECT_FALSE(buffer.contains(0, kBlockA));
    EXPECT_FALSE(buffer.contains(1, kBlockC));

    Entry *reused = buffer.insert(0, kBlockA, second.data());
    ASSERT_NE(reused, nullptr);
    EXPECT_TRUE(reused->valid);
    EXPECT_EQ(reused->data, second);
}

} // anonymous namespace

} // namespace o3
} // namespace gem5
