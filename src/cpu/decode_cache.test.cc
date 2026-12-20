/*
 * Copyright (c) 2026 The asg-gem5 contributors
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

#include <gtest/gtest.h>

#include "cpu/decode_cache.hh"

using namespace gem5;

namespace
{

// Like StaticInstPtr, entries start out empty.
struct Entry
{
    int value = 0;
};

} // anonymous namespace

TEST(DecodeCacheAddrMap, LookupCreatesOneChunkPerPage)
{
    decode_cache::AddrMap<Entry> map;
    EXPECT_EQ(map.size(), 0);

    map.lookup(0x1000).value = 1;
    map.lookup(0x1ffc).value = 2;
    EXPECT_EQ(map.size(), 1);

    map.lookup(0x7000).value = 3;
    EXPECT_EQ(map.size(), 2);

    EXPECT_EQ(map.lookup(0x1000).value, 1);
    EXPECT_EQ(map.lookup(0x1ffc).value, 2);
    EXPECT_EQ(map.lookup(0x7000).value, 3);
}

TEST(DecodeCacheAddrMap, EvictOldestOnlyOnMiss)
{
    decode_cache::AddrMap<Entry, 12, 2> map;
    map.lookup(0x1000).value = 1;
    map.lookup(0x2000).value = 2;
    EXPECT_EQ(map.lookup(0x1000).value, 1);
    map.lookup(0x3000).value = 3;
    EXPECT_EQ(map.size(), 2);
    EXPECT_EQ(map.lookup(0x2000).value, 2);
    EXPECT_EQ(map.lookup(0x1000).value, 0);
    EXPECT_EQ(map.lookup(0x3000).value, 3);
}

TEST(DecodeCacheAddrMap, EvictRecentChunk)
{
    decode_cache::AddrMap<Entry, 12, 1> map;
    map.lookup(0).value = 1;
    map.lookup(0x1000).value = 2;
    EXPECT_EQ(map.lookup(0).value, 0);
    EXPECT_EQ(map.size(), 1);
}
