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

#include "mem/cache/base.hh"
#include "params/WriteAllocator.hh"

namespace gem5
{
namespace
{

TEST(WriteAllocatorTest, ChangesModeOnlyAfterContiguousThresholds)
{
    WriteAllocatorParams params;
    params.name = "allocator";
    params.eventq_index = 0;
    params.block_size = 64;
    params.coalesce_limit = 1;
    params.no_allocate_limit = 2;
    params.delay_threshold = 2;
    WriteAllocator allocator(params);

    allocator.updateMode(0x0, 32, 0x0);
    allocator.updateMode(0x20, 32, 0x0);
    EXPECT_FALSE(allocator.coalesce());
    EXPECT_TRUE(allocator.allocate());
    EXPECT_TRUE(allocator.delay(0x0));
    EXPECT_TRUE(allocator.delay(0x0));
    EXPECT_FALSE(allocator.delay(0x0));

    allocator.updateMode(0x40, 32, 0x40);
    EXPECT_TRUE(allocator.coalesce());
    EXPECT_TRUE(allocator.allocate());
    allocator.updateMode(0x60, 32, 0x40);
    allocator.updateMode(0x80, 32, 0x80);
    EXPECT_TRUE(allocator.coalesce());
    EXPECT_FALSE(allocator.allocate());

    allocator.updateMode(0x200, 32, 0x200);
    EXPECT_FALSE(allocator.coalesce());
    EXPECT_TRUE(allocator.allocate());
}

TEST(WriteAllocatorTest, DefaultLineThresholdsAreStrictBoundaries)
{
    WriteAllocatorParams params;
    params.name = "allocator";
    params.eventq_index = 0;
    params.block_size = 64;
    params.coalesce_limit = 2;
    params.no_allocate_limit = 12;
    params.delay_threshold = 1;
    WriteAllocator allocator(params);

    for (unsigned line = 1; line <= 13; ++line) {
        const Addr address = 0x100 + (line - 1) * 64;
        allocator.updateMode(address, 64, address);
        if (line == 2) {
            EXPECT_FALSE(allocator.coalesce());
        } else if (line == 3) {
            EXPECT_TRUE(allocator.coalesce());
            EXPECT_TRUE(allocator.allocate());
        } else if (line == 12) {
            EXPECT_TRUE(allocator.allocate());
        } else if (line == 13) {
            EXPECT_TRUE(allocator.coalesce());
            EXPECT_FALSE(allocator.allocate());
        }
    }

    allocator.reset();
    EXPECT_FALSE(allocator.coalesce());
    EXPECT_TRUE(allocator.allocate());
}

} // anonymous namespace
} // namespace gem5
