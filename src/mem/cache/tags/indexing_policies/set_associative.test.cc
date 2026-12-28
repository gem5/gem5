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

#include <array>

#include "mem/cache/tags/indexing_policies/set_associative.hh"
#include "params/SetAssociative.hh"

namespace gem5
{
namespace
{

TEST(SetAssociativeTest, MapsEveryWayToTheSameSet)
{
    SetAssociativeParams params;
    params.name = "index";
    params.eventq_index = 0;
    params.assoc = 2;
    params.size = 512;
    params.entry_size = 64;
    SetAssociative policy(params);

    std::array<ReplaceableEntry, 8> entries;
    for (unsigned i = 0; i < entries.size(); ++i) {
        policy.setEntry(&entries[i], i);
    }

    const auto first = policy.getPossibleEntries(0x40);
    ASSERT_EQ(first.size(), 2);
    EXPECT_EQ(first[0], &entries[2]);
    EXPECT_EQ(first[1], &entries[3]);
    EXPECT_EQ(policy.getPossibleEntries(0x7f), first);
    EXPECT_EQ(policy.getPossibleEntries(0x140), first);
    EXPECT_EQ(policy.extractTag(0x40), 0);
    EXPECT_EQ(policy.extractTag(0x140), 1);

    const auto last_set = policy.getPossibleEntries(0xc0);
    ASSERT_EQ(last_set.size(), 2);
    EXPECT_EQ(last_set[0], &entries[6]);
    EXPECT_EQ(last_set[1], &entries[7]);
    const auto wrapped_set = policy.getPossibleEntries(0x100);
    ASSERT_EQ(wrapped_set.size(), 2);
    EXPECT_EQ(wrapped_set[0], &entries[0]);
    EXPECT_EQ(wrapped_set[1], &entries[1]);
    EXPECT_EQ(policy.extractTag(0xc0), 0);
    EXPECT_EQ(policy.extractTag(0x100), 1);
}

} // anonymous namespace
} // namespace gem5
