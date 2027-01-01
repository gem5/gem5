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

#include "mem/cache/tags/indexing_policies/skewed_associative.hh"
#include "params/SkewedAssociative.hh"

namespace gem5
{
namespace
{

TEST(SkewedAssociativeTest, SelectsWaySpecificSetsWithoutLineOffset)
{
    SkewedAssociativeParams params;
    params.name = "index";
    params.eventq_index = 0;
    params.assoc = 4;
    params.size = 1024;
    params.entry_size = 64;
    SkewedAssociative policy(params);

    std::array<ReplaceableEntry, 16> entries;
    for (unsigned i = 0; i < entries.size(); ++i) {
        policy.setEntry(&entries[i], i);
    }

    // In a four-set cache, set and tag bits both feed the skew. These
    // candidates are not the conventional set-one entries (4 through 7).
    const auto line = policy.getPossibleEntries(0x40);
    ASSERT_EQ(line.size(), 4);
    EXPECT_EQ(line[0], &entries[8]);
    EXPECT_EQ(line[1], &entries[13]);
    EXPECT_EQ(line[2], &entries[10]);
    EXPECT_EQ(line[3], &entries[15]);
    EXPECT_EQ(policy.getPossibleEntries(0x7f), line);
    for (unsigned way = 0; way < line.size(); ++way) {
        ASSERT_NE(line[way], nullptr);
        EXPECT_EQ(line[way]->getWay(), way);
    }

    // Both addresses have conventional set one, but a different tag must
    // change at least one skewed candidate.
    const auto different_tag = policy.getPossibleEntries(0x140);
    ASSERT_EQ(different_tag.size(), line.size());
    EXPECT_NE(different_tag, line);
    for (unsigned way = 0; way < different_tag.size(); ++way) {
        ASSERT_NE(different_tag[way], nullptr);
        EXPECT_EQ(different_tag[way]->getWay(), way);
    }
}

} // anonymous namespace
} // namespace gem5
