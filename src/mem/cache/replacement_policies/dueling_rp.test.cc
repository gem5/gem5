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
#include <memory>

#include "mem/cache/replacement_policies/dueling_rp.hh"
#include "mem/cache/replacement_policies/replaceable_entry.hh"
#include "params/BaseReplacementPolicy.hh"
#include "params/DuelingRP.hh"
#include "sim/root.hh"

namespace gem5
{

// statistics.cc only needs the root pointer for name lookup in this test.
Root *Root::_root = nullptr;

namespace
{

class CountingPolicy : public replacement_policy::Base
{
  private:
    const bool chooseLast;

  public:
    mutable unsigned resets = 0;
    mutable unsigned touches = 0;
    unsigned invalidations = 0;
    mutable unsigned selections = 0;

    CountingPolicy(const Params &p, bool choose_last)
        : Base(p), chooseLast(choose_last)
    {}

    void
    invalidate(
        const std::shared_ptr<replacement_policy::ReplacementData> &) override
    {
        ++invalidations;
    }

    void
    touch(const std::shared_ptr<replacement_policy::ReplacementData> &)
        const override
    {
        ++touches;
    }

    void
    reset(const std::shared_ptr<replacement_policy::ReplacementData> &)
        const override
    {
        ++resets;
    }

    ReplaceableEntry *
    getVictim(const ReplacementCandidates &candidates) const override
    {
        ++selections;
        return chooseLast ? candidates.back() : candidates.front();
    }

    std::shared_ptr<replacement_policy::ReplacementData>
    instantiateEntry() override
    {
        return std::make_shared<replacement_policy::ReplacementData>();
    }
};

TEST(DuelingRPTest, SamplesRouteToTheirPolicyAndRestoreEntryData)
{
    BaseReplacementPolicyParams child_params;
    child_params.eventq_index = 0;
    CountingPolicy first_policy(child_params, false);
    CountingPolicy second_policy(child_params, true);

    DuelingRPParams p;
    p.eventq_index = 0;
    p.constituency_size = 4;
    p.team_size = 2;
    p.replacement_policy_a = &first_policy;
    p.replacement_policy_b = &second_policy;
    replacement_policy::Dueling policy(p);

    std::array<ReplaceableEntry, 4> entries;
    std::array<std::shared_ptr<replacement_policy::ReplacementData>, 4> data;
    for (unsigned i = 0; i < entries.size(); ++i) {
        data[i] = policy.instantiateEntry();
        entries[i].replacementData = data[i];
        policy.reset(data[i]);
    }
    EXPECT_EQ(first_policy.resets, 4);
    EXPECT_EQ(second_policy.resets, 4);

    policy.touch(data[0]);
    policy.invalidate(data[0]);
    EXPECT_EQ(first_policy.touches, 1);
    EXPECT_EQ(second_policy.touches, 1);
    EXPECT_EQ(first_policy.invalidations, 1);
    EXPECT_EQ(second_policy.invalidations, 1);

    ReplacementCandidates first_team{&entries[0], &entries[1]};
    ReplacementCandidates second_team{&entries[2], &entries[3]};
    EXPECT_EQ(policy.getVictim(first_team), &entries[0]);
    EXPECT_EQ(policy.getVictim(second_team), &entries[3]);
    EXPECT_EQ(first_policy.selections, 1);
    EXPECT_EQ(second_policy.selections, 1);
    for (unsigned i = 0; i < entries.size(); ++i) {
        EXPECT_EQ(entries[i].replacementData, data[i]);
    }
}

TEST(DuelingRPTest, FollowerUsesPolicyWithFewerSampleMisses)
{
    BaseReplacementPolicyParams child_params;
    child_params.eventq_index = 0;
    CountingPolicy first_policy(child_params, false);
    CountingPolicy second_policy(child_params, true);

    DuelingRPParams p;
    p.eventq_index = 0;
    p.constituency_size = 6;
    p.team_size = 2;
    p.replacement_policy_a = &first_policy;
    p.replacement_policy_b = &second_policy;
    replacement_policy::Dueling policy(p);

    // Each constituency has two A samples, two followers, and two B samples.
    std::array<ReplaceableEntry, 6> entries;
    for (auto &entry : entries) {
        entry.replacementData = policy.instantiateEntry();
        policy.reset(entry.replacementData);
    }
    ReplacementCandidates followers{&entries[2], &entries[3]};
    const auto first_data = entries[2].replacementData;
    const auto second_data = entries[3].replacementData;

    // Misses in A's sample sets make B the better policy for followers.
    for (unsigned i = 0; i < 1024; ++i) {
        policy.reset(entries[0].replacementData);
    }
    EXPECT_EQ(policy.getVictim(followers), &entries[3]);

    // Misses in B's sample sets reverse the selected follower policy.
    for (unsigned i = 0; i < 1024; ++i) {
        policy.reset(entries[4].replacementData);
    }
    EXPECT_EQ(policy.getVictim(followers), &entries[2]);
    EXPECT_EQ(entries[2].replacementData, first_data);
    EXPECT_EQ(entries[3].replacementData, second_data);
}

} // anonymous namespace
} // namespace gem5
