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

#include <memory>

#include "mem/cache/replacement_policies/brrip_rp.hh"
#include "mem/cache/replacement_policies/replaceable_entry.hh"
#include "params/BRRIPRP.hh"

namespace gem5
{
namespace
{

class InspectBRRIP : public replacement_policy::BRRIP
{
  public:
    using BRRIP::BRRIP;

    int
    rrpv(
        const std::shared_ptr<replacement_policy::ReplacementData> &data) const
    {
        return std::static_pointer_cast<BRRIPReplData>(data)->rrpv;
    }
};

BRRIPRPParams
params(unsigned btp, bool hit_priority = false)
{
    BRRIPRPParams p;
    p.eventq_index = 0;
    p.num_bits = 2;
    p.btp = btp;
    p.hit_priority = hit_priority;
    return p;
}

TEST(BRRIPRPTest, InvalidEntryTakesPriority)
{
    auto p = params(100);
    replacement_policy::BRRIP policy(p);
    ReplaceableEntry first;
    ReplaceableEntry second;
    first.replacementData = policy.instantiateEntry();
    second.replacementData = policy.instantiateEntry();
    ReplacementCandidates candidates{&first, &second};

    policy.reset(first.replacementData);
    EXPECT_EQ(policy.getVictim(candidates), &second);
    policy.reset(second.replacementData);
    policy.invalidate(first.replacementData);
    EXPECT_EQ(policy.getVictim(candidates), &first);
}

TEST(BRRIPRPTest, TouchProtectsAnEntryFromVictimization)
{
    for (const bool hit_priority : {false, true}) {
        auto p = params(100, hit_priority);
        replacement_policy::BRRIP policy(p);
        ReplaceableEntry first;
        ReplaceableEntry second;
        first.replacementData = policy.instantiateEntry();
        second.replacementData = policy.instantiateEntry();
        ReplacementCandidates candidates{&first, &second};

        policy.reset(first.replacementData);
        policy.reset(second.replacementData);
        policy.touch(first.replacementData);
        EXPECT_EQ(policy.getVictim(candidates), &second);
    }
}

TEST(BRRIPRPTest, HitPriorityDiffersFromFrequencyPriority)
{
    for (const bool hit_priority : {false, true}) {
        auto p = params(100, hit_priority);
        replacement_policy::BRRIP policy(p);
        ReplaceableEntry one_hit;
        ReplaceableEntry two_hits;
        one_hit.replacementData = policy.instantiateEntry();
        two_hits.replacementData = policy.instantiateEntry();
        policy.reset(one_hit.replacementData);
        policy.reset(two_hits.replacementData);
        policy.touch(one_hit.replacementData);
        policy.touch(two_hits.replacementData);
        policy.touch(two_hits.replacementData);

        // Frequency priority retains the difference between one and two
        // hits. Hit priority protects both entries equally after their hit.
        ReplacementCandidates candidates{&two_hits, &one_hit};
        EXPECT_EQ(policy.getVictim(candidates),
                  hit_priority ? &two_hits : &one_hit);
    }
}

TEST(BRRIPRPTest, InsertionProbabilityEndpoints)
{
    for (const unsigned btp : {0u, 100u}) {
        auto p = params(btp);
        InspectBRRIP policy(p);
        auto data = policy.instantiateEntry();
        policy.reset(data);
        EXPECT_EQ(policy.rrpv(data), btp == 0 ? 3 : 2);
    }
}

} // anonymous namespace
} // namespace gem5
