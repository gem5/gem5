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

#include "mem/cache/replacement_policies/bip_rp.hh"
#include "mem/cache/replacement_policies/replaceable_entry.hh"
#include "params/BIPRP.hh"
#include "sim/eventq.hh"

namespace gem5
{
namespace
{

EventQueue eventQueue("BIPRPTest Queue");

TEST(BIPRPTest, InsertionProbabilityEndpointsSelectDifferentVictims)
{
    curEventQueue(&eventQueue);

    for (const unsigned btp : {0u, 100u}) {
        BIPRPParams p;
        p.eventq_index = 0;
        p.btp = btp;
        replacement_policy::BIP policy(p);
        ReplaceableEntry older;
        ReplaceableEntry inserted;
        older.replacementData = policy.instantiateEntry();
        inserted.replacementData = policy.instantiateEntry();
        ReplacementCandidates candidates{&older, &inserted};

        eventQueue.setCurTick(curTick() + 10);
        policy.touch(older.replacementData);
        eventQueue.setCurTick(curTick() + 1);
        policy.reset(inserted.replacementData);
        EXPECT_EQ(policy.getVictim(candidates), btp == 0 ? &inserted : &older);

        eventQueue.setCurTick(curTick() + 1);
        policy.touch(inserted.replacementData);
        EXPECT_EQ(policy.getVictim(candidates), &older);
    }
}

TEST(BIPRPTest, InvalidatedEntryIsReplacedBeforeRecentEntry)
{
    curEventQueue(&eventQueue);
    BIPRPParams p;
    p.eventq_index = 0;
    p.btp = 100;
    replacement_policy::BIP policy(p);

    ReplaceableEntry recent;
    ReplaceableEntry invalidated;
    recent.replacementData = policy.instantiateEntry();
    invalidated.replacementData = policy.instantiateEntry();
    eventQueue.setCurTick(curTick() + 1);
    policy.reset(recent.replacementData);
    policy.reset(invalidated.replacementData);
    eventQueue.setCurTick(curTick() + 1);
    policy.touch(recent.replacementData);
    policy.invalidate(invalidated.replacementData);

    ReplacementCandidates candidates{&recent, &invalidated};
    EXPECT_EQ(policy.getVictim(candidates), &invalidated);
}

} // anonymous namespace
} // namespace gem5
