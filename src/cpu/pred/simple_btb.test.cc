/*
 * Copyright (c) 2026 The Regents of the University of California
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
 * HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include "arch/generic/pcstate.hh"
#include "cpu/pred/simple_btb.hh"
#include "mem/cache/replacement_policies/lru_rp.hh"
#include "params/BTBSetAssociative.hh"
#include "params/LRURP.hh"
#include "params/SimpleBTB.hh"
#include "params/SrcClockDomain.hh"
#include "params/VoltageDomain.hh"
#include "sim/clock_domain.hh"
#include "sim/eventq.hh"
#include "sim/power/power_model.hh"
#include "sim/voltage_domain.hh"

namespace gem5
{

// ClockedObject calls this only for configured power models. This test has
// none, so keep the standalone binary independent of power system sources.
void
PowerModel::setClockedObject(ClockedObject *)
{
    ADD_FAILURE() << "Unexpected power model in SimpleBTB test";
}

} // namespace gem5

namespace gem5::branch_prediction
{
namespace
{

TEST(SimpleBTBTest, StoresPerThreadTargetsAndInvalidatesEntries)
{
    EventQueue event_queue("btb_test");
    curEventQueue(&event_queue);

    VoltageDomainParams voltage_params;
    voltage_params.name = "voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.0};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams clock_params;
    clock_params.name = "clock";
    clock_params.eventq_index = 0;
    clock_params.voltage_domain = &voltage;
    clock_params.clock = {10};
    clock_params.domain_id = 1;
    clock_params.init_perf_level = 0;
    SrcClockDomain clock(clock_params);

    LRURPParams repl_params;
    repl_params.name = "replacement";
    repl_params.eventq_index = 0;
    replacement_policy::LRU replacement(repl_params);

    BTBSetAssociativeParams index_params;
    index_params.name = "index";
    index_params.eventq_index = 0;
    index_params.assoc = 2;
    index_params.num_entries = 4;
    index_params.set_shift = 2;
    index_params.tag_bits = 16;
    index_params.numThreads = 2;
    BTBSetAssociative indexing(index_params);

    SimpleBTBParams params;
    params.name = "btb";
    params.eventq_index = 0;
    params.clk_domain = &clock;
    params.numThreads = 2;
    params.latency = Cycles(2);
    params.numEntries = 4;
    params.associativity = 2;
    params.btbReplPolicy = &replacement;
    params.btbIndexingPolicy = &indexing;
    SimpleBTB btb(params);

    GenericISA::SimplePCState<4> first_target(0x100);
    GenericISA::SimplePCState<4> second_target(0x200);
    EXPECT_FALSE(btb.valid(0, 0x40));
    EXPECT_EQ(btb.lookup(0, 0x40).target, nullptr);

    btb.update(0, 0x40, first_target);
    btb.update(1, 0x40, second_target);
    ASSERT_TRUE(btb.valid(0, 0x40));
    ASSERT_TRUE(btb.valid(1, 0x40));
    auto first = btb.lookup(0, 0x40);
    auto second = btb.lookup(1, 0x40);
    ASSERT_NE(first.target, nullptr);
    ASSERT_NE(second.target, nullptr);
    EXPECT_EQ(first.target->instAddr(), 0x100);
    EXPECT_EQ(second.target->instAddr(), 0x200);
    EXPECT_EQ(first.latency, Cycles(2));

    btb.memInvalidate();
    EXPECT_FALSE(btb.valid(0, 0x40));
    EXPECT_FALSE(btb.valid(1, 0x40));

    // LRU records ticks, so separate insertion and lookup timestamps.
    event_queue.setCurTick(1);
    btb.update(0, 0x40, first_target);
    event_queue.setCurTick(2);
    btb.update(0, 0x48, second_target);
    ASSERT_TRUE(btb.valid(0, 0x40));
    ASSERT_TRUE(btb.valid(0, 0x48));
    event_queue.setCurTick(3);
    ASSERT_NE(btb.lookup(0, 0x40).target, nullptr);
    event_queue.setCurTick(4);
    btb.update(0, 0x50, second_target);
    EXPECT_TRUE(btb.valid(0, 0x40));
    EXPECT_FALSE(btb.valid(0, 0x48));
    EXPECT_TRUE(btb.valid(0, 0x50));

    btb.update(0, 0x40, second_target);
    auto updated = btb.lookup(0, 0x40);
    ASSERT_NE(updated.target, nullptr);
    EXPECT_EQ(updated.target->instAddr(), 0x200);
    EXPECT_EQ(btb.lookup(0, 0x48).target, nullptr);
}

} // anonymous namespace
} // namespace gem5::branch_prediction
