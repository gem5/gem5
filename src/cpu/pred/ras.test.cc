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
#include "cpu/pred/ras.hh"
#include "params/ReturnAddrStack.hh"

namespace gem5::branch_prediction
{
namespace
{

TEST(ReturnAddrStackTest, RestoresSquashedReturnWithoutChangingOtherThread)
{
    ReturnAddrStackParams params;
    params.name = "ras";
    params.eventq_index = 0;
    params.numThreads = 2;
    params.numEntries = 2;
    ReturnAddrStack ras(params);

    GenericISA::SimplePCState<4> first_return(0x100);
    GenericISA::SimplePCState<4> other_return(0x200);
    void *first_call = nullptr;
    void *other_call = nullptr;
    ras.push(0, first_return, first_call);
    ras.push(1, other_return, other_call);
    ras.commit(0, false, BranchType::CallDirect, first_call);
    ras.commit(1, false, BranchType::CallDirect, other_call);

    void *speculative_return = nullptr;
    const PCStateBase *target = ras.pop(0, speculative_return);
    ASSERT_NE(target, nullptr);
    EXPECT_EQ(target->instAddr(), 0x100);
    ras.squash(0, speculative_return);
    EXPECT_EQ(speculative_return, nullptr);

    void *replayed_return = nullptr;
    target = ras.pop(0, replayed_return);
    ASSERT_NE(target, nullptr);
    EXPECT_EQ(target->instAddr(), 0x100);
    ras.commit(0, false, BranchType::Return, replayed_return);

    void *second_thread_return = nullptr;
    target = ras.pop(1, second_thread_return);
    ASSERT_NE(target, nullptr);
    EXPECT_EQ(target->instAddr(), 0x200);
    ras.commit(1, false, BranchType::Return, second_thread_return);
}

TEST(ReturnAddrStackTest, WrapsAtCapacityAndSquashesSpeculativeCall)
{
    ReturnAddrStackParams params;
    params.name = "small_ras";
    params.eventq_index = 0;
    params.numThreads = 1;
    params.numEntries = 2;
    ReturnAddrStack ras(params);

    GenericISA::SimplePCState<4> first(0x100);
    GenericISA::SimplePCState<4> second(0x200);
    GenericISA::SimplePCState<4> third(0x300);
    for (const auto *address : {&first, &second, &third}) {
        void *history = nullptr;
        ras.push(0, *address, history);
        ras.commit(0, false, BranchType::CallDirect, history);
    }

    void *history = nullptr;
    const PCStateBase *target = ras.pop(0, history);
    ASSERT_NE(target, nullptr);
    EXPECT_EQ(target->instAddr(), 0x300);
    ras.commit(0, false, BranchType::Return, history);

    target = ras.pop(0, history);
    ASSERT_NE(target, nullptr);
    EXPECT_EQ(target->instAddr(), 0x200);
    ras.squash(0, history);

    GenericISA::SimplePCState<4> speculative(0x400);
    ras.push(0, speculative, history);
    ras.squash(0, history);
    target = ras.pop(0, history);
    ASSERT_NE(target, nullptr);
    EXPECT_EQ(target->instAddr(), 0x200);
    ras.commit(0, false, BranchType::Return, history);

    ras.reset();
    GenericISA::SimplePCState<4> after_reset(0x500);
    ras.push(0, after_reset, history);
    ras.commit(0, false, BranchType::CallDirect, history);
    target = ras.pop(0, history);
    ASSERT_NE(target, nullptr);
    EXPECT_EQ(target->instAddr(), 0x500);
    ras.commit(0, false, BranchType::Return, history);
}

TEST(ReturnAddrStackTest, EmptyStackNeverPredictsAStaleReturn)
{
    ReturnAddrStackParams params;
    params.name = "empty_ras";
    params.eventq_index = 0;
    params.numThreads = 1;
    params.numEntries = 2;
    ReturnAddrStack ras(params);

    GenericISA::SimplePCState<4> first(0x100);
    GenericISA::SimplePCState<4> second(0x200);
    for (const auto *address : {&first, &second}) {
        void *history = nullptr;
        ras.push(0, *address, history);
        ras.commit(0, false, BranchType::CallDirect, history);
    }

    for (const Addr expected : {0x200, 0x100}) {
        void *history = nullptr;
        const PCStateBase *target = ras.pop(0, history);
        ASSERT_NE(target, nullptr);
        EXPECT_EQ(target->instAddr(), expected);
        ras.commit(0, false, BranchType::Return, history);
    }

    void *history = nullptr;
    EXPECT_EQ(ras.pop(0, history), nullptr);
    EXPECT_EQ(history, nullptr);
    ras.squash(0, history);

    ras.push(0, first, history);
    ras.commit(0, false, BranchType::CallDirect, history);
    const PCStateBase *target = ras.pop(0, history);
    ASSERT_NE(target, nullptr);
    EXPECT_EQ(target->instAddr(), 0x100);
    ras.commit(0, false, BranchType::Return, history);

    ras.push(0, second, history);
    ras.commit(0, false, BranchType::CallDirect, history);
    ras.reset();
    EXPECT_EQ(ras.pop(0, history), nullptr);
    EXPECT_EQ(history, nullptr);
}

} // anonymous namespace
} // namespace gem5::branch_prediction
