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
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include <memory>

#include "arch/riscv/mmu.hh"
#include "arch/riscv/pma_checker.hh"
#include "mem/request.hh"
#include "params/PMAChecker.hh"
#include "sim/eventq.hh"

namespace gem5::RiscvISA
{
namespace
{

class ScopedCurrentEventQueue
{
  public:
    ScopedCurrentEventQueue() { curEventQueue(getEventQueue(0)); }
    ~ScopedCurrentEventQueue() { curEventQueue(nullptr); }
};

TEST(PMACheckerTest, MarksOnlyRequestsContainedInUncacheableRange)
{
    ScopedCurrentEventQueue current_queue;

    PMACheckerParams params;
    params.name = "pma";
    params.eventq_index = 0;
    params.uncacheable = {AddrRange(0x1000, 0x2000)};
    PMAChecker checker(params);

    auto inside = std::make_shared<Request>(0x1ffc, 4, Request::Flags{}, 0);
    EXPECT_EQ(checker.check(inside, BaseMMU::Read), NoFault);
    EXPECT_TRUE(inside->isUncacheable());
    EXPECT_TRUE(inside->isStrictlyOrdered());

    auto crossing = std::make_shared<Request>(0x1ffe, 4, Request::Flags{}, 0);
    EXPECT_EQ(checker.check(crossing, BaseMMU::Read), NoFault);
    EXPECT_FALSE(crossing->isUncacheable());
    EXPECT_FALSE(crossing->isStrictlyOrdered());

    auto before = std::make_shared<Request>(0x0ffc, 4, Request::Flags{}, 0);
    auto start = std::make_shared<Request>(0x1000, 4, Request::Flags{}, 0);
    auto after = std::make_shared<Request>(0x2000, 4, Request::Flags{}, 0);
    EXPECT_EQ(checker.check(before, BaseMMU::Write), NoFault);
    EXPECT_FALSE(before->isUncacheable());
    EXPECT_EQ(checker.check(start, BaseMMU::Write), NoFault);
    EXPECT_TRUE(start->isUncacheable());
    EXPECT_EQ(checker.check(after, BaseMMU::Write), NoFault);
    EXPECT_FALSE(after->isUncacheable());

    PMACheckerParams replacement_params;
    replacement_params.name = "replacement";
    replacement_params.eventq_index = 0;
    PMAChecker replacement(replacement_params);
    replacement.takeOverFrom(&checker);
    auto taken_over =
        std::make_shared<Request>(0x1ffc, 4, Request::Flags{}, 0);
    EXPECT_EQ(replacement.check(taken_over, BaseMMU::Read), NoFault);
    EXPECT_TRUE(taken_over->isUncacheable());
}

TEST(PMACheckerTest, AllowsMisalignedAccessOnlyInConfiguredRange)
{
    ScopedCurrentEventQueue current_queue;

    PMACheckerParams params;
    params.name = "pma";
    params.eventq_index = 0;
    params.misaligned = {AddrRange(0x3000, 0x4000)};
    PMAChecker checker(params);

    Request::Flags flags;
    flags.set(MMU::WordAlign);
    auto allowed = std::make_shared<Request>(0x3001, 4, flags, 0);
    auto denied = std::make_shared<Request>(0x4001, 4, flags, 0);
    EXPECT_EQ(checker.check(allowed, BaseMMU::Read), NoFault);
    EXPECT_NE(checker.check(denied, BaseMMU::Read, 0x4001), NoFault);

    auto crossing = std::make_shared<Request>(0x3ffd, 4, flags, 0);
    EXPECT_NE(checker.check(crossing, BaseMMU::Write, 0x3ffd), NoFault);
    EXPECT_EQ(checker.check(crossing, BaseMMU::Execute), NoFault);

    PMACheckerParams replacement_params;
    replacement_params.name = "replacement";
    replacement_params.eventq_index = 0;
    PMAChecker replacement(replacement_params);
    replacement.takeOverFrom(&checker);
    EXPECT_EQ(replacement.check(allowed, BaseMMU::Read), NoFault);
    EXPECT_NE(replacement.check(denied, BaseMMU::Read, 0x4001), NoFault);
}

TEST(PMACheckerTest, ChecksVirtualAlignmentOnlyWhenNeeded)
{
    ScopedCurrentEventQueue current_queue;

    Request::Flags flags;
    flags.set(MMU::WordAlign);
    auto request = std::make_shared<Request>(0x1001, 4, flags, 0, 0, 0);

    PMACheckerParams strict_params;
    strict_params.name = "strict_pma";
    strict_params.eventq_index = 0;
    PMAChecker strict(strict_params);
    EXPECT_NE(strict.checkVAddrAlignment(request, BaseMMU::Read), NoFault);
    EXPECT_EQ(strict.checkVAddrAlignment(request, BaseMMU::Execute), NoFault);

    PMACheckerParams selective_params;
    selective_params.name = "selective_pma";
    selective_params.eventq_index = 0;
    selective_params.misaligned = {AddrRange(0x3000, 0x4000)};
    PMAChecker selective(selective_params);
    EXPECT_EQ(selective.checkVAddrAlignment(request, BaseMMU::Read), NoFault);
    request->setPaddr(0x3001);
    EXPECT_EQ(selective.check(request, BaseMMU::Read), NoFault);
    request->setPaddr(0x4001);
    EXPECT_NE(selective.check(request, BaseMMU::Read), NoFault);
}

} // anonymous namespace
} // namespace gem5::RiscvISA
