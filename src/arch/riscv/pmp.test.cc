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

#include "arch/riscv/faults.hh"
#include "arch/riscv/pmp.hh"
#include "mem/request.hh"
#include "params/PMP.hh"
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

TEST(PMPTest, ChecksPermissionsAndLockedEntries)
{
    ScopedCurrentEventQueue current_queue;

    PMPParams params;
    params.name = "pmp";
    params.eventq_index = 0;
    params.pmp_entries = 2;
    PMP pmp(params);

    constexpr Addr address = 0x1000;
    auto request = std::make_shared<Request>(address, 4, Request::Flags{}, 0);

    // NA4 entry at address, initially granting read access only.
    ASSERT_TRUE(pmp.pmpUpdateAddr(0, address >> 2));
    ASSERT_TRUE(pmp.pmpUpdateCfg(0, 0x10 | 0x1));
    EXPECT_EQ(pmp.pmpCheck(request, BaseMMU::Read, PRV_U, nullptr), NoFault);
    EXPECT_NE(pmp.pmpCheck(request, BaseMMU::Write, PRV_U, nullptr), NoFault);
    EXPECT_EQ(pmp.pmpCheck(request, BaseMMU::Write, PRV_M, nullptr), NoFault);

    // Locking the entry applies its permissions even in M mode and prevents
    // subsequent writes to its address and configuration registers.
    ASSERT_TRUE(pmp.pmpUpdateCfg(0, 0x80 | 0x10 | 0x1));
    EXPECT_NE(pmp.pmpCheck(request, BaseMMU::Write, PRV_M, nullptr), NoFault);
    EXPECT_FALSE(pmp.pmpUpdateAddr(0, (address + 4) >> 2));
    EXPECT_FALSE(pmp.pmpUpdateCfg(0, 0x10 | 0x3));
    EXPECT_EQ(pmp.pmpCheck(request, BaseMMU::Read, PRV_U, nullptr), NoFault);
}

TEST(PMPTest, RejectsPartialMatchEvenInMachineMode)
{
    ScopedCurrentEventQueue current_queue;

    PMPParams params;
    params.name = "pmp_partial_match";
    params.eventq_index = 0;
    params.pmp_entries = 1;
    PMP pmp(params);

    constexpr Addr address = 0x1000;
    ASSERT_TRUE(pmp.pmpUpdateAddr(0, address >> 2));
    ASSERT_TRUE(pmp.pmpUpdateCfg(0, 0x10 | 0x1)); // Readable NA4 entry.

    // The access covers the entry's four bytes plus four bytes beyond it.
    auto request = std::make_shared<Request>(address, 8, Request::Flags{}, 0);
    auto fault = pmp.pmpCheck(request, BaseMMU::Read, PRV_M, nullptr);
    ASSERT_NE(fault, NoFault);
    EXPECT_NE(std::dynamic_pointer_cast<AddressFault>(fault), nullptr);
}

TEST(PMPTest, DefaultsDependOnPrivilegeAndImplementedEntries)
{
    ScopedCurrentEventQueue current_queue;

    PMPParams no_entries_params;
    no_entries_params.name = "pmp_no_entries";
    no_entries_params.eventq_index = 0;
    no_entries_params.pmp_entries = 0;
    PMP no_entries(no_entries_params);

    PMPParams off_params;
    off_params.name = "pmp_off";
    off_params.eventq_index = 0;
    off_params.pmp_entries = 1;
    PMP off_entries(off_params);

    auto request = std::make_shared<Request>(0x1000, 4, Request::Flags{}, 0);
    EXPECT_EQ(no_entries.pmpCheck(request, BaseMMU::Read, PRV_U, nullptr),
              NoFault);
    EXPECT_EQ(no_entries.pmpCheck(request, BaseMMU::Read, PRV_S, nullptr),
              NoFault);
    EXPECT_EQ(off_entries.pmpCheck(request, BaseMMU::Read, PRV_M, nullptr),
              NoFault);
    EXPECT_NE(off_entries.pmpCheck(request, BaseMMU::Read, PRV_U, nullptr),
              NoFault);
    EXPECT_NE(off_entries.pmpCheck(request, BaseMMU::Read, PRV_S, nullptr),
              NoFault);
}

TEST(PMPTest, HigherPriorityPartialMatchBlocksBroaderEntry)
{
    ScopedCurrentEventQueue current_queue;

    PMPParams params;
    params.name = "pmp_priority";
    params.eventq_index = 0;
    params.pmp_entries = 2;
    PMP pmp(params);

    constexpr Addr address = 0x1000;
    ASSERT_TRUE(pmp.pmpUpdateAddr(0, address >> 2));
    ASSERT_TRUE(pmp.pmpUpdateCfg(0, 0x10 | 0x1)); // NA4, read only.
    ASSERT_TRUE(pmp.pmpUpdateAddr(1, address >> 2));
    ASSERT_TRUE(pmp.pmpUpdateCfg(1, 0x18 | 0x3)); // NAPOT, eight bytes, RW.

    auto low = std::make_shared<Request>(address, 4, Request::Flags{}, 0);
    auto high = std::make_shared<Request>(address + 4, 4, Request::Flags{}, 0);
    auto crossing = std::make_shared<Request>(address, 8, Request::Flags{}, 0);
    EXPECT_EQ(pmp.pmpCheck(low, BaseMMU::Read, PRV_U, nullptr), NoFault);
    EXPECT_NE(pmp.pmpCheck(low, BaseMMU::Write, PRV_U, nullptr), NoFault);
    EXPECT_EQ(pmp.pmpCheck(high, BaseMMU::Write, PRV_U, nullptr), NoFault);
    EXPECT_NE(pmp.pmpCheck(crossing, BaseMMU::Read, PRV_U, nullptr), NoFault);
}

TEST(PMPTest, TorUsesPreviousAddressAndLocksIt)
{
    ScopedCurrentEventQueue current_queue;

    PMPParams params;
    params.name = "pmp_tor";
    params.eventq_index = 0;
    params.pmp_entries = 2;
    PMP pmp(params);

    ASSERT_TRUE(pmp.pmpUpdateAddr(0, 0x1000 >> 2));
    ASSERT_TRUE(pmp.pmpUpdateAddr(1, 0x1020 >> 2));
    ASSERT_TRUE(pmp.pmpUpdateCfg(1, 0x80 | 0x08 | 0x4));
    EXPECT_FALSE(pmp.pmpUpdateAddr(0, 0x1004 >> 2));

    auto before = std::make_shared<Request>(0x0ffc, 4, Request::Flags{}, 0);
    auto start = std::make_shared<Request>(0x1000, 4, Request::Flags{}, 0);
    auto end = std::make_shared<Request>(0x101c, 4, Request::Flags{}, 0);
    auto after = std::make_shared<Request>(0x1020, 4, Request::Flags{}, 0);
    EXPECT_NE(pmp.pmpCheck(before, BaseMMU::Execute, PRV_U, nullptr), NoFault);
    EXPECT_EQ(pmp.pmpCheck(start, BaseMMU::Execute, PRV_U, nullptr), NoFault);
    EXPECT_EQ(pmp.pmpCheck(end, BaseMMU::Execute, PRV_U, nullptr), NoFault);
    EXPECT_NE(pmp.pmpCheck(after, BaseMMU::Execute, PRV_U, nullptr), NoFault);
    EXPECT_NE(pmp.pmpCheck(start, BaseMMU::Read, PRV_M, nullptr), NoFault);
}

} // anonymous namespace
} // namespace gem5::RiscvISA
