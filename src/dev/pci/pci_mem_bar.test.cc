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

#include "dev/pci/device.hh"
#include "dev/pci/pci_bar_test_fixture.hh"
#include "params/PciMemBar.hh"

namespace gem5
{
namespace
{

TEST(PciMemBarTest, ValidatesMemoryRegionSize)
{
    PciMemBarParams params;
    params.name = "mem_bar";
    params.eventq_index = 0;
    params.size = 0x1000;
    PciMemBar bar(params);

    EXPECT_TRUE(bar.isMem());
    EXPECT_FALSE(bar.isIo());
    EXPECT_EQ(bar.size(), 0x1000);
    EXPECT_EQ(bar.range(), AddrRange(0, 0x1000));
    EXPECT_FALSE(bar.wide());

    params.size = 16;
    PciMemBar minimum_bar(params);
    EXPECT_EQ(minimum_bar.size(), 16);
    EXPECT_EQ(minimum_bar.range(), AddrRange(0, 16));

    params.size = 0;
    EXPECT_DEATH((void)PciMemBar(params), "Illegal size");
    params.size = 0x1800;
    EXPECT_DEATH((void)PciMemBar(params), "Illegal size");
    params.size = 4;
    EXPECT_DEATH((void)PciMemBar(params), "Illegal size");
    params.size = 8;
    EXPECT_DEATH((void)PciMemBar(params), "Illegal size");
}

TEST(PciMemBarTest, MasksConfigWritesAndTranslatesAddress)
{
    PciMemBarParams params;
    params.name = "written_mem_bar";
    params.eventq_index = 0;
    params.size = 16;
    PciMemBar bar(params);
    pci_bar_test::BarTestEnvironment environment(&bar);

    EXPECT_EQ(bar.write(environment.interface(), 0x1234500f), 0x12345000);
    EXPECT_EQ(bar.lower(), 0x12345000);
    EXPECT_EQ(bar.addr(), 0x112345000ULL);
    EXPECT_EQ(bar.range(), AddrRange(0x112345000ULL, 0x112345010ULL));

    EXPECT_EQ(bar.write(environment.interface(), 0xffffffff), 0xfffffff0);
    EXPECT_EQ(bar.lower(), 0xfffffff0);
    EXPECT_EQ(bar.addr(), 0x1fffffff0ULL);
}

TEST(PciMemBarTest, ConfigSpaceReadbackMasksFixedBits)
{
    PciMemBarParams params;
    params.name = "config_mem_bar";
    params.eventq_index = 0;
    params.size = 16;
    PciMemBar bar(params);
    pci_bar_test::BarTestEnvironment environment(&bar);

    EXPECT_TRUE(environment.writeConfig32(PCI0_BASE_ADDR0, 0x1234500f));
    const auto [response, value] = environment.readConfig32(PCI0_BASE_ADDR0);
    EXPECT_TRUE(response);
    EXPECT_EQ(value, 0x12345000);
    EXPECT_EQ(bar.addr(), 0x112345000ULL);
    EXPECT_EQ(bar.range(), AddrRange(0x112345000ULL, 0x112345010ULL));
}

} // anonymous namespace
} // namespace gem5
