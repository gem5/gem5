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
#include "params/PciIoBar.hh"

namespace gem5
{
namespace
{

TEST(PciIoBarTest, ValidatesIoRegionSize)
{
    PciIoBarParams params;
    params.name = "io_bar";
    params.eventq_index = 0;
    params.size = 0x100;
    PciIoBar bar(params);

    EXPECT_TRUE(bar.isIo());
    EXPECT_FALSE(bar.isMem());
    EXPECT_EQ(bar.size(), 0x100);
    EXPECT_EQ(bar.range(), AddrRange(0, 0x100));

    params.size = 4;
    PciIoBar minimum_bar(params);
    EXPECT_EQ(minimum_bar.size(), 4);
    EXPECT_EQ(minimum_bar.range(), AddrRange(0, 4));

    params.size = 0;
    EXPECT_DEATH((void)PciIoBar(params), "Illegal size");
    params.size = 0x180;
    EXPECT_DEATH((void)PciIoBar(params), "Illegal size");
    params.size = 2;
    EXPECT_DEATH((void)PciIoBar(params), "Illegal size");
}

TEST(PciIoBarTest, MasksConfigWritesAndTranslatesAddress)
{
    PciIoBarParams params;
    params.name = "written_io_bar";
    params.eventq_index = 0;
    params.size = 0x100;
    PciIoBar bar(params);
    pci_bar_test::BarTestEnvironment environment(&bar);

    EXPECT_EQ(bar.write(environment.interface(), 0x12345fff), 0x12345f01);
    EXPECT_EQ(bar.addr(), 0x12355f00);
    EXPECT_EQ(bar.range(), AddrRange(0x12355f00, 0x12356000));
}

TEST(PciIoBarTest, ConfigSpaceReadbackPreservesIoType)
{
    PciIoBarParams params;
    params.name = "config_io_bar";
    params.eventq_index = 0;
    params.size = 0x100;
    PciIoBar bar(params);
    pci_bar_test::BarTestEnvironment environment(&bar);

    EXPECT_TRUE(environment.writeConfig32(PCI0_BASE_ADDR0, 0x12345fff));
    const auto [response, value] = environment.readConfig32(PCI0_BASE_ADDR0);
    EXPECT_TRUE(response);
    EXPECT_EQ(value, 0x12345f01);
    EXPECT_EQ(bar.addr(), 0x12355f00);
    EXPECT_EQ(bar.range(), AddrRange(0x12355f00, 0x12356000));
}

} // anonymous namespace
} // namespace gem5
