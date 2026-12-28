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
#include "params/PciMemUpperBar.hh"

namespace gem5
{
namespace
{

TEST(PciMemUpperBarTest, PairsWithLowerHalfAsWideBar)
{
    PciMemBarParams lower_params;
    lower_params.name = "lower_bar";
    lower_params.eventq_index = 0;
    lower_params.size = 0x2000;
    PciMemBar lower(lower_params);

    PciMemUpperBarParams upper_params;
    upper_params.name = "upper_bar";
    upper_params.eventq_index = 0;
    PciMemUpperBar upper(upper_params);

    ASSERT_FALSE(lower.wide());
    EXPECT_FALSE(upper.isMem());
    EXPECT_FALSE(upper.isIo());
    EXPECT_EQ(upper.size(), 0);
    upper.lower(&lower);
    EXPECT_TRUE(lower.wide());
    EXPECT_EQ(lower.size(), 0x2000);
}

TEST(PciMemUpperBarTest, PairsRegionLargerThan32Bits)
{
    PciMemBarParams lower_params;
    lower_params.name = "large_lower_bar";
    lower_params.eventq_index = 0;
    lower_params.size = 1ULL << 33;
    PciMemBar lower(lower_params);

    PciMemUpperBarParams upper_params;
    upper_params.name = "large_upper_bar";
    upper_params.eventq_index = 0;
    PciMemUpperBar upper(upper_params);

    upper.lower(&lower);
    EXPECT_TRUE(lower.wide());
    EXPECT_EQ(lower.size(), 1ULL << 33);
    EXPECT_EQ(lower.range(), AddrRange(0, 1ULL << 33));
}

TEST(PciMemUpperBarTest, WritesTranslateBothAddressHalves)
{
    PciMemBarParams lower_params;
    lower_params.name = "written_lower_bar";
    lower_params.eventq_index = 0;
    lower_params.size = 0x2000;
    PciMemBar lower(lower_params);

    PciMemUpperBarParams upper_params;
    upper_params.name = "written_upper_bar";
    upper_params.eventq_index = 0;
    PciMemUpperBar upper(upper_params);
    pci_bar_test::BarTestEnvironment environment(&lower, &upper);

    EXPECT_TRUE(lower.wide());
    EXPECT_EQ(lower.write(environment.interface(), 0x3fff), 0x2004);
    EXPECT_EQ(upper.write(environment.interface(), 2), 2);
    EXPECT_EQ(lower.lower(), 0x2000);
    EXPECT_EQ(lower.upper(), 0x200000000ULL);
    EXPECT_EQ(lower.addr(), 0x300002000ULL);
    EXPECT_EQ(lower.range(), AddrRange(0x300002000ULL, 0x300004000ULL));
}

TEST(PciMemUpperBarTest, MasksUpperBitsFixedByWideAperture)
{
    PciMemBarParams lower_params;
    lower_params.name = "large_written_lower_bar";
    lower_params.eventq_index = 0;
    lower_params.size = 1ULL << 33;
    PciMemBar lower(lower_params);

    PciMemUpperBarParams upper_params;
    upper_params.name = "large_written_upper_bar";
    upper_params.eventq_index = 0;
    PciMemUpperBar upper(upper_params);
    pci_bar_test::BarTestEnvironment environment(&lower, &upper);

    EXPECT_EQ(upper.write(environment.interface(), 3), 2);
    EXPECT_EQ(lower.upper(), 0x200000000ULL);
    EXPECT_EQ(lower.addr(), 0x300000000ULL);
}

TEST(PciMemUpperBarTest, ConfigSpaceReadbackKeepsWidePairTogether)
{
    PciMemBarParams lower_params;
    lower_params.name = "config_lower_bar";
    lower_params.eventq_index = 0;
    lower_params.size = 0x2000;
    PciMemBar lower(lower_params);

    PciMemUpperBarParams upper_params;
    upper_params.name = "config_upper_bar";
    upper_params.eventq_index = 0;
    PciMemUpperBar upper(upper_params);
    pci_bar_test::BarTestEnvironment environment(&lower, &upper);

    EXPECT_TRUE(environment.writeConfig32(PCI0_BASE_ADDR0, 0x3fff));
    EXPECT_TRUE(environment.writeConfig32(PCI0_BASE_ADDR1, 2));
    const auto [lower_response, lower_value] =
        environment.readConfig32(PCI0_BASE_ADDR0);
    const auto [upper_response, upper_value] =
        environment.readConfig32(PCI0_BASE_ADDR1);
    EXPECT_TRUE(lower_response);
    EXPECT_TRUE(upper_response);
    EXPECT_EQ(lower_value, 0x2004);
    EXPECT_EQ(upper_value, 2);
    EXPECT_EQ(lower.addr(), 0x300002000ULL);
    EXPECT_EQ(lower.range(), AddrRange(0x300002000ULL, 0x300004000ULL));
}

} // anonymous namespace
} // namespace gem5
