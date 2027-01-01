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

#include "base/gtest/logging.hh"
#include "params/SrcClockDomain.hh"
#include "params/VoltageDomain.hh"
#include "sim/clock_domain.hh"
#include "sim/voltage_domain.hh"

namespace gem5
{
namespace
{

TEST(VoltageDomainTest, SelectsConfiguredOperatingPoint)
{
    VoltageDomainParams params;
    params.name = "voltage";
    params.eventq_index = 0;
    params.voltage = {1.2, 1.0, 0.8};
    VoltageDomain domain(params);

    EXPECT_EQ(domain.numVoltages(), 3);
    EXPECT_EQ(domain.perfLevel(), 0);
    EXPECT_DOUBLE_EQ(domain.voltage(), 1.2);
    EXPECT_DOUBLE_EQ(domain.voltage(2), 0.8);

    domain.perfLevel(1);
    EXPECT_EQ(domain.perfLevel(), 1);
    EXPECT_DOUBLE_EQ(domain.voltage(), 1.0);
    domain.perfLevel(1);
    EXPECT_DOUBLE_EQ(domain.voltage(), 1.0);
}

TEST(VoltageDomainTest, SingleVoltageDoesNotChangeOnSanitise)
{
    VoltageDomainParams params;
    params.name = "single_voltage";
    params.eventq_index = 0;
    params.voltage = {0.9};
    VoltageDomain domain(params);

    EXPECT_FALSE(domain.sanitiseVoltages());
    EXPECT_EQ(domain.perfLevel(), 0);
    EXPECT_DOUBLE_EQ(domain.voltage(), 0.9);
}

TEST(VoltageDomainTest, RejectsMissingOrUnsortedOperatingPoints)
{
    VoltageDomainParams params;
    params.name = "invalid_voltage";
    params.eventq_index = 0;

    EXPECT_THROW({ VoltageDomain domain(params); }, GTestException);
    params.voltage = {0.8, 1.2};
    EXPECT_THROW({ VoltageDomain domain(params); }, GTestException);
}

TEST(VoltageDomainTest, FollowsFastestOfTwoSourceClocks)
{
    VoltageDomainParams voltage_params;
    voltage_params.name = "shared_voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.2, 1.0, 0.8};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams first_params;
    first_params.name = "first_clock";
    first_params.eventq_index = 0;
    first_params.voltage_domain = &voltage;
    first_params.clock = {10, 20, 40};
    first_params.domain_id = 1;
    first_params.init_perf_level = 2;
    SrcClockDomain first(first_params);

    SrcClockDomainParams second_params;
    second_params.name = "second_clock";
    second_params.eventq_index = 0;
    second_params.voltage_domain = &voltage;
    second_params.clock = {10, 20, 40};
    second_params.domain_id = 2;
    second_params.init_perf_level = 2;
    SrcClockDomain second(second_params);

    EXPECT_TRUE(voltage.sanitiseVoltages());
    EXPECT_EQ(voltage.perfLevel(), 2);
    EXPECT_DOUBLE_EQ(voltage.voltage(), 0.8);
    EXPECT_FALSE(voltage.sanitiseVoltages());

    first.perfLevel(1);
    EXPECT_EQ(voltage.perfLevel(), 1);
    second.perfLevel(0);
    EXPECT_EQ(voltage.perfLevel(), 0);
    first.perfLevel(2);
    EXPECT_EQ(voltage.perfLevel(), 0);
    second.perfLevel(2);
    EXPECT_EQ(voltage.perfLevel(), 2);
}

} // anonymous namespace
} // namespace gem5
