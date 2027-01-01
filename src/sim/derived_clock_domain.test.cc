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
#include "params/DerivedClockDomain.hh"
#include "params/SrcClockDomain.hh"
#include "params/VoltageDomain.hh"
#include "sim/clock_domain.hh"
#include "sim/voltage_domain.hh"

namespace gem5
{
namespace
{

TEST(DerivedClockDomainTest, PropagatesParentPeriodThroughTwoDividers)
{
    VoltageDomainParams voltage_params;
    voltage_params.name = "voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.2, 0.8};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams source_params;
    source_params.name = "source";
    source_params.eventq_index = 0;
    source_params.voltage_domain = &voltage;
    source_params.clock = {10, 20};
    source_params.domain_id = 7;
    source_params.init_perf_level = 0;
    SrcClockDomain source(source_params);

    DerivedClockDomainParams first_params;
    first_params.name = "first";
    first_params.eventq_index = 0;
    first_params.clk_domain = &source;
    first_params.clk_divider = 3;
    DerivedClockDomain first(first_params);

    DerivedClockDomainParams second_params;
    second_params.name = "second";
    second_params.eventq_index = 0;
    second_params.clk_domain = &first;
    second_params.clk_divider = 2;
    DerivedClockDomain second(second_params);

    EXPECT_EQ(first.clockPeriod(), 30);
    EXPECT_EQ(second.clockPeriod(), 60);
    EXPECT_EQ(second.voltageDomain(), &voltage);

    source.perfLevel(1);
    EXPECT_EQ(first.clockPeriod(), 60);
    EXPECT_EQ(second.clockPeriod(), 120);
    EXPECT_DOUBLE_EQ(second.voltage(), 0.8);

    source.perfLevel(0);
    EXPECT_EQ(first.clockPeriod(), 30);
    EXPECT_EQ(second.clockPeriod(), 60);
    EXPECT_DOUBLE_EQ(second.voltage(), 1.2);
}

TEST(DerivedClockDomainTest, RejectsZeroDivider)
{
    VoltageDomainParams voltage_params;
    voltage_params.name = "voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.0};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams source_params;
    source_params.name = "source";
    source_params.eventq_index = 0;
    source_params.voltage_domain = &voltage;
    source_params.clock = {10};
    source_params.domain_id = 7;
    source_params.init_perf_level = 0;
    SrcClockDomain source(source_params);

    DerivedClockDomainParams params;
    params.name = "invalid_derived";
    params.eventq_index = 0;
    params.clk_domain = &source;
    params.clk_divider = 0;
    EXPECT_THROW({ DerivedClockDomain domain(params); }, GTestException);
}

} // anonymous namespace
} // namespace gem5
