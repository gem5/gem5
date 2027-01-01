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

TEST(SrcClockDomainTest, ChangesClockAndVoltageAtPerformanceLevel)
{
    VoltageDomainParams voltage_params;
    voltage_params.name = "voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.2, 1.0, 0.8};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams clock_params;
    clock_params.name = "clock";
    clock_params.eventq_index = 0;
    clock_params.voltage_domain = &voltage;
    clock_params.clock = {10, 20, 40};
    clock_params.domain_id = 7;
    clock_params.init_perf_level = 1;
    SrcClockDomain clock(clock_params);

    EXPECT_EQ(clock.domainID(), 7);
    EXPECT_EQ(clock.perfLevel(), 1);
    EXPECT_EQ(clock.clockPeriod(), 20);
    EXPECT_EQ(clock.clkPeriodAtPerfLevel(2), 40);
    EXPECT_TRUE(clock.validPerfLevel(2));
    EXPECT_FALSE(clock.validPerfLevel(3));

    clock.startup();
    EXPECT_EQ(voltage.perfLevel(), 1);
    EXPECT_DOUBLE_EQ(clock.voltage(), 1.0);

    clock.perfLevel(2);
    EXPECT_EQ(clock.clockPeriod(), 40);
    EXPECT_EQ(voltage.perfLevel(), 2);
    EXPECT_DOUBLE_EQ(clock.voltage(), 0.8);

    clock.perfLevel(0);
    EXPECT_EQ(clock.clockPeriod(), 10);
    EXPECT_EQ(voltage.perfLevel(), 0);
    EXPECT_DOUBLE_EQ(clock.voltage(), 1.2);
    clock.perfLevel(0);
    EXPECT_EQ(clock.clockPeriod(), 10);
}

TEST(SrcClockDomainTest, RejectsInvalidOperatingPoints)
{
    VoltageDomainParams voltage_params;
    voltage_params.name = "voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.2, 0.8};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams params;
    params.name = "invalid_clock";
    params.eventq_index = 0;
    params.voltage_domain = &voltage;
    params.domain_id = 7;
    params.init_perf_level = 0;

    EXPECT_THROW({ SrcClockDomain domain(params); }, GTestException);
    params.clock = {10};
    EXPECT_THROW({ SrcClockDomain domain(params); }, GTestException);
    params.clock = {20, 10};
    EXPECT_THROW({ SrcClockDomain domain(params); }, GTestException);
    params.clock = {10, 20};
    params.init_perf_level = 2;
    EXPECT_THROW({ SrcClockDomain domain(params); }, GTestException);
    params.init_perf_level = 0;
    params.clock = {0, 20};
    EXPECT_THROW({ SrcClockDomain domain(params); }, GTestException);
}

} // anonymous namespace
} // namespace gem5
