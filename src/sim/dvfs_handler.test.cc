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

#include <cstdlib>
#include <fstream>
#include <sstream>

#include <unistd.h>

#include "base/statistics.hh"
#include "params/DVFSHandler.hh"
#include "params/SrcClockDomain.hh"
#include "params/VoltageDomain.hh"
#include "sim/clock_domain.hh"
#include "sim/dvfs_handler.hh"
#include "sim/eventq.hh"
#include "sim/serialize.hh"
#include "sim/voltage_domain.hh"

namespace gem5
{
namespace
{

unsigned dumps;
unsigned resets;
void
countDump()
{
    ++dumps;
}
void
countReset()
{
    ++resets;
}

TEST(DVFSHandlerTest, AppliesValidatedTransitionsAfterLatency)
{
    EventQueue *event_queue = getEventQueue(0);
    curEventQueue(event_queue);
    event_queue->setCurTick(0);
    dumps = 0;
    resets = 0;
    statistics::registerHandlers(countReset, countDump);

    VoltageDomainParams voltage_params;
    voltage_params.name = "voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.2, 0.8};
    VoltageDomain voltage(voltage_params);

    VoltageDomainParams system_voltage_params;
    system_voltage_params.name = "system_voltage";
    system_voltage_params.eventq_index = 0;
    system_voltage_params.voltage = {1.0};
    VoltageDomain system_voltage(system_voltage_params);

    SrcClockDomainParams system_params;
    system_params.name = "system_clock";
    system_params.eventq_index = 0;
    system_params.voltage_domain = &system_voltage;
    system_params.clock = {10};
    system_params.domain_id = 1;
    system_params.init_perf_level = 0;
    SrcClockDomain system_clock(system_params);

    SrcClockDomainParams controlled_params;
    controlled_params.name = "controlled_clock";
    controlled_params.eventq_index = 0;
    controlled_params.voltage_domain = &voltage;
    controlled_params.clock = {10, 20};
    controlled_params.domain_id = 7;
    controlled_params.init_perf_level = 0;
    SrcClockDomain controlled_clock(controlled_params);

    DVFSHandlerParams params;
    params.name = "dvfs";
    params.eventq_index = 0;
    params.domains = {&controlled_clock};
    params.sys_clk_domain = &system_clock;
    params.enable = true;
    params.transition_latency = 25;
    DVFSHandler handler(params);

    EXPECT_TRUE(handler.isEnabled());
    ASSERT_EQ(handler.numDomains(), 1);
    EXPECT_EQ(handler.domainID(0), 7);
    EXPECT_TRUE(handler.validDomainID(7));
    EXPECT_EQ(handler.numPerfLevels(7), 2);
    EXPECT_EQ(handler.clkPeriodAtPerfLevel(7, 1), 20);
    EXPECT_DOUBLE_EQ(handler.voltageAtPerfLevel(7, 1), 0.8);
    EXPECT_EQ(handler.transLatency(), 25);

    EXPECT_TRUE(handler.perfLevel(7, 1));
    EXPECT_FALSE(handler.perfLevel(7, 2));
    EXPECT_EQ(handler.perfLevel(7), 0);

    VoltageDomainParams other_voltage_params;
    other_voltage_params.name = "other_voltage";
    other_voltage_params.eventq_index = 0;
    other_voltage_params.voltage = {1.2, 0.8};
    VoltageDomain other_voltage(other_voltage_params);

    SrcClockDomainParams other_clock_params;
    other_clock_params.name = "other_clock";
    other_clock_params.eventq_index = 0;
    other_clock_params.voltage_domain = &other_voltage;
    other_clock_params.clock = {10, 20};
    other_clock_params.domain_id = 7;
    other_clock_params.init_perf_level = 0;
    SrcClockDomain other_clock(other_clock_params);

    DVFSHandlerParams other_params;
    other_params.name = "other_dvfs";
    other_params.eventq_index = 0;
    other_params.domains = {&other_clock};
    other_params.sys_clk_domain = &system_clock;
    other_params.enable = true;
    other_params.transition_latency = 25;
    DVFSHandler other_handler(other_params);

    event_queue->serviceEvents(24);
    EXPECT_EQ(handler.perfLevel(7), 0);
    EXPECT_EQ(dumps, 0);
    event_queue->serviceEvents(25);
    EXPECT_EQ(handler.perfLevel(7), 1);
    EXPECT_EQ(controlled_clock.clockPeriod(), 20);
    EXPECT_DOUBLE_EQ(voltage.voltage(), 0.8);
    EXPECT_EQ(other_clock.perfLevel(), 0);
    EXPECT_EQ(dumps, 1);
    EXPECT_EQ(resets, 1);

    EXPECT_FALSE(handler.perfLevel(7, 1));
    EXPECT_TRUE(event_queue->empty());

    EXPECT_TRUE(handler.perfLevel(7, 0));
    EXPECT_FALSE(handler.perfLevel(7, 2));
    event_queue->serviceEvents(49);
    EXPECT_EQ(handler.perfLevel(7), 1);
    event_queue->serviceEvents(50);
    EXPECT_EQ(handler.perfLevel(7), 0);
    EXPECT_EQ(dumps, 2);
    EXPECT_EQ(resets, 2);

    EXPECT_TRUE(handler.perfLevel(7, 1));
    EXPECT_FALSE(handler.perfLevel(7, 0));
    EXPECT_TRUE(event_queue->empty());
    EXPECT_EQ(other_clock.perfLevel(), 0);

    // Restore a pending transition into the other handler, whose domain has
    // the same ID but belongs to a different clock and voltage domain.
    EXPECT_TRUE(handler.perfLevel(7, 1));
    std::ostringstream serialized;
    handler.serializeSection(serialized, "saved_dvfs");
    EXPECT_FALSE(handler.perfLevel(7, 0));
    EXPECT_TRUE(event_queue->empty());

    char checkpoint_dir[] = "/tmp/gem5-dvfs-test-XXXXXX";
    ASSERT_NE(mkdtemp(checkpoint_dir), nullptr);
    const std::string checkpoint_file =
        std::string(checkpoint_dir) + "/" + CheckpointIn::baseFilename;
    {
        std::ofstream out(checkpoint_file);
        ASSERT_TRUE(out.good());
        out << serialized.str();
    }
    CheckpointIn checkpoint(checkpoint_dir);
    other_handler.unserializeSection(checkpoint, "saved_dvfs");
    event_queue->serviceEvents(74);
    EXPECT_EQ(other_clock.perfLevel(), 0);
    event_queue->serviceEvents(75);
    EXPECT_EQ(other_clock.perfLevel(), 1);
    EXPECT_EQ(controlled_clock.perfLevel(), 0);
    EXPECT_EQ(dumps, 3);
    EXPECT_EQ(resets, 3);
    std::remove(checkpoint_file.c_str());
    rmdir(checkpoint_dir);

    statistics::registerHandlers(nullptr, nullptr);
}

} // anonymous namespace
} // namespace gem5
