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

#include <fstream>
#include <memory>

#include "base/gtest/serialization_fixture.hh"
#include "dev/riscv/plic.hh"
#include "mem/packet.hh"
#include "mem/port.hh"
#include "mem/request.hh"
#include "params/Plic.hh"
#include "sim/clock_domain.hh"
#include "sim/eventq.hh"
#include "sim/voltage_domain.hh"

namespace gem5
{

// RecordingPlic captures interrupt lines without constructing CPUs. A
// call to either production CPU callback would bypass those observations.
void
Plic::setInterrupt(int, bool)
{
    FAIL() << "Unexpected CPU interrupt delivery";
}

void
Plic::clearKvmInterrupt(int)
{
    FAIL() << "Unexpected KVM interrupt delivery";
}

namespace
{

class PlicRequestPort : public RequestPort
{
  public:
    PlicRequestPort() : RequestPort("plic_test_port") {}

  protected:
    bool
    recvTimingResp(PacketPtr) override
    {
        return true;
    }
    void
    recvReqRetry() override
    {}
};

class ScopedCurrentEventQueue
{
  public:
    explicit ScopedCurrentEventQueue(EventQueue *queue)
    {
        curEventQueue(queue);
    }

    ~ScopedCurrentEventQueue() { curEventQueue(nullptr); }
};

class RecordingPlic : public Plic
{
  public:
    explicit RecordingPlic(const Params &params)
        : Plic(params), interruptLines(params.n_contexts, false)
    {}

    bool
    interruptLine(int context_id) const
    {
        return interruptLines.at(context_id);
    }

    size_t
    configuredContexts() const
    {
        return contextConfigs.size();
    }

  protected:
    void
    setInterrupt(int context_id, bool asserted) override
    {
        interruptLines.at(context_id) = asserted;
    }

    void
    clearKvmInterrupt(int) override
    {}

  private:
    std::vector<bool> interruptLines;
};

TEST(PlicTest, TracksPendingSourcesAcrossRegisterBoundary)
{
    ScopedCurrentEventQueue current_queue(getEventQueue(0));

    VoltageDomainParams voltage_params;
    voltage_params.name = "plic_voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.0};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams clock_params;
    clock_params.name = "plic_clock";
    clock_params.eventq_index = 0;
    clock_params.voltage_domain = &voltage;
    clock_params.clock = {1000};
    clock_params.domain_id = -1;
    clock_params.init_perf_level = 0;
    SrcClockDomain clock(clock_params);

    PlicParams params;
    params.name = "plic";
    params.eventq_index = 0;
    params.clk_domain = &clock;
    params.system = nullptr;
    params.pio_addr = 0x10000000;
    params.pio_latency = 0;
    params.pio_size = 0x4000000;
    params.n_src = 64;
    params.n_contexts = 2;
    params.hart_config = "";
    params.output_latency = 3;
    RecordingPlic plic(params);

    PlicRequestPort port;
    port.bind(plic.getPort("pio"));
    plic.init();

    auto read32 = [&](Addr offset) {
        auto request = std::make_shared<Request>(params.pio_addr + offset, 4,
                                                 Request::Flags{}, 0);
        Packet packet(request, MemCmd::ReadReq);
        packet.allocate();
        port.sendAtomic(&packet);
        EXPECT_TRUE(packet.isResponse());
        return packet.getLE<uint32_t>();
    };

    auto write32 = [&](Addr offset, uint32_t value) {
        auto request = std::make_shared<Request>(params.pio_addr + offset, 4,
                                                 Request::Flags{}, 0);
        Packet packet(request, MemCmd::WriteReq);
        packet.allocate();
        packet.setLE<uint32_t>(value);
        port.sendAtomic(&packet);
        EXPECT_TRUE(packet.isResponse());
    };

    // Source 0 is reserved. Model its priority register as read-only zero;
    // its pending bit must remain zero even if software writes priority 0.
    write32(0, 7);
    EXPECT_EQ(read32(0), 0);
    plic.post(0);
    EXPECT_EQ(read32(0x1000), 0);

    write32(31 * 4, 7);
    write32(32 * 4, 7);
    write32(0x2000, 0x80000000);
    write32(0x2004, 1);
    EXPECT_EQ(read32(31 * 4), 7);
    EXPECT_EQ(read32(0x1000), 0);
    EXPECT_EQ(read32(0x1004), 0);

    plic.post(31);
    plic.post(32);
    EXPECT_EQ(read32(0x1000), 0x80000000);
    EXPECT_EQ(read32(0x1004), 0x1);

    plic.clear(31);
    EXPECT_EQ(read32(0x1000), 0x80000000);
    EXPECT_EQ(read32(0x1004), 0x1);
    plic.clear(32);
    EXPECT_EQ(read32(0x1004), 0x1);
    EXPECT_EQ(read32(0x200004), 31);
    EXPECT_EQ(read32(0x1000), 0);
    EXPECT_EQ(read32(0x200004), 32);
    EXPECT_EQ(read32(0x1004), 0);
    write32(0x200004, 31);
    write32(0x200004, 32);

    // Posting and writing queue an output update, which must run before the
    // SimObject and its event are destroyed.
    auto *event_queue = getEventQueue(0);
    ASSERT_FALSE(event_queue->empty());
    event_queue->serviceOne();
    EXPECT_TRUE(event_queue->empty());
}

TEST(PlicTest, ArbitratesContextsAndClaimsAcrossThreshold)
{
    auto *event_queue = getEventQueue(0);
    ScopedCurrentEventQueue current_queue(event_queue);

    VoltageDomainParams voltage_params;
    voltage_params.name = "context_voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.0};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams clock_params;
    clock_params.name = "context_clock";
    clock_params.eventq_index = 0;
    clock_params.voltage_domain = &voltage;
    clock_params.clock = {1000};
    clock_params.domain_id = -1;
    clock_params.init_perf_level = 0;
    SrcClockDomain clock(clock_params);

    PlicParams params;
    params.name = "context_plic";
    params.eventq_index = 0;
    params.clk_domain = &clock;
    params.system = nullptr;
    params.pio_addr = 0x10000000;
    params.pio_latency = 0;
    params.pio_size = 0x4000000;
    params.n_src = 32;
    params.n_contexts = 2;
    params.hart_config = "";
    params.output_latency = 3;
    RecordingPlic plic(params);

    PlicRequestPort port;
    port.bind(plic.getPort("pio"));
    plic.init();

    auto read32 = [&](Addr offset) {
        auto request = std::make_shared<Request>(params.pio_addr + offset, 4,
                                                 Request::Flags{}, 0);
        Packet packet(request, MemCmd::ReadReq);
        packet.allocate();
        port.sendAtomic(&packet);
        EXPECT_TRUE(packet.isResponse());
        return packet.getLE<uint32_t>();
    };

    auto write32 = [&](Addr offset, uint32_t value) {
        auto request = std::make_shared<Request>(params.pio_addr + offset, 4,
                                                 Request::Flags{}, 0);
        Packet packet(request, MemCmd::WriteReq);
        packet.allocate();
        packet.setLE<uint32_t>(value);
        port.sendAtomic(&packet);
        EXPECT_TRUE(packet.isResponse());
    };

    write32(4, 3);
    write32(8, 5);
    write32(0x2000, 0x7);
    write32(0x2080, 0x4);
    EXPECT_EQ(read32(0x2000), 0x6);
    EXPECT_EQ(read32(0x2080), 0x4);
    write32(0x200000, 5);
    EXPECT_EQ(read32(0x200000), 5);

    plic.post(1);
    plic.post(2);
    EXPECT_FALSE(plic.interruptLine(0));
    EXPECT_FALSE(plic.interruptLine(1));
    ASSERT_FALSE(event_queue->empty());
    event_queue->serviceOne();
    EXPECT_FALSE(plic.interruptLine(0));
    EXPECT_TRUE(plic.interruptLine(1));

    write32(0x200000, 4);
    EXPECT_TRUE(plic.interruptLine(0));
    write32(0x200000, 5);
    EXPECT_FALSE(plic.interruptLine(0));

    // A threshold suppresses notification, but does not prevent a claim.
    EXPECT_EQ(read32(0x200004), 2);
    EXPECT_EQ(read32(0x1000), 0x2);
    EXPECT_EQ(read32(0x201004), 0);
    write32(0x200000, 0);
    EXPECT_FALSE(plic.interruptLine(0));
    EXPECT_EQ(read32(0x200004), 1);
    EXPECT_EQ(read32(0x1000), 0);
    EXPECT_EQ(read32(0x200004), 0);
    ASSERT_FALSE(event_queue->empty());
    event_queue->serviceOne();
    EXPECT_FALSE(plic.interruptLine(0));
    EXPECT_FALSE(plic.interruptLine(1));

    // Disabled completions are ignored; enabled IDs can complete in either
    // order, independent of the most recent claim.
    plic.clear(1);
    plic.clear(2);
    write32(0x200004, 3);
    write32(0x200004, 2);
    write32(0x200004, 1);
    ASSERT_FALSE(event_queue->empty());
    event_queue->serviceOne();
    EXPECT_FALSE(plic.interruptLine(0));
    EXPECT_FALSE(plic.interruptLine(1));
    EXPECT_EQ(read32(0x1000), 0);
    EXPECT_EQ(read32(0x200004), 0);

    while (!event_queue->empty()) {
        event_queue->serviceOne();
    }

    // Equal priorities select the lower source ID for context 0.
    write32(0x200000, 0);
    write32(4, 5);
    plic.post(1);
    plic.post(2);
    ASSERT_FALSE(event_queue->empty());
    event_queue->serviceOne();
    EXPECT_TRUE(plic.interruptLine(0));
    EXPECT_TRUE(plic.interruptLine(1));
    EXPECT_EQ(read32(0x200004), 1);
    EXPECT_EQ(read32(0x201004), 2);
    plic.clear(1);
    plic.clear(2);
    write32(0x200004, 1);
    write32(0x201004, 2);
    while (!event_queue->empty()) {
        event_queue->serviceOne();
    }
    EXPECT_FALSE(plic.interruptLine(0));
    EXPECT_FALSE(plic.interruptLine(1));

    // A source that remains asserted cannot issue a second request until
    // its first claim has been completed.
    plic.post(1);
    EXPECT_EQ(read32(0x200004), 1);
    plic.post(1);
    EXPECT_EQ(read32(0x1000), 0);
    EXPECT_EQ(read32(0x200004), 0);
    write32(0x200004, 1);
    EXPECT_EQ(read32(0x1000), 0x2);
    EXPECT_EQ(read32(0x200004), 1);
    plic.clear(1);
    write32(0x200004, 1);
    plic.post(1);
    EXPECT_EQ(read32(0x1000), 0x2);
    EXPECT_EQ(read32(0x200004), 1);
    plic.clear(1);
    write32(0x200004, 1);
    while (!event_queue->empty()) {
        event_queue->serviceOne();
    }
}

TEST(PlicTest, LegacyContextCountDoesNotAddAnExtraContext)
{
    ScopedCurrentEventQueue current_queue(getEventQueue(0));

    VoltageDomainParams voltage_params;
    voltage_params.name = "odd_context_voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.0};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams clock_params;
    clock_params.name = "odd_context_clock";
    clock_params.eventq_index = 0;
    clock_params.voltage_domain = &voltage;
    clock_params.clock = {1000};
    clock_params.domain_id = -1;
    clock_params.init_perf_level = 0;
    SrcClockDomain clock(clock_params);

    PlicParams params;
    params.name = "odd_context_plic";
    params.eventq_index = 0;
    params.clk_domain = &clock;
    params.system = nullptr;
    params.pio_addr = 0x10000000;
    params.pio_size = 0x4000000;
    params.n_src = 32;
    params.n_contexts = 1;
    params.hart_config = "";
    params.output_latency = 3;
    RecordingPlic plic(params);

    EXPECT_EQ(plic.configuredContexts(), 1);
}

TEST_F(SerializationFixture, PlicRestoresClaimedSourceGate)
{
    auto *event_queue = getEventQueue(0);
    ScopedCurrentEventQueue current_queue(event_queue);

    VoltageDomainParams voltage_params;
    voltage_params.name = "checkpoint_voltage";
    voltage_params.eventq_index = 0;
    voltage_params.voltage = {1.0};
    VoltageDomain voltage(voltage_params);

    SrcClockDomainParams clock_params;
    clock_params.name = "checkpoint_clock";
    clock_params.eventq_index = 0;
    clock_params.voltage_domain = &voltage;
    clock_params.clock = {1000};
    clock_params.domain_id = -1;
    clock_params.init_perf_level = 0;
    SrcClockDomain clock(clock_params);

    PlicParams params;
    params.name = "checkpoint_plic";
    params.eventq_index = 0;
    params.clk_domain = &clock;
    params.system = nullptr;
    params.pio_addr = 0x10000000;
    params.pio_size = 0x4000000;
    params.n_src = 32;
    params.n_contexts = 2;
    params.hart_config = "";
    params.output_latency = 3;
    RecordingPlic original(params);
    RecordingPlic restored(params);
    PlicRequestPort original_port;
    PlicRequestPort restored_port;
    original_port.bind(original.getPort("pio"));
    restored_port.bind(restored.getPort("pio"));
    original.init();
    restored.init();

    auto access = [&](PlicRequestPort &port, Addr offset, MemCmd cmd,
                      uint32_t value = 0) {
        auto request = std::make_shared<Request>(params.pio_addr + offset, 4,
                                                 Request::Flags{}, 0);
        Packet packet(request, cmd);
        packet.allocate();
        if (cmd == MemCmd::WriteReq) {
            packet.setLE<uint32_t>(value);
        }
        port.sendAtomic(&packet);
        EXPECT_TRUE(packet.isResponse());
        return packet.getLE<uint32_t>();
    };

    access(original_port, 4, MemCmd::WriteReq, 3);
    access(original_port, 0x2000, MemCmd::WriteReq, 0x2);
    original.post(1);
    EXPECT_EQ(access(original_port, 0x200004, MemCmd::ReadReq), 1);
    while (!event_queue->empty()) {
        event_queue->serviceOne();
    }

    {
        std::ofstream cp(getCptPath());
        Serializable::ScopedCheckpointSection section(cp, "plic");
        original.serialize(cp);
    }
    CheckpointIn cp(getDirName());
    {
        Serializable::ScopedCheckpointSection section(cp, "plic");
        restored.unserialize(cp);
    }

    restored.post(1);
    EXPECT_EQ(access(restored_port, 0x1000, MemCmd::ReadReq), 0);
    access(restored_port, 0x200004, MemCmd::WriteReq, 1);
    EXPECT_EQ(access(restored_port, 0x1000, MemCmd::ReadReq), 0x2);
    restored.clear(1);
    EXPECT_EQ(access(restored_port, 0x200004, MemCmd::ReadReq), 1);
    access(restored_port, 0x200004, MemCmd::WriteReq, 1);
    while (!event_queue->empty()) {
        event_queue->serviceOne();
    }
}

} // anonymous namespace
} // namespace gem5
