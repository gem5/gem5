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

#ifndef __DEV_PCI_PCI_BAR_TEST_FIXTURE_HH__
#define __DEV_PCI_PCI_BAR_TEST_FIXTURE_HH__

#include <memory>
#include <utility>

#include "dev/pci/device.hh"
#include "mem/packet_access.hh"
#include "mem/request.hh"
#include "params/PciEndpoint.hh"
#include "params/SrcClockDomain.hh"
#include "params/VoltageDomain.hh"
#include "sim/clock_domain.hh"
#include "sim/eventq.hh"
#include "sim/voltage_domain.hh"

namespace gem5
{
namespace pci_bar_test
{

constexpr Addr ConfigBase = 0xe0000000;

class TestConfigPort : public RequestPort
{
  public:
    TestConfigPort() : RequestPort("pci_config_test") {}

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

class TestEndpoint : public PciEndpoint
{
  public:
    explicit TestEndpoint(const PciEndpointParams &params)
        : PciEndpoint(params)
    {}

    const PciUpstream::DeviceInterface &
    interface() const
    {
        return *upstreamInterface;
    }

    Tick
    readDevice(PacketPtr) override
    {
        return 0;
    }
    Tick
    writeDevice(PacketPtr) override
    {
        return 0;
    }
    void
    recvBusChange() override
    {}
};

class TestUpstream : public PciUpstream
{
  public:
    explicit TestUpstream(PciDevice &device)
        : PciUpstream(nullptr, nullptr, {&device}, "pci_test_upstream")
    {}

  protected:
    AddrRange
    getConfigAddrRange() const override
    {
        return AddrRange(0, 0);
    }
    void
    interfacePostInt(const PciDevice &) override
    {}
    void
    interfaceClearInt(const PciDevice &) override
    {}
    AddrRange
    interfaceConfigRange(const PciDevice &) const override
    {
        return AddrRange(ConfigBase, ConfigBase + 0x100);
    }
    Addr
    interfacePioAddr(const PciDevice &, Addr addr) const override
    {
        return addr + 0x10000;
    }
    Addr
    interfaceMemAddr(const PciDevice &, Addr addr) const override
    {
        return addr + 0x100000000ULL;
    }
    Addr
    interfaceDmaAddr(const PciDevice &, Addr addr) const override
    {
        return addr;
    }
    AddrRange
    interfaceBusConfigRange(PciBusNum, PciBusNum) const override
    {
        return AddrRange(0, 0);
    }
    PciBusNum
    getBusNum() const override
    {
        return 0;
    }
};

class BarTestEnvironment
{
  private:
    class ScopedEventQueue
    {
      public:
        ScopedEventQueue() { curEventQueue(getEventQueue(0)); }
        ~ScopedEventQueue() { curEventQueue(nullptr); }
    } eventQueue;

    std::unique_ptr<VoltageDomain> voltage;
    std::unique_ptr<SrcClockDomain> clock;
    std::unique_ptr<TestEndpoint> endpoint;
    std::unique_ptr<TestUpstream> upstream;
    TestConfigPort configPort;

  public:
    explicit BarTestEnvironment(PciBar *bar0, PciBar *bar1 = nullptr)
    {
        VoltageDomainParams voltage_params{};
        voltage_params.name = "bar_voltage";
        voltage_params.eventq_index = 0;
        voltage_params.voltage = {1.0};
        voltage = std::make_unique<VoltageDomain>(voltage_params);

        SrcClockDomainParams clock_params{};
        clock_params.name = "bar_clock";
        clock_params.eventq_index = 0;
        clock_params.voltage_domain = voltage.get();
        clock_params.clock = {1000};
        clock_params.domain_id = -1;
        clock_params.init_perf_level = 0;
        clock = std::make_unique<SrcClockDomain>(clock_params);

        PciEndpointParams endpoint_params{};
        endpoint_params.name = "bar_endpoint";
        endpoint_params.eventq_index = 0;
        endpoint_params.system = nullptr;
        endpoint_params.clk_domain = clock.get();
        endpoint_params.BAR0 = bar0;
        endpoint_params.BAR1 = bar1;
        endpoint = std::make_unique<TestEndpoint>(endpoint_params);
        upstream = std::make_unique<TestUpstream>(*endpoint);
        configPort.bind(endpoint->getPort("pio"));
    }

    const PciUpstream::DeviceInterface &
    interface() const
    {
        return endpoint->interface();
    }

    bool
    writeConfig32(Addr offset, uint32_t value)
    {
        auto request = std::make_shared<Request>(ConfigBase + offset, 4,
                                                 Request::Flags{}, 0);
        Packet packet(request, MemCmd::WriteReq);
        packet.allocate();
        packet.setLE<uint32_t>(value);
        configPort.sendAtomic(&packet);
        return packet.isResponse();
    }

    std::pair<bool, uint32_t>
    readConfig32(Addr offset)
    {
        auto request = std::make_shared<Request>(ConfigBase + offset, 4,
                                                 Request::Flags{}, 0);
        Packet packet(request, MemCmd::ReadReq);
        packet.allocate();
        configPort.sendAtomic(&packet);
        return {packet.isResponse(), packet.getLE<uint32_t>()};
    }
};

} // namespace pci_bar_test
} // namespace gem5

#endif // __DEV_PCI_PCI_BAR_TEST_FIXTURE_HH__
