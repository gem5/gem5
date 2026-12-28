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
 * HOLDERS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <gtest/gtest.h>

#include <memory>

#include "base/gtest/logging.hh"
#include "mem/addr_mapper.hh"
#include "mem/packet.hh"
#include "mem/port.hh"
#include "mem/request.hh"
#include "params/RangeAddrMapper.hh"
#include "sim/eventq.hh"

namespace gem5
{
namespace
{

class TestRangeAddrMapper : public RangeAddrMapper
{
  public:
    using AddrMapper::recvMemBackdoorReq;
    using RangeAddrMapper::RangeAddrMapper;
    using RangeAddrMapper::recvTimingReq;
    using RangeAddrMapper::remapAddr;
};

class RejectingResponsePort : public ResponsePort
{
  public:
    RejectingResponsePort() : ResponsePort("rejecting_port") {}

    Addr observedAddr = 0;

    AddrRangeList
    getAddrRanges() const override
    {
        return {};
    }

  protected:
    Tick
    recvAtomic(PacketPtr) override
    {
        return 0;
    }
    void
    recvFunctional(PacketPtr) override
    {}
    void
    recvRespRetry() override
    {}
    bool
    recvTimingReq(PacketPtr packet) override
    {
        observedAddr = packet->getAddr();
        return false;
    }
};

class TrackingSenderState : public Packet::SenderState
{
  public:
    explicit TrackingSenderState(bool &was_destroyed)
        : destroyed(was_destroyed)
    {}

    ~TrackingSenderState() override { destroyed = true; }

  private:
    bool &destroyed;
};

class RecordingBackdoorPort : public RejectingResponsePort
{
  public:
    unsigned requests = 0;
    AddrRange observedRange;
    MemBackdoorPtr providedBackdoor = nullptr;

  protected:
    void
    recvMemBackdoorReq(const MemBackdoorReq &request,
                       MemBackdoorPtr &backdoor) override
    {
        ++requests;
        observedRange = request.range();
        backdoor = providedBackdoor;
    }
};

TEST(RangeAddrMapperTest, MapsBoundariesAndLeavesOtherAddressesAlone)
{
    RangeAddrMapperParams params;
    params.name = "mapper";
    params.eventq_index = 0;
    params.original_ranges = {AddrRange(0x1000, 0x2000),
                              AddrRange(0x3000, 0x4000)};
    params.remapped_ranges = {AddrRange(0x8000, 0x9000),
                              AddrRange(0x8000, 0x9000)};
    TestRangeAddrMapper mapper(params);

    EXPECT_EQ(mapper.remapAddr(0x1000), 0x8000);
    EXPECT_EQ(mapper.remapAddr(0x1fff), 0x8fff);
    EXPECT_EQ(mapper.remapAddr(0x3000), 0x8000);
    EXPECT_EQ(mapper.remapAddr(0x3fff), 0x8fff);
    EXPECT_EQ(mapper.remapAddr(0x2000), 0x2000);
    EXPECT_EQ(mapper.remapAddr(0x4000), 0x4000);

    const auto ranges = mapper.getAddrRanges();
    ASSERT_EQ(ranges.size(), 2);
    EXPECT_EQ(ranges.front(), params.original_ranges.front());
    EXPECT_EQ(ranges.back(), params.original_ranges.back());
}

TEST(RangeAddrMapperTest, RejectsMismatchedRangeListsAndSizes)
{
    RangeAddrMapperParams params;
    params.name = "mapper";
    params.eventq_index = 0;
    params.original_ranges = {AddrRange(0x1000, 0x2000)};
    EXPECT_THROW((void)TestRangeAddrMapper(params), GTestException);

    params.remapped_ranges = {AddrRange(0x8000, 0x8800)};
    EXPECT_THROW((void)TestRangeAddrMapper(params), GTestException);
}

TEST(RangeAddrMapperTest, RejectedTimingRequestPreservesPriorSenderState)
{
    EventQueue queue("range_mapper_retry_test");
    EventQueue *previous_queue = curEventQueue();
    curEventQueue(&queue);

    RangeAddrMapperParams params;
    params.name = "mapper";
    params.eventq_index = 0;
    params.original_ranges = {AddrRange(0x1000, 0x2000)};
    params.remapped_ranges = {AddrRange(0x8000, 0x9000)};
    RejectingResponsePort downstream;
    TestRangeAddrMapper mapper(params);
    mapper.getPort("mem_side_port").bind(downstream);

    for (const bool cache_responding : {false, true}) {
        SCOPED_TRACE(cache_responding);
        auto request =
            std::make_shared<Request>(0x1100, 8, Request::Flags{}, 0);
        Packet packet(request, MemCmd::ReadReq);
        if (cache_responding) {
            packet.setCacheResponding();
        }

        bool destroyed = false;
        auto *sentinel = new TrackingSenderState(destroyed);
        packet.pushSenderState(sentinel);
        EXPECT_FALSE(mapper.recvTimingReq(&packet));
        EXPECT_EQ(downstream.observedAddr, 0x8100);
        EXPECT_EQ(packet.getAddr(), 0x1100);
        EXPECT_EQ(packet.senderState, sentinel);
        EXPECT_FALSE(destroyed);
        if (packet.senderState == sentinel) {
            delete packet.popSenderState();
        }
    }
    curEventQueue(previous_queue);
}

TEST(RangeAddrMapperTest, BackdoorRangeUsesHalfOpenMappedBounds)
{
    RangeAddrMapperParams params;
    params.name = "mapper";
    params.eventq_index = 0;
    params.original_ranges = {AddrRange(0x1000, 0x2000)};
    params.remapped_ranges = {AddrRange(0x8000, 0x9000)};
    RecordingBackdoorPort downstream;
    TestRangeAddrMapper mapper(params);
    mapper.getPort("mem_side_port").bind(downstream);

    MemBackdoorPtr backdoor = nullptr;
    MemBackdoorReq full(AddrRange(0x1000, 0x2000),
                        MemBackdoor::Flags::Readable);
    mapper.recvMemBackdoorReq(full, backdoor);
    EXPECT_EQ(downstream.requests, 1);
    EXPECT_EQ(downstream.observedRange, AddrRange(0x8000, 0x9000));

    MemBackdoorReq interior(AddrRange(0x1100, 0x1200),
                            MemBackdoor::Flags::Readable);
    mapper.recvMemBackdoorReq(interior, backdoor);
    EXPECT_EQ(downstream.requests, 2);
    EXPECT_EQ(downstream.observedRange, AddrRange(0x8100, 0x8200));

    MemBackdoorReq crossing(AddrRange(0x1fc0, 0x2040),
                            MemBackdoor::Flags::Readable);
    mapper.recvMemBackdoorReq(crossing, backdoor);
    EXPECT_EQ(downstream.requests, 2);
    EXPECT_EQ(backdoor, nullptr);

    RangeAddrMapperParams split_params;
    split_params.name = "split_mapper";
    split_params.eventq_index = 0;
    split_params.original_ranges = {AddrRange(0x1000, 0x1800),
                                    AddrRange(0x1800, 0x2000)};
    split_params.remapped_ranges = {AddrRange(0x8000, 0x8800),
                                    AddrRange(0x9000, 0x9800)};
    RecordingBackdoorPort split_downstream;
    TestRangeAddrMapper split_mapper(split_params);
    split_mapper.getPort("mem_side_port").bind(split_downstream);
    MemBackdoorReq split_crossing(AddrRange(0x17c0, 0x1840),
                                  MemBackdoor::Flags::Readable);
    MemBackdoorPtr split_backdoor = nullptr;
    split_mapper.recvMemBackdoorReq(split_crossing, split_backdoor);
    EXPECT_EQ(split_downstream.requests, 0);
    EXPECT_EQ(split_backdoor, nullptr);

    MemBackdoorReq empty(AddrRange(0x1000, 0x1000),
                         MemBackdoor::Flags::Readable);
    mapper.recvMemBackdoorReq(empty, backdoor);
    EXPECT_EQ(downstream.requests, 2);
    EXPECT_EQ(backdoor, nullptr);

    MemBackdoorReq unmapped(AddrRange(0x3000, 0x3100),
                            MemBackdoor::Flags::Readable);
    uint8_t memory[0x100]{};
    MemBackdoor passthrough(AddrRange(0x3000, 0x3100), memory,
                            MemBackdoor::Flags::Readable);
    downstream.providedBackdoor = &passthrough;
    mapper.recvMemBackdoorReq(unmapped, backdoor);
    EXPECT_EQ(downstream.requests, 3);
    EXPECT_EQ(downstream.observedRange, unmapped.range());
    EXPECT_EQ(backdoor, &passthrough);
}

TEST(RangeAddrMapperTest, DistinctBackdoorsRetainTheirSourceData)
{
    RangeAddrMapperParams params;
    params.name = "mapper";
    params.eventq_index = 0;
    params.original_ranges = {AddrRange(0x1000, 0x2000)};
    params.remapped_ranges = {AddrRange(0x8000, 0x9000)};

    uint8_t first_memory[0x1000]{};
    uint8_t second_memory[0x1000]{};
    MemBackdoor first_source(AddrRange(0x8000, 0x9000), first_memory,
                             MemBackdoor::Readable);
    MemBackdoor second_source(AddrRange(0x8000, 0x9000), second_memory,
                              MemBackdoor::Writeable);
    RecordingBackdoorPort downstream;
    TestRangeAddrMapper mapper(params);
    mapper.getPort("mem_side_port").bind(downstream);

    MemBackdoorReq read(AddrRange(0x1000, 0x2000), MemBackdoor::Readable);
    downstream.providedBackdoor = &first_source;
    MemBackdoorPtr first_result = nullptr;
    mapper.recvMemBackdoorReq(read, first_result);
    ASSERT_NE(first_result, nullptr);
    EXPECT_EQ(first_result->range(), read.range());
    EXPECT_EQ(first_result->ptr(), first_memory);
    EXPECT_TRUE(first_result->readable());
    EXPECT_FALSE(first_result->writeable());

    MemBackdoorReq write(AddrRange(0x1000, 0x2000), MemBackdoor::Writeable);
    downstream.providedBackdoor = &second_source;
    MemBackdoorPtr second_result = nullptr;
    mapper.recvMemBackdoorReq(write, second_result);
    ASSERT_NE(second_result, nullptr);
    EXPECT_EQ(second_result->range(), write.range());
    EXPECT_EQ(second_result->ptr(), second_memory);
    EXPECT_FALSE(second_result->readable());
    EXPECT_TRUE(second_result->writeable());
}

} // anonymous namespace
} // namespace gem5
