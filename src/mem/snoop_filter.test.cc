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
#include "mem/snoop_filter.hh"
#include "params/SnoopFilter.hh"
#include "sim/eventq.hh"
#include "sim/root.hh"

namespace gem5
{

// The statistics implementation references the Root singleton, which this
// standalone test does not construct or use.
Root *Root::_root = nullptr;

namespace
{

class TestRequestPort : public RequestPort
{
  public:
    using RequestPort::RequestPort;

    bool
    isSnooping() const override
    {
        return true;
    }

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

class TestResponsePort : public QueuedResponsePort
{
  public:
    TestResponsePort(EventManager &manager, const std::string &name, PortID id)
        : QueuedResponsePort(name, queue, id), queue(manager, *this)
    {}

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
    bool
    recvTimingReq(PacketPtr) override
    {
        return true;
    }

  private:
    RespPacketQueue queue;
};

TEST(SnoopFilterTest, TracksAcceptedRequestsAndDiscardsRetriedRequests)
{
    EventQueue event_queue("snoop_filter_test");
    curEventQueue(&event_queue);
    EventManager manager(&event_queue);
    TestRequestPort requester0("requester0");
    TestRequestPort requester1("requester1");
    TestResponsePort responder0(manager, "responder0", 0);
    TestResponsePort responder1(manager, "responder1", 1);
    requester0.bind(responder0);
    requester1.bind(responder1);

    SnoopFilterParams params;
    params.name = "filter";
    params.eventq_index = 0;
    params.lookup_latency = Cycles(3);
    params.max_capacity = 128;
    SnoopFilter filter(params, 64);
    filter.setCPUSidePorts({&responder0, &responder1});

    auto req = std::make_shared<Request>(0x100, 64, 0, 0);
    Packet packet(req, MemCmd::ReadSharedReq, 64);

    EXPECT_TRUE(filter.lookupSnoop(&packet).first.empty());
    EXPECT_TRUE(filter.lookupRequest(&packet, responder0).first.empty());
    filter.finishRequest(false, 0x100, false);
    EXPECT_EQ(filter.lookupSnoop(&packet).first,
              SnoopFilter::SnoopList({&responder0}));

    EXPECT_EQ(filter.lookupRequest(&packet, responder1).first,
              SnoopFilter::SnoopList({&responder0}));
    filter.finishRequest(true, 0x100, false);
    EXPECT_EQ(filter.lookupSnoop(&packet).first,
              SnoopFilter::SnoopList({&responder0}));
    curEventQueue(nullptr);
}

TEST(SnoopFilterTest, MissingLineDoesNotConsumeCapacity)
{
    EventQueue event_queue("snoop_filter_capacity_test");
    curEventQueue(&event_queue);
    EventManager manager(&event_queue);
    TestRequestPort requester("requester");
    TestResponsePort responder(manager, "responder", 0);
    requester.bind(responder);

    SnoopFilterParams params;
    params.name = "filter";
    params.eventq_index = 0;
    params.lookup_latency = Cycles(3);
    params.max_capacity = 64;
    SnoopFilter filter(params, 64);
    filter.setCPUSidePorts({&responder});

    auto resident_req = std::make_shared<Request>(0x100, 64, 0, 0);
    Packet resident(resident_req, MemCmd::ReadSharedReq, 64);
    EXPECT_TRUE(filter.lookupRequest(&resident, responder).first.empty());
    filter.finishRequest(false, 0x100, false);
    ASSERT_EQ(filter.lookupSnoop(&resident).first,
              SnoopFilter::SnoopList({&responder}));

    auto absent_req = std::make_shared<Request>(0x200, 64, 0, 0);
    Packet absent(absent_req, MemCmd::ReadSharedReq, 64);
    EXPECT_TRUE(filter.lookupSnoop(&absent).first.empty());
    EXPECT_EQ(filter.lookupSnoop(&resident).first,
              SnoopFilter::SnoopList({&responder}));
    curEventQueue(nullptr);
}

TEST(SnoopFilterTest, NewRequestCannotExceedCapacity)
{
    EventQueue event_queue("snoop_filter_capacity_test");
    curEventQueue(&event_queue);
    EventManager manager(&event_queue);
    TestRequestPort requester("requester");
    TestResponsePort responder(manager, "responder", 0);
    requester.bind(responder);

    SnoopFilterParams params;
    params.name = "filter";
    params.eventq_index = 0;
    params.lookup_latency = Cycles(3);
    params.max_capacity = 64;
    SnoopFilter filter(params, 64);
    filter.setCPUSidePorts({&responder});

    auto resident_req = std::make_shared<Request>(0x100, 64, 0, 0);
    Packet resident(resident_req, MemCmd::ReadSharedReq, 64);
    EXPECT_TRUE(filter.lookupRequest(&resident, responder).first.empty());
    filter.finishRequest(false, 0x100, false);

    auto absent_req = std::make_shared<Request>(0x200, 64, 0, 0);
    Packet absent(absent_req, MemCmd::ReadSharedReq, 64);
    EXPECT_THROW(filter.lookupRequest(&absent, responder), GTestException);
    EXPECT_NE(gtestLogOutput.str().find("snoop filter exceeded capacity of 1"),
              std::string::npos);
    EXPECT_EQ(filter.lookupSnoop(&resident).first,
              SnoopFilter::SnoopList({&responder}));

    Packet response(resident_req, MemCmd::ReadResp, 64);
    filter.updateResponse(&response, responder);
    Packet eviction(resident_req, MemCmd::CleanEvict, 64);
    EXPECT_TRUE(filter.lookupRequest(&eviction, responder).first.empty());
    filter.finishRequest(false, 0x100, false);
    EXPECT_TRUE(filter.lookupSnoop(&resident).first.empty());
    EXPECT_TRUE(filter.lookupRequest(&absent, responder).first.empty());
    filter.finishRequest(false, 0x200, false);
    EXPECT_EQ(filter.lookupSnoop(&absent).first,
              SnoopFilter::SnoopList({&responder}));
    curEventQueue(nullptr);
}

TEST(SnoopFilterTest, PendingEvictionDoesNotCountAsLiveCapacity)
{
    EventQueue event_queue("snoop_filter_pending_eviction_test");
    curEventQueue(&event_queue);
    EventManager manager(&event_queue);
    TestRequestPort requester("requester");
    TestResponsePort responder(manager, "responder", 0);
    requester.bind(responder);

    SnoopFilterParams params;
    params.name = "filter";
    params.eventq_index = 0;
    params.lookup_latency = Cycles(3);
    params.max_capacity = 64;
    SnoopFilter filter(params, 64);
    filter.setCPUSidePorts({&responder});

    auto resident_req = std::make_shared<Request>(0x100, 64, 0, 0);
    Packet resident(resident_req, MemCmd::ReadSharedReq, 64);
    EXPECT_TRUE(filter.lookupRequest(&resident, responder).first.empty());
    filter.finishRequest(false, 0x100, false);
    Packet response(resident_req, MemCmd::ReadResp, 64);
    filter.updateResponse(&response, responder);

    Packet eviction(resident_req, MemCmd::CleanEvict, 64);
    EXPECT_TRUE(filter.lookupRequest(&eviction, responder).first.empty());
    // The eviction cleared the only holder, but finishRequest has not yet
    // removed its zero-mask entry from the filter's map.
    EXPECT_TRUE(filter.lookupSnoop(&resident).first.empty());

    auto incoming_req = std::make_shared<Request>(0x200, 64, 0, 0);
    Packet incoming(incoming_req, MemCmd::ReadSharedReq, 64);
    EXPECT_TRUE(filter.lookupRequest(&incoming, responder).first.empty());
    filter.finishRequest(false, 0x200, false);
    filter.finishRequest(false, 0x100, false);
    EXPECT_TRUE(filter.lookupSnoop(&resident).first.empty());
    EXPECT_EQ(filter.lookupSnoop(&incoming).first,
              SnoopFilter::SnoopList({&responder}));
    curEventQueue(nullptr);
}

TEST(SnoopFilterTest, ResponseAndEvictionPreserveSecureLineIsolation)
{
    EventQueue event_queue("snoop_filter_security_test");
    curEventQueue(&event_queue);
    EventManager manager(&event_queue);
    TestRequestPort requester0("requester0");
    TestRequestPort requester1("requester1");
    TestResponsePort responder0(manager, "responder0", 0);
    TestResponsePort responder1(manager, "responder1", 1);
    requester0.bind(responder0);
    requester1.bind(responder1);

    SnoopFilterParams params;
    params.name = "filter";
    params.eventq_index = 0;
    params.lookup_latency = Cycles(3);
    params.max_capacity = 128;
    SnoopFilter filter(params, 64);
    filter.setCPUSidePorts({&responder0, &responder1});

    auto normal_req = std::make_shared<Request>(0x100, 64, 0, 0);
    auto secure_req = std::make_shared<Request>(0x100, 64, Request::SECURE, 0);
    Packet normal(normal_req, MemCmd::ReadSharedReq, 64);
    Packet secure(secure_req, MemCmd::ReadSharedReq, 64);
    EXPECT_TRUE(filter.lookupRequest(&normal, responder0).first.empty());
    filter.finishRequest(false, 0x100, false);
    EXPECT_TRUE(filter.lookupRequest(&secure, responder1).first.empty());
    filter.finishRequest(false, 0x100, true);

    Packet normal_response(normal_req, MemCmd::ReadResp, 64);
    Packet secure_response(secure_req, MemCmd::ReadResp, 64);
    filter.updateResponse(&normal_response, responder0);
    filter.updateResponse(&secure_response, responder1);
    EXPECT_EQ(filter.lookupSnoop(&normal).first,
              SnoopFilter::SnoopList({&responder0}));
    EXPECT_EQ(filter.lookupSnoop(&secure).first,
              SnoopFilter::SnoopList({&responder1}));

    Packet eviction(normal_req, MemCmd::CleanEvict, 64);
    EXPECT_TRUE(filter.lookupRequest(&eviction, responder0).first.empty());
    filter.finishRequest(false, 0x100, false);
    EXPECT_TRUE(filter.lookupSnoop(&normal).first.empty());
    EXPECT_EQ(filter.lookupSnoop(&secure).first,
              SnoopFilter::SnoopList({&responder1}));
    curEventQueue(nullptr);
}

TEST(SnoopFilterTest, InvalidatingSnoopClearsHoldersButWritebackDoesNot)
{
    EventQueue event_queue("snoop_filter_invalidation_test");
    curEventQueue(&event_queue);
    EventManager manager(&event_queue);
    TestRequestPort requester("requester");
    TestResponsePort responder(manager, "responder", 0);
    requester.bind(responder);

    SnoopFilterParams params;
    params.name = "filter";
    params.eventq_index = 0;
    params.lookup_latency = Cycles(3);
    params.max_capacity = 64;
    SnoopFilter filter(params, 64);
    filter.setCPUSidePorts({&responder});

    auto req = std::make_shared<Request>(0x100, 64, 0, 0);
    Packet read(req, MemCmd::ReadSharedReq, 64);
    EXPECT_TRUE(filter.lookupRequest(&read, responder).first.empty());
    filter.finishRequest(false, 0x100, false);
    Packet response(req, MemCmd::ReadResp, 64);
    filter.updateResponse(&response, responder);

    Packet writeback(req, MemCmd::WritebackDirty, 64);
    EXPECT_EQ(filter.lookupSnoop(&writeback).first,
              SnoopFilter::SnoopList({&responder}));
    EXPECT_EQ(filter.lookupSnoop(&read).first,
              SnoopFilter::SnoopList({&responder}));

    Packet invalidate(req, MemCmd::ReadExReq, 64);
    EXPECT_EQ(filter.lookupSnoop(&invalidate).first,
              SnoopFilter::SnoopList({&responder}));
    EXPECT_TRUE(filter.lookupSnoop(&read).first.empty());
    curEventQueue(nullptr);
}

TEST(SnoopFilterTest, SnoopResponsesTransferAndReleaseOwnership)
{
    EventQueue event_queue("snoop_filter_response_test");
    curEventQueue(&event_queue);
    EventManager manager(&event_queue);
    TestRequestPort requester0("requester0");
    TestRequestPort requester1("requester1");
    TestResponsePort responder0(manager, "responder0", 0);
    TestResponsePort responder1(manager, "responder1", 1);
    requester0.bind(responder0);
    requester1.bind(responder1);

    SnoopFilterParams params;
    params.name = "filter";
    params.eventq_index = 0;
    params.lookup_latency = Cycles(3);
    params.max_capacity = 128;
    SnoopFilter filter(params, 64);
    filter.setCPUSidePorts({&responder0, &responder1});

    auto req = std::make_shared<Request>(0x100, 64, 0, 0);
    Packet read(req, MemCmd::ReadSharedReq, 64);
    EXPECT_TRUE(filter.lookupRequest(&read, responder0).first.empty());
    filter.finishRequest(false, 0x100, false);
    Packet memory_response(req, MemCmd::ReadResp, 64);
    filter.updateResponse(&memory_response, responder0);

    EXPECT_EQ(filter.lookupRequest(&read, responder1).first,
              SnoopFilter::SnoopList({&responder0}));
    filter.finishRequest(false, 0x100, false);
    Packet snoop_response(req, MemCmd::ReadSharedReq, 64);
    snoop_response.setCacheResponding();
    snoop_response.makeResponse();
    filter.updateSnoopResponse(&snoop_response, responder0, responder1);
    EXPECT_EQ(filter.lookupSnoop(&read).first,
              SnoopFilter::SnoopList({&responder1}));

    filter.updateSnoopForward(&snoop_response, responder1, requester1);
    EXPECT_TRUE(filter.lookupSnoop(&read).first.empty());
    curEventQueue(nullptr);
}

} // anonymous namespace
} // namespace gem5
