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
#include <ostream>

#include "base/gtest/logging.hh"
#include "enums/MessageRandomization.hh"
#include "enums/PwrState.hh"
#include "mem/request.hh"
#include "mem/ruby/common/Consumer.hh"
#include "mem/ruby/network/MessageBuffer.hh"
#include "params/ClockDomain.hh"
#include "params/ClockedObject.hh"
#include "params/MessageBuffer.hh"
#include "sim/clock_domain.hh"
#include "sim/clocked_object.hh"
#include "sim/eventq.hh"
#include "sim/root.hh"

namespace gem5
{

// The statistics implementation references the Root singleton, which this
// standalone test does not construct or use.
Root *Root::_root = nullptr;

// The generated enum source also initializes Python bindings. Only its
// string table is needed by the power-state dependency of this fixture.
namespace enums
{
const char *PwrStateStrings[Num_PwrState] = {"UNDEFINED", "ON", "CLK_GATED",
                                             "SRAM_RETENTION", "OFF"};
}

namespace ruby
{
namespace
{

class TestMessage : public Message
{
  public:
    TestMessage() : Message(0, 64, nullptr) {}

    MsgPtr
    clone() const override
    {
        return std::make_shared<TestMessage>(*this);
    }

    void
    print(std::ostream &out) const override
    {
        out << "test message";
    }
};

class FunctionalTestMessage : public TestMessage
{
  public:
    explicit FunctionalTestMessage(Addr address) : target(address) {}

    MsgPtr
    clone() const override
    {
        return std::make_shared<FunctionalTestMessage>(*this);
    }

    bool
    functionalRead(Packet *packet) override
    {
        ++reads;
        return packet->getAddr() == target;
    }

    bool
    functionalWrite(Packet *packet) override
    {
        ++writes;
        return packet->getAddr() == target;
    }

    unsigned reads = 0;
    unsigned writes = 0;

  private:
    const Addr target;
};

class TestClockDomain : public ClockDomain
{
  public:
    explicit TestClockDomain(const ClockDomainParams &params)
        : ClockDomain(params, nullptr)
    {
        _clockPeriod = 1;
    }
};

class TestConsumer : public Consumer
{
  public:
    using Consumer::Consumer;

    void
    wakeup() override
    {}
    void
    print(std::ostream &out) const override
    {
        out << "test consumer";
    }
};

TEST(MessageBufferTest, EnforcesCapacityAndSeparatesDeferredAddresses)
{
    EventQueue event_queue("message_buffer_test");
    curEventQueue(&event_queue);
    MessageBufferParams params;
    params.name = "buffer";
    params.eventq_index = 0;
    params.buffer_size = 2;
    params.max_dequeue_rate = 0;
    params.ordered = true;
    params.randomization = MessageRandomization::disabled;
    params.allow_zero_latency = false;
    params.routing_priority = 0;
    MessageBuffer buffer(params);

    EXPECT_TRUE(buffer.areNSlotsAvailable(2, 1));
    EXPECT_FALSE(buffer.areNSlotsAvailable(3, 1));
    EXPECT_FALSE(buffer.isReady(1));
    EXPECT_EQ(buffer.readyTime(), MaxTick);

    EXPECT_TRUE(buffer.isDeferredMsgMapEmpty(0x100));
    EXPECT_TRUE(buffer.isDeferredMsgMapEmpty(0x200));
    buffer.deferEnqueueingMessage(0x100, std::make_shared<TestMessage>());
    EXPECT_FALSE(buffer.isDeferredMsgMapEmpty(0x100));
    EXPECT_TRUE(buffer.isDeferredMsgMapEmpty(0x200));
    curEventQueue(nullptr);
}

TEST(MessageBufferTest, EnqueueDequeueAndCapacityRemainCycleVisible)
{
    EventQueue *event_queue = getEventQueue(0);
    curEventQueue(event_queue);
    EventManager manager(event_queue);

    ClockDomainParams domain_params;
    domain_params.name = "domain";
    domain_params.eventq_index = 0;
    TestClockDomain domain(domain_params);
    ClockedObjectParams consumer_params;
    consumer_params.name = "consumer_object";
    consumer_params.eventq_index = 0;
    consumer_params.clk_domain = &domain;
    ClockedObject consumer_object(consumer_params);
    TestConsumer consumer(&consumer_object);

    MessageBufferParams params;
    params.name = "buffer";
    params.eventq_index = 0;
    params.buffer_size = 1;
    params.max_dequeue_rate = 0;
    params.ordered = true;
    params.randomization = MessageRandomization::disabled;
    params.allow_zero_latency = false;
    params.routing_priority = 0;
    MessageBuffer buffer(params);
    buffer.setConsumer(&consumer);

    manager.setCurTick(1);
    auto message = std::make_shared<TestMessage>();
    buffer.enqueue(message, 1, 2, false, false);
    EXPECT_FALSE(buffer.isReady(2));
    EXPECT_EQ(buffer.readyTime(), 3);
    EXPECT_FALSE(buffer.areNSlotsAvailable(1, 2));
    EXPECT_EQ(buffer.peek(), message.get());

    event_queue->serviceEvents(3);
    EXPECT_TRUE(buffer.isReady(3));
    EXPECT_EQ(buffer.dequeue(3), 1);
    EXPECT_TRUE(buffer.isEmpty());
    EXPECT_FALSE(buffer.areNSlotsAvailable(1, 3));
    EXPECT_TRUE(buffer.areNSlotsAvailable(1, 4));
    curEventQueue(nullptr);
}

TEST(MessageBufferTest, OrdersReadyMessagesAndLimitsDequeuesPerCycle)
{
    EventQueue *event_queue = getEventQueue(0);
    curEventQueue(event_queue);
    EventManager manager(event_queue);

    ClockDomainParams domain_params;
    domain_params.name = "domain";
    domain_params.eventq_index = 0;
    TestClockDomain domain(domain_params);
    ClockedObjectParams consumer_params;
    consumer_params.name = "consumer_object";
    consumer_params.eventq_index = 0;
    consumer_params.clk_domain = &domain;
    ClockedObject consumer_object(consumer_params);
    TestConsumer consumer(&consumer_object);

    MessageBufferParams params;
    params.name = "buffer";
    params.eventq_index = 0;
    params.buffer_size = 2;
    params.max_dequeue_rate = 1;
    params.ordered = true;
    params.randomization = MessageRandomization::disabled;
    params.allow_zero_latency = false;
    params.routing_priority = 0;
    MessageBuffer buffer(params);
    buffer.setConsumer(&consumer);

    const Tick start = event_queue->getCurTick() + 1;
    manager.setCurTick(start);
    EXPECT_THROW(buffer.enqueue(std::make_shared<TestMessage>(), start, 0,
                                false, false),
                 GTestException);
    EXPECT_TRUE(buffer.isEmpty());
    auto first = std::make_shared<TestMessage>();
    auto second = std::make_shared<TestMessage>();
    buffer.enqueue(first, start, 2, false, false);
    buffer.enqueue(second, start, 2, false, false);
    EXPECT_EQ(buffer.peek(), first.get());
    EXPECT_FALSE(buffer.areNSlotsAvailable(1, start));

    event_queue->serviceEvents(start + 2);
    ASSERT_TRUE(buffer.isReady(start + 2));
    buffer.dequeue(start + 2);
    EXPECT_EQ(buffer.peek(), second.get());
    EXPECT_FALSE(buffer.isReady(start + 2));
    EXPECT_FALSE(buffer.areNSlotsAvailable(1, start + 2));

    event_queue->serviceEvents(start + 3);
    EXPECT_TRUE(buffer.isReady(start + 3));
    EXPECT_TRUE(buffer.areNSlotsAvailable(1, start + 3));
    buffer.dequeue(start + 3);
    EXPECT_TRUE(buffer.isEmpty());

    auto deferred = std::make_shared<TestMessage>();
    buffer.deferEnqueueingMessage(0x100, deferred);
    EXPECT_FALSE(buffer.isDeferredMsgMapEmpty(0x100));
    buffer.enqueueDeferredMessages(0x100, start + 4, 1, false, false);
    EXPECT_TRUE(buffer.isDeferredMsgMapEmpty(0x100));
    event_queue->serviceEvents(start + 5);
    ASSERT_TRUE(buffer.isReady(start + 5));
    EXPECT_EQ(buffer.peek(), deferred.get());
    buffer.dequeue(start + 5);
    EXPECT_TRUE(buffer.isEmpty());
    curEventQueue(nullptr);
}

TEST(MessageBufferTest, UnorderedMessagesRecycleByReadyTimeAndClear)
{
    EventQueue *event_queue = getEventQueue(0);
    curEventQueue(event_queue);
    EventManager manager(event_queue);

    ClockDomainParams domain_params;
    domain_params.name = "domain";
    domain_params.eventq_index = 0;
    TestClockDomain domain(domain_params);
    ClockedObjectParams consumer_params;
    consumer_params.name = "consumer_object";
    consumer_params.eventq_index = 0;
    consumer_params.clk_domain = &domain;
    ClockedObject consumer_object(consumer_params);
    TestConsumer consumer(&consumer_object);

    MessageBufferParams params;
    params.name = "buffer";
    params.eventq_index = 0;
    params.buffer_size = 2;
    params.max_dequeue_rate = 0;
    params.ordered = false;
    params.randomization = MessageRandomization::disabled;
    params.allow_zero_latency = false;
    params.routing_priority = 0;
    MessageBuffer buffer(params);
    buffer.setConsumer(&consumer);

    const Tick start = event_queue->getCurTick() + 1;
    manager.setCurTick(start);
    auto later = std::make_shared<TestMessage>();
    auto earlier = std::make_shared<TestMessage>();
    buffer.enqueue(later, start, 5, false, false);
    buffer.enqueue(earlier, start, 2, false, false);
    EXPECT_FALSE(buffer.getOrdered());
    EXPECT_EQ(buffer.readyTime(), start + 2);
    EXPECT_EQ(buffer.peek(), earlier.get());

    event_queue->serviceEvents(start + 2);
    ASSERT_TRUE(buffer.isReady(start + 2));
    buffer.recycle(start + 2, 4);
    EXPECT_EQ(buffer.readyTime(), start + 5);
    EXPECT_EQ(buffer.peek(), later.get());

    event_queue->serviceEvents(start + 5);
    ASSERT_TRUE(buffer.isReady(start + 5));
    buffer.dequeue(start + 5);
    EXPECT_EQ(buffer.readyTime(), start + 6);
    EXPECT_EQ(buffer.peek(), earlier.get());

    buffer.clear();
    EXPECT_TRUE(buffer.isEmpty());
    EXPECT_EQ(buffer.readyTime(), MaxTick);
    event_queue->serviceEvents(start + 6);
    EXPECT_TRUE(buffer.areNSlotsAvailable(2, start + 6));
    curEventQueue(nullptr);
}

TEST(MessageBufferTest, StalledMessageRemainsVisibleToFunctionalAccess)
{
    EventQueue *event_queue = getEventQueue(0);
    curEventQueue(event_queue);
    EventManager manager(event_queue);

    ClockDomainParams domain_params;
    domain_params.name = "domain";
    domain_params.eventq_index = 0;
    TestClockDomain domain(domain_params);
    ClockedObjectParams consumer_params;
    consumer_params.name = "consumer_object";
    consumer_params.eventq_index = 0;
    consumer_params.clk_domain = &domain;
    ClockedObject consumer_object(consumer_params);
    TestConsumer consumer(&consumer_object);

    MessageBufferParams params;
    params.name = "buffer";
    params.eventq_index = 0;
    params.buffer_size = 1;
    params.max_dequeue_rate = 0;
    params.ordered = true;
    params.randomization = MessageRandomization::disabled;
    params.allow_zero_latency = false;
    params.routing_priority = 0;
    MessageBuffer buffer(params);
    buffer.setConsumer(&consumer);

    const Tick start = event_queue->getCurTick() + 1;
    manager.setCurTick(start);
    auto message = std::make_shared<FunctionalTestMessage>(0x100);
    buffer.enqueue(message, start, 1, false, false);
    auto request = std::make_shared<Request>(0x100, 1, 0, 0);
    Packet read(request, MemCmd::ReadReq);
    EXPECT_TRUE(buffer.functionalRead(&read));
    EXPECT_EQ(message->reads, 1);

    event_queue->serviceEvents(start + 1);
    ASSERT_TRUE(buffer.isReady(start + 1));
    buffer.stallMessage(0x100, start + 1);
    EXPECT_TRUE(buffer.isEmpty());
    EXPECT_TRUE(buffer.hasStalledMsg(0x100));
    EXPECT_EQ(buffer.getStallMapSize(), 1);
    EXPECT_FALSE(buffer.areNSlotsAvailable(1, start + 2));

    EXPECT_TRUE(buffer.functionalRead(&read));
    EXPECT_EQ(message->reads, 2);
    auto miss_request = std::make_shared<Request>(0x200, 1, 0, 0);
    Packet miss(miss_request, MemCmd::ReadReq);
    EXPECT_FALSE(buffer.functionalRead(&miss));
    Packet write(request, MemCmd::WriteReq);
    EXPECT_EQ(buffer.functionalWrite(&write), 1);
    EXPECT_EQ(message->writes, 1);
    Packet miss_write(miss_request, MemCmd::WriteReq);
    EXPECT_EQ(buffer.functionalWrite(&miss_write), 0);

    buffer.reanalyzeMessages(0x100, start + 2);
    EXPECT_TRUE(buffer.isStallMapEmpty());
    EXPECT_EQ(buffer.getStallMapSize(), 0);
    event_queue->serviceEvents(start + 2);
    ASSERT_TRUE(buffer.isReady(start + 2));
    EXPECT_EQ(buffer.peek(), message.get());
    buffer.dequeue(start + 2);
    EXPECT_TRUE(buffer.areNSlotsAvailable(1, start + 3));
    curEventQueue(nullptr);
}

} // anonymous namespace
} // namespace ruby
} // namespace gem5
