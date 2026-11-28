/*
 * Copyright (c) 2026 The authors of this file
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

#include <barrier>
#include <thread>
#include <vector>

#include "mem/ruby/system/LineTransitionHistory.hh"

namespace gem5
{
namespace ruby
{
namespace
{

TEST(LineTransitionHistoryTest, Disabled)
{
    LineTransitionHistory history(0, 64);
    history.addRequest(0x100);
    EXPECT_FALSE(history.enabled());
    history.record(0x104, 10, [] {
        ADD_FAILURE() << "Formatted an event with recording disabled";
        return "";
    });
    EXPECT_TRUE(history.describe(0x100).empty());
    history.removeRequest(0x100);
}

TEST(LineTransitionHistoryTest, SharedLineAndBoundedEvents)
{
    LineTransitionHistory history(2, 128);
    history.addRequest(0x100);
    history.addRequest(0x180);
    history.record(0x140, 10, [] {
        ADD_FAILURE() << "Formatted an event evicted before the timeout";
        return "";
    });
    history.addRequest(0x100);
    history.record(0x17f, 12, [] { return "second"; });
    history.record(0x180, 15, [] { return "other line"; });
    history.removeRequest(0x100);
    history.record(0x100, 12, [] { return "third"; });

    EXPECT_EQ(history.describe(0x100),
              "Recent SLICC events for cache line 0x100:\n  tick=12 second\n"
              "  tick=12 third\n");
    EXPECT_EQ(
        history.describe(0x180),
        "Recent SLICC events for cache line 0x180:\n  tick=15 other line\n");

    history.removeRequest(0x100);
    history.record(0x120, 20, [] {
        ADD_FAILURE() << "Recorded an event after the last completion";
        return "";
    });
    history.addRequest(0x100);
    EXPECT_EQ(
        history.describe(0x100),
        "Recent SLICC events for cache line 0x100:\n  (none recorded)\n");
}

TEST(LineTransitionHistoryTest, FormatsOnlyTheNewestTicksOnDemand)
{
    LineTransitionHistory history(2, 64);
    history.addRequest(0x100);
    unsigned formats = 0;
    for (Tick tick : {20, 30, 10, 25}) {
        history.record(0x100, tick, [tick, &formats] {
            ++formats;
            return std::to_string(tick);
        });
    }
    EXPECT_EQ(formats, 0);
    EXPECT_EQ(history.describe(0x100),
              "Recent SLICC events for cache line 0x100:\n"
              "  tick=25 25\n  tick=30 30\n");
    EXPECT_EQ(formats, 2);
    history.removeRequest(0x100);
}

TEST(LineTransitionHistoryTest, ConcurrentEventQueues)
{
    constexpr Addr shared = 0x100;
    constexpr int queues = 4;
    constexpr int iterations = 64;
    LineTransitionHistory history(2, 64);
    history.addRequest(shared);
    std::barrier start(queues);
    std::vector<std::thread> workers;
    for (int id = 0; id < queues; ++id) {
        workers.emplace_back([&, id] {
            const Addr private_line = shared + (id + 1) * 64;
            start.arrive_and_wait();
            for (int i = 0; i < iterations; ++i) {
                const Tick tick = i * queues + id;
                history.addRequest(shared);
                history.addRequest(private_line);
                history.record(shared + id, tick,
                               [id] { return std::to_string(id); });
                history.record(private_line, tick, [] { return "private"; });
                EXPECT_NE(history.describe(private_line).find("private"),
                          std::string::npos);
                EXPECT_EQ(history.describe(shared).find("private"),
                          std::string::npos);
                history.removeRequest(private_line);
                history.removeRequest(shared);
            }
        });
    }
    for (auto &worker : workers) {
        worker.join();
    }

    EXPECT_EQ(history.describe(shared),
              "Recent SLICC events for cache line 0x100:\n"
              "  tick=254 2\n  tick=255 3\n");
    history.removeRequest(shared);
    EXPECT_EQ(
        history.describe(shared),
        "Recent SLICC events for cache line 0x100:\n  (none recorded)\n");
}

} // anonymous namespace
} // namespace ruby
} // namespace gem5
