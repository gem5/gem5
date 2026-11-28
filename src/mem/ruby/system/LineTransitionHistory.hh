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

#ifndef __MEM_RUBY_SYSTEM_LINE_TRANSITION_HISTORY_HH__
#define __MEM_RUBY_SYSTEM_LINE_TRANSITION_HISTORY_HH__

#include <cassert>
#include <cstddef>
#include <functional>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>

#include "base/intmath.hh"
#include "base/types.hh"

namespace gem5
{
namespace ruby
{

/** Recent SLICC events shared by all Sequencers in one RubySystem. */
class LineTransitionHistory
{
  private:
    // Event queues can observe ticks out of order. Equal ticks retain the
    // order in which the recorder observed the events.
    using Events = std::multimap<Tick, std::function<std::string()>>;

    struct Line
    {
        size_t requests = 0;
        Events events;
    };

    const size_t depth;
    const unsigned blockSize;
    mutable std::mutex mutex;
    std::unordered_map<Addr, Line> lines;

  public:
    LineTransitionHistory(size_t depth, unsigned block_size)
        : depth(depth), blockSize(block_size)
    {}

    bool
    enabled() const
    {
        return depth != 0;
    }

    // The Sequencer already keys its outstanding requests by line address.
    void
    addRequest(Addr line_addr)
    {
        if (!enabled()) {
            return;
        }
        std::lock_guard lock(mutex);
        ++lines[line_addr].requests;
    }

    void
    removeRequest(Addr line_addr)
    {
        if (!enabled()) {
            return;
        }
        std::lock_guard lock(mutex);
        auto it = lines.find(line_addr);
        assert(it != lines.end() && it->second.requests);
        if (--it->second.requests == 0) {
            lines.erase(it);
        }
    }

    // Store the formatter only for watched lines. Capture event values by
    // copy: formatting runs later, possibly on a different event queue.
    template <typename Format>
    void
    record(Addr addr, Tick tick, Format format)
    {
        if (!enabled()) {
            return;
        }
        std::lock_guard lock(mutex);
        auto it = lines.find(roundDown(addr, blockSize));
        if (it == lines.end()) {
            return;
        }
        auto &events = it->second.events;
        events.emplace(tick, std::move(format));
        if (events.size() > depth) {
            events.erase(events.begin());
        }
    }

    std::string
    describe(Addr line_addr) const
    {
        if (!enabled()) {
            return {};
        }
        Events events;
        {
            std::lock_guard lock(mutex);
            const auto it = lines.find(line_addr);
            if (it != lines.end()) {
                events = it->second.events;
            }
        }

        std::ostringstream out;
        out << "Recent SLICC events for cache line 0x" << std::hex << line_addr
            << ":\n";
        if (events.empty()) {
            out << "  (none recorded)\n";
            return out.str();
        }
        for (const auto &[tick, format] : events) {
            out << "  tick=" << std::dec << tick << ' ' << format() << '\n';
        }
        return out.str();
    }
};

} // namespace ruby
} // namespace gem5

#endif // __MEM_RUBY_SYSTEM_LINE_TRANSITION_HISTORY_HH__
