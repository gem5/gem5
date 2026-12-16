/*
 * Copyright (c) 2026 Jiaqi Wang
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

#ifndef __CPU_MULTI_FRAGMENT_HH__
#define __CPU_MULTI_FRAGMENT_HH__

#include <cstddef>
#include <vector>

#include "base/types.hh"
#include "mem/request.hh"

namespace gem5
{

/**
 * One architecturally ordered fragment of a non-contiguous memory access.
 * dataOffset selects the corresponding bytes in the instruction's aggregate
 * data buffer. Each fragment may still be split by a CPU at cache-line/page
 * boundaries.
 */
struct MemFragment
{
    Addr addr;
    unsigned size;
    size_t dataOffset;
    Fault addressFault = NoFault;
};

/** A retryable, ordered collection of memory fragments for one instruction. */
struct MultiFragmentRequest
{
    std::vector<MemFragment> fragments;
    size_t dataSize = 0;
    Request::Flags flags = 0;

    bool
    valid() const
    {
        if (fragments.empty() || dataSize == 0) {
            return false;
        }
        for (const auto &fragment : fragments) {
            if (fragment.size == 0 || fragment.dataOffset > dataSize ||
                fragment.size > dataSize - fragment.dataOffset) {
                return false;
            }
        }
        return true;
    }
};

} // namespace gem5

#endif // __CPU_MULTI_FRAGMENT_HH__
