/*
 * Copyright (c) 2026 Google LLC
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

#include "cpu/o3/inst_buffer.hh"

#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>

#include "base/intmath.hh"
#include "base/logging.hh"
#include "base/named.hh"
#include "base/trace.hh"
#include "base/types.hh"
#include "debug/Fetch.hh"

namespace gem5
{

namespace o3
{

InstructionBuffer::InstructionBuffer(const std::string &name,
                                     unsigned num_threads, unsigned block_size)
    : Named(name),
      numThreads(num_threads),
      blockSize(block_size),
      blockMask(block_size ? (static_cast<Addr>(block_size) - 1) : 0)
{
    fatal_if(numThreads == 0, "InstructionBuffer numThreads must be > 0\n");
    fatal_if(blockSize == 0 || !isPowerOf2(blockSize),
             "InstructionBuffer blockSize (%u) must be a power of 2\n",
             blockSize);

    Entry empty_entry;
    empty_entry.data.resize(blockSize, 0);
    entries.assign(numThreads, empty_entry);
}

InstructionBuffer::Entry *
InstructionBuffer::lookup(ThreadID tid, Addr pc)
{
    assert(tid < numThreads);
    Addr aligned_pc = alignPC(pc);
    Entry &entry = entries[tid];
    if (entry.valid && entry.pc == aligned_pc) {
        DPRINTF(Fetch, "InstructionBuffer: [tid:%i] Hit for PC %#x\n", tid,
                pc);
        return &entry;
    }
    DPRINTF(Fetch, "InstructionBuffer: [tid:%i] Miss for PC %#x\n", tid, pc);
    return nullptr;
}

bool
InstructionBuffer::contains(ThreadID tid, Addr pc) const
{
    assert(tid < numThreads);
    Addr aligned_pc = alignPC(pc);
    const Entry &entry = entries[tid];
    return entry.valid && entry.pc == aligned_pc;
}

InstructionBuffer::Entry *
InstructionBuffer::insert(ThreadID tid, Addr pc, const uint8_t *data)
{
    assert(tid < numThreads);
    Addr aligned_pc = alignPC(pc);
    Entry &entry = entries[tid];
    entry.pc = aligned_pc;
    std::memcpy(entry.data.data(), data, blockSize);
    entry.valid = true;
    DPRINTF(Fetch, "InstructionBuffer: [tid:%i] Insert block PC %#x\n", tid,
            aligned_pc);
    return &entry;
}

void
InstructionBuffer::invalidateAll(ThreadID tid)
{
    assert(tid < numThreads);
    DPRINTF(Fetch, "InstructionBuffer: [tid:%i] Invalidating buffer\n", tid);
    entries[tid].valid = false;
    entries[tid].pc = 0;
}

void
InstructionBuffer::flushAll()
{
    for (unsigned tid = 0; tid < numThreads; ++tid) {
        invalidateAll(static_cast<ThreadID>(tid));
    }
}

} // namespace o3
} // namespace gem5
