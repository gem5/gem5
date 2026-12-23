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

#ifndef __CPU_O3_INST_BUFFER_HH__
#define __CPU_O3_INST_BUFFER_HH__

#include <cstdint>
#include <string>
#include <vector>

#include "base/named.hh"
#include "base/types.hh"

namespace gem5
{

namespace o3
{

/**
 * Single-block-per-thread post-I-cache fetch buffer for O3CPU.
 *
 * Holds the active fetched cache block per hardware thread while instructions
 * are decoded, invalidating it when a new demand fetch is issued or on
 * serializing/trap flushes while retaining it across ordinary branch squashes.
 */
class InstructionBuffer : public Named
{
  public:
    struct Entry
    {
        Addr pc = 0;
        std::vector<uint8_t> data;
        bool valid = false;
    };

    /**
     * Construct a single-block-per-thread instruction buffer.
     *
     * @param name Object name for tracing.
     * @param num_threads Number of hardware threads.
     * @param block_size Power-of-2 byte size of each fetched block
     *        (matching Fetch::fetchBufferSize), used for block alignment,
     *        per-thread storage sizing, and insert() copy length.
     */
    InstructionBuffer(const std::string &name, unsigned num_threads,
                      unsigned block_size);

    /** Look up the buffered fetch block matching `(tid, alignPC(pc))`. */
    Entry *lookup(ThreadID tid, Addr pc);

    /** Side-effect-free tag check for `(tid, alignPC(pc))`. */
    bool contains(ThreadID tid, Addr pc) const;

    /** Insert or replace the fetched block for `tid`. */
    Entry *insert(ThreadID tid, Addr pc, const uint8_t *data);

    /** Invalidate buffered block for `tid` (demand/serialize/trap/reset). */
    void invalidateAll(ThreadID tid);

    /** Invalidate buffered blocks across all hardware threads. */
    void flushAll();

  private:
    const unsigned numThreads;
    const unsigned blockSize;
    const Addr blockMask;
    std::vector<Entry> entries;

    Addr
    alignPC(Addr pc) const
    {
        return pc & ~blockMask;
    }
};

} // namespace o3
} // namespace gem5

#endif // __CPU_O3_INST_BUFFER_HH__
