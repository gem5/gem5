/*
 * Copyright (c) 2011 Google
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

#ifndef __CPU_DECODE_CACHE_HH__
#define __CPU_DECODE_CACHE_HH__

#include <deque>
#include <unordered_map>

#include "base/bitfield.hh"
#include "base/compiler.hh"
#include "base/types.hh"
#include "cpu/static_inst_fwd.hh"

namespace gem5
{

namespace decode_cache
{

/// Hash for decoded instructions.
template <typename EMI>
using InstMap = std::unordered_map<EMI, StaticInstPtr>;

/// A sparse map from an Addr to a Value, stored in page chunks.
template<class Value, Addr CacheChunkShift = 12, size_t MaxChunks = 4096>
class AddrMap
{
  protected:
    static constexpr Addr CacheChunkBytes = 1ULL << CacheChunkShift;

    static constexpr Addr
    chunkOffset(Addr addr)
    {
        return addr & (CacheChunkBytes - 1);
    }

    static constexpr Addr
    chunkStart(Addr addr)
    {
        return addr & ~(CacheChunkBytes - 1);
    }

    // A chunk of cache entries.
    struct CacheChunk
    {
        Value items[CacheChunkBytes];
    };
    static_assert(MaxChunks > 0);
    using ChunkMap = std::unordered_map<Addr, CacheChunk>;
    using Chunk = typename ChunkMap::value_type;

    ChunkMap chunkMap;
    std::deque<Addr> insertionOrder;
    // Pointers to elements remain valid across rehashes.
    Chunk *recent[2] = {};

    CacheChunk *
    getChunk(Addr addr)
    {
        const Addr key = chunkStart(addr);
        if (recent[0] && recent[0]->first == key)
            return &recent[0]->second;

        Chunk *chunk = recent[1];
        if (!chunk || chunk->first != key) {
            auto it = chunkMap.find(key);
            if (it == chunkMap.end()) {
                // FIFO keeps the hit path independent of eviction policy.
                if (chunkMap.size() == MaxChunks) {
                    recent[0] = recent[1] = nullptr;
                    chunkMap.erase(insertionOrder.front());
                    insertionOrder.pop_front();
                }
                insertionOrder.push_back(key);
                it = chunkMap.try_emplace(key).first;
            }
            chunk = &*it;
        }
        recent[1] = recent[0];
        recent[0] = chunk;
        return &chunk->second;
    }

  public:
    AddrMap() = default;
    AddrMap(const AddrMap &) = delete;
    AddrMap &operator=(const AddrMap &) = delete;

    /// Number of chunks currently allocated.
    size_t
    size() const
    {
        return chunkMap.size();
    }

    /// A subsequent lookup may evict the returned entry.
    Value &
    lookup(Addr addr)
    {
        CacheChunk *chunk = getChunk(addr);
        return chunk->items[chunkOffset(addr)];
    }
};

} // namespace decode_cache
} // namespace gem5

#endif // __CPU_DECODE_CACHE_HH__
