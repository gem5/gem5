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

#ifndef __ARCH_X86_REGS_TILE_HH__
#define __ARCH_X86_REGS_TILE_HH__

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <ostream>
#include <string>

#include "arch/x86/types.hh"
#include "base/types.hh"
#include "sim/faults.hh"
#include "sim/serialize.hh"

namespace gem5
{

class ExecContext;
class Packet;
class ThreadContext;

namespace X86ISA
{

inline constexpr int AmxMaxRows = 16;
inline constexpr int AmxMaxColumnBytes = 64;
inline constexpr int AmxNumTiles = 8;
inline constexpr size_t AmxTileConfigBytes = 64;
inline constexpr RegVal AmxLegacyXcr0Mask = (1ULL << 0) | (1ULL << 1);
inline constexpr RegVal AmxTileXcr0Mask = (1ULL << 17) | (1ULL << 18);

using AmxRawTileConfig = std::array<uint8_t, AmxTileConfigBytes>;

struct AmxTileConfig
{
    uint8_t paletteId = 0;
    uint8_t startRow = 0;
    uint8_t reserved0[14] = {};
    uint16_t columnBytes[AmxNumTiles] = {};
    uint8_t reserved1[16] = {};
    uint8_t rows[AmxNumTiles] = {};
    uint8_t reserved2[8] = {};
};

static_assert(sizeof(AmxTileConfig) == AmxTileConfigBytes);

struct AmxTileRegister
{
    uint8_t data[AmxMaxRows][AmxMaxColumnBytes] = {};

    void
    zero()
    {
        std::memset(data, 0, sizeof(data));
    }

    bool
    operator==(const AmxTileRegister &other) const
    {
        return std::memcmp(data, other.data, sizeof(data)) == 0;
    }

    bool
    operator!=(const AmxTileRegister &other) const
    {
        return !(*this == other);
    }
};

inline std::ostream &
operator<<(std::ostream &os, const AmxTileRegister &tile)
{
    os << "[";
    size_t count = 0;
    for (const auto &row : tile.data) {
        for (uint8_t value : row) {
            if (count && count % 4 == 0) {
                os << "_";
            }
            char byte[3];
            std::snprintf(byte, sizeof(byte), "%02x", value);
            os << byte;
            ++count;
        }
    }
    return os << "]";
}

struct AmxTileState
{
    bool seEnabled = false;
    bool configured = false;
    AmxTileConfig config = {};

    void reset();
    void copyArchStateFrom(const AmxTileState &other);
    bool loadConfig(const AmxRawTileConfig &raw, std::string &reason);
    void serialize(CheckpointOut &cp) const;
    void unserialize(CheckpointIn &cp);
};

AmxTileConfig decodeAmxTileConfig(const AmxRawTileConfig &raw);
bool validateAmxTileConfig(const AmxTileConfig &config, std::string &reason);
RegVal amxSeXcr0(RegVal xcr0, bool enable_amx);
bool amxControlsEnabled(RegVal cr4, RegVal xcr0);
bool amxAddressValid(Addr address, unsigned size);
Addr amxAddressOffset(const ExtMachInst &machInst, Addr next_rip, RegVal base,
                      RegVal index, unsigned scale);

AmxTileState &getAmxState(ThreadContext *tc);
Fault amxRequireEnabled(ThreadContext *tc);
bool amxEncodingValid(const ExtMachInst &machInst, bool uses_vvvv,
                      bool tile_reg, bool tile_rm);
Fault amxCheckEncoding(const ExtMachInst &machInst, bool uses_vvvv,
                       bool tile_reg, bool tile_rm);
Fault amxApplyTileConfig(ThreadContext *tc, const uint8_t *buf);
void amxStoreTileConfig(ThreadContext *tc, uint8_t *buf);
void amxTileRelease(ThreadContext *tc);
void amxZeroAllTiles(ExecContext *xc, const StaticInst *si);
void amxTileZeroState(AmxTileState &state, AmxTileRegister &tile,
                      unsigned tmm_idx);
Fault amxTileZero(ExecContext *xc, const StaticInst *si,
                  const ExtMachInst &machInst);
Fault amxComputeEA(ExecContext *xc, const StaticInst *si,
                   const ExtMachInst &machInst, unsigned first_addr_operand,
                   Addr &ea);
struct AmxTileSib
{
    Addr membegin = 0;
    Addr stride = 0;
    bool usesSib = false;
    Addr segmentBase = 0;
    bool addr32 = false;
    bool stack = false;

    Addr
    rowAddress(unsigned row) const
    {
        const Addr offset = membegin + row * stride;
        return segmentBase + (addr32 ? static_cast<uint32_t>(offset) : offset);
    }
};

enum class AmxTileMemStatus
{
    Ok,
    MemFault, // mid-instruction memory fault; start_row already updated
    UdNotConfigured,
    UdInvalidTile,
    UdNotSib,
    UdRegisterOperand,
    UdColsbAlignment,
};

AmxTileMemStatus amxCheckTileMemOperands(const AmxTileState &state,
                                         unsigned tmm_idx,
                                         const ExtMachInst &machInst);
AmxTileMemStatus amxTileLoadState(
    AmxTileState &state, AmxTileRegister &tile, unsigned tmm_idx,
    const AmxTileSib &sib,
    const std::function<AmxTileMemStatus(unsigned row, Addr ea, uint8_t *buf,
                                         size_t nbytes)> &read_row);
AmxTileMemStatus amxTileStoreState(
    AmxTileState &state, const AmxTileRegister &tile, unsigned tmm_idx,
    const AmxTileSib &sib,
    const std::function<AmxTileMemStatus(
        unsigned row, Addr ea, const uint8_t *buf, size_t nbytes)> &write_row);

enum class AmxTdpbKind
{
    Bf16,
    Ssd, // tsrc1 signed, tsrc2 signed
    Sud, // tsrc1 signed, tsrc2 unsigned
    Usd, // tsrc1 unsigned, tsrc2 signed
    Uud, // tsrc1 unsigned, tsrc2 unsigned
};

enum class AmxTdpbStatus
{
    Ok,
    UdNotConfigured,
    UdInvalidTile,
    UdNotRegister,
    UdShape,
};

AmxTdpbStatus amxCheckTdpbOperands(const AmxTileState &state, unsigned dest,
                                   unsigned src1, unsigned src2,
                                   const ExtMachInst &machInst);
AmxTdpbStatus amxTdpbState(AmxTileState &state, AmxTileRegister &dest_tile,
                           const AmxTileRegister &src1_tile,
                           const AmxTileRegister &src2_tile, unsigned dest,
                           unsigned src1, unsigned src2, AmxTdpbKind kind);
AmxTdpbStatus amxTdpbf16psState(AmxTileState &state,
                                AmxTileRegister &dest_tile,
                                const AmxTileRegister &src1_tile,
                                const AmxTileRegister &src2_tile,
                                unsigned dest, unsigned src1, unsigned src2);

Fault amxTileLoad(ExecContext *xc, const StaticInst *si,
                  const ExtMachInst &machInst);
Fault amxTileLoadT1(ExecContext *xc, const StaticInst *si,
                    const ExtMachInst &machInst);
Fault amxTileStore(ExecContext *xc, const StaticInst *si,
                   const ExtMachInst &machInst);
Fault amxInitiateTileLoad(ExecContext *xc, const StaticInst *si,
                          const ExtMachInst &machInst);
Fault amxInitiateTileStore(ExecContext *xc, const StaticInst *si,
                           const ExtMachInst &machInst);
Fault amxCompleteTileLoad(Packet *pkt, ExecContext *xc, const StaticInst *si);
Fault amxCompleteTileStore(ExecContext *xc);
Fault amxFaultTileLoad(Packet *pkt, unsigned fault_fragment,
                       const Fault &fault, ExecContext *xc,
                       const StaticInst *si, const ExtMachInst &machInst);
Fault amxFaultTileStore(unsigned fault_fragment, const Fault &fault,
                        ExecContext *xc, const ExtMachInst &machInst);
Fault amxTileMemStatusToFault(AmxTileMemStatus status);
Fault amxTdpb(ExecContext *xc, const StaticInst *si,
              const ExtMachInst &machInst, AmxTdpbKind kind);
Fault amxTdpbStatusToFault(AmxTdpbStatus status);

} // namespace X86ISA
} // namespace gem5

#endif // __ARCH_X86_REGS_TILE_HH__
