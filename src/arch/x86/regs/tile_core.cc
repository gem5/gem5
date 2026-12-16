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

#include <softfloat.h>

#include <algorithm>
#include <cstdint>
#include <cstring>

#include "arch/x86/regs/tile.hh"
#include "base/logging.hh"
#include "base/trace.hh"
#include "debug/AMX.hh"
#include "sim/serialize.hh"

namespace gem5
{
namespace X86ISA
{
namespace
{

bool
allZero(const uint8_t *bytes, size_t size)
{
    return std::all_of(bytes, bytes + size,
                       [](uint8_t byte) { return byte == 0; });
}

} // anonymous namespace

void
AmxTileState::reset()
{
    const bool keep_enable = seEnabled;
    *this = AmxTileState{};
    seEnabled = keep_enable;
}

void
AmxTileState::copyArchStateFrom(const AmxTileState &other)
{
    const bool keep_enable = seEnabled;
    *this = other;
    seEnabled = keep_enable;
}

void
AmxTileState::serialize(CheckpointOut &cp) const
{
    if (!seEnabled && !configured) {
        return;
    }

    bool amx_configured = configured;
    SERIALIZE_SCALAR(amx_configured);
    arrayParamOut(cp, "amxConfig", reinterpret_cast<const uint8_t *>(&config),
                  AmxTileConfigBytes);
}

void
AmxTileState::unserialize(CheckpointIn &cp)
{
    bool amx_configured = false;
    if (UNSERIALIZE_OPT_SCALAR(amx_configured)) {
        configured = amx_configured;
        arrayParamIn(cp, "amxConfig", reinterpret_cast<uint8_t *>(&config),
                     AmxTileConfigBytes);
    } else {
        reset();
    }
}

RegVal
amxSeXcr0(RegVal xcr0, bool enable_amx)
{
    if (!enable_amx) {
        return xcr0;
    }
    return xcr0 | AmxLegacyXcr0Mask | AmxTileXcr0Mask;
}

bool
amxControlsEnabled(RegVal cr4, RegVal xcr0)
{
    constexpr RegVal osxsave = 1ULL << 18;
    return (cr4 & osxsave) && (xcr0 & AmxTileXcr0Mask) == AmxTileXcr0Mask;
}

bool
amxAddressValid(Addr address, unsigned size)
{
    constexpr Addr low_max = (1ULL << 47) - 1;
    constexpr Addr high_min = ~low_max;
    const Addr last_offset = size - 1;
    return address <= low_max - last_offset || address >= high_min;
}

bool
amxEncodingValid(const ExtMachInst &machInst, bool uses_vvvv, bool tile_reg,
                 bool tile_rm)
{
    return machInst.mode.submode == SixtyFourBitMode && !machInst.rex.w &&
           (!tile_reg || !machInst.rex.r) && (!tile_rm || !machInst.rex.b) &&
           !machInst.vex.l && !machInst.vex.invalidLegacyPrefix &&
           !machInst.legacy.lock &&
           (uses_vvvv ? machInst.vex.v < AmxNumTiles : machInst.vex.v == 0);
}

AmxTileConfig
decodeAmxTileConfig(const AmxRawTileConfig &raw)
{
    AmxTileConfig config = {};
    config.paletteId = raw[0];
    config.startRow = raw[1];
    std::copy_n(raw.begin() + 2, sizeof(config.reserved0), config.reserved0);

    for (int tile = 0; tile < AmxNumTiles; ++tile) {
        const size_t offset = 16 + tile * 2;
        config.columnBytes[tile] =
            static_cast<uint16_t>(raw[offset]) |
            (static_cast<uint16_t>(raw[offset + 1]) << 8);
    }

    std::copy_n(raw.begin() + 32, sizeof(config.reserved1), config.reserved1);
    std::copy_n(raw.begin() + 48, AmxNumTiles, config.rows);
    std::copy_n(raw.begin() + 56, sizeof(config.reserved2), config.reserved2);
    return config;
}

bool
validateAmxTileConfig(const AmxTileConfig &config, std::string &reason)
{
    const auto reject = [&reason](const std::string &message) {
        reason = message;
        return false;
    };

    if (config.paletteId == 0) {
        return true;
    }
    if (config.paletteId != 1) {
        return reject("unsupported palette " +
                      std::to_string(config.paletteId));
    }
    if (!allZero(config.reserved0, sizeof(config.reserved0))) {
        return reject("reserved bytes 2-15 must be zero");
    }
    if (!allZero(config.reserved1, sizeof(config.reserved1))) {
        return reject("reserved bytes 32-47 must be zero");
    }
    if (!allZero(config.reserved2, sizeof(config.reserved2))) {
        return reject("reserved bytes 56-63 must be zero");
    }

    for (int tile = 0; tile < AmxNumTiles; ++tile) {
        const uint16_t rows = config.rows[tile];
        const uint16_t columns = config.columnBytes[tile];

        if (rows > AmxMaxRows) {
            return reject("tile " + std::to_string(tile) +
                          " has more than 16 rows");
        }
        if (columns > AmxMaxColumnBytes) {
            return reject("tile " + std::to_string(tile) +
                          " has more than 64 column bytes");
        }
        if ((rows == 0) != (columns == 0)) {
            return reject("tile " + std::to_string(tile) +
                          " has mismatched row and column dimensions");
        }
    }
    return true;
}

bool
AmxTileState::loadConfig(const AmxRawTileConfig &raw, std::string &reason)
{
    const auto decoded = decodeAmxTileConfig(raw);
    if (!validateAmxTileConfig(decoded, reason)) {
        return false;
    }
    config = decoded.paletteId == 0 ? AmxTileConfig{} : decoded;
    configured = decoded.paletteId != 0;
    return true;
}

Addr
amxAddressOffset(const ExtMachInst &machInst, Addr next_rip, RegVal base,
                 RegVal index, unsigned scale)
{
    const bool rip_relative = machInst.modRM.mod == 0 &&
                              machInst.modRM.rm == 5 &&
                              machInst.mode.submode == SixtyFourBitMode;
    Addr offset = (rip_relative ? next_rip : 0) + base + index * scale +
                  machInst.displacement;
    if (machInst.addrSize == 4) {
        offset &= 0xffffffffULL;
    }
    return offset;
}

void
amxTileZeroState(AmxTileState &state, AmxTileRegister &tile, unsigned tmm_idx)
{
    panic_if(tmm_idx >= AmxNumTiles, "TILEZERO: bad tmm %u", tmm_idx);
    tile.zero();
    state.config.startRow = 0;
    DPRINTF(AMX, "TILEZERO tmm%u\n", tmm_idx);
}

namespace
{

void
zeroTileRowPadding(AmxTileRegister &tile, unsigned row, uint16_t colsb)
{
    if (colsb < AmxMaxColumnBytes) {
        std::memset(tile.data[row] + colsb, 0, AmxMaxColumnBytes - colsb);
    }
}

void
zeroTileUpperRows(AmxTileRegister &tile, unsigned start_row)
{
    for (unsigned row = start_row; row < AmxMaxRows; ++row) {
        std::memset(tile.data[row], 0, AmxMaxColumnBytes);
    }
}

} // anonymous namespace

AmxTileMemStatus
amxCheckTileMemOperands(const AmxTileState &state, unsigned tmm_idx,
                        const ExtMachInst &machInst)
{
    if (!state.configured) {
        return AmxTileMemStatus::UdNotConfigured;
    }
    if (machInst.modRM.mod == 3) {
        return AmxTileMemStatus::UdRegisterOperand;
    }
    if (machInst.addrSize == 2 || machInst.modRM.rm != 4) {
        return AmxTileMemStatus::UdNotSib;
    }
    if (tmm_idx >= AmxNumTiles) {
        return AmxTileMemStatus::UdInvalidTile;
    }

    const uint16_t rows = state.config.rows[tmm_idx];
    const uint16_t colsb = state.config.columnBytes[tmm_idx];
    if (state.config.startRow >= rows || colsb == 0) {
        return AmxTileMemStatus::UdInvalidTile;
    }
    if ((colsb % 4) != 0) {
        return AmxTileMemStatus::UdColsbAlignment;
    }
    return AmxTileMemStatus::Ok;
}

AmxTileMemStatus
amxTileLoadState(
    AmxTileState &state, AmxTileRegister &tile, unsigned tmm_idx,
    const AmxTileSib &sib,
    const std::function<AmxTileMemStatus(unsigned row, Addr ea, uint8_t *buf,
                                         size_t nbytes)> &read_row)
{
    if (!sib.usesSib) {
        return AmxTileMemStatus::UdNotSib;
    }

    const uint16_t rows = state.config.rows[tmm_idx];
    const uint16_t colsb = state.config.columnBytes[tmm_idx];
    unsigned start = state.config.startRow;

    // SDM: zero_upper_rows(tdest, start) before the row loop.
    zeroTileUpperRows(tile, start);

    // Temp row buffer so a faulting read does not clobber tmm destination.
    uint8_t row_buf[AmxMaxColumnBytes];

    while (start < rows) {
        const Addr ea = sib.rowAddress(start);
        AmxTileMemStatus st = read_row(start, ea, row_buf, colsb);
        if (st == AmxTileMemStatus::MemFault) {
            // SDM: on mid-instruction memory fault, tilecfg.start_row := start
            // (the faulting row; instruction is restartable from here).
            state.config.startRow = static_cast<uint8_t>(start);
            DPRINTF(AMX, "TILELOADD fault tmm%u start_row=%u\n", tmm_idx,
                    start);
            return AmxTileMemStatus::MemFault;
        }
        if (st != AmxTileMemStatus::Ok) {
            return st;
        }

        std::memcpy(tile.data[start], row_buf, colsb);
        zeroTileRowPadding(tile, start, colsb);
        start = start + 1;
    }

    state.config.startRow = 0;
    DPRINTF(AMX, "TILELOADD tmm%u rows=%u colsb=%u\n", tmm_idx, rows, colsb);
    return AmxTileMemStatus::Ok;
}

AmxTileMemStatus
amxTileStoreState(
    AmxTileState &state, const AmxTileRegister &tile, unsigned tmm_idx,
    const AmxTileSib &sib,
    const std::function<AmxTileMemStatus(
        unsigned row, Addr ea, const uint8_t *buf, size_t nbytes)> &write_row)
{
    if (!sib.usesSib) {
        return AmxTileMemStatus::UdNotSib;
    }

    const uint16_t rows = state.config.rows[tmm_idx];
    const uint16_t colsb = state.config.columnBytes[tmm_idx];
    unsigned start = state.config.startRow;
    while (start < rows) {
        const Addr ea = sib.rowAddress(start);
        AmxTileMemStatus st = write_row(start, ea, tile.data[start], colsb);
        if (st == AmxTileMemStatus::MemFault) {
            state.config.startRow = static_cast<uint8_t>(start);
            DPRINTF(AMX, "TILESTORED fault tmm%u start_row=%u\n", tmm_idx,
                    start);
            return AmxTileMemStatus::MemFault;
        }
        if (st != AmxTileMemStatus::Ok) {
            return st;
        }
        start = start + 1;
    }

    state.config.startRow = 0;
    DPRINTF(AMX, "TILESTORED tmm%u rows=%u colsb=%u\n", tmm_idx, rows, colsb);
    return AmxTileMemStatus::Ok;
}

namespace
{

bool
tileConfiguredNonEmpty(const AmxTileState &state, unsigned tmm_idx)
{
    if (tmm_idx >= AmxNumTiles) {
        return false;
    }
    return state.config.rows[tmm_idx] != 0 &&
           state.config.columnBytes[tmm_idx] != 0;
}

int32_t
extendSrcByte(uint8_t byte, bool is_signed)
{
    if (is_signed) {
        return static_cast<int32_t>(static_cast<int8_t>(byte));
    }
    return static_cast<int32_t>(byte);
}

void
dpbdAccumulate(uint32_t &c_dword, const uint8_t *a_dword,
               const uint8_t *b_dword, bool a_signed, bool b_signed)
{
    // Byte products fit in int32; accumulate with uint32 wrap (mod 2^32).
    uint32_t acc = c_dword;
    for (unsigned i = 0; i < 4; ++i) {
        const int32_t a = extendSrcByte(a_dword[i], a_signed);
        const int32_t b = extendSrcByte(b_dword[i], b_signed);
        const int32_t prod = a * b;
        acc = static_cast<uint32_t>(static_cast<uint32_t>(prod) + acc);
    }
    c_dword = acc;
}

} // anonymous namespace

AmxTdpbStatus
amxCheckTdpbOperands(const AmxTileState &state, unsigned dest, unsigned src1,
                     unsigned src2, const ExtMachInst &machInst)
{
    if (!state.configured) {
        return AmxTdpbStatus::UdNotConfigured;
    }
    if (machInst.modRM.mod != 3) {
        return AmxTdpbStatus::UdNotRegister;
    }
    if (dest == src1 || dest == src2 || src1 == src2 ||
        !tileConfiguredNonEmpty(state, dest) ||
        !tileConfiguredNonEmpty(state, src1) ||
        !tileConfiguredNonEmpty(state, src2)) {
        return AmxTdpbStatus::UdInvalidTile;
    }

    const uint16_t dest_rows = state.config.rows[dest];
    const uint16_t dest_colsb = state.config.columnBytes[dest];
    const uint16_t src1_rows = state.config.rows[src1];
    const uint16_t src1_colsb = state.config.columnBytes[src1];
    const uint16_t src2_rows = state.config.rows[src2];
    const uint16_t src2_colsb = state.config.columnBytes[src2];

    if ((dest_colsb % 4) != 0 || (src1_colsb % 4) != 0 ||
        (src2_colsb % 4) != 0) {
        return AmxTdpbStatus::UdShape;
    }
    if (dest_rows != src1_rows) {
        return AmxTdpbStatus::UdShape;
    }
    if (dest_colsb != src2_colsb) {
        return AmxTdpbStatus::UdShape;
    }
    if (src1_colsb != static_cast<uint16_t>(src2_rows * 4)) {
        return AmxTdpbStatus::UdShape;
    }
    return AmxTdpbStatus::Ok;
}

AmxTdpbStatus
amxTdpbState(AmxTileState &state, AmxTileRegister &dest_tile,
             const AmxTileRegister &src1_tile,
             const AmxTileRegister &src2_tile, unsigned dest, unsigned src1,
             unsigned src2, AmxTdpbKind kind)
{
    if (kind == AmxTdpbKind::Bf16) {
        return amxTdpbf16psState(state, dest_tile, src1_tile, src2_tile, dest,
                                 src1, src2);
    }
    const bool a_signed =
        (kind == AmxTdpbKind::Ssd || kind == AmxTdpbKind::Sud);
    const bool b_signed =
        (kind == AmxTdpbKind::Ssd || kind == AmxTdpbKind::Usd);

    const uint16_t dest_rows = state.config.rows[dest];
    const uint16_t dest_colsb = state.config.columnBytes[dest];
    const uint16_t src1_colsb = state.config.columnBytes[src1];
    const unsigned k_groups = src1_colsb / 4;
    const unsigned n_dwords = dest_colsb / 4;

    for (unsigned m = 0; m < dest_rows; ++m) {
        uint8_t tmp[AmxMaxColumnBytes] = {};
        std::memcpy(tmp, dest_tile.data[m], dest_colsb);

        for (unsigned k = 0; k < k_groups; ++k) {
            for (unsigned n = 0; n < n_dwords; ++n) {
                uint32_t c;
                std::memcpy(&c, tmp + n * 4, sizeof(c));
                dpbdAccumulate(c, src1_tile.data[m] + k * 4,
                               src2_tile.data[k] + n * 4, a_signed, b_signed);
                std::memcpy(tmp + n * 4, &c, sizeof(c));
            }
        }

        std::memcpy(dest_tile.data[m], tmp, dest_colsb);
        zeroTileRowPadding(dest_tile, m, dest_colsb);
    }

    zeroTileUpperRows(dest_tile, dest_rows);
    state.config.startRow = 0;
    DPRINTF(AMX,
            "TDPB kind=%d dest=tmm%u src1=tmm%u src2=tmm%u "
            "rows=%u colsb=%u K=%u\n",
            static_cast<int>(kind), dest, src1, src2, dest_rows, dest_colsb,
            src1_colsb);
    return AmxTdpbStatus::Ok;
}

namespace
{

uint32_t
fp32Daz(uint32_t value)
{
    const uint32_t exponent = (value >> 23) & 0xff;
    const uint32_t fraction = value & 0x7fffff;
    return exponent == 0 && fraction != 0 ? value & 0x80000000 : value;
}

uint32_t
fp32Ftz(uint32_t value)
{
    return fp32Daz(value);
}

bool
fp32IsNaN(uint32_t value)
{
    return (value & 0x7f800000) == 0x7f800000 && (value & 0x007fffff) != 0;
}

bool
fp32IsInf(uint32_t value)
{
    return (value & 0x7fffffff) == 0x7f800000;
}

bool
fp32IsZero(uint32_t value)
{
    return (value & 0x7fffffff) == 0;
}

uint32_t
fp32QuietNaN(uint32_t value)
{
    return value | 0x00400000;
}

uint16_t
loadBf16(const uint8_t *row, unsigned index)
{
    uint16_t value;
    std::memcpy(&value, row + index * sizeof(value), sizeof(value));
    return value;
}

uint32_t
amxFp32Fma(uint32_t lhs, uint32_t rhs, uint32_t addend)
{
    lhs = fp32Daz(lhs);
    rhs = fp32Daz(rhs);
    addend = fp32Daz(addend);
    if (fp32IsNaN(lhs)) {
        return fp32QuietNaN(lhs);
    }
    if (fp32IsNaN(rhs)) {
        return fp32QuietNaN(rhs);
    }
    if (fp32IsNaN(addend)) {
        return fp32QuietNaN(addend);
    }
    if ((fp32IsInf(lhs) && fp32IsZero(rhs)) ||
        (fp32IsZero(lhs) && fp32IsInf(rhs))) {
        return 0xffc00000;
    }
    return fp32Ftz(
        f32_mulAdd(float32_t{lhs}, float32_t{rhs}, float32_t{addend}).v);
}

uint32_t
amxFp32Add(uint32_t lhs, uint32_t rhs)
{
    lhs = fp32Daz(lhs);
    rhs = fp32Daz(rhs);
    if (fp32IsNaN(lhs)) {
        return fp32QuietNaN(lhs);
    }
    if (fp32IsNaN(rhs)) {
        return fp32QuietNaN(rhs);
    }
    if (fp32IsInf(lhs) && fp32IsInf(rhs) && ((lhs ^ rhs) >> 31)) {
        return 0xffc00000;
    }
    return fp32Ftz(f32_add(float32_t{lhs}, float32_t{rhs}).v);
}

} // anonymous namespace

AmxTdpbStatus
amxTdpbf16psState(AmxTileState &state, AmxTileRegister &dest_tile,
                  const AmxTileRegister &src1_tile,
                  const AmxTileRegister &src2_tile, unsigned dest,
                  unsigned src1, unsigned src2)
{
    const uint_fast8_t saved_rounding = softfloat_roundingMode;
    const uint_fast8_t saved_exceptions = softfloat_exceptionFlags;
    softfloat_roundingMode = softfloat_round_near_even;
    softfloat_exceptionFlags = 0;

    const uint16_t dest_rows = state.config.rows[dest];
    const uint16_t dest_colsb = state.config.columnBytes[dest];
    const unsigned k_groups = state.config.columnBytes[src1] / 4;
    const unsigned n_dwords = dest_colsb / 4;

    for (unsigned m = 0; m < dest_rows; ++m) {
        uint32_t products[AmxMaxColumnBytes / 2] = {};
        for (unsigned k = 0; k < k_groups; ++k) {
            for (unsigned n = 0; n < n_dwords; ++n) {
                const uint32_t a0 =
                    static_cast<uint32_t>(loadBf16(src1_tile.data[m], 2 * k))
                    << 16;
                const uint32_t a1 = static_cast<uint32_t>(
                                        loadBf16(src1_tile.data[m], 2 * k + 1))
                                    << 16;
                const uint32_t b0 =
                    static_cast<uint32_t>(loadBf16(src2_tile.data[k], 2 * n))
                    << 16;
                const uint32_t b1 = static_cast<uint32_t>(
                                        loadBf16(src2_tile.data[k], 2 * n + 1))
                                    << 16;
                products[2 * n] = amxFp32Fma(a0, b0, products[2 * n]);
                products[2 * n + 1] = amxFp32Fma(a1, b1, products[2 * n + 1]);
            }
        }
        for (unsigned n = 0; n < n_dwords; ++n) {
            uint32_t result;
            std::memcpy(&result, dest_tile.data[m] + n * 4, sizeof(result));
            const uint32_t pair =
                amxFp32Add(products[2 * n], products[2 * n + 1]);
            result = amxFp32Add(result, pair);
            std::memcpy(dest_tile.data[m] + n * 4, &result, sizeof(result));
        }
        zeroTileRowPadding(dest_tile, m, dest_colsb);
    }

    zeroTileUpperRows(dest_tile, dest_rows);
    state.config.startRow = 0;
    softfloat_roundingMode = saved_rounding;
    softfloat_exceptionFlags = saved_exceptions;
    DPRINTF(AMX,
            "TDPBF16PS dest=tmm%u src1=tmm%u src2=tmm%u "
            "rows=%u colsb=%u K=%u\n",
            dest, src1, src2, dest_rows, dest_colsb, k_groups);
    return AmxTdpbStatus::Ok;
}

} // namespace X86ISA
} // namespace gem5
