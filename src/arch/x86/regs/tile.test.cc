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

#include <gtest/gtest.h>

#include <cstring>
#include <fstream>
#include <string>

#include "arch/x86/regs/tile.hh"
#include "base/gtest/serialization_fixture.hh"
#include "sim/serialize.hh"

using namespace gem5;
using namespace gem5::X86ISA;

namespace
{

struct TestAmxTileState : public AmxTileState
{
    std::array<AmxTileRegister, AmxNumTiles> tmm = {};
};

void
amxTileZeroState(TestAmxTileState &state, unsigned tmm_idx)
{
    amxTileZeroState(static_cast<AmxTileState &>(state), state.tmm[tmm_idx],
                     tmm_idx);
}

AmxTileMemStatus
amxTileLoadState(
    TestAmxTileState &state, unsigned tmm_idx, const AmxTileSib &sib,
    const std::function<AmxTileMemStatus(unsigned, Addr, uint8_t *, size_t)>
        &read_row)
{
    return amxTileLoadState(static_cast<AmxTileState &>(state),
                            state.tmm[tmm_idx], tmm_idx, sib, read_row);
}

AmxTileMemStatus
amxTileStoreState(TestAmxTileState &state, unsigned tmm_idx,
                  const AmxTileSib &sib,
                  const std::function<AmxTileMemStatus(
                      unsigned, Addr, const uint8_t *, size_t)> &write_row)
{
    return amxTileStoreState(static_cast<AmxTileState &>(state),
                             state.tmm[tmm_idx], tmm_idx, sib, write_row);
}

AmxTdpbStatus
amxTdpbState(TestAmxTileState &state, unsigned dest, unsigned src1,
             unsigned src2, AmxTdpbKind kind)
{
    const AmxTileRegister src1_copy = state.tmm[src1];
    const AmxTileRegister src2_copy = state.tmm[src2];
    return amxTdpbState(static_cast<AmxTileState &>(state), state.tmm[dest],
                        src1_copy, src2_copy, dest, src1, src2, kind);
}

AmxTdpbStatus
amxTdpbf16psState(TestAmxTileState &state, unsigned dest, unsigned src1,
                  unsigned src2)
{
    const AmxTileRegister src1_copy = state.tmm[src1];
    const AmxTileRegister src2_copy = state.tmm[src2];
    return amxTdpbf16psState(static_cast<AmxTileState &>(state),
                             state.tmm[dest], src1_copy, src2_copy, dest, src1,
                             src2);
}

AmxRawTileConfig
makePalette1Raw()
{
    AmxRawTileConfig raw{};
    raw[0] = 1;
    raw[16] = 64;
    raw[48] = 8;
    return raw;
}

void
fillTilePattern(AmxTileRegister &tile, uint8_t value)
{
    std::memset(tile.data, value, sizeof(tile.data));
}

bool
tileAllZero(const AmxTileRegister &tile)
{
    for (const auto &row : tile.data) {
        for (const auto byte : row) {
            if (byte != 0) {
                return false;
            }
        }
    }
    return true;
}

bool
tileAllEqual(const AmxTileRegister &tile, uint8_t value)
{
    for (const auto &row : tile.data) {
        for (const auto byte : row) {
            if (byte != value) {
                return false;
            }
        }
    }
    return true;
}

} // anonymous namespace

TEST(AmxTile, TileZeroClearsTargetOnly)
{
    TestAmxTileState state{};
    state.configured = true;
    state.config.paletteId = 1;
    state.config.startRow = 3;

    for (unsigned tile = 0; tile < AmxNumTiles; ++tile) {
        fillTilePattern(state.tmm[tile], static_cast<uint8_t>(0x10 + tile));
    }

    amxTileZeroState(state, 2);

    EXPECT_TRUE(tileAllZero(state.tmm[2]));
    EXPECT_EQ(state.config.startRow, 0);
    for (unsigned tile = 0; tile < AmxNumTiles; ++tile) {
        if (tile == 2) {
            continue;
        }
        EXPECT_TRUE(
            tileAllEqual(state.tmm[tile], static_cast<uint8_t>(0x10 + tile)))
            << "tile " << tile << " changed unexpectedly";
    }
}

TEST(AmxTile, ResetPreservesEnable)
{
    AmxTileState state{};
    state.seEnabled = true;
    state.configured = true;
    state.config.paletteId = 1;

    state.reset();

    EXPECT_TRUE(state.seEnabled);
    EXPECT_FALSE(state.configured);
    EXPECT_EQ(state.config.paletteId, 0);
}

TEST(AmxTile, SeXcr0EnablesOnlyRequiredLegacyAndTileState)
{
    constexpr RegVal unrelated = (1ULL << 9) | (1ULL << 42);
    const RegVal without_avx = amxSeXcr0(unrelated, true);
    EXPECT_EQ(without_avx & AmxLegacyXcr0Mask, AmxLegacyXcr0Mask);
    EXPECT_EQ(without_avx & AmxTileXcr0Mask, AmxTileXcr0Mask);
    EXPECT_EQ(without_avx & (1ULL << 2), 0);
    EXPECT_EQ(without_avx & unrelated, unrelated);
    EXPECT_EQ(amxSeXcr0(unrelated, false), unrelated);
}

TEST(AmxTile, ControlsRequireOsxsaveAndBothTileComponents)
{
    constexpr RegVal osxsave = 1ULL << 18;
    EXPECT_TRUE(amxControlsEnabled(osxsave, AmxTileXcr0Mask));
    EXPECT_FALSE(amxControlsEnabled(0, AmxTileXcr0Mask));
    EXPECT_FALSE(amxControlsEnabled(osxsave, 1ULL << 17));
    EXPECT_FALSE(amxControlsEnabled(osxsave, 1ULL << 18));
}

TEST(AmxTile, ConfigAccessChecksTheEntireCanonicalRange)
{
    constexpr Addr low_max = (1ULL << 47) - 1;
    constexpr Addr high_min = ~low_max;
    EXPECT_TRUE(amxAddressValid(0, AmxTileConfigBytes));
    EXPECT_TRUE(amxAddressValid(low_max - 63, AmxTileConfigBytes));
    EXPECT_FALSE(amxAddressValid(low_max - 62, AmxTileConfigBytes));
    EXPECT_FALSE(amxAddressValid(low_max, AmxTileConfigBytes));
    EXPECT_FALSE(amxAddressValid(low_max + 1, AmxTileConfigBytes));
    EXPECT_FALSE(amxAddressValid(high_min - 1, AmxTileConfigBytes));
    EXPECT_TRUE(amxAddressValid(high_min, AmxTileConfigBytes));
    EXPECT_TRUE(amxAddressValid(~Addr(0), AmxTileConfigBytes));
}

TEST(AmxTile, RipRelativeAddressSizeOverride)
{
    ExtMachInst inst{};
    inst.mode.submode = SixtyFourBitMode;
    inst.modRM.mod = 0;
    inst.modRM.rm = 5;
    inst.displacement = 0x100;
    inst.addrSize = 8;
    EXPECT_EQ(amxAddressOffset(inst, 0x401009, 0, 0, 0), 0x401109);
    inst.addrSize = 4;
    EXPECT_EQ(amxAddressOffset(inst, 0xfffffff0, 0, 0, 0), 0xf0);
    EXPECT_EQ(amxAddressOffset(inst, 0x100401009ULL, 0, 0, 0), 0x401109);
    inst.displacement = static_cast<Addr>(-0x100);
    EXPECT_EQ(amxAddressOffset(inst, 0x80, 0, 0, 0), 0xffffff80ULL);
}

TEST(AmxTile, ValidatePalette1Accepts)
{
    const AmxTileConfig config = decodeAmxTileConfig(makePalette1Raw());
    std::string reason;
    EXPECT_TRUE(validateAmxTileConfig(config, reason)) << reason;
}

TEST(AmxTile, RejectsIllegalPalette)
{
    auto raw = makePalette1Raw();
    raw[0] = 2;
    const AmxTileConfig config = decodeAmxTileConfig(raw);
    std::string reason;
    EXPECT_FALSE(validateAmxTileConfig(config, reason));
    EXPECT_NE(reason.find("palette"), std::string::npos);
}

TEST(AmxTile, PaletteZeroIgnoresPayload)
{
    AmxTileState state{};
    AmxRawTileConfig raw{};
    raw.fill(0xff);
    raw[0] = 0;
    std::string reason;
    ASSERT_TRUE(state.loadConfig(raw, reason)) << reason;
    EXPECT_FALSE(state.configured);
    const AmxTileConfig zero{};
    EXPECT_EQ(std::memcmp(&state.config, &zero, sizeof(zero)), 0);
}

TEST(AmxTile, PaletteOnePreservesStartRow)
{
    AmxTileState state{};
    auto raw = makePalette1Raw();
    raw[1] = 3;
    std::string reason;
    ASSERT_TRUE(state.loadConfig(raw, reason)) << reason;
    EXPECT_TRUE(state.configured);
    EXPECT_EQ(state.config.startRow, 3);
}

TEST(AmxTile, InvalidConfigPreservesState)
{
    AmxTileState state{};
    auto raw = makePalette1Raw();
    raw[1] = 3;
    std::string reason;
    ASSERT_TRUE(state.loadConfig(raw, reason));
    const auto before = state.config;
    raw[2] = 1;
    EXPECT_FALSE(state.loadConfig(raw, reason));
    EXPECT_TRUE(state.configured);
    EXPECT_EQ(std::memcmp(&state.config, &before, sizeof(before)), 0);
}

TEST(AmxTile, RejectsReservedNonZero)
{
    auto raw = makePalette1Raw();
    raw[2] = 1;
    auto config = decodeAmxTileConfig(raw);
    std::string reason;
    EXPECT_FALSE(validateAmxTileConfig(config, reason));
    EXPECT_NE(reason.find("reserved"), std::string::npos);

    raw = makePalette1Raw();
    raw[32] = 1;
    config = decodeAmxTileConfig(raw);
    EXPECT_FALSE(validateAmxTileConfig(config, reason));

    raw = makePalette1Raw();
    raw[56] = 1;
    config = decodeAmxTileConfig(raw);
    EXPECT_FALSE(validateAmxTileConfig(config, reason));
}

TEST(AmxTile, RejectsRowsOrColumnsOutOfRange)
{
    auto raw = makePalette1Raw();
    raw[48] = 17;
    auto config = decodeAmxTileConfig(raw);
    std::string reason;
    EXPECT_FALSE(validateAmxTileConfig(config, reason));
    EXPECT_NE(reason.find("16 rows"), std::string::npos);

    raw = makePalette1Raw();
    raw[16] = 65;
    config = decodeAmxTileConfig(raw);
    EXPECT_FALSE(validateAmxTileConfig(config, reason));
    EXPECT_NE(reason.find("64 column"), std::string::npos);
}

TEST(AmxTile, RejectsMismatchedRowsAndColumns)
{
    auto raw = makePalette1Raw();
    raw[16] = 0;
    raw[17] = 0;
    const AmxTileConfig config = decodeAmxTileConfig(raw);
    std::string reason;
    EXPECT_FALSE(validateAmxTileConfig(config, reason));
    EXPECT_NE(reason.find("mismatched"), std::string::npos);
}

TEST(AmxTile, RejectsReservedEncodingFields)
{
    ExtMachInst inst{};
    inst.mode.submode = SixtyFourBitMode;
    EXPECT_TRUE(amxEncodingValid(inst, false, false, false));
    EXPECT_TRUE(amxEncodingValid(inst, false, true, false));
    inst.rex.w = 1;
    EXPECT_FALSE(amxEncodingValid(inst, false, false, false));
    inst.rex.w = 0;
    inst.vex.v = 1;
    EXPECT_FALSE(amxEncodingValid(inst, false, false, false));
    inst.vex.v = 0;
    inst.vex.l = 1;
    EXPECT_FALSE(amxEncodingValid(inst, false, false, false));
    inst.vex.l = 0;
    inst.mode.submode = CompatabilityMode;
    EXPECT_FALSE(amxEncodingValid(inst, false, false, false));
}

TEST(AmxTile, EncodingExtensionsFollowOperandRoles)
{
    ExtMachInst inst{};
    inst.mode.submode = SixtyFourBitMode;
    inst.rex.r = 1;
    EXPECT_TRUE(amxEncodingValid(inst, false, false, false));
    EXPECT_FALSE(amxEncodingValid(inst, false, true, false));
    inst.rex.r = 0;
    inst.rex.b = 1;
    inst.rex.x = 1;
    EXPECT_TRUE(amxEncodingValid(inst, false, false, false));
    EXPECT_TRUE(amxEncodingValid(inst, false, true, false));
}

TEST(AmxTile, RejectsLegacyPrefixes)
{
    ExtMachInst inst{};
    inst.mode.submode = SixtyFourBitMode;
    inst.vex.invalidLegacyPrefix = 1;
    EXPECT_FALSE(amxEncodingValid(inst, false, false, false));
    EXPECT_FALSE(amxEncodingValid(inst, false, true, false));
    inst.vex.invalidLegacyPrefix = 0;
    inst.legacy.lock = 1;
    EXPECT_FALSE(amxEncodingValid(inst, false, false, false));
}

class AmxCheckpointFixture : public SerializationFixture
{
};

TEST_F(AmxCheckpointFixture, AmxStateRoundTrip)
{
    AmxTileState before{};
    before.seEnabled = true;
    before.configured = true;
    before.config = decodeAmxTileConfig(makePalette1Raw());

    std::ofstream cpt_stream;
    Serializable::generateCheckpointOut(getDirName(), cpt_stream);
    {
        Serializable::ScopedCheckpointSection sec(cpt_stream, "AmxState");
        before.serialize(cpt_stream);
    }
    cpt_stream.close();

    AmxTileState after{};
    after.seEnabled = true;
    CheckpointIn cpt_in(getDirName());
    {
        Serializable::ScopedCheckpointSection sec(cpt_in, "AmxState");
        after.unserialize(cpt_in);
    }

    EXPECT_TRUE(after.seEnabled);
    EXPECT_EQ(after.configured, before.configured);
    EXPECT_EQ(after.config.paletteId, before.config.paletteId);
    EXPECT_EQ(after.config.startRow, before.config.startRow);
    EXPECT_EQ(after.config.columnBytes[0], before.config.columnBytes[0]);
    EXPECT_EQ(after.config.rows[0], before.config.rows[0]);
}

TEST_F(AmxCheckpointFixture, DisabledStateIsOmitted)
{
    AmxTileState state{};

    std::ofstream cpt_stream;
    Serializable::generateCheckpointOut(getDirName(), cpt_stream);
    {
        Serializable::ScopedCheckpointSection sec(cpt_stream, "AmxState");
        state.serialize(cpt_stream);
    }
    cpt_stream.close();

    CheckpointIn cpt_in(getDirName());
    bool configured = true;
    {
        Serializable::ScopedCheckpointSection sec(cpt_in, "AmxState");
        EXPECT_FALSE(optParamIn(cpt_in, "amx_configured", configured));
        EXPECT_FALSE(cpt_in.entryExists("AmxState", "amxConfig"));
        EXPECT_FALSE(cpt_in.entryExists("AmxState", "amxTmm"));
    }
}

TEST_F(AmxCheckpointFixture, EnabledUnconfiguredStateRoundTrip)
{
    AmxTileState before{};
    before.seEnabled = true;
    before.config.paletteId = 0x2b;

    std::ofstream cpt_stream;
    Serializable::generateCheckpointOut(getDirName(), cpt_stream);
    {
        Serializable::ScopedCheckpointSection sec(cpt_stream, "AmxState");
        before.serialize(cpt_stream);
    }
    cpt_stream.close();

    AmxTileState after{};
    after.seEnabled = true;
    CheckpointIn cpt_in(getDirName());
    {
        Serializable::ScopedCheckpointSection sec(cpt_in, "AmxState");
        after.unserialize(cpt_in);
    }

    EXPECT_TRUE(after.seEnabled);
    EXPECT_FALSE(after.configured);
    EXPECT_EQ(after.config.paletteId, 0x2b);
}

TEST_F(AmxCheckpointFixture, MissingLegacyStateResetsAndKeepsEnable)
{
    std::ofstream cpt_stream;
    Serializable::generateCheckpointOut(getDirName(), cpt_stream);
    {
        Serializable::ScopedCheckpointSection sec(cpt_stream, "AmxState");
    }
    cpt_stream.close();

    AmxTileState state{};
    state.seEnabled = true;
    state.configured = true;
    state.config.paletteId = 1;

    CheckpointIn cpt_in(getDirName());
    {
        Serializable::ScopedCheckpointSection sec(cpt_in, "AmxState");
        state.unserialize(cpt_in);
    }

    EXPECT_TRUE(state.seEnabled);
    EXPECT_FALSE(state.configured);
    EXPECT_EQ(state.config.paletteId, 0);
}

TEST_F(AmxCheckpointFixture, CompleteLegacyFalseConfiguredStateIsRead)
{
    AmxTileState before{};
    before.config.paletteId = 0x5a;

    std::ofstream cpt_stream;
    Serializable::generateCheckpointOut(getDirName(), cpt_stream);
    {
        Serializable::ScopedCheckpointSection sec(cpt_stream, "AmxState");
        bool amx_configured = false;
        paramOut(cpt_stream, "amx_configured", amx_configured);
        arrayParamOut(cpt_stream, "amxConfig",
                      reinterpret_cast<const uint8_t *>(&before.config),
                      AmxTileConfigBytes);
    }
    cpt_stream.close();

    AmxTileState after{};
    after.seEnabled = true;
    CheckpointIn cpt_in(getDirName());
    {
        Serializable::ScopedCheckpointSection sec(cpt_in, "AmxState");
        after.unserialize(cpt_in);
    }

    EXPECT_TRUE(after.seEnabled);
    EXPECT_FALSE(after.configured);
    EXPECT_EQ(after.config.paletteId, 0x5a);
}

TEST_F(AmxCheckpointFixture, ConfiguredStateSurvivesOnDisabledInstance)
{
    AmxTileState before{};
    before.configured = true;
    before.config = decodeAmxTileConfig(makePalette1Raw());

    std::ofstream cpt_stream;
    Serializable::generateCheckpointOut(getDirName(), cpt_stream);
    {
        Serializable::ScopedCheckpointSection sec(cpt_stream, "AmxState");
        before.serialize(cpt_stream);
    }
    cpt_stream.close();

    AmxTileState after{};
    CheckpointIn cpt_in(getDirName());
    {
        Serializable::ScopedCheckpointSection sec(cpt_in, "AmxState");
        after.unserialize(cpt_in);
    }

    EXPECT_FALSE(after.seEnabled);
    EXPECT_TRUE(after.configured);
    EXPECT_EQ(after.config.paletteId, 1);
}

TEST(AmxTile, CopyArchStateKeepsDestinationEnable)
{
    AmxTileState source{};
    source.seEnabled = true;
    source.configured = true;
    source.config = decodeAmxTileConfig(makePalette1Raw());

    AmxTileState destination{};
    destination.copyArchStateFrom(source);

    EXPECT_FALSE(destination.seEnabled);
    EXPECT_TRUE(destination.configured);
    EXPECT_EQ(destination.config.paletteId, 1);
}

TEST(AmxTile, NonRipRelativeAddressForms)
{
    ExtMachInst inst{};
    inst.mode.submode = SixtyFourBitMode;
    inst.addrSize = 4;
    inst.modRM.mod = 0;
    inst.modRM.rm = 4; // SIB absolute addressing does not add RIP.
    inst.displacement = 0x100;
    EXPECT_EQ(amxAddressOffset(inst, 0x401009, 0, 0, 1), 0x100);
    inst.modRM.mod = 1;
    inst.modRM.rm = 5;
    EXPECT_EQ(amxAddressOffset(inst, 0x401009, 0x1000, 0x20, 4), 0x1180);
    inst.mode.submode = CompatabilityMode;
    inst.modRM.mod = 0;
    EXPECT_EQ(amxAddressOffset(inst, 0x401009, 0, 0, 0), 0x100);
}

static void
configureTile0(TestAmxTileState &state, uint8_t rows, uint16_t colsb)
{
    state.configured = true;
    state.config.paletteId = 1;
    state.config.rows[0] = rows;
    state.config.columnBytes[0] = colsb;
}

TEST(AmxTile, LoadStoreRoundtripStride)
{
    constexpr unsigned rows = 4;
    constexpr unsigned colsb = 16;
    constexpr unsigned stride = 32;

    uint8_t mem[rows * stride] = {};
    for (unsigned r = 0; r < rows; ++r) {
        for (unsigned c = 0; c < colsb; ++c) {
            mem[r * stride + c] = static_cast<uint8_t>(0x40 + r * 4 + c);
        }
    }

    TestAmxTileState state{};
    configureTile0(state, rows, colsb);
    AmxTileSib sib{.membegin = 0, .stride = stride, .usesSib = true};

    const AmxTileMemStatus load_st = amxTileLoadState(
        state, 0, sib,
        [&](unsigned row, Addr ea, uint8_t *buf, size_t nbytes) {
            EXPECT_EQ(ea, row * stride);
            std::memcpy(buf, mem + row * stride, nbytes);
            return AmxTileMemStatus::Ok;
        });
    EXPECT_EQ(load_st, AmxTileMemStatus::Ok);
    EXPECT_EQ(state.config.startRow, 0);

    uint8_t out[rows * stride];
    std::memset(out, 0xff, sizeof(out));
    const AmxTileMemStatus store_st = amxTileStoreState(
        state, 0, sib,
        [&](unsigned row, Addr ea, const uint8_t *buf, size_t nbytes) {
            EXPECT_EQ(ea, row * stride);
            std::memcpy(out + row * stride, buf, nbytes);
            return AmxTileMemStatus::Ok;
        });
    EXPECT_EQ(store_st, AmxTileMemStatus::Ok);
    for (unsigned r = 0; r < rows; ++r) {
        EXPECT_EQ(std::memcmp(mem + r * stride, out + r * stride, colsb), 0)
            << "row " << r;
    }
}

TEST(AmxTile, LoadZerosPaddingAndUpperRows)
{
    constexpr unsigned rows = 2;
    constexpr unsigned colsb = 8;

    TestAmxTileState state{};
    configureTile0(state, rows, colsb);
    std::memset(state.tmm[0].data, 0xaa, sizeof(state.tmm[0].data));

    uint8_t row0[colsb] = {1, 2, 3, 4, 5, 6, 7, 8};
    AmxTileSib sib{.membegin = 0x1000, .stride = 16, .usesSib = true};
    const AmxTileMemStatus st = amxTileLoadState(
        state, 0, sib,
        [&](unsigned row, Addr ea, uint8_t *buf, size_t nbytes) {
            if (row == 0) {
                std::memcpy(buf, row0, nbytes);
            } else {
                std::memset(buf, 0xbb, nbytes);
            }
            return AmxTileMemStatus::Ok;
        });
    EXPECT_EQ(st, AmxTileMemStatus::Ok);
    EXPECT_EQ(std::memcmp(state.tmm[0].data[0], row0, colsb), 0);
    for (unsigned c = colsb; c < AmxMaxColumnBytes; ++c) {
        EXPECT_EQ(state.tmm[0].data[0][c], 0);
    }
    for (unsigned r = rows; r < AmxMaxRows; ++r) {
        for (unsigned c = 0; c < AmxMaxColumnBytes; ++c) {
            EXPECT_EQ(state.tmm[0].data[r][c], 0)
                << "row " << r << " col " << c;
        }
    }
}

TEST(AmxTile, RejectsLoadWithoutConfiguration)
{
    TestAmxTileState state{};
    ExtMachInst machInst = {};
    machInst.modRM.mod = 0;
    machInst.modRM.rm = 4;
    machInst.modRM.reg = 0;
    machInst.addrSize = 3;
    EXPECT_EQ(amxCheckTileMemOperands(state, 0, machInst),
              AmxTileMemStatus::UdNotConfigured);
}

TEST(AmxTile, RejectsInvalidTileOperands)
{
    ExtMachInst machInst = {};
    machInst.mode.submode = SixtyFourBitMode;

    EXPECT_TRUE(amxEncodingValid(machInst, false, false, false));

    machInst.rex.w = 1;
    EXPECT_FALSE(amxEncodingValid(machInst, false, false, false));
    machInst.rex.w = 0;

    machInst.rex.r = 1;
    EXPECT_TRUE(amxEncodingValid(machInst, false, false, false));
    EXPECT_FALSE(amxEncodingValid(machInst, false, true, false));
    machInst.rex.r = 0;

    machInst.vex.v = 1;
    EXPECT_FALSE(amxEncodingValid(machInst, false, false, false));
    EXPECT_TRUE(amxEncodingValid(machInst, true, false, false));
    machInst.vex.v = AmxNumTiles;
    EXPECT_FALSE(amxEncodingValid(machInst, true, false, false));
    machInst.vex.v = 0;

    machInst.rex.b = 1;
    EXPECT_TRUE(amxEncodingValid(machInst, false, false, false));
    EXPECT_FALSE(amxEncodingValid(machInst, false, false, true));
    machInst.rex.b = 0;
    machInst.rex.x = 1;
    EXPECT_TRUE(amxEncodingValid(machInst, false, false, true));
    machInst.rex.x = 0;

    machInst.vex.l = 1;
    EXPECT_FALSE(amxEncodingValid(machInst, false, false, false));
    machInst.vex.l = 0;
    machInst.vex.invalidLegacyPrefix = 1;
    EXPECT_FALSE(amxEncodingValid(machInst, false, false, false));
    machInst.vex.invalidLegacyPrefix = 0;
    machInst.legacy.lock = 1;
    EXPECT_FALSE(amxEncodingValid(machInst, false, false, false));
    machInst.legacy.lock = 0;

    machInst.mode.submode = ProtectedMode;
    EXPECT_FALSE(amxEncodingValid(machInst, false, false, false));
}

// Simulate a cross-page TILELOADD: rows 0..fault_row-1 succeed, fault_row
// faults. Verify start_row, partial TMM, then "fix mapping" and restart.
TEST(AmxTile, LoadFaultUpdatesStartRowAndRestarts)
{
    constexpr unsigned rows = 4;
    constexpr unsigned colsb = 16;
    constexpr unsigned stride = 64; // one row per "page" for the mock
    constexpr unsigned fault_row = 2;

    uint8_t mem[rows * stride] = {};
    for (unsigned r = 0; r < rows; ++r) {
        for (unsigned c = 0; c < colsb; ++c) {
            mem[r * stride + c] = static_cast<uint8_t>(0x10 + r * 5 + c);
        }
    }

    TestAmxTileState state{};
    configureTile0(state, rows, colsb);
    std::memset(state.tmm[0].data, 0xcc, sizeof(state.tmm[0].data));
    AmxTileSib sib{.membegin = 0, .stride = stride, .usesSib = true};

    bool page1_mapped = false;
    unsigned reads = 0;
    const AmxTileMemStatus fault_st = amxTileLoadState(
        state, 0, sib,
        [&](unsigned row, Addr /*ea*/, uint8_t *buf, size_t nbytes) {
            ++reads;
            if (row >= fault_row && !page1_mapped) {
                return AmxTileMemStatus::MemFault;
            }
            std::memcpy(buf, mem + row * stride, nbytes);
            return AmxTileMemStatus::Ok;
        });

    EXPECT_EQ(fault_st, AmxTileMemStatus::MemFault);
    EXPECT_EQ(state.config.startRow, fault_row);
    EXPECT_EQ(reads, fault_row + 1); // attempted the faulting row once
    for (unsigned r = 0; r < fault_row; ++r) {
        EXPECT_EQ(std::memcmp(state.tmm[0].data[r], mem + r * stride, colsb),
                  0)
            << "loaded row " << r;
        for (unsigned c = colsb; c < AmxMaxColumnBytes; ++c) {
            EXPECT_EQ(state.tmm[0].data[r][c], 0);
        }
    }
    // Faulting and later rows were zeroed by zero_upper_rows, not filled.
    for (unsigned r = fault_row; r < AmxMaxRows; ++r) {
        for (unsigned c = 0; c < AmxMaxColumnBytes; ++c) {
            EXPECT_EQ(state.tmm[0].data[r][c], 0) << "row " << r;
        }
    }

    // Repair mapping and re-execute; must resume at start_row.
    page1_mapped = true;
    reads = 0;
    const AmxTileMemStatus ok_st = amxTileLoadState(
        state, 0, sib,
        [&](unsigned row, Addr /*ea*/, uint8_t *buf, size_t nbytes) {
            ++reads;
            EXPECT_GE(row, fault_row);
            std::memcpy(buf, mem + row * stride, nbytes);
            return AmxTileMemStatus::Ok;
        });
    EXPECT_EQ(ok_st, AmxTileMemStatus::Ok);
    EXPECT_EQ(state.config.startRow, 0);
    EXPECT_EQ(reads, rows - fault_row);
    for (unsigned r = 0; r < rows; ++r) {
        EXPECT_EQ(std::memcmp(state.tmm[0].data[r], mem + r * stride, colsb),
                  0)
            << "final row " << r;
    }
}

TEST(AmxTile, StoreFaultUpdatesStartRowAndRestarts)
{
    constexpr unsigned rows = 4;
    constexpr unsigned colsb = 8;
    constexpr unsigned stride = 32;
    constexpr unsigned fault_row = 1;

    TestAmxTileState state{};
    configureTile0(state, rows, colsb);
    for (unsigned r = 0; r < rows; ++r) {
        for (unsigned c = 0; c < colsb; ++c) {
            state.tmm[0].data[r][c] = static_cast<uint8_t>(0x80 + r * 3 + c);
        }
    }

    uint8_t out[rows * stride];
    std::memset(out, 0xff, sizeof(out));
    AmxTileSib sib{.membegin = 0x1000, .stride = stride, .usesSib = true};

    bool page1_writable = false;
    unsigned writes = 0;
    const AmxTileMemStatus fault_st = amxTileStoreState(
        state, 0, sib,
        [&](unsigned row, Addr /*ea*/, const uint8_t *buf, size_t nbytes) {
            ++writes;
            if (row >= fault_row && !page1_writable) {
                return AmxTileMemStatus::MemFault;
            }
            std::memcpy(out + row * stride, buf, nbytes);
            return AmxTileMemStatus::Ok;
        });

    EXPECT_EQ(fault_st, AmxTileMemStatus::MemFault);
    EXPECT_EQ(state.config.startRow, fault_row);
    EXPECT_EQ(writes, fault_row + 1);
    for (unsigned c = 0; c < colsb; ++c) {
        EXPECT_EQ(out[c], state.tmm[0].data[0][c]);
    }
    for (unsigned r = fault_row; r < rows; ++r) {
        for (unsigned c = 0; c < colsb; ++c) {
            EXPECT_EQ(out[r * stride + c], 0xff);
        }
    }

    page1_writable = true;
    writes = 0;
    const AmxTileMemStatus ok_st = amxTileStoreState(
        state, 0, sib,
        [&](unsigned row, Addr /*ea*/, const uint8_t *buf, size_t nbytes) {
            ++writes;
            EXPECT_GE(row, fault_row);
            std::memcpy(out + row * stride, buf, nbytes);
            return AmxTileMemStatus::Ok;
        });
    EXPECT_EQ(ok_st, AmxTileMemStatus::Ok);
    EXPECT_EQ(state.config.startRow, 0);
    EXPECT_EQ(writes, rows - fault_row);
    for (unsigned r = 0; r < rows; ++r) {
        EXPECT_EQ(std::memcmp(out + r * stride, state.tmm[0].data[r], colsb),
                  0);
    }
}

namespace
{

ExtMachInst
tdpbRegInst()
{
    ExtMachInst machInst = {};
    machInst.modRM.mod = 3;
    return machInst;
}

void
configureTdpb(TestAmxTileState &state, unsigned dest, unsigned src1,
              unsigned src2, uint8_t m, uint16_t k, uint16_t n_dwords)
{
    state.configured = true;
    state.config.paletteId = 1;
    state.config.rows[dest] = m;
    state.config.columnBytes[dest] = static_cast<uint16_t>(n_dwords * 4);
    state.config.rows[src1] = m;
    state.config.columnBytes[src1] = k;
    state.config.rows[src2] = static_cast<uint8_t>(k / 4);
    state.config.columnBytes[src2] = static_cast<uint16_t>(n_dwords * 4);
}

uint32_t
loadDword(const uint8_t *bytes)
{
    uint32_t value = 0;
    std::memcpy(&value, bytes, sizeof(value));
    return value;
}

void
storeDword(uint8_t *bytes, uint32_t value)
{
    std::memcpy(bytes, &value, sizeof(value));
}

} // namespace

TEST(AmxTile, TdpbSsdSingleElementHandCalc)
{
    // M=1, N=1, K=4. A={1,-2,3,-4}, B packed {5,6,-7,8}.
    // SSD: 1*5 + (-2)*6 + 3*(-7) + (-4)*8 = 5-12-21-32 = -60
    TestAmxTileState state{};
    configureTdpb(state, 0, 1, 2, 1, 4, 1);
    const uint8_t a[4] = {1, 0xfe, 3, 0xfc};
    const uint8_t b[4] = {5, 6, 0xf9, 8};
    std::memcpy(state.tmm[1].data[0], a, 4);
    std::memcpy(state.tmm[2].data[0], b, 4);
    storeDword(state.tmm[0].data[0], 0);

    EXPECT_EQ(amxCheckTdpbOperands(state, 0, 1, 2, tdpbRegInst()),
              AmxTdpbStatus::Ok);
    EXPECT_EQ(amxTdpbState(state, 0, 1, 2, AmxTdpbKind::Ssd),
              AmxTdpbStatus::Ok);
    EXPECT_EQ(static_cast<int32_t>(loadDword(state.tmm[0].data[0])), -60);
    EXPECT_EQ(state.config.startRow, 0);
    for (unsigned c = 4; c < AmxMaxColumnBytes; ++c) {
        EXPECT_EQ(state.tmm[0].data[0][c], 0);
    }
    for (unsigned r = 1; r < AmxMaxRows; ++r) {
        for (unsigned c = 0; c < AmxMaxColumnBytes; ++c) {
            EXPECT_EQ(state.tmm[0].data[r][c], 0);
        }
    }
}

TEST(AmxTile, TdpbFourSignednessHandCalc)
{
    TestAmxTileState base{};
    configureTdpb(base, 0, 1, 2, 1, 4, 1);
    const uint8_t a[4] = {1, 0xfe, 3, 0xfc}; // 1, -2, 3, -4
    const uint8_t b[4] = {5, 6, 0xf9, 8};    // 5, 6, -7, 8

    struct Case
    {
        AmxTdpbKind kind;
        int32_t expected;
    };
    // SUD: 1*5 + (-2)*6 + 3*249 + (-4)*8 = 708
    // USD: 1*5 + 254*6 + 3*(-7) + 252*8 = 3524
    // UUD: 1*5 + 254*6 + 3*249 + 252*8 = 4292
    const Case cases[] = {
        {AmxTdpbKind::Ssd, -60},
        {AmxTdpbKind::Sud, 708},
        {AmxTdpbKind::Usd, 3524},
        {AmxTdpbKind::Uud, 4292},
    };

    for (const auto &c : cases) {
        TestAmxTileState state = base;
        std::memcpy(state.tmm[1].data[0], a, 4);
        std::memcpy(state.tmm[2].data[0], b, 4);
        EXPECT_EQ(amxTdpbState(state, 0, 1, 2, c.kind), AmxTdpbStatus::Ok)
            << static_cast<int>(c.kind);
        EXPECT_EQ(static_cast<int32_t>(loadDword(state.tmm[0].data[0])),
                  c.expected)
            << static_cast<int>(c.kind);
        EXPECT_EQ(std::memcmp(state.tmm[1].data[0], a, 4), 0);
        EXPECT_EQ(std::memcmp(state.tmm[2].data[0], b, 4), 0);
    }
}

TEST(AmxTile, TdpbWraparoundAndNonzeroAcc)
{
    TestAmxTileState state{};
    configureTdpb(state, 0, 1, 2, 1, 4, 1);
    const uint8_t ones[4] = {1, 1, 1, 1};
    std::memcpy(state.tmm[1].data[0], ones, 4);
    std::memcpy(state.tmm[2].data[0], ones, 4);
    storeDword(state.tmm[0].data[0], 0xfffffffe);
    EXPECT_EQ(amxTdpbState(state, 0, 1, 2, AmxTdpbKind::Ssd),
              AmxTdpbStatus::Ok);
    EXPECT_EQ(loadDword(state.tmm[0].data[0]), 0x2u);
}

TEST(AmxTile, TdpbFullTileMatchesReference)
{
    constexpr uint8_t m = 2;
    constexpr uint16_t k = 8;
    constexpr uint16_t n_dwords = 2;
    TestAmxTileState state{};
    configureTdpb(state, 0, 1, 2, m, k, n_dwords);

    for (unsigned row = 0; row < m; ++row) {
        for (unsigned col = 0; col < k; ++col) {
            state.tmm[1].data[row][col] =
                static_cast<uint8_t>(0x10 + row * 5 + col);
        }
        storeDword(state.tmm[0].data[row] + 0, 7 + row);
        storeDword(state.tmm[0].data[row] + 4, 11 + row);
    }
    for (unsigned kg = 0; kg < k / 4; ++kg) {
        for (unsigned n = 0; n < n_dwords; ++n) {
            for (unsigned i = 0; i < 4; ++i) {
                state.tmm[2].data[kg][4 * n + i] =
                    static_cast<uint8_t>(0x20 + kg * 4 + i + n);
            }
        }
    }

    AmxTileRegister src1_before = state.tmm[1];
    AmxTileRegister src2_before = state.tmm[2];
    EXPECT_EQ(amxTdpbState(state, 0, 1, 2, AmxTdpbKind::Ssd),
              AmxTdpbStatus::Ok);
    EXPECT_EQ(std::memcmp(&state.tmm[1], &src1_before, sizeof(src1_before)),
              0);
    EXPECT_EQ(std::memcmp(&state.tmm[2], &src2_before, sizeof(src2_before)),
              0);

    for (unsigned row = 0; row < m; ++row) {
        for (unsigned n = 0; n < n_dwords; ++n) {
            int32_t acc = (n == 0) ? static_cast<int32_t>(7 + row)
                                   : static_cast<int32_t>(11 + row);
            for (unsigned kg = 0; kg < k / 4; ++kg) {
                for (unsigned i = 0; i < 4; ++i) {
                    const int32_t av =
                        static_cast<int32_t>(static_cast<int8_t>(
                            state.tmm[1].data[row][kg * 4 + i]));
                    const int32_t bv = static_cast<int32_t>(
                        static_cast<int8_t>(src2_before.data[kg][4 * n + i]));
                    acc += av * bv;
                }
            }
            EXPECT_EQ(static_cast<int32_t>(
                          loadDword(state.tmm[0].data[row] + n * 4)),
                      acc)
                << "row " << row << " n " << n;
        }
        for (unsigned c = n_dwords * 4; c < AmxMaxColumnBytes; ++c) {
            EXPECT_EQ(state.tmm[0].data[row][c], 0);
        }
    }
}

TEST(AmxTile, TdpbRejectsUnconfiguredInvalidShapeAndMemory)
{
    TestAmxTileState state{};
    ExtMachInst reg = tdpbRegInst();
    EXPECT_EQ(amxCheckTdpbOperands(state, 0, 1, 2, reg),
              AmxTdpbStatus::UdNotConfigured);

    configureTdpb(state, 0, 1, 2, 2, 8, 2);
    ExtMachInst mem = {};
    mem.modRM.mod = 0;
    EXPECT_EQ(amxCheckTdpbOperands(state, 0, 1, 2, mem),
              AmxTdpbStatus::UdNotRegister);

    state.config.rows[3] = 0;
    state.config.columnBytes[3] = 0;
    EXPECT_EQ(amxCheckTdpbOperands(state, 0, 1, 3, reg),
              AmxTdpbStatus::UdInvalidTile);

    state.config.rows[1] = 1; // dest.rows=2 != src1.rows
    EXPECT_EQ(amxCheckTdpbOperands(state, 0, 1, 2, reg),
              AmxTdpbStatus::UdShape);
}

TEST(AmxTile, TdpbRequiresDistinctTiles)
{
    TestAmxTileState state{};
    configureTdpb(state, 0, 1, 2, 2, 8, 2);
    ExtMachInst reg{};
    reg.modRM.mod = 3;
    EXPECT_EQ(amxCheckTdpbOperands(state, 0, 0, 2, reg),
              AmxTdpbStatus::UdInvalidTile);
    EXPECT_EQ(amxCheckTdpbOperands(state, 0, 1, 0, reg),
              AmxTdpbStatus::UdInvalidTile);
    EXPECT_EQ(amxCheckTdpbOperands(state, 0, 1, 1, reg),
              AmxTdpbStatus::UdInvalidTile);
}

TEST(AmxTile, TdpbIgnoresStartRowAndClearsIt)
{
    TestAmxTileState state{};
    configureTdpb(state, 0, 1, 2, 2, 4, 1);
    state.config.startRow = 1;
    const uint8_t a0[4] = {1, 0, 0, 0};
    const uint8_t a1[4] = {2, 0, 0, 0};
    const uint8_t b[4] = {3, 0, 0, 0};
    std::memcpy(state.tmm[1].data[0], a0, 4);
    std::memcpy(state.tmm[1].data[1], a1, 4);
    std::memcpy(state.tmm[2].data[0], b, 4);
    EXPECT_EQ(amxTdpbState(state, 0, 1, 2, AmxTdpbKind::Ssd),
              AmxTdpbStatus::Ok);
    EXPECT_EQ(loadDword(state.tmm[0].data[0]), 3u);
    EXPECT_EQ(loadDword(state.tmm[0].data[1]), 6u);
    EXPECT_EQ(state.config.startRow, 0);
}

TEST(AmxTile, Tdpbf16psUsesDeterministicFp32Accumulation)
{
    struct Case
    {
        uint16_t a[2];
        uint16_t b[2];
        uint32_t c;
        uint32_t expected;
    };
    const Case cases[] = {
        {{0x3f80, 0x4000}, {0x4040, 0x4080}, 0, 0x41300000},
        {{0x3f80, 0x4000}, {0x4040, 0x4080}, 0x40a00000, 0x41800000},
        {{0x0001, 0x8001}, {0x3f80, 0x3f80}, 0x3f800000, 0x3f800000},
        {{0x7f80, 0x0000}, {0x0000, 0x7f80}, 0, 0xffc00000},
        {{0x0080, 0}, {0x3f00, 0}, 0, 0},
        {{0x7f7f, 0}, {0x4000, 0}, 0, 0x7f800000},
        {{0x7f80, 0}, {0x3f80, 0}, 0xff800000, 0xffc00000},
        {{0xff82, 0}, {0x3f80, 0}, 0, 0xffc20000},
        {{0x3f80, 0}, {0x3f80, 0}, 0x7f812345, 0x7fc12345},
        {{0x7fc1, 0x3f80}, {0x3f80, 0x3f80}, 0, 0x7fc10000},
    };

    for (const auto &test : cases) {
        TestAmxTileState state{};
        configureTdpb(state, 0, 1, 2, 1, 4, 1);
        std::memcpy(state.tmm[1].data[0], test.a, sizeof(test.a));
        std::memcpy(state.tmm[2].data[0], test.b, sizeof(test.b));
        storeDword(state.tmm[0].data[0], test.c);

        EXPECT_EQ(amxTdpbf16psState(state, 0, 1, 2), AmxTdpbStatus::Ok);
        EXPECT_EQ(loadDword(state.tmm[0].data[0]), test.expected);
    }
}
