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

#include "arch/x86/regs/tile.hh"

#include <cstring>
#include <vector>

#include "arch/x86/emulenv.hh"
#include "arch/x86/faults.hh"
#include "arch/x86/isa.hh"
#include "arch/x86/regs/int.hh"
#include "arch/x86/regs/mat.hh"
#include "arch/x86/regs/misc.hh"
#include "arch/x86/utility.hh"
#include "base/trace.hh"
#include "cpu/exec_context.hh"
#include "cpu/multi_fragment.hh"
#include "cpu/thread_context.hh"
#include "debug/AMX.hh"
#include "sim/faults.hh"
#include "sim/full_system.hh"

namespace gem5
{
namespace X86ISA
{

AmxTileState &
getAmxState(ThreadContext *tc)
{
    auto *isa = dynamic_cast<ISA *>(tc->getIsaPtr());
    panic_if(!isa, "AMX requires an X86ISA instance");
    return isa->amxState;
}

Fault
amxRequireEnabled(ThreadContext *tc)
{
    const RegVal xcr0 = tc->readMiscRegNoEffect(misc_reg::Xcr0);
    const RegVal cr4 = tc->readMiscRegNoEffect(misc_reg::Cr4);
    if (FullSystem || !getAmxState(tc).seEnabled ||
        !amxControlsEnabled(cr4, xcr0)) {
        return std::make_shared<InvalidOpcode>();
    }
    return NoFault;
}

Fault
amxCheckEncoding(const ExtMachInst &machInst, bool uses_vvvv, bool tile_reg,
                 bool tile_rm)
{
    if (!amxEncodingValid(machInst, uses_vvvv, tile_reg, tile_rm)) {
        return std::make_shared<InvalidOpcode>();
    }
    return NoFault;
}

Fault
amxApplyTileConfig(ThreadContext *tc, const uint8_t *buf)
{
    AmxRawTileConfig raw{};
    std::memcpy(raw.data(), buf, AmxTileConfigBytes);
    AmxTileState &state = getAmxState(tc);
    std::string reason;
    if (!state.loadConfig(raw, reason)) {
        DPRINTF(AMX, "LDTILECFG rejected: %s\n", reason.c_str());
        return std::make_shared<GeneralProtection>(0);
    }

    DPRINTF(AMX, "LDTILECFG palette=%u configured=%d\n",
            state.config.paletteId, state.configured);
    return NoFault;
}

void
amxStoreTileConfig(ThreadContext *tc, uint8_t *buf)
{
    AmxRawTileConfig raw{};
    const AmxTileState &state = getAmxState(tc);
    if (!state.configured) {
        std::memset(buf, 0, AmxTileConfigBytes);
        return;
    }

    raw[0] = state.config.paletteId;
    raw[1] = state.config.startRow;
    for (int tile = 0; tile < AmxNumTiles; ++tile) {
        const size_t offset = 16 + tile * 2;
        raw[offset] = state.config.columnBytes[tile] & 0xff;
        raw[offset + 1] = (state.config.columnBytes[tile] >> 8) & 0xff;
        raw[48 + tile] = state.config.rows[tile];
    }
    std::memcpy(buf, raw.data(), AmxTileConfigBytes);
    DPRINTF(AMX, "STTILECFG\n");
}

void
amxTileRelease(ThreadContext *tc)
{
    AmxTileState &state = getAmxState(tc);
    state.configured = false;
    state.config = {};
    DPRINTF(AMX, "TILERELEASE\n");
}

void
amxZeroAllTiles(ExecContext *xc, const StaticInst *si)
{
    MatRegContainer zero{};
    zero.zero();
    for (unsigned tile = 0; tile < AmxNumTiles; ++tile) {
        xc->setRegOperand(si, tile, &zero);
    }
}

Fault
amxTileZero(ExecContext *xc, const StaticInst *si, const ExtMachInst &machInst)
{
    Fault fault = amxCheckEncoding(machInst, false, true, false);
    if (fault != NoFault) {
        return fault;
    }
    const unsigned tmm_idx = machInst.modRM.reg;
    panic_if(tmm_idx >= AmxNumTiles, "TILEZERO: bad tmm %u", tmm_idx);
    AmxTileState &state = getAmxState(xc->tcBase());
    if (!state.configured || state.config.rows[tmm_idx] == 0 ||
        state.config.columnBytes[tmm_idx] == 0) {
        return std::make_shared<InvalidOpcode>();
    }
    MatRegContainer zero{};
    zero.zero();
    xc->setRegOperand(si, 0, &zero);
    state.config.startRow = 0;
    return NoFault;
}

static Fault
amxAddressFault(Addr address, unsigned size, bool stack)
{
    if (amxAddressValid(address, size)) {
        return NoFault;
    }
    if (stack) {
        return std::make_shared<StackFault>(0);
    }
    return std::make_shared<GeneralProtection>(0);
}

Fault
amxComputeEA(ExecContext *xc, const StaticInst *si,
             const ExtMachInst &machInst, unsigned first_addr_operand,
             Addr &ea)
{
    EmulEnv env(0, 0, machInst.opSize, machInst.addrSize, machInst.stackSize);
    env.doModRM(machInst);

    unsigned operand = first_addr_operand;
    const RegVal base =
        env.base == int_reg::T0 ? 0 : xc->getRegOperand(si, operand++);
    const RegVal index =
        env.index == int_reg::T0 ? 0 : xc->getRegOperand(si, operand++);
    const Addr offset = amxAddressOffset(
        machInst, xc->pcState().as<PCState>().npc(), base, index, env.scale);
    const Addr seg_base =
        xc->tcBase()->readMiscReg(misc_reg::segEffBase(env.seg));

    ea = seg_base + offset;
    DPRINTF(AMX, "AMX EA=%#x (seg=%#x offset=%#x)\n", ea, seg_base, offset);
    return amxAddressFault(ea, AmxTileConfigBytes, env.seg == segment_idx::Ss);
}

Fault
amxTileMemStatusToFault(AmxTileMemStatus status)
{
    switch (status) {
        case AmxTileMemStatus::Ok:
            return NoFault;
        case AmxTileMemStatus::MemFault:
            // Caller must return the concrete memory Fault from
            // readMem/writeMem.
            panic("MemFault must be handled by returning the memory Fault");
        default:
            return std::make_shared<InvalidOpcode>();
    }
}

static Fault
prepareTileAccess(ExecContext *xc, const StaticInst *si,
                  const ExtMachInst &machInst, AmxTileSib &sib,
                  MatRegContainer &tile)
{
    auto *tc = xc->tcBase();
    Fault fault = amxRequireEnabled(tc);
    if (fault != NoFault) {
        return fault;
    }
    fault = amxCheckEncoding(machInst, false, true, false);
    if (fault != NoFault) {
        return fault;
    }
    fault = amxTileMemStatusToFault(amxCheckTileMemOperands(
        getAmxState(tc), machInst.modRM.reg, machInst));
    if (fault != NoFault) {
        return fault;
    }
    xc->getRegOperand(si, 0, &tile);
    EmulEnv env(0, 0, machInst.opSize, machInst.addrSize, machInst.stackSize);
    env.doModRM(machInst);

    sib.usesSib = true;
    sib.stack = env.seg == segment_idx::Ss;
    unsigned operand = 1;
    const RegVal base =
        env.base == int_reg::T0 ? 0 : xc->getRegOperand(si, operand++);
    const RegVal index =
        env.index == int_reg::T0 ? 0 : xc->getRegOperand(si, operand++);
    sib.segmentBase = xc->tcBase()->readMiscReg(misc_reg::segEffBase(env.seg));

    sib.addr32 = machInst.addrSize == 4;
    sib.membegin = base + machInst.displacement;
    sib.stride = index * env.scale;

    DPRINTF(AMX, "AMX SIB membegin=%#x stride=%#x usesSib=%d\n", sib.membegin,
            sib.stride, sib.usesSib);
    return NoFault;
}

namespace
{

Fault
amxTileLoadCommon(ExecContext *xc, const StaticInst *si,
                  const ExtMachInst &machInst)
{
    MatRegContainer tile;
    AmxTileSib sib;
    Fault fault = prepareTileAccess(xc, si, machInst, sib, tile);
    if (fault != NoFault) {
        return fault;
    }
    auto &state = getAmxState(xc->tcBase());
    const unsigned tmm_idx = machInst.modRM.reg;
    AmxTileMemStatus status;
    Fault mem_fault = NoFault;
    status =
        amxTileLoadState(state, tile, tmm_idx, sib,
                         [xc, &mem_fault, &sib](unsigned /*row*/, Addr ea,
                                                uint8_t *buf, size_t nbytes) {
                             mem_fault =
                                 amxAddressFault(ea, nbytes, sib.stack);
                             if (mem_fault != NoFault) {
                                 return AmxTileMemStatus::MemFault;
                             }
                             const std::vector<bool> byte_enable(nbytes, true);
                             mem_fault =
                                 xc->readMem(ea, buf, nbytes, 0, byte_enable);
                             if (mem_fault != NoFault) {
                                 return AmxTileMemStatus::MemFault;
                             }
                             return AmxTileMemStatus::Ok;
                         });
    if (status == AmxTileMemStatus::MemFault) {
        panic_if(mem_fault == NoFault,
                 "TILELOADD MemFault without memory Fault object");
        // The completed prefix is architectural state used by start_row when
        // the faulting instruction is replayed.
        xc->setRegOperand(si, 0, &tile);
        return mem_fault;
    }
    fault = amxTileMemStatusToFault(status);
    if (fault == NoFault) {
        xc->setRegOperand(si, 0, &tile);
    }
    return fault;
}

Fault
amxTileStoreCommon(ExecContext *xc, const StaticInst *si,
                   const ExtMachInst &machInst)
{
    MatRegContainer tile;
    AmxTileSib sib;
    Fault fault = prepareTileAccess(xc, si, machInst, sib, tile);
    if (fault != NoFault) {
        return fault;
    }
    auto &state = getAmxState(xc->tcBase());
    const unsigned tmm_idx = machInst.modRM.reg;
    AmxTileMemStatus status;
    Fault mem_fault = NoFault;
    status = amxTileStoreState(
        state, tile, tmm_idx, sib,
        [xc, &mem_fault, &sib](unsigned /*row*/, Addr ea, const uint8_t *buf,
                               size_t nbytes) {
            mem_fault = amxAddressFault(ea, nbytes, sib.stack);
            if (mem_fault != NoFault) {
                return AmxTileMemStatus::MemFault;
            }
            const std::vector<bool> byte_enable(nbytes, true);
            mem_fault = xc->writeMem(const_cast<uint8_t *>(buf), nbytes, ea, 0,
                                     nullptr, byte_enable);
            if (mem_fault != NoFault) {
                return AmxTileMemStatus::MemFault;
            }
            return AmxTileMemStatus::Ok;
        });
    if (status == AmxTileMemStatus::MemFault) {
        panic_if(mem_fault == NoFault,
                 "TILESTORED MemFault without memory Fault object");
        return mem_fault;
    }
    return amxTileMemStatusToFault(status);
}

} // anonymous namespace

Fault
amxTileLoad(ExecContext *xc, const StaticInst *si, const ExtMachInst &machInst)
{
    return amxTileLoadCommon(xc, si, machInst);
}

Fault
amxTileLoadT1(ExecContext *xc, const StaticInst *si,
              const ExtMachInst &machInst)
{
    // TILELOADDT1 is a cache hint only; functional behavior matches TILELOADD.
    return amxTileLoadCommon(xc, si, machInst);
}

Fault
amxTileStore(ExecContext *xc, const StaticInst *si,
             const ExtMachInst &machInst)
{
    return amxTileStoreCommon(xc, si, machInst);
}

namespace
{

Fault
prepareTimingTileAccess(ExecContext *xc, const StaticInst *si,
                        const ExtMachInst &machInst, bool load,
                        MultiFragmentRequest &request, MatRegContainer &tile)
{
    AmxTileSib sib;
    Fault fault = prepareTileAccess(xc, si, machInst, sib, tile);
    if (fault != NoFault) {
        return fault;
    }
    auto &state = getAmxState(xc->tcBase());
    const unsigned tmm_idx = machInst.modRM.reg;
    const unsigned start = state.config.startRow;
    const unsigned rows = state.config.rows[tmm_idx];
    const unsigned colsb = state.config.columnBytes[tmm_idx];
    if (load) {
        for (unsigned row = start; row < AmxMaxRows; ++row) {
            std::memset(tile.data[row], 0, AmxMaxColumnBytes);
        }
    }

    request.dataSize = sizeof(tile);
    for (unsigned row = start; row < rows; ++row) {
        const Addr ea = sib.rowAddress(row);
        request.fragments.push_back({
            .addr = ea,
            .size = colsb,
            .dataOffset = row * AmxMaxColumnBytes,
            .addressFault = amxAddressFault(ea, colsb, sib.stack),
        });
    }
    panic_if(!request.valid(), "AMX produced invalid tile memory request");
    return NoFault;
}

} // anonymous namespace

Fault
amxInitiateTileLoad(ExecContext *xc, const StaticInst *si,
                    const ExtMachInst &machInst)
{
    MultiFragmentRequest request;
    MatRegContainer tile;
    Fault fault =
        prepareTimingTileAccess(xc, si, machInst, true, request, tile);
    if (fault != NoFault) {
        return fault;
    }
    return xc->initiateMemReadFragments(
        request, reinterpret_cast<const uint8_t *>(&tile));
}

Fault
amxInitiateTileStore(ExecContext *xc, const StaticInst *si,
                     const ExtMachInst &machInst)
{
    MultiFragmentRequest request;
    MatRegContainer tile;
    Fault fault =
        prepareTimingTileAccess(xc, si, machInst, false, request, tile);
    if (fault != NoFault) {
        return fault;
    }
    return xc->writeMemFragments(reinterpret_cast<const uint8_t *>(&tile),
                                 request);
}

Fault
amxCompleteTileLoad(Packet *pkt, ExecContext *xc, const StaticInst *si)
{
    panic_if(pkt->getSize() != sizeof(MatRegContainer),
             "bad TILELOADD aggregate response size %u", pkt->getSize());
    MatRegContainer tile;
    std::memcpy(&tile, pkt->getConstPtr<uint8_t>(), sizeof(tile));
    xc->setRegOperand(si, 0, &tile);
    getAmxState(xc->tcBase()).config.startRow = 0;
    return NoFault;
}

Fault
amxCompleteTileStore(ExecContext *xc)
{
    getAmxState(xc->tcBase()).config.startRow = 0;
    return NoFault;
}

Fault
amxFaultTileLoad(Packet *pkt, unsigned fault_fragment, const Fault &fault,
                 ExecContext *xc, const StaticInst *si,
                 const ExtMachInst &machInst)
{
    AmxTileState &state = getAmxState(xc->tcBase());
    const unsigned row = state.config.startRow + fault_fragment;
    state.config.startRow = row;
    MatRegContainer tile;
    std::memcpy(&tile, pkt->getConstPtr<uint8_t>(), sizeof(tile));
    xc->setRegOperand(si, 0, &tile);
    DPRINTF(AMX, "TILELOADD fault tmm%u start_row=%u\n", machInst.modRM.reg,
            row);
    return fault;
}

Fault
amxFaultTileStore(unsigned fault_fragment, const Fault &fault, ExecContext *xc,
                  const ExtMachInst &machInst)
{
    AmxTileState &state = getAmxState(xc->tcBase());
    const unsigned row = state.config.startRow + fault_fragment;
    state.config.startRow = row;
    DPRINTF(AMX, "TILESTORED fault tmm%u start_row=%u\n", machInst.modRM.reg,
            row);
    return fault;
}

Fault
amxTdpbStatusToFault(AmxTdpbStatus status)
{
    switch (status) {
        case AmxTdpbStatus::Ok:
            return NoFault;
        case AmxTdpbStatus::UdNotConfigured:
        case AmxTdpbStatus::UdInvalidTile:
        case AmxTdpbStatus::UdNotRegister:
        case AmxTdpbStatus::UdShape:
            return std::make_shared<InvalidOpcode>();
        default:
            return std::make_shared<InvalidOpcode>();
    }
}

Fault
amxTdpb(ExecContext *xc, const StaticInst *si, const ExtMachInst &machInst,
        AmxTdpbKind kind)
{
    ThreadContext *tc = xc->tcBase();
    Fault fault = amxRequireEnabled(tc);
    if (fault != NoFault) {
        return fault;
    }
    fault = amxCheckEncoding(machInst, true, true, true);
    if (fault != NoFault) {
        return fault;
    }

    const unsigned dest = machInst.modRM.reg;
    const unsigned src1 = machInst.modRM.rm;
    const unsigned src2 = machInst.vex.v;
    AmxTileState &state = getAmxState(tc);

    MatRegContainer dest_tile;
    MatRegContainer src1_tile;
    MatRegContainer src2_tile;
    xc->getRegOperand(si, 0, &dest_tile);
    xc->getRegOperand(si, 1, &src1_tile);
    xc->getRegOperand(si, 2, &src2_tile);

    AmxTdpbStatus status =
        amxCheckTdpbOperands(state, dest, src1, src2, machInst);
    fault = amxTdpbStatusToFault(status);
    if (fault != NoFault) {
        return fault;
    }

    status = amxTdpbState(state, dest_tile, src1_tile, src2_tile, dest, src1,
                          src2, kind);
    fault = amxTdpbStatusToFault(status);
    if (fault == NoFault) {
        xc->setRegOperand(si, 0, &dest_tile);
    }
    return fault;
}

} // namespace X86ISA
} // namespace gem5
