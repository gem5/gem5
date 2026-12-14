/*
 * Copyright (c) 2012 Google
 * Copyright (c) The University of Virginia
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

#include "arch/riscv/decoder.hh"
#include "arch/riscv/insts/zcmt.hh"
#include "arch/riscv/isa.hh"
#include "arch/riscv/types.hh"
#include "base/bitfield.hh"
#include "debug/Decode.hh"

namespace gem5
{

namespace RiscvISA
{

Decoder::Decoder(const RiscvDecoderParams &p) : InstDecoder(p, &machInst)
{
    isa = dynamic_cast<ISA *>(p.isa);
    vlen = isa->getVecLenInBits();
    elen = isa->getVecElemLenInBits();
    _hasZcd = isa->reportsExtension("Zcd");
    reset();
}

void Decoder::reset()
{
    InstDecoder::reset();
    aligned = true;
    mid = false;
    machInst = 0;
    emi = 0;
    jvtEntry = 0;
}

void
Decoder::takeOverFrom(InstDecoder *old)
{
    InstDecoder::takeOverFrom(old);
    vtypeHistory.clear();
    hasPendingEntry = false;
    needsSyncFromArch = true;
}

void
Decoder::setLastDecodeSeqNum(InstSeqNum seq_num)
{
    speculativeMode = true;
    if (hasPendingEntry) {
        vtypeHistory.push_back({seq_num, pendingOldVtype});
        hasPendingEntry = false;
    }
}

void
Decoder::squash(InstSeqNum squash_seq_num, bool full_squash)
{
    speculativeMode = true;
    hasPendingEntry = false;
    if (full_squash) {
        vtypeHistory.clear();
        needsSyncFromArch = true;
        return;
    }
    while (!vtypeHistory.empty() &&
           vtypeHistory.back().seqNum > squash_seq_num) {
        vtype = vtypeHistory.back().oldVtype;
        vtypeHistory.pop_back();
    }
}

void
Decoder::commit(InstSeqNum done_seq_num)
{
    while (!vtypeHistory.empty() &&
           vtypeHistory.front().seqNum <= done_seq_num) {
        vtypeHistory.pop_front();
    }
}

void
Decoder::resolveSync(InstSeqNum seq_num, RegVal val)
{
    vtype = val;
    needsSyncFromArch = false;
}

void
Decoder::moreBytes(const PCStateBase &pc, Addr fetchPC)
{
    // The MSB of the upper and lower halves of a machine instruction.
    constexpr size_t max_bit = sizeof(machInst) * 8 - 1;
    constexpr size_t mid_bit = sizeof(machInst) * 4 - 1;

    auto inst = letoh(machInst);
    DPRINTF(Decode, "Requesting bytes 0x%08x from address %#x\n", inst,
            fetchPC);

    PCState pc_state = pc.as<PCState>();

    if (GEM5_UNLIKELY(pc_state.zcmtSecondFetch())) {
        if (mid) {
            replaceBits(jvtEntry, sizeof(jvtEntry) * 8 - 1, max_bit + 1, inst);
            mid = false;
            instDone = true;
            outOfBytes = true;
        } else {
            replaceBits(jvtEntry, max_bit, 0, inst);
            mid = (pc_state.rvType() != RV32);
            instDone = (pc_state.rvType() == RV32);
            outOfBytes = true;
        }

        if (instDone && pc_state.rvType() == RV32) {
            jvtEntry = sext<32>(jvtEntry);
        }
        return;
    }

    bool aligned = pc.instAddr() % sizeof(machInst) == 0;
    if (aligned) {
        emi.instBits = inst;
        if (compressed(inst))
            emi.instBits = bits(inst, mid_bit, 0);
        outOfBytes = !compressed(emi);
        instDone = true;
    } else {
        if (mid) {
            assert(bits(emi.instBits, max_bit, mid_bit + 1) == 0);
            replaceBits(emi.instBits, max_bit, mid_bit + 1, inst);
            mid = false;
            outOfBytes = false;
            instDone = true;
        } else {
            emi.instBits = bits(inst, max_bit, mid_bit + 1);
            mid = !compressed(emi);
            outOfBytes = true;
            instDone = compressed(emi);
        }
    }
}

StaticInstPtr
Decoder::decode(ExtMachInst mach_inst, Addr addr)
{
    DPRINTF(Decode, "Decoding instruction 0x%08x at address %#x\n",
            mach_inst.instBits, addr);

    StaticInstPtr &si = instMap[mach_inst];
    if (!si)
        si = decodeInst(mach_inst);

    si->size(compressed(mach_inst) ? 2 : 4);

    DPRINTF(Decode, "Decode: Decoded %s instruction: %#x\n",
            si->getName(), mach_inst);
    return si;
}

StaticInstPtr
Decoder::decode(PCStateBase &_next_pc)
{
    if (!instDone)
        return nullptr;
    instDone = false;

    auto &next_pc = _next_pc.as<PCState>();

    if (GEM5_UNLIKELY(next_pc.zcmtSecondFetch())) {
        return new ZcmtSecondFetchInst(emi, jvtEntry);
    }

    if (compressed(emi)) {
        next_pc.npc(next_pc.instAddr() + sizeof(machInst) / 2);
        next_pc.compressed(true);
    } else {
        next_pc.npc(next_pc.instAddr() + sizeof(machInst));
        next_pc.compressed(false);
    }

    if (!speculativeMode || needsSyncFromArch) {
        vtype = isa->getArchVtype();
        needsSyncFromArch = false;
        hasPendingEntry = false;
    }

    const bool is_vec_mem = (emi.opcode == 0x07 || emi.opcode == 0x27) &&
                            (emi.width == 0 || emi.width >= 5);
    const bool is_op_v = (emi.opcode == 0x57);
    const bool is_vset = is_op_v && (emi.funct3 == 0x7);
    const bool is_vec_op = is_vec_mem || (is_op_v && !is_vset);

    emi.vtype8 = 0;
    emi.vill = 0;
    if (is_vec_op) {
        emi.vtype8 = vtype & 0x3f;
        emi.vill = vtype.vill;
    } else if (is_vset) {
        VTYPE old_vtype = vtype;
        if (emi.bit31 == 0) {
            // vsetvli
            vtype = computeNewVtype(emi.zimm_vsetvli, elen);
            hasPendingEntry = true;
            pendingOldVtype = old_vtype;
        } else if (emi.bit30 == 1) {
            // vsetivli
            vtype = computeNewVtype(emi.zimm_vsetivli, elen);
            hasPendingEntry = true;
            pendingOldVtype = old_vtype;
        } else {
            // vsetvl: exact vtype resolved via IsStallDecodeAfter
            hasPendingEntry = true;
            pendingOldVtype = old_vtype;
        }
    }

    emi.rv_type = static_cast<int>(next_pc.rvType());
    emi.has_zcd = _hasZcd;

    return decode(emi, next_pc.instAddr());
}

} // namespace RiscvISA
} // namespace gem5
