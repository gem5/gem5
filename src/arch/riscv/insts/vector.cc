/*
 * Copyright (c) 2022 PLCT Lab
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

#include "arch/riscv/insts/vector.hh"

#include <algorithm>
#include <sstream>
#include <string>

#include "arch/riscv/insts/static_inst.hh"
#include "arch/riscv/isa.hh"
#include "arch/riscv/regs/misc.hh"
#include "arch/riscv/regs/vector.hh"
#include "arch/riscv/utility.hh"
#include "cpu/static_inst.hh"

namespace gem5
{

namespace RiscvISA
{

/**
 * This function translates the 3-bit value of vlmul bits to the corresponding
 * lmul value as specified in RVV 1.0 spec p11-12 chapter 3.4.2.
 *
 * I.e.,
 * vlmul = -3 -> LMUL = 1/8
 * vlmul = -2 -> LMUL = 1/4
 * vlmul = -1 -> LMUL = 1/2
 * vlmul = 0 -> LMUL = 1
 * vlmul = 1 -> LMUL = 2
 * vlmul = 2 -> LMUL = 4
 * vlmul = 3 -> LMUL = 8
 *
**/
float
getVflmul(uint32_t vlmul_encoding)
{
    int vlmul = sext<3>(vlmul_encoding & 7);
    float vflmul = vlmul >= 0 ? 1 << vlmul : 1.0 / (1 << -vlmul);
    return vflmul;
}

uint32_t
getVlmax(VTYPE vtype, uint32_t vlen)
{
    uint32_t sew = getSew(vtype.vsew);
    // vlmax is defined in RVV 1.0 spec p12 chapter 3.4.2.
    uint32_t vlmax = (vlen/sew) * getVflmul(vtype.vlmul);
    return vlmax;
}

std::string
VConfOp::generateDisassembly(Addr pc, const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", ";
    if (bit31 && bit30 == 0) {
        ss << registerName(srcRegIdx(0)) << ", " << registerName(srcRegIdx(1));
    } else if (bit31 && bit30) {
        ss << uimm << ", " << generateZimmDisassembly();
    } else {
        ss << registerName(srcRegIdx(0)) << ", " << generateZimmDisassembly();
    }
    return ss.str();
}

std::string
VConfOp::generateZimmDisassembly() const
{
    std::stringstream s;

    // VSETIVLI uses ZIMM10 and VSETVLI uses ZIMM11
    uint64_t zimm = (bit31 && bit30) ? zimm10 : zimm11;

    bool frac_lmul = bits(zimm, 2);
    int sew = 1 << (bits(zimm, 5, 3) + 3);
    int lmul = bits(zimm, 1, 0);
    auto vta = bits(zimm, 6) == 1 ? "ta" : "tu";
    auto vma = bits(zimm, 7) == 1 ? "ma" : "mu";
    s << "e" << sew;
    if (frac_lmul) {
        std::string lmul_str = "";
        switch(lmul){
        case 3:
            lmul_str = "f2";
            break;
        case 2:
            lmul_str = "f4";
            break;
        case 1:
            lmul_str = "f8";
            break;
        default:
            panic("Unsupport fractional LMUL");
        }
        s << ", m" << lmul_str;
    } else {
        s << ", m" << (1 << lmul);
    }
    s << ", " << vta << ", " << vma;
    return s.str();
}

std::string
VectorNonSplitInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", "
        << registerName(srcRegIdx(0));
    if (machInst.vm == 0) ss << ", v0.t";
    return ss.str();
}

std::string VectorArithMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", ";
    if (machInst.funct3 == 0x3) {
        // OPIVI
      ss  << registerName(srcRegIdx(0)) << ", " << machInst.vecimm;
    } else {
      ss  << registerName(srcRegIdx(1)) << ", " << registerName(srcRegIdx(0));
    }
    if (machInst.vm == 0) ss << ", v0.t";
    return ss.str();
}

std::string VectorArithMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", ";
    if (machInst.funct3 == 0x3) {
        // OPIVI
      ss  << registerName(srcRegIdx(0)) << ", " << machInst.vecimm;
    } else {
      ss  << registerName(srcRegIdx(1)) << ", " << registerName(srcRegIdx(0));
    }
    if (machInst.vm == 0) ss << ", v0.t";
    return ss.str();
}

std::string VectorVMUNARY0MicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0));
    if (machInst.vm == 0) ss << ", v0.t";
    return ss.str();
}

std::string VectorVMUNARY0MacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0));
    if (machInst.vm == 0) ss << ", v0.t";
    return ss.str();
}

std::string VectorSlideMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    bool is_vi = (machInst.funct3 == 0x3);
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) <<  ", ";
    ss << registerName(srcRegIdx(!is_vi));
    if (numVs2Regs > 1) {
        ss << "-" << registerName(srcRegIdx(!is_vi + numVs2Regs - 1));
    }
    if (is_vi) {
        ss << ", " << machInst.vecimm;
    } else {
        ss << ", " << registerName(srcRegIdx(0));
    }
    if (machInst.vm == 0) ss << ", v0.t";
    return ss.str();
}

std::string VectorSlideMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(vecRegClass[machInst.vd]) << ", "
       << registerName(vecRegClass[machInst.vs2]) << ", ";
    if (machInst.funct3 == 0x3) {
        ss << machInst.vecimm;
    } else if (machInst.funct3 == 0x5) {
        ss << registerName(floatRegClass[machInst.rs1]);
    } else {
        ss << registerName(intRegClass[machInst.rs1]);
    }
    if (machInst.vm == 0) ss << ", v0.t";
    return ss.str();
}

std::string
VectorGatherMacroInst::generateDisassembly(
    Addr pc, const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(vecRegClass[machInst.vd]) << ", "
       << registerName(vecRegClass[machInst.vs2]) << ", ";
    if (machInst.funct3 == 0x3) {
        ss << machInst.vecimm;
    } else if (machInst.funct3 == 0x1) {
        ss << registerName(intRegClass[machInst.rs1]);
    } else {
        ss << registerName(vecRegClass[machInst.vs1]);
    }
    if (machInst.vm == 0) {
        ss << ", v0.t";
    }
    return ss.str();
}

std::string
VectorGatherMicroInst::generateDisassembly(
    Addr pc, const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", ";
    ss << registerName(srcRegIdx(0));
    if (numVs2Regs > 1) {
        ss << "-" << registerName(srcRegIdx(numVs2Regs - 1));
    }
    ss << ", " << registerName(srcRegIdx(numVs2Regs));
    if (numVs1Regs > 1) {
        ss << "-" << registerName(srcRegIdx(numVs2Regs + numVs1Regs - 1));
    }
    if (machInst.vm == 0) {
        ss << ", v0.t";
    }
    return ss.str();
}

std::string
VectorNarrowingMacroInst::generateDisassembly(
    Addr pc, const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(vecRegClass[machInst.vd]) << ", "
       << registerName(vecRegClass[machInst.vs2]);
    if (machInst.funct3 == 0x3) { // OPIVI
        ss << ", " << machInst.vecimm;
    } else if (machInst.funct3 == 0x4) { // OPIVX
        ss << ", " << registerName(intRegClass[machInst.rs1]);
    } else if (machInst.funct3 == 0x0) { // OPIVV
        ss << ", " << registerName(vecRegClass[machInst.vs1]);
    }
    if (machInst.vm == 0) {
        ss << ", v0.t";
    }
    return ss.str();
}

std::string
VectorNarrowingMicroInst::generateDisassembly(
    Addr pc, const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", ";
    ss << registerName(srcRegIdx(0));
    if (numVs2Regs > 1) {
        ss << "-" << registerName(srcRegIdx(numVs2Regs - 1));
    }
    if (machInst.funct3 == 0x3) { // OPIVI
        ss << ", " << machInst.vecimm;
    } else if (machInst.funct3 == 0x4 ||
               machInst.funct3 == 0x0) { // OPIVX, OPIVV
        ss << ", " << registerName(srcRegIdx(numVs2Regs));
    }
    if (machInst.vm == 0) {
        ss << ", v0.t";
    }
    return ss.str();
}

std::string VleMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    unsigned vlenb = vlen >> 3;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", "
       << vlenb * microIdx << '(' << registerName(srcRegIdx(0)) << ')' << ", "
       << registerName(srcRegIdx(1));
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string VlWholeMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    unsigned vlenb = vlen >> 3;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", "
       << vlenb * microIdx << '(' << registerName(srcRegIdx(0)) << ')';
    return ss.str();
}

std::string VseMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    unsigned vlenb = vlen >> 3;
    ss << mnemonic << ' ' << registerName(srcRegIdx(1)) << ", "
       << vlenb * microIdx  << '(' << registerName(srcRegIdx(0)) << ')';
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string VsWholeMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    unsigned vlenb = vlen >> 3;
    ss << mnemonic << ' ' << registerName(srcRegIdx(1)) << ", "
       << vlenb * microIdx << '(' << registerName(srcRegIdx(0)) << ')';
    return ss.str();
}

std::string VleMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')';
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string VlWholeMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')';
    return ss.str();
}

std::string VseMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(srcRegIdx(1)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')';
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string VsWholeMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(srcRegIdx(1)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')';
    return ss.str();
}

std::string VlElementMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')';
    if (has_rs2) {
        ss << ", " << registerName(srcRegIdx(1));
    }
    if (!machInst.vm)
        ss << ", v0.t";
    return ss.str();
}

std::string VlElementMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')';
    if (has_rs2) {
        ss << ", " << registerName(srcRegIdx(1));
    }
    if (microIdx != 0 || machInst.vtype8.vma == 0 || machInst.vtype8.vta == 0)
        ss << ", " << registerName(srcRegIdx(has_rs2 ? 2 : 1));
    if (!machInst.vm)
        ss << ", v0.t";
    return ss.str();
}

std::string VsElementMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(srcRegIdx(has_rs2 ? 2 : 1))
        << ", " << '(' << registerName(srcRegIdx(0)) << ')';
    if (has_rs2) {
        ss << ", " << registerName(srcRegIdx(1));
    }
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string VsElementMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(srcRegIdx(2)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')';
    if (has_rs2) {
        ss << ", " << registerName(srcRegIdx(1));
    }
    if (microIdx != 0 || machInst.vtype8.vma == 0 || machInst.vtype8.vta == 0)
        ss << ", " << registerName(srcRegIdx(has_rs2 ? 2 : 1));
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string VlIndexMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", "
        << '(' << registerName(srcRegIdx(0)) << "),"
        << registerName(srcRegIdx(1));
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string VlIndexMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' '
        << registerName(destRegIdx(0)) << "[" << uint16_t(vdElemIdx) << "], "
        << '(' << registerName(srcRegIdx(0)) << "), "
        << registerName(srcRegIdx(1)) << "[" << uint16_t(vs2ElemIdx) << "]";
    if (microIdx != 0 || machInst.vtype8.vma == 0 || machInst.vtype8.vta == 0)
        ss << ", " << registerName(srcRegIdx(2));
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string VsIndexMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(srcRegIdx(2)) << ", "
        << '(' << registerName(srcRegIdx(0)) << "),"
        << registerName(srcRegIdx(1));
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string VsIndexMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' '
        << registerName(srcRegIdx(2)) << "[" << uint16_t(vs3ElemIdx) << "], "
        << '(' << registerName(srcRegIdx(0)) << "), "
        << registerName(srcRegIdx(1)) << "[" << uint16_t(vs2ElemIdx) << "]";
    if (!machInst.vm) ss << ", v0.t";
    return ss.str();
}

std::string
VectorUnaryMacroInst::generateDisassembly(
    Addr pc, const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", "
       << registerName(srcRegIdx(0));
    if (!machInst.vm) {
        ss << ", v0.t";
    }
    return ss.str();
}

std::string
VectorUnaryMicroInst::generateDisassembly(
    Addr pc, const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", "
       << registerName(srcRegIdx(0));
    if (!machInst.vm) {
        ss << ", v0.t";
    }
    return ss.str();
}

std::string
VMvWholeMacroInst::generateDisassembly(Addr pc,
    const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " <<
        registerName(srcRegIdx(1));
    return ss.str();
}

std::string
VMvWholeMicroInst::generateDisassembly(Addr pc,
    const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " <<
        registerName(srcRegIdx(1));
    return ss.str();
}

VMaskMergeMicroInst::VMaskMergeMicroInst(ExtMachInst extMachInst,
    uint8_t _dstReg, uint8_t _numSrcs, uint32_t _elen, uint32_t _vlen,
    size_t _elemSize)
    : VectorArithMicroInst("vmask_mv_micro", extMachInst,
                            SimdAddOp, 0, 0, _elen, _vlen),
      elemSize(_elemSize)
{
    setRegIdxArrays(
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::destRegIdxArr));

    _numSrcRegs = 0;
    _numDestRegs = 0;

    setDestRegIdx(_numDestRegs++, vecRegClass[_dstReg]);
    _numTypedDestRegs[VecRegClass]++;
    for (uint8_t i=0; i<_numSrcs; i++) {
        setSrcRegIdx(_numSrcRegs++, vecRegClass[VecMemInternalReg0 + i]);
    }
}

Fault
VMaskMergeMicroInst::execute(ExecContext* xc,
    trace::InstRecord* traceData) const
{
    vreg_t& tmp_d0 = *(vreg_t *)xc->getWritableRegOperand(this, 0);
    auto Vd = tmp_d0.as<uint8_t>();
    uint32_t vlenb = vlen >> 3;
    const uint32_t elems_per_vreg = vlenb / elemSize;

    vreg_t tmp_s;
    for (uint8_t i = 0; i < this->_numSrcRegs; i++) {
        xc->getRegOperand(this, i, &tmp_s);
        auto s = tmp_s.as<uint8_t>();
        if (elems_per_vreg < 8) {
            const uint32_t m = (1 << elems_per_vreg) - 1;
            const uint32_t mask = m << (i * elems_per_vreg % 8);
            // clr & ext bits
            Vd[(i * elems_per_vreg) / 8] &= ~mask;
            Vd[(i * elems_per_vreg) / 8] |= s[(i * elems_per_vreg) / 8] & mask;
        } else {
            const uint32_t byte_offset = elems_per_vreg / 8;
            memcpy(Vd + i * byte_offset, s + i * byte_offset, byte_offset);
        }
    }

    // Handle tail: mask-producing instructions are always tail-agnostic.
    // We treat agnostic as 1s.
    uint32_t vl = machInst.vl;
    for (uint32_t i = vl; i < vlen; ++i) {
        Vd[i / 8] |= (1 << (i % 8));
    }

    if (traceData) {
        traceData->setData(vecRegClass, &tmp_d0);
    }
    return NoFault;
}

std::string
VMaskMergeMicroInst::generateDisassembly(Addr pc,
    const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0));
    for (uint8_t i = 0; i < this->_numSrcRegs; i++) {
        ss << ", " << registerName(srcRegIdx(i));
    }
    unsigned vlenb = vlen >> 3;
    ss << ", offset:" << vlenb / elemSize;
    return ss.str();
}

Fault
VxsatMicroInst::execute(ExecContext* xc, trace::InstRecord* traceData) const
{
    if (*vxsat) {
        xc->setMiscReg(MISCREG_VXSAT, *vxsat);
        auto vcsr = xc->readMiscReg(MISCREG_VCSR);
        xc->setMiscReg(MISCREG_VCSR, ((vcsr & ~1) | *vxsat));
    }
    return NoFault;
}

std::string
VxsatMicroInst::generateDisassembly(Addr pc,
    const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << "VXSAT" << ", " << (*vxsat ? "0x1" : "0x0");
    return ss.str();
}

VlFFTrimVlMicroOp::VlFFTrimVlMicroOp(ExtMachInst _machInst, uint32_t _microVl,
                                     uint32_t _microIdx, uint32_t _elen,
                                     uint32_t _vlen)
    : VectorMicroInst("vlff_trimvl_v_micro", _machInst, SimdConfigOp, _microVl,
                      _microIdx, _elen, _vlen)
{
    setRegIdxArrays(
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
        nullptr
    );

    // Depend on all load micro-ops via the pinned fault-only-first status
    // vector register.
    if (microIdx > 0) {
        setSrcRegIdx(_numSrcRegs++, vecRegClass[VecFoFInternalReg]);
    }

    this->flags[IsControl] = true;
    this->flags[IsIndirectControl] = true;
    this->flags[IsInteger] = true;
    this->flags[IsUncondControl] = true;
}

uint32_t
VlFFTrimVlMicroOp::calcVl(const vreg_t &fof_reg) const
{
    uint32_t vl = 0;
    auto fof_slots = fof_reg.as<uint64_t>();
    for (uint32_t i = 0; i < microIdx; i++) {
        vl += unpackVlFFFaultIdx(fof_slots[i]);
        if (unpackVlFFTrimVl(fof_slots[i])) {
            break;
        }
    }
    // Count only complete segments in the contiguous raw-slot prefix.
    return vl / (machInst.nf + 1);
}

Fault
VlFFTrimVlMicroOp::execute(ExecContext *xc, trace::InstRecord *traceData) const
{
    auto tc = xc->tcBase();
    bool set_dirty = false;
    bool check_vill = false;
    Fault update_fault = updateVPUStatus(xc, machInst, set_dirty, check_vill);
    if (update_fault != NoFault) { return update_fault; }

    PCState pc;
    set(pc, xc->pcState());

    uint32_t new_vl = 0;
    if (microIdx > 0) {
        vreg_t fof_reg;
        xc->getRegOperand(this, 0, &fof_reg);
        new_vl = calcVl(fof_reg);
    }

    tc->setMiscReg(MISCREG_VSTART, 0);

    RegVal final_val = new_vl;
    if (traceData) {
        traceData->setData(miscRegClass, final_val);
    }

    pc.vl(new_vl);
    pc.new_vconf(true);
    xc->pcState(pc);

    return NoFault;
}

std::unique_ptr<PCStateBase>
VlFFTrimVlMicroOp::branchTarget(ThreadContext *tc) const
{
    PCStateBase *pc_ptr = tc->pcState().clone();

    uint32_t new_vl = 0;
    if (microIdx > 0) {
        vreg_t fof_reg;
        tc->getReg(vecRegClass[VecFoFInternalReg], &fof_reg);
        new_vl = calcVl(fof_reg);
    }

    pc_ptr->as<PCState>().vl(new_vl);
    return std::unique_ptr<PCStateBase>{pc_ptr};
}

std::string
VlFFTrimVlMicroOp::generateDisassembly(Addr pc,
    const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << " vl";
    return ss.str();
}

namespace
{

/**
 * Shared fault-only-first handling for the RISC-V unit-stride (vle*ff) and
 * segmented (vlseg*ff) fault-only-first loads.
 *
 * Per the RVV spec such an access only traps when element 0 faults.  If a
 * later element faults the trap is suppressed and vl is trimmed down to the
 * leading elements that loaded cleanly.  Each load micro-op records its
 * per-execution {faultIdx, trimVl} in its slot of the pinned internal
 * VecFoFInternalReg destination register, and the trailing VlFFTrimVlMicroOp
 * reads that register to compute the new vl.
 *
 * This runs from StaticInst::handleMemFault() so that it is applied both when
 * the fault is returned synchronously (atomic/O3/minor CPU) and when it is
 * delivered asynchronously after translation (timing CPU).
 *
 * @param fault        Fault raised by the memory access.
 * @param vaddr        Virtual address the access was initiated at, i.e. the
 *                     EA of element 0 of this microop.
 * @param elem_offset  Offset of this microop in raw EEW slots relative to
 *                     the start of the entire access.
 * @param micro_vl     Number of elements this microop covers.
 * @param eew_bytes    Size of a single element in bytes.
 * @param num_fields   Number of fields per segment; 1 for unit-stride loads.
 * @param fof_slot_idx Slot index for this microop in VecFoFInternalReg.
 * @param inst         The load microop writing VecFoFInternalReg as dest 1.
 * @param xc           Execution context for this dynamic instruction.
 * @return NoFault if the fault was suppressed, otherwise the original fault.
 */
Fault
faultOnlyFirstTrim(const Fault &fault, Addr vaddr, uint32_t elem_offset,
                   uint32_t micro_vl, uint64_t eew_bytes, uint32_t num_fields,
                   uint32_t fof_slot_idx, const StaticInst *inst,
                   ExecContext *xc)
{
    if (fault == NoFault) {
        return NoFault;
    }

    assert(xc != nullptr);
    Addr fault_addr;
    if (getFaultVAddr(fault, fault_addr)) {
        assert(fault_addr >= vaddr);
        // Clamp to this access's slot count so an out-of-range fault
        // address cannot inflate vl.
        const uint32_t fault_idx =
            std::min<uint64_t>((fault_addr - vaddr) / eew_bytes, micro_vl);
        // All fields of a segment belong to the same architectural element.
        if ((elem_offset + fault_idx) / num_fields != 0) {
            auto &fof_reg =
                *static_cast<vreg_t *>(xc->getWritableRegOperand(inst, 1));
            fof_reg.as<uint64_t>()[fof_slot_idx] =
                packVlFFSlot(fault_idx, true);
            return NoFault;
        }
    }
    return fault;
}

} // anonymous namespace

Fault
VleMicroInst::handleMemFault(const Fault &fault, Addr vaddr,
                             ExecContext *xc) const
{
    // Only fault-only-first loads may suppress a fault; every other
    // unit-stride load must take the fault normally.
    if (opClass() != SimdUnitStrideFaultOnlyFirstLoadOp) {
        return fault;
    }

    return faultOnlyFirstTrim(
        fault, vaddr, microIdx * (vlen / width_EEW(machInst.width)), microVl,
        width_EEW(machInst.width) / 8, 1, microIdx, this, xc);
}

void
VleMicroInst::initFoFSlot(ExecContext *xc) const
{
    if (opClass() != SimdUnitStrideFaultOnlyFirstLoadOp) {
        return;
    }
    assert(xc != nullptr);
    auto &fof_reg = *static_cast<vreg_t *>(xc->getWritableRegOperand(this, 1));
    fof_reg.as<uint64_t>()[microIdx] = packVlFFSlot(microVl, false);
}

uint32_t
VleMicroInst::readFoFFaultIdx(ExecContext *xc) const
{
    if (opClass() != SimdUnitStrideFaultOnlyFirstLoadOp) {
        return microVl;
    }
    const auto &fof_reg =
        *static_cast<const vreg_t *>(xc->getWritableRegOperand(this, 1));
    return unpackVlFFFaultIdx(fof_reg.as<uint64_t>()[microIdx]);
}

Fault
VlSegMicroInst::handleMemFault(const Fault &fault, Addr vaddr,
                               ExecContext *xc) const
{
    if (opClass() != SimdUnitStrideSegmentedFaultOnlyFirstLoadOp) {
        return fault;
    }

    return faultOnlyFirstTrim(fault, vaddr, elemOffset, microVl,
                              width_EEW(machInst.width) / 8, numFields,
                              fofSlotIdx, this, xc);
}

void
VlSegMicroInst::initFoFSlot(ExecContext *xc) const
{
    if (opClass() != SimdUnitStrideSegmentedFaultOnlyFirstLoadOp) {
        return;
    }
    assert(xc != nullptr);
    auto &fof_reg = *static_cast<vreg_t *>(xc->getWritableRegOperand(this, 1));
    fof_reg.as<uint64_t>()[fofSlotIdx] = packVlFFSlot(microVl, false);
}

uint32_t
VlSegMicroInst::readFoFFaultIdx(ExecContext *xc) const
{
    if (opClass() != SimdUnitStrideSegmentedFaultOnlyFirstLoadOp) {
        return microVl;
    }
    const auto &fof_reg =
        *static_cast<const vreg_t *>(xc->getWritableRegOperand(this, 1));
    return unpackVlFFFaultIdx(fof_reg.as<uint64_t>()[fofSlotIdx]);
}

std::string VlSegMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')' <<
        ", " << registerName(srcRegIdx(1));
    if (!machInst.vm)
        ss << ", v0.t";
    return ss.str();
}

std::string VlSegMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')' <<
        ", "<< registerName(srcRegIdx(1));
    if (microIdx != 0 || machInst.vtype8.vma == 0 || machInst.vtype8.vta == 0)
        ss << ", " << registerName(srcRegIdx(2));
    if (!machInst.vm)
        ss << ", v0.t";
    return ss.str();
}

VlSegDeIntrlvMicroInst::VlSegDeIntrlvMicroInst(ExtMachInst extMachInst,
                        uint32_t _micro_vl, uint32_t _dstReg,
                        uint32_t _numSrcs, uint32_t _microIdx,
                        uint32_t _numMicroops, uint32_t _field, uint32_t _elen,
                        uint32_t _vlen, uint32_t _sizeOfElement)
    : VectorArithMicroInst("vlseg_deintrlv_micro", extMachInst,
                            SimdAddOp, 0, 0, _elen, _vlen)
{
    setRegIdxArrays(
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::destRegIdxArr));

    _numSrcRegs = 0;
    _numDestRegs = 0;
    numSrcs = _numSrcs;
    numMicroops = _numMicroops;
    field =_field;
    sizeOfElement = _sizeOfElement;
    microIdx = _microIdx;
    micro_vl = _micro_vl;

    setDestRegIdx(_numDestRegs++, vecRegClass[_dstReg]);
    _numTypedDestRegs[VecRegClass]++;
    for (uint32_t i=0; i < _numSrcs; i++) {
        uint32_t index = VecMemInternalReg0 + i + (microIdx * _numSrcs);
        setSrcRegIdx(_numSrcRegs++, vecRegClass[index]);
    }

    if (!extMachInst.vtype8.vta
        || (!extMachInst.vm && !extMachInst.vtype8.vma)) {
        oldDstIdx = _numSrcRegs;
        setSrcRegIdx(_numSrcRegs++, destRegIdxArr[0]);
    }
    if (!extMachInst.vm) {
        vmsrcIdx = _numSrcRegs;
        setSrcRegIdx(_numSrcRegs++, vecRegClass[0]);
    }
}

Fault
VlSegDeIntrlvMicroInst::execute(ExecContext* xc, trace::InstRecord* traceData) const
{
    vreg_t& tmp_d0 = *(vreg_t *)xc->getWritableRegOperand(this, 0);
    auto Vd = tmp_d0.as<uint8_t>();
    const uint32_t elems_per_vreg = micro_vl;
    vreg_t tmp_s;
    auto s = tmp_s.as<uint8_t>();
    uint32_t elem = 0;
    uint32_t index = field;

    vreg_t tmp_v0;
    uint8_t *v0;
    if (!machInst.vm) {
        xc->getRegOperand(this, vmsrcIdx, &tmp_v0);
        v0 = tmp_v0.as<uint8_t>();
    }

    const size_t micro_vlmax = vlen / width_EEW(machInst.width);

    if (!machInst.vtype8.vta || (!machInst.vm && !machInst.vtype8.vma)) {
        RiscvISA::vreg_t old_vd;
        xc->getRegOperand(this, oldDstIdx, &old_vd);
        tmp_d0 = old_vd;
    } else {
        tmp_d0.set(0xff);
    }

    for (uint32_t i = 0; i < numSrcs; i++) {
        xc->getRegOperand(this, i, &tmp_s);
        s = tmp_s.as<uint8_t>();

        while (index < (i + 1) * elems_per_vreg)
        {
            size_t ei = elem + micro_vlmax * microIdx;
            if (machInst.vm || elem_mask(v0, ei)) {
                memcpy(Vd + (elem * sizeOfElement),
                       s + ((index % elems_per_vreg) * sizeOfElement),
                       sizeOfElement);
            }
            index += numSrcs;
            elem++;
        }
    }

    if (traceData) {
        traceData->setData(vecRegClass, &tmp_d0);
    }
    return NoFault;
}

std::string
VlSegDeIntrlvMicroInst::generateDisassembly(Addr pc, const loader::SymbolTable *symtab)
    const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0));
    for (uint8_t i = 0; i < this->_numSrcRegs; i++) {
        ss << ", " << registerName(srcRegIdx(i));
    }
    ss << ", field: " << field;
    return ss.str();
}

std::string VsSegMacroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(srcRegIdx(1)) << ", " << '('
       << registerName(srcRegIdx(0)) << ')';
    if (!machInst.vm)
        ss << ", v0.t";
    return ss.str();
}

std::string VsSegMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " <<
        '(' << registerName(srcRegIdx(0)) << ')' <<
        ", "<< registerName(srcRegIdx(1));
    if (!machInst.vm)
        ss << ", v0.t";
    return ss.str();
}

VsSegIntrlvMicroInst::VsSegIntrlvMicroInst(ExtMachInst extMachInst,
                        uint32_t _micro_vl, uint32_t _dstReg,
                        uint32_t _numSrcs, uint32_t _microIdx,
                        uint32_t _numMicroops, uint32_t _field, uint32_t _elen,
                        uint32_t _vlen, uint32_t _sizeOfElement)
    : VectorArithMicroInst("vsseg_reintrlv_micro", extMachInst,
                            SimdAddOp, 0, 0, _elen, _vlen)
{
    setRegIdxArrays(
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::destRegIdxArr));

    _numSrcRegs = 0;
    _numDestRegs = 0;
    numSrcs = _numSrcs;
    numMicroops = _numMicroops;
    field =_field;
    sizeOfElement = _sizeOfElement;
    microIdx = _microIdx;
    micro_vl = _micro_vl;

    setDestRegIdx(_numDestRegs++, vecRegClass[VecMemInternalReg0 + field +
        (_microIdx * numSrcs)]);

    _numTypedDestRegs[VecRegClass]++;
    for (uint8_t i=0; i<_numSrcs; i++) {
        setSrcRegIdx(_numSrcRegs++, vecRegClass[_dstReg + (i * numMicroops) +
            (microIdx)]);
    }
}

Fault
VsSegIntrlvMicroInst::execute(ExecContext* xc,
    trace::InstRecord* traceData) const
{
    const uint32_t elems_per_vreg = micro_vl;
    vreg_t& tmp_d0 = *(vreg_t *)xc->getWritableRegOperand(this, 0);
    auto Vd = tmp_d0.as<uint8_t>();

    vreg_t tmp_s;
    auto s = tmp_s.as<uint8_t>();
    xc->getRegOperand(this, 0, &tmp_s);
    s = tmp_s.as<uint8_t>();

    uint32_t indexVd = 0;
    uint32_t srcReg = (field * elems_per_vreg) % numSrcs;
    uint32_t indexs = (field * elems_per_vreg) / numSrcs;

    while (indexVd < elems_per_vreg) {
        xc->getRegOperand(this, srcReg, &tmp_s);
        s = tmp_s.as<uint8_t>();

        memcpy(Vd + (indexVd * sizeOfElement),
                    s + (indexs * sizeOfElement),
                    sizeOfElement);

        indexVd++;
        srcReg++;
        if (srcReg >= numSrcs) {
            srcReg = 0;
            indexs++;
        }
    }

    if (traceData) {
        traceData->setData(vecRegClass, &tmp_d0);
    }
    return NoFault;
}

std::string
VsSegIntrlvMicroInst::generateDisassembly(Addr pc,
    const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0));
    for (uint8_t i = 0; i < this->_numSrcRegs; i++) {
        ss << ", " << registerName(srcRegIdx(i));
    }
    ss << ", field: " << field;
    return ss.str();
}

VCpyVsMicroInst::VCpyVsMicroInst(ExtMachInst _machInst, uint32_t _microIdx,
                                 uint8_t _vsRegIdx, uint32_t _elen,
                                 uint32_t _vlen)
    : VectorArithMicroInst("vcpyvs_v_micro", _machInst, SimdMiscOp, 0,
                           _microIdx, _elen, _vlen)
{
    setRegIdxArrays(
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::destRegIdxArr));

    _numSrcRegs = 0;
    _numDestRegs = 0;
    setDestRegIdx(_numDestRegs++, vecRegClass[VecMemInternalReg0 + _microIdx]);
    _numTypedDestRegs[VecRegClass]++;
    setSrcRegIdx(_numSrcRegs++, vecRegClass[_vsRegIdx + _microIdx]);
}

Fault
VCpyVsMicroInst::execute(ExecContext* xc, trace::InstRecord* traceData) const
{
    bool set_dirty = true;
    bool check_vill = false;
    Fault update_fault = updateVPUStatus(xc, machInst, set_dirty, check_vill);
    if (update_fault != NoFault) { return update_fault; }

    // copy vector source reg to vtmp
    vreg_t& vtmp = *(vreg_t *)xc->getWritableRegOperand(this, 0);
    vreg_t vs;
    xc->getRegOperand(this, 0, &vs);
    vtmp = vs;

    if (traceData) {
        traceData->setData(vecRegClass, &vtmp);
    }

    return NoFault;
}

std::string
VCpyVsMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", "
       << registerName(srcRegIdx(0));
    return ss.str();
}

VPinVdMicroInst::VPinVdMicroInst(ExtMachInst _machInst, uint32_t _vdRegOffset,
                                 uint32_t _elemGroupIdx, uint32_t _numVdPins,
                                 uint32_t _eewb, uint32_t _elen,
                                 uint32_t _vlen)
    : VectorArithMicroInst("vpinvd_v_micro", _machInst, SimdMiscOp, 0,
                           _elemGroupIdx, _elen, _vlen),
      vdRegOffset(_vdRegOffset),
      eewb(_eewb)
{
    setRegIdxArrays(
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::destRegIdxArr));

    _numSrcRegs = 0;
    _numDestRegs = 0;
    setDestRegIdx(_numDestRegs++, vecRegClass[_machInst.vd + vdRegOffset]);
    _numTypedDestRegs[VecRegClass]++;

    if (!_machInst.vtype8.vta || (!_machInst.vm && !_machInst.vtype8.vma)) {
        setSrcRegIdx(_numSrcRegs++, vecRegClass[_machInst.vd + vdRegOffset]);
    }

    if (!_machInst.vm) {
        setSrcRegIdx(_numSrcRegs++, vecRegClass[0]);
    }

    RegId Vd = destRegIdx(0);
    Vd.setNumPinnedWrites(_numVdPins);
    setDestRegIdx(0, Vd);
}

Fault
VPinVdMicroInst::execute(ExecContext* xc, trace::InstRecord* traceData) const
{
    bool set_dirty = true;
    bool check_vill = false;
    Fault update_fault = updateVPUStatus(xc, machInst, set_dirty, check_vill);
    if (update_fault != NoFault) { return update_fault; }

    const uint32_t vl = machInst.vl;
    const uint32_t micro_vlmax = (vlen >> 3) / eewb;
    const uint32_t micro_vl =
        std::min(vl - micro_vlmax * microIdx, micro_vlmax);
    const uint32_t active_bytes = micro_vl * eewb;
    const uint32_t total_bytes = micro_vlmax * eewb;

    vreg_t& vd_container = *(vreg_t *)xc->getWritableRegOperand(this, 0);
    uint8_t* vd = vd_container.as<uint8_t>();

    // tail/mask policy: both undisturbed if one is, 1s if none
    vreg_t old_vd_container;
    uint8_t *old_vd = nullptr;
    if (!machInst.vtype8.vta || (!machInst.vm && !machInst.vtype8.vma)) {
        xc->getRegOperand(this, 0, &old_vd_container);
        old_vd = old_vd_container.as<uint8_t>();
    }

    // apply tail policy
    if (machInst.vtype8.vta && (machInst.vm || machInst.vtype8.vma)) {
        memset(vd + active_bytes, 0xff, total_bytes - active_bytes);
    } else {
        memcpy(vd + active_bytes, old_vd + active_bytes,
               total_bytes - active_bytes);
    }

    // apply mask policy
    if (!machInst.vm) {
        vreg_t v0_container;
        xc->getRegOperand(this, _numSrcRegs - 1, &v0_container);
        uint8_t* v0 = v0_container.as<uint8_t>();

        for (uint32_t i = 0; i < micro_vl; i++) {
            if (!elem_mask(v0, i + microIdx * micro_vlmax)) {
                if (machInst.vtype8.vma && machInst.vtype8.vta) {
                    memset(vd + i * eewb, 0xff, eewb);
                } else {
                    memcpy(vd + i * eewb, old_vd + i * eewb, eewb);
                }
            }
        }
    }

    if (traceData) {
        traceData->setData(vecRegClass, &vd_container);
    }

    return NoFault;
}

std::string
VPinVdMicroInst::generateDisassembly(Addr pc,
        const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", ";

    if (!machInst.vtype8.vta || (!machInst.vm && !machInst.vtype8.vma)) {
        ss << registerName(srcRegIdx(0));
    } else {
        ss << "~0";
    }

    return ss.str();
}

} // namespace RiscvISA
} // namespace gem5
