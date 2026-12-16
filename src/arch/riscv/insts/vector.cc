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
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << "["
       << uint16_t(vdElemIdx) << "], " << '(' << registerName(srcRegIdx(0))
       << "), " << registerName(srcRegIdx(1)) << "[" << uint16_t(vs2ElemIdx)
       << "]";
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
                                         uint8_t _dstReg, uint8_t _numSrcs,
                                         uint32_t _elen, uint32_t _vlen,
                                         size_t _elemSize)
    : VectorArithMicroInst("vmask_mv_micro", extMachInst, SimdAddOp, 0, _elen,
                           _vlen),
      numMaskSrcs(_numSrcs),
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
    for (uint8_t i = 0; i < _numSrcs; i++) {
        setSrcRegIdx(_numSrcRegs++, vecRegClass[VecMemInternalReg0 + i]);
    }
    oldDstIdx = _numSrcRegs;
    setSrcRegIdx(_numSrcRegs++, vecRegClass[_dstReg]);
    addVlVtypeSrcs();
}

Fault
VMaskMergeMicroInst::execute(ExecContext* xc,
    trace::InstRecord* traceData) const
{
    const uint32_t cur_vl = xc->getRegOperand(this, vlSrcIdx);
    vreg_t& tmp_d0 = *(vreg_t *)xc->getWritableRegOperand(this, 0);

    if (cur_vl == 0) {
        xc->getRegOperand(this, oldDstIdx, &tmp_d0);
        if (traceData) {
            traceData->setData(vecRegClass, &tmp_d0);
        }
        return NoFault;
    }

    auto Vd = tmp_d0.as<uint8_t>();
    uint32_t vlenb = vlen >> 3;
    const uint32_t elems_per_vreg = vlenb / elemSize;

    vreg_t tmp_s;
    for (uint8_t i = 0; i < numMaskSrcs; i++) {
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
    for (uint32_t i = cur_vl; i < vlen; ++i) {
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
    for (uint8_t i = 0; i < numMaskSrcs; i++) {
        ss << ", " << registerName(srcRegIdx(i));
    }
    unsigned vlenb = vlen >> 3;
    ss << ", offset:" << vlenb / elemSize;
    return ss.str();
}

VxsatMicroInst::VxsatMicroInst(ExtMachInst extMachInst, uint32_t _numSrcs,
                               uint32_t _elen, uint32_t _vlen)
    : VectorArithMicroInst("vxsat_micro", extMachInst, SimdMiscOp, 0, _elen,
                           _vlen)
{
    setRegIdxArrays(reinterpret_cast<RegIdArrayPtr>(
                        &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
                    nullptr);

    _numSrcRegs = 0;
    _numDestRegs = 0;
    assert(_numSrcs <= 8);
    for (uint32_t i = 0; i < _numSrcs; ++i) {
        setSrcRegIdx(_numSrcRegs++, rmisc_reg::VffTmp(i));
    }
}

Fault
VxsatMicroInst::execute(ExecContext* xc, trace::InstRecord* traceData) const
{
    bool any_sat = false;
    for (int i = 0; i < _numSrcRegs; ++i) {
        if (xc->getRegOperand(this, i)) {
            any_sat = true;
        }
    }
    if (any_sat) {
        xc->setMiscReg(MISCREG_VXSAT, 1);
        auto vcsr = xc->readMiscReg(MISCREG_VCSR);
        xc->setMiscReg(MISCREG_VCSR, (vcsr | 1));
    }
    return NoFault;
}

std::string
VxsatMicroInst::generateDisassembly(Addr pc,
    const loader::SymbolTable *symtab) const
{
    std::stringstream ss;
    ss << mnemonic << ' ' << "VXSAT";
    return ss.str();
}

VlFFTrimVlMicroOp::VlFFTrimVlMicroOp(ExtMachInst _machInst, uint32_t _numLoads,
                                     uint32_t _elen, uint32_t _vlen)
    : VectorMicroInst("vlff_trimvl_v_micro", _machInst, SimdConfigOp, 0, _elen,
                      _vlen),
      numLoads(_numLoads)
{
    setRegIdxArrays(
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::destRegIdxArr));

    _numSrcRegs = 0;
    _numDestRegs = 0;

    setDestRegIdx(_numDestRegs++, rmisc_reg::Vl);
    _numTypedDestRegs[RenameableMiscRegClass]++;

    assert(numLoads <= 8);
    for (uint32_t i = 0; i < numLoads; ++i) {
        setSrcRegIdx(_numSrcRegs++, rmisc_reg::VffTmp(i));
    }
    addVlVtypeSrcs();
}

Fault
VlFFTrimVlMicroOp::execute(ExecContext *xc, trace::InstRecord *traceData) const
{
    const uint32_t cur_vl = xc->getRegOperand(this, vlSrcIdx);
    const VTYPE cur_vtype = xc->getRegOperand(this, vtypeSrcIdx);
    Fault update_fault =
        updateVPUStatus(xc, machInst, cur_vtype, false, false);
    if (update_fault != NoFault) { return update_fault; }

    uint32_t raw_elems = 0;
    bool any_trimmed = false;
    for (uint32_t i = 0; i < numLoads; ++i) {
        uint64_t val = xc->getRegOperand(this, i);
        bool trimmed = (val >> 32) != 0;
        uint32_t loaded = static_cast<uint32_t>(val & 0xffffffffULL);
        raw_elems += loaded;
        if (trimmed) {
            any_trimmed = true;
            break;
        }
    }

    uint32_t new_vl = any_trimmed ? (raw_elems / (machInst.nf + 1)) : cur_vl;

    xc->setMiscReg(MISCREG_VSTART, 0);
    xc->setRegOperand(this, 0, static_cast<RegVal>(new_vl));
    if (traceData) {
        traceData->setData(renameableMiscRegClass,
                           static_cast<RegVal>(new_vl));
    }

    return NoFault;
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

Fault
faultOnlyFirstTrim(const Fault &fault, Addr vaddr, uint32_t elem_offset,
                   uint32_t micro_vl, uint64_t eew_bytes, uint32_t num_fields,
                   ExecContext *xc)
{
    Addr fault_addr;
    if (fault != NoFault && getFaultVAddr(fault, fault_addr)) {
        assert(fault_addr >= vaddr);
        // Clamp to this access's slot count so an out-of-range fault
        // address cannot inflate vl.
        uint32_t fault_idx =
            std::min<uint64_t>((fault_addr - vaddr) / eew_bytes, micro_vl);
        // All fields of a segment belong to the same architectural element.
        if ((elem_offset + fault_idx) / num_fields != 0) {
            if (xc) {
                xc->setMemFaultResult((1ULL << 32) | fault_idx);
            }
            return NoFault;
        }
    }
    return fault;
}

} // anonymous namespace

Fault
VleMicroInst::handleMemFault(const Fault &fault, Addr vaddr, size_t req_size,
                             ExecContext *xc) const
{
    // Only fault-only-first loads may suppress a fault; every other
    // unit-stride load must take the fault normally.
    if (opClass() != SimdUnitStrideFaultOnlyFirstLoadOp) {
        return fault;
    }

    const uint64_t eew_bytes = width_EEW(machInst.width) / 8;
    const uint32_t micro_vl = req_size / eew_bytes;
    return faultOnlyFirstTrim(fault, vaddr,
                              microIdx * (vlen / width_EEW(machInst.width)),
                              micro_vl, eew_bytes, 1, xc);
}

Fault
VlSegMicroInst::handleMemFault(const Fault &fault, Addr vaddr, size_t req_size,
                               ExecContext *xc) const
{
    if (opClass() != SimdUnitStrideSegmentedFaultOnlyFirstLoadOp) {
        return fault;
    }

    const uint64_t eew_bytes = width_EEW(machInst.width) / 8;
    const uint32_t micro_vl = req_size / eew_bytes;
    const uint32_t micro_vlmax = vlen / width_EEW(machInst.width);
    const uint32_t elem_offset =
        microIdx * micro_vlmax * numFields + field * micro_vl;
    return faultOnlyFirstTrim(fault, vaddr, elem_offset, micro_vl, eew_bytes,
                              numFields, xc);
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
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", " << '('
       << registerName(srcRegIdx(0)) << ')' << ", "
       << registerName(srcRegIdx(1));
    if (!machInst.vm)
        ss << ", v0.t";
    return ss.str();
}

VlSegDeIntrlvMicroInst::VlSegDeIntrlvMicroInst(
    ExtMachInst extMachInst, uint32_t _dstReg, uint32_t _numSrcs,
    uint32_t _microIdx, uint32_t _numMicroops, uint32_t _field, uint32_t _elen,
    uint32_t _vlen, uint32_t _sizeOfElement)
    : VectorArithMicroInst("vlseg_deintrlv_micro", extMachInst, SimdAddOp,
                           _microIdx, _elen, _vlen)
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
    field = _field;
    sizeOfElement = _sizeOfElement;

    setDestRegIdx(_numDestRegs++, vecRegClass[_dstReg]);
    _numTypedDestRegs[VecRegClass]++;
    for (uint32_t i = 0; i < _numSrcs; i++) {
        uint32_t index = VecMemInternalReg0 + i + (microIdx * _numSrcs);
        setSrcRegIdx(_numSrcRegs++, vecRegClass[index]);
    }

    oldDstIdx = _numSrcRegs;
    setSrcRegIdx(_numSrcRegs++, destRegIdxArr[0]);
    if (!extMachInst.vm) {
        vmsrcIdx = _numSrcRegs;
        setSrcRegIdx(_numSrcRegs++, vecRegClass[0]);
    }
    addVlVtypeSrcs();
}

Fault
VlSegDeIntrlvMicroInst::execute(ExecContext* xc, trace::InstRecord* traceData) const
{
    const uint32_t cur_vl = xc->getRegOperand(this, vlSrcIdx);
    const VTYPE cur_vtype = xc->getRegOperand(this, vtypeSrcIdx);
    const size_t micro_vlmax = vlen / width_EEW(machInst.width);
    const uint32_t micro_vl = calcMicroVl(cur_vl, this->microIdx, micro_vlmax);

    vreg_t& tmp_d0 = *(vreg_t *)xc->getWritableRegOperand(this, 0);
    auto Vd = tmp_d0.as<uint8_t>();

    if (micro_vl == 0 || !cur_vtype.vta || (!machInst.vm && !cur_vtype.vma)) {
        RiscvISA::vreg_t old_vd;
        xc->getRegOperand(this, oldDstIdx, &old_vd);
        tmp_d0 = old_vd;
    } else {
        tmp_d0.set(0xff);
    }

    if (micro_vl > 0) {
        const uint32_t elems_per_vreg = micro_vl;
        vreg_t tmp_s;
        auto s = tmp_s.as<uint8_t>();
        uint32_t elem = 0;
        uint32_t index = field;

        vreg_t tmp_v0;
        uint8_t *v0 = nullptr;
        if (!machInst.vm) {
            xc->getRegOperand(this, vmsrcIdx, &tmp_v0);
            v0 = tmp_v0.as<uint8_t>();
        }

        for (uint32_t i = 0; i < numSrcs; i++) {
            xc->getRegOperand(this, i, &tmp_s);
            s = tmp_s.as<uint8_t>();

            while (index < (i + 1) * elems_per_vreg) {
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
    for (uint8_t i = 0; i < numSrcs; i++) {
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

VsSegIntrlvMicroInst::VsSegIntrlvMicroInst(
    ExtMachInst extMachInst, uint32_t _dstReg, uint32_t _numSrcs,
    uint32_t _microIdx, uint32_t _numMicroops, uint32_t _field, uint32_t _elen,
    uint32_t _vlen, uint32_t _sizeOfElement)
    : VectorArithMicroInst("vsseg_reintrlv_micro", extMachInst, SimdAddOp,
                           _microIdx, _elen, _vlen)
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
    field = _field;
    sizeOfElement = _sizeOfElement;

    setDestRegIdx(_numDestRegs++, vecRegClass[VecMemInternalReg0 + field +
        (_microIdx * numSrcs)]);

    _numTypedDestRegs[VecRegClass]++;
    for (uint8_t i = 0; i < _numSrcs; i++) {
        setSrcRegIdx(_numSrcRegs++,
                     vecRegClass[_dstReg + (i * numMicroops) + microIdx]);
    }
    addVlVtypeSrcs();
}

Fault
VsSegIntrlvMicroInst::execute(ExecContext* xc,
    trace::InstRecord* traceData) const
{
    const uint32_t cur_vl = xc->getRegOperand(this, vlSrcIdx);
    const size_t micro_vlmax = vlen / width_EEW(machInst.width);
    const uint32_t elems_per_vreg =
        calcMicroVl(cur_vl, this->microIdx, micro_vlmax);

    vreg_t& tmp_d0 = *(vreg_t *)xc->getWritableRegOperand(this, 0);
    auto Vd = tmp_d0.as<uint8_t>();

    if (elems_per_vreg > 0) {
        vreg_t tmp_s;
        auto s = tmp_s.as<uint8_t>();
        uint32_t indexVd = 0;
        uint32_t srcReg = (field * elems_per_vreg) % numSrcs;
        uint32_t indexs = (field * elems_per_vreg) / numSrcs;

        while (indexVd < elems_per_vreg) {
            xc->getRegOperand(this, srcReg, &tmp_s);
            s = tmp_s.as<uint8_t>();

            memcpy(Vd + (indexVd * sizeOfElement),
                   s + (indexs * sizeOfElement), sizeOfElement);

            indexVd++;
            srcReg++;
            if (srcReg >= numSrcs) {
                srcReg = 0;
                indexs++;
            }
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
    for (uint8_t i = 0; i < numSrcs; i++) {
        ss << ", " << registerName(srcRegIdx(i));
    }
    ss << ", field: " << field;
    return ss.str();
}

VCpyVsMicroInst::VCpyVsMicroInst(ExtMachInst _machInst, uint32_t _microIdx,
                                 uint8_t _vsRegIdx, uint32_t _elen,
                                 uint32_t _vlen)
    : VectorArithMicroInst("vcpyvs_v_micro", _machInst, SimdMiscOp, _microIdx,
                           _elen, _vlen)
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
    bool set_dirty = false;
    bool check_vill = false;
    Fault update_fault =
        updateVPUStatus(xc, machInst, VTYPE(0), set_dirty, check_vill);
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

VPinVdMicroInst::VPinVdMicroInst(ExtMachInst _machInst, uint32_t _vdRegIdx,
                                 uint32_t _regGroupIdx, uint32_t _numVdPins,
                                 uint32_t _elemBits, uint32_t _elen,
                                 uint32_t _vlen)
    : VectorArithMicroInst("vpinvd_v_micro", _machInst, SimdMiscOp,
                           _regGroupIdx, _elen, _vlen),
      elemBits(_elemBits)
{
    setRegIdxArrays(
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
        reinterpret_cast<RegIdArrayPtr>(
            &std::remove_pointer_t<decltype(this)>::destRegIdxArr));

    _numSrcRegs = 0;
    _numDestRegs = 0;
    setDestRegIdx(_numDestRegs++, vecRegClass[_vdRegIdx]);
    _numTypedDestRegs[VecRegClass]++;

    oldDstIdx = _numSrcRegs;
    setSrcRegIdx(_numSrcRegs++, vecRegClass[_vdRegIdx]);

    if (!_machInst.vm) {
        vmsrcIdx = _numSrcRegs;
        setSrcRegIdx(_numSrcRegs++, vecRegClass[0]);
    }
    addVlVtypeSrcs();

    RegId Vd = destRegIdx(0);
    Vd.setNumPinnedWrites(_numVdPins);
    setDestRegIdx(0, Vd);
}

Fault
VPinVdMicroInst::execute(ExecContext* xc, trace::InstRecord* traceData) const
{
    const uint32_t cur_vl = xc->getRegOperand(this, vlSrcIdx);
    const VTYPE cur_vtype = xc->getRegOperand(this, vtypeSrcIdx);

    bool set_dirty = (cur_vl > 0);
    bool check_vill = true;
    Fault update_fault =
        updateVPUStatus(xc, machInst, cur_vtype, set_dirty, check_vill);
    if (update_fault != NoFault) { return update_fault; }

    const uint32_t eewb = elemBits >> 3;
    const uint32_t micro_vlmax = vlen / elemBits;
    const uint32_t micro_vl = calcMicroVl(cur_vl, this->microIdx, micro_vlmax);
    const uint32_t active_bytes = micro_vl * eewb;
    const uint32_t total_bytes = micro_vlmax * eewb;

    vreg_t& vd_container = *(vreg_t *)xc->getWritableRegOperand(this, 0);
    uint8_t* vd = vd_container.as<uint8_t>();

    vreg_t old_vd_container;
    xc->getRegOperand(this, oldDstIdx, &old_vd_container);
    uint8_t *old_vd = old_vd_container.as<uint8_t>();

    if (cur_vl == 0) {
        vd_container = old_vd_container;
    } else {
        // apply tail policy
        if (cur_vtype.vta && (machInst.vm || cur_vtype.vma)) {
            memset(vd + active_bytes, 0xff, total_bytes - active_bytes);
        } else {
            memcpy(vd + active_bytes, old_vd + active_bytes,
                   total_bytes - active_bytes);
        }

        // apply mask policy
        if (!machInst.vm) {
            vreg_t v0_container;
            xc->getRegOperand(this, vmsrcIdx, &v0_container);
            uint8_t *v0 = v0_container.as<uint8_t>();

            for (uint32_t i = 0; i < micro_vl; i++) {
                if (!elem_mask(v0, i + microIdx * micro_vlmax)) {
                    if (cur_vtype.vma && cur_vtype.vta) {
                        memset(vd + i * eewb, 0xff, eewb);
                    } else {
                        memcpy(vd + i * eewb, old_vd + i * eewb, eewb);
                    }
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
    ss << mnemonic << ' ' << registerName(destRegIdx(0)) << ", "
       << registerName(srcRegIdx(0));
    return ss.str();
}

} // namespace RiscvISA
} // namespace gem5
