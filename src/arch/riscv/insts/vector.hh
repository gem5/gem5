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

#ifndef __ARCH_RISCV_INSTS_VECTOR_HH__
#define __ARCH_RISCV_INSTS_VECTOR_HH__

#include <string>

#include "arch/riscv/faults.hh"
#include "arch/riscv/insts/static_inst.hh"
#include "arch/riscv/isa.hh"
#include "arch/riscv/regs/misc.hh"
#include "arch/riscv/regs/rmisc.hh"
#include "arch/riscv/utility.hh"
#include "cpu/exec_context.hh"
#include "cpu/static_inst.hh"

namespace gem5
{

namespace RiscvISA
{

float
getVflmul(uint32_t vlmul_encoding);

inline uint32_t
getSew(uint32_t vsew)
{
    assert(vsew <= 3);
    return (8 << vsew);
}

uint32_t
getVlmax(VTYPE vtype, uint32_t vlen);

inline VTYPE
computeNewVtype(RegVal req_vtype_val, uint32_t elen)
{
    VTYPE req_vtype = req_vtype_val;
    float vflmul = getVflmul(req_vtype.vlmul);
    bool new_vill = req_vtype.vsew > 3 ||
                    !(vflmul >= 0.125f && vflmul <= 8.0f) ||
                    bits(req_vtype_val, 63, 8) != 0;
    if (!new_vill) {
        uint32_t sew = getSew(req_vtype.vsew);
        new_vill = (float)sew > std::min(vflmul, 1.0f) * (float)elen;
    }
    if (new_vill) {
        VTYPE ill = 0;
        ill.vill = 1;
        return ill;
    }
    return req_vtype;
}

inline uint32_t
get_emul(uint32_t eew, uint32_t sew, float vflmul, bool is_mask_ldst)
{
    eew = is_mask_ldst ? 1 : eew;
    float vemul = is_mask_ldst ? 1 : (float)eew / sew * vflmul;
    uint32_t emul = vemul < 1 ? 1 : vemul;
    return emul;
}

/**
 * Base class for Vector Config operations
 */
class VConfOp : public RiscvStaticInst
{
  protected:
    uint64_t bit30;
    uint64_t bit31;
    uint64_t zimm10;
    uint64_t zimm11;
    uint64_t uimm;
    uint32_t elen;
    uint32_t vlen;
    VConfOp(const char *mnem, ExtMachInst _extMachInst,
            uint32_t _elen, uint32_t _vlen, OpClass __opClass)
        : RiscvStaticInst(mnem, _extMachInst, __opClass),
          bit30(_extMachInst.bit30), bit31(_extMachInst.bit31),
          zimm10(_extMachInst.zimm_vsetivli),
          zimm11(_extMachInst.zimm_vsetvli),
          uimm(_extMachInst.uimm_vsetivli),
          elen(_elen),
          vlen(_vlen)
    {
        this->flags[IsVector] = true;
    }

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;

    std::string generateZimmDisassembly() const;
};

inline uint8_t checked_vtype(bool vill, uint8_t vtype) {
    panic_if(vill, "vill has been set");
    const uint8_t vsew = bits(vtype, 5, 3);
    panic_if(vsew >= 0b100, "vsew: %#x not supported", vsew);
    const uint8_t vlmul = bits(vtype, 2, 0);
    panic_if(vlmul == 0b100, "vlmul: %#x not supported", vlmul);
    return vtype;
}

inline uint32_t
calcMicroVl(uint32_t cur_vl, uint32_t micro_idx, uint32_t micro_vlmax)
{
    const uint32_t start = micro_idx * micro_vlmax;
    if (cur_vl <= start) {
        return 0;
    }
    return std::min(cur_vl - start, micro_vlmax);
}

class VectorVillInst : public RiscvStaticInst
{
  private:
    RegId srcRegIdxArr[1];
    bool forceIllegal;

  public:
    VectorVillInst(ExtMachInst _machInst, bool _forceIllegal = false)
        : RiscvStaticInst("vill", _machInst, No_OpClass),
          forceIllegal(_forceIllegal)
    {
        setRegIdxArrays(
            reinterpret_cast<RegIdArrayPtr>(&VectorVillInst::srcRegIdxArr),
            nullptr);
        _numSrcRegs = 0;
        _numDestRegs = 0;
        setSrcRegIdx(_numSrcRegs++, rmisc_reg::Vtype);
        this->flags[IsVector] = true;
    }

    Fault
    execute(ExecContext *xc, trace::InstRecord *traceData) const override
    {
        VTYPE cur_vtype = xc->getRegOperand(this, 0);
        Fault fault = updateVPUStatus(xc, machInst, cur_vtype, false, true);
        if (fault != NoFault) {
            return fault;
        }
        if (forceIllegal) {
            return std::make_shared<IllegalInstFault>(
                "Illegal vector instruction configuration", machInst);
        }
        return NoFault;
    }

    std::string
    generateDisassembly(Addr pc,
                        const loader::SymbolTable *symtab) const override
    {
        return mnemonic;
    }
};

class VectorNonSplitInst : public RiscvStaticInst
{
  protected:
    uint8_t vtype;
    uint32_t elen;
    uint32_t vlen;
    int oldDstIdx = -1;
    int vmsrcIdx = -1;
    int vlSrcIdx = -1;
    int vtypeSrcIdx = -1;

    void
    addVlVtypeSrcs()
    {
        vlSrcIdx = _numSrcRegs;
        setSrcRegIdx(_numSrcRegs++, rmisc_reg::Vl);
        vtypeSrcIdx = _numSrcRegs;
        setSrcRegIdx(_numSrcRegs++, rmisc_reg::Vtype);
    }

    VectorNonSplitInst(const char *mnem, ExtMachInst _machInst,
                       OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : RiscvStaticInst(mnem, _machInst, __opClass),
          vtype(_machInst.vtype8),
          elen(_elen),
          vlen(_vlen)
    {
        this->flags[IsVector] = true;
    }

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VectorMacroInst : public RiscvMacroInst
{
  protected:
    uint8_t vtype;
    uint32_t elen;
    uint32_t vlen;
    int oldDstIdx = -1;
    int vmsrcIdx = -1;
    const uint8_t vsew;
    const int8_t vlmul;
    const uint32_t sew;
    const float vflmul;

    VectorMacroInst(const char *mnem, ExtMachInst _machInst, OpClass __opClass,
                    uint32_t _elen, uint32_t _vlen)
        : RiscvMacroInst(mnem, _machInst, __opClass),
          vtype(_machInst.vtype8),
          elen(_elen),
          vlen(_vlen),
          vsew(_machInst.vtype8.vsew),
          vlmul(vtype_vlmul(_machInst.vtype8)),
          sew((8 << vsew)),
          vflmul(vlmul < 0 ? (1.0 / (1 << (-vlmul))) : (1 << vlmul))
    {
        this->flags[IsVector] = true;
    }
};

class VectorMicroInst : public RiscvMicroInst
{
  protected:
    uint32_t microIdx;
    uint8_t vtype;
    uint32_t elen;
    uint32_t vlen;
    int oldDstIdx = -1;
    int vmsrcIdx = -1;
    int vlSrcIdx = -1;
    int vtypeSrcIdx = -1;
    const uint8_t vsew;
    const int8_t vlmul;
    const uint32_t sew;
    const float vflmul;

    void
    addVlVtypeSrcs()
    {
        vlSrcIdx = _numSrcRegs;
        setSrcRegIdx(_numSrcRegs++, rmisc_reg::Vl);
        vtypeSrcIdx = _numSrcRegs;
        setSrcRegIdx(_numSrcRegs++, rmisc_reg::Vtype);
    }

    VectorMicroInst(const char *mnem, ExtMachInst _machInst, OpClass __opClass,
                    uint32_t _microIdx, uint32_t _elen, uint32_t _vlen)
        : RiscvMicroInst(mnem, _machInst, __opClass),
          microIdx(_microIdx),
          vtype(_machInst.vtype8),
          elen(_elen),
          vlen(_vlen),
          vsew(_machInst.vtype8.vsew),
          vlmul(vtype_vlmul(_machInst.vtype8)),
          sew((8 << vsew)),
          vflmul(vlmul < 0 ? (1.0 / (1 << (-vlmul))) : (1 << vlmul))
    {
        this->flags[IsVector] = true;
    }
};

class VectorNopMicroInst : public RiscvMicroInst
{
protected:
  RegId srcRegIdxArr[1];
  const Fault fault;

public:
    VectorNopMicroInst(ExtMachInst _machInst, const Fault &fault = NoFault)
        : RiscvMicroInst("vnop", _machInst, No_OpClass)
        , fault(fault)
    {
        setRegIdxArrays(
            reinterpret_cast<RegIdArrayPtr>(&VectorNopMicroInst::srcRegIdxArr),
            nullptr);
        _numSrcRegs = 0;
        _numDestRegs = 0;
        setSrcRegIdx(_numSrcRegs++, rmisc_reg::Vtype);
    }

    Fault execute(ExecContext* xc, trace::InstRecord* traceData)
        const override
    {
        if (fault != NoFault) {
            return fault;
        }
        VTYPE cur_vtype = xc->getRegOperand(this, 0);
        // This micro-op does not modify vector state, so set_dirty is false.
        // The vector specification allows VS to remain unchanged in this case.
        return updateVPUStatus(xc, machInst, cur_vtype, false, true);
    }

    std::string generateDisassembly(Addr pc, const loader::SymbolTable *symtab)
      const override
    {
        std::stringstream ss;
        ss << mnemonic;
        return ss.str();
    }
};

class VectorArithMicroInst : public VectorMicroInst
{
protected:
  VectorArithMicroInst(const char *mnem, ExtMachInst _machInst,
                       OpClass __opClass, uint32_t _microIdx, uint32_t _elen,
                       uint32_t _vlen)
      : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
  {}

  std::string
  generateDisassembly(Addr pc,
                      const loader::SymbolTable *symtab) const override;
};

class VectorArithMacroInst : public VectorMacroInst
{
  protected:
    VectorArithMacroInst(const char* mnem, ExtMachInst _machInst,
                         OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {
        this->flags[IsVector] = true;
    }
    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VectorVMUNARY0MicroInst : public VectorMicroInst
{
protected:
  VectorVMUNARY0MicroInst(const char *mnem, ExtMachInst _machInst,
                          OpClass __opClass, uint32_t _microIdx,
                          uint32_t _elen, uint32_t _vlen)
      : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
  {}

  std::string
  generateDisassembly(Addr pc,
                      const loader::SymbolTable *symtab) const override;
};

class VectorVMUNARY0MacroInst : public VectorMacroInst
{
  protected:
    VectorVMUNARY0MacroInst(const char* mnem, ExtMachInst _machInst,
                         OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {
        this->flags[IsVector] = true;
    }

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VectorSlideMacroInst : public VectorMacroInst
{
  protected:
    VectorSlideMacroInst(const char* mnem, ExtMachInst _machInst,
                         OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {
        this->flags[IsVector] = true;
    }

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VectorSlideMicroInst : public VectorMicroInst
{
  protected:
    uint8_t numVs2Regs = 0;
    VectorSlideMicroInst(const char *mnem, ExtMachInst _machInst,
                         OpClass __opClass, uint32_t _microIdx, uint32_t _elen,
                         uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VectorGatherMacroInst : public VectorMacroInst
{
  protected:
    VectorGatherMacroInst(const char *mnem, ExtMachInst _machInst,
                          OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {
        this->flags[IsVector] = true;
    }

    std::string
    generateDisassembly(Addr pc,
                        const loader::SymbolTable *symtab) const override;
};

class VectorGatherMicroInst : public VectorMicroInst
{
  protected:
    uint8_t numVs1Regs = 0;
    uint8_t numVs2Regs = 0;
    VectorGatherMicroInst(const char *mnem, ExtMachInst _machInst,
                          OpClass __opClass, uint32_t _microIdx,
                          uint32_t _elen, uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
    {}

    std::string
    generateDisassembly(Addr pc,
                        const loader::SymbolTable *symtab) const override;
};

class VectorNarrowingMacroInst : public VectorMacroInst
{
  protected:
    VectorNarrowingMacroInst(const char *mnem, ExtMachInst _machInst,
                             OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {
        this->flags[IsVector] = true;
    }

    std::string
    generateDisassembly(Addr pc,
                        const loader::SymbolTable *symtab) const override;
};

class VectorNarrowingMicroInst : public VectorMicroInst
{
  protected:
    uint8_t numVs2Regs = 0;
    VectorNarrowingMicroInst(const char *mnem, ExtMachInst _machInst,
                             OpClass __opClass, uint32_t _microIdx,
                             uint32_t _elen, uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
    {}

    std::string
    generateDisassembly(Addr pc,
                        const loader::SymbolTable *symtab) const override;
};

class VectorMemMicroInst : public VectorMicroInst
{
  protected:
    uint32_t offset; // Used to calculate EA.
    Request::Flags memAccessFlags;
    const uint8_t veew;
    const uint32_t eew;

    VectorMemMicroInst(const char *mnem, ExtMachInst _machInst,
                       OpClass __opClass, uint32_t _microIdx, uint32_t _offset,
                       uint32_t _elen, uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen),
          offset(_offset),
          memAccessFlags(0),
          veew(_machInst.width),
          eew(width_EEW(veew))
    {}
};

class VectorMemMacroInst : public VectorMacroInst
{
  protected:
    const uint8_t veew;
    const uint32_t eew;
    VectorMemMacroInst(const char* mnem, ExtMachInst _machInst,
                        OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
        , veew(_machInst.width)
        , eew(width_EEW(veew))
    {}
};

class VleMacroInst : public VectorMemMacroInst
{
  protected:
    VleMacroInst(const char* mnem, ExtMachInst _machInst,
                   OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VseMacroInst : public VectorMemMacroInst
{
  protected:
    VseMacroInst(const char* mnem, ExtMachInst _machInst,
                   OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VleMicroInst : public VectorMicroInst
{
  public:
    // Fault-only-first loads (vle*ff) suppress a fault on any element but
    // the first and trim vl instead; see handleMemFault() in vector.cc.
    Fault handleMemFault(const Fault &fault, Addr vaddr, size_t req_size,
                         ExecContext *xc) const override;

  protected:
    Request::Flags memAccessFlags;

    VleMicroInst(const char *mnem, ExtMachInst _machInst, OpClass __opClass,
                 uint32_t _microIdx, uint32_t _elen, uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
    {
        this->flags[IsLoad] = true;
    }

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VseMicroInst : public VectorMicroInst
{
  protected:
    Request::Flags memAccessFlags;

    VseMicroInst(const char *mnem, ExtMachInst _machInst, OpClass __opClass,
                 uint32_t _microIdx, uint32_t _elen, uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
    {
        this->flags[IsStore] = true;
    }

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VlWholeMacroInst : public VectorMemMacroInst
{
  protected:
    VlWholeMacroInst(const char *mnem, ExtMachInst _machInst,
                     OpClass __opClass, uint32_t _elen, uint32_t _vlen)
      : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {}

    std::string generateDisassembly(
      Addr pc, const loader::SymbolTable *symtab) const override;
};

class VlWholeMicroInst : public VectorMicroInst
{
  protected:
    Request::Flags memAccessFlags;

    VlWholeMicroInst(const char *mnem, ExtMachInst _machInst,
                     OpClass __opClass, uint32_t _microIdx, uint32_t _elen,
                     uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
    {}

    std::string generateDisassembly(
      Addr pc, const loader::SymbolTable *symtab) const override;
};

class VsWholeMacroInst : public VectorMemMacroInst
{
  protected:
    VsWholeMacroInst(const char *mnem, ExtMachInst _machInst,
                     OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VsWholeMicroInst : public VectorMicroInst
{
  protected:
    Request::Flags memAccessFlags;

    VsWholeMicroInst(const char *mnem, ExtMachInst _machInst,
                     OpClass __opClass, uint32_t _microIdx, uint32_t _elen,
                     uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
    {}

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VlElementMacroInst : public VectorMemMacroInst
{
  protected:
    const bool has_rs2;
    VlElementMacroInst(const char* mnem, ExtMachInst _machInst,
                  OpClass __opClass, bool _has_rs2, uint32_t _elen,
                  uint32_t _vlen)
        : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen),
          has_rs2(_has_rs2)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VlElementMicroInst : public VectorMemMicroInst
{
  protected:
    uint32_t regIdx;
    const bool has_rs2;
    VlElementMicroInst(const char *mnem, ExtMachInst _machInst,
                       OpClass __opClass, uint32_t _regIdx, uint32_t _microIdx,
                       uint32_t _offset, bool _has_rs2, uint32_t _elen,
                       uint32_t _vlen)
        : VectorMemMicroInst(mnem, _machInst, __opClass, _microIdx, _offset,
                             _elen, _vlen),
          regIdx(_regIdx),
          has_rs2(_has_rs2)
    {}

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VsElementMacroInst : public VectorMemMacroInst
{
  protected:
    const bool has_rs2;
    VsElementMacroInst(const char* mnem, ExtMachInst _machInst,
                  OpClass __opClass, bool _has_rs2, uint32_t _elen,
                  uint32_t _vlen)
        : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen),
          has_rs2(_has_rs2)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VsElementMicroInst : public VectorMemMicroInst
{
  protected:
    uint32_t regIdx;
    const bool has_rs2;
    VsElementMicroInst(const char *mnem, ExtMachInst _machInst,
                       OpClass __opClass, uint32_t _regIdx, uint32_t _microIdx,
                       uint32_t _offset, bool _has_rs2, uint32_t _elen,
                       uint32_t _vlen)
        : VectorMemMicroInst(mnem, _machInst, __opClass, _microIdx, _offset,
                             _elen, _vlen),
          regIdx(_regIdx),
          has_rs2(_has_rs2)
    {}

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VlIndexMacroInst : public VectorMemMacroInst
{
  protected:
    VlIndexMacroInst(const char* mnem, ExtMachInst _machInst,
                   OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VlIndexMicroInst : public VectorMemMicroInst
{
  protected:
    uint32_t vdRegIdx;
    uint32_t vdElemIdx;
    uint32_t vs2RegIdx;
    uint32_t vs2ElemIdx;
    VlIndexMicroInst(const char *mnem, ExtMachInst _machInst,
                     OpClass __opClass, uint32_t _vdRegIdx,
                     uint32_t _vdElemIdx, uint32_t _vs2RegIdx,
                     uint32_t _vs2ElemIdx, uint32_t _elen, uint32_t _vlen)
        : VectorMemMicroInst(mnem, _machInst, __opClass, 0, 0, _elen, _vlen),
          vdRegIdx(_vdRegIdx),
          vdElemIdx(_vdElemIdx),
          vs2RegIdx(_vs2RegIdx),
          vs2ElemIdx(_vs2ElemIdx)
    {}

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VsIndexMacroInst : public VectorMemMacroInst
{
  protected:
    VsIndexMacroInst(const char* mnem, ExtMachInst _machInst,
                   OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VsIndexMicroInst : public VectorMemMicroInst
{
  protected:
    uint32_t vs3RegIdx;
    uint32_t vs3ElemIdx;
    uint32_t vs2RegIdx;
    uint32_t vs2ElemIdx;
    VsIndexMicroInst(const char *mnem, ExtMachInst _machInst,
                     OpClass __opClass, uint32_t _vs3RegIdx,
                     uint32_t _vs3ElemIdx, uint32_t _vs2RegIdx,
                     uint32_t _vs2ElemIdx, uint32_t _elen, uint32_t _vlen)
        : VectorMemMicroInst(mnem, _machInst, __opClass, 0, 0, _elen, _vlen),
          vs3RegIdx(_vs3RegIdx),
          vs3ElemIdx(_vs3ElemIdx),
          vs2RegIdx(_vs2RegIdx),
          vs2ElemIdx(_vs2ElemIdx)
    {}

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VectorUnaryMacroInst : public VectorArithMacroInst
{
  public:
    using VectorArithMacroInst::VectorArithMacroInst;

    std::string
    generateDisassembly(Addr pc,
                        const loader::SymbolTable *symtab) const override;
};

class VMvWholeMacroInst : public VectorArithMacroInst
{
  protected:
    VMvWholeMacroInst(const char* mnem, ExtMachInst _machInst,
                      OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorArithMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VectorUnaryMicroInst : public VectorArithMicroInst
{
  public:
    using VectorArithMicroInst::VectorArithMicroInst;

    std::string
    generateDisassembly(Addr pc,
                        const loader::SymbolTable *symtab) const override;
};

class VMvWholeMicroInst : public VectorArithMicroInst
{
  protected:
    VMvWholeMicroInst(const char *mnem, ExtMachInst _machInst,
                      OpClass __opClass, uint32_t _microIdx, uint32_t _elen,
                      uint32_t _vlen)
        : VectorArithMicroInst(mnem, _machInst, __opClass, _microIdx, _elen,
                               _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};


class VMaskMergeMicroInst : public VectorArithMicroInst
{
  private:
    RegId srcRegIdxArr[NumVecInternalRegs + 3];
    RegId destRegIdxArr[1];
    uint8_t numMaskSrcs;

  public:
    size_t elemSize;
    VMaskMergeMicroInst(ExtMachInst extMachInst, uint8_t _dstReg,
                        uint8_t _numSrcs, uint32_t _elen, uint32_t _vlen,
                        size_t _elemSize);
    Fault execute(ExecContext *, trace::InstRecord *) const override;
    std::string generateDisassembly(Addr,
        const loader::SymbolTable *) const override;
};

class VxsatMicroInst : public VectorArithMicroInst
{
  private:
    RegId srcRegIdxArr[8];

  public:
    VxsatMicroInst(ExtMachInst extMachInst, uint32_t _numSrcs, uint32_t _elen,
                   uint32_t _vlen);
    Fault execute(ExecContext *, trace::InstRecord *) const override;
    std::string generateDisassembly(Addr, const loader::SymbolTable *)
        const override;
};

class VlFFTrimVlMicroOp : public VectorMicroInst
{
  private:
    RegId srcRegIdxArr[10];
    RegId destRegIdxArr[1];
    uint32_t numLoads;

  public:
    VlFFTrimVlMicroOp(ExtMachInst _machInst, uint32_t _numLoads,
                      uint32_t _elen, uint32_t _vlen);
    Fault execute(ExecContext *, trace::InstRecord *) const override;
    std::string generateDisassembly(Addr, const loader::SymbolTable *)
        const override;
};

class VlSegMacroInst : public VectorMemMacroInst
{
  protected:
    VlSegMacroInst(const char* mnem, ExtMachInst _machInst,
                   OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VlSegMicroInst : public VectorMicroInst
{
  public:
    Fault handleMemFault(const Fault &fault, Addr vaddr, size_t req_size,
                         ExecContext *xc) const override;

  protected:
    Request::Flags memAccessFlags;
    uint8_t regIdx;
    const uint32_t field;
    const uint32_t numFields;

    VlSegMicroInst(const char *mnem, ExtMachInst _machInst, OpClass __opClass,
                   uint32_t _microIdx, uint32_t _numMicroops, uint32_t _field,
                   uint32_t _numFields, uint32_t _elen, uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen),
          field(_field),
          numFields(_numFields)
    {
        this->flags[IsLoad] = true;
    }

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VlSegDeIntrlvMicroInst : public VectorArithMicroInst
{
  private:
    RegId srcRegIdxArr[NumVecInternalRegs + 4];
    RegId destRegIdxArr[1];
    uint32_t numSrcs;
    uint32_t numMicroops;
    uint32_t field;
    uint32_t sizeOfElement;

  public:
    VlSegDeIntrlvMicroInst(ExtMachInst extMachInst, uint32_t _dstReg,
                           uint32_t _numSrcs, uint32_t _microIdx,
                           uint32_t _numMicroops, uint32_t _field,
                           uint32_t _elen, uint32_t _vlen,
                           uint32_t _sizeOfElement);

    Fault execute(ExecContext *, trace::InstRecord *) const override;

    std::string generateDisassembly(Addr,
        const loader::SymbolTable *)  const override;
};

class VsSegMacroInst : public VectorMemMacroInst
{
  protected:
    VsSegMacroInst(const char* mnem, ExtMachInst _machInst,
                   OpClass __opClass, uint32_t _elen, uint32_t _vlen)
        : VectorMemMacroInst(mnem, _machInst, __opClass, _elen, _vlen)
    {}

    std::string generateDisassembly(
            Addr pc, const loader::SymbolTable *symtab) const override;
};

class VsSegMicroInst : public VectorMicroInst
{
  protected:
    Request::Flags memAccessFlags;
    uint8_t regIdx;

    VsSegMicroInst(const char *mnem, ExtMachInst _machInst, OpClass __opClass,
                   uint32_t _microIdx, uint32_t _numMicroops, uint32_t _field,
                   uint32_t _numFields, uint32_t _elen, uint32_t _vlen)
        : VectorMicroInst(mnem, _machInst, __opClass, _microIdx, _elen, _vlen)
    {
        this->flags[IsStore] = true;
    }

    std::string generateDisassembly(
        Addr pc, const loader::SymbolTable *symtab) const override;
};

class VsSegIntrlvMicroInst : public VectorArithMicroInst
{
  private:
    RegId srcRegIdxArr[NumVecInternalRegs + 2];
    RegId destRegIdxArr[1];
    uint32_t numSrcs;
    uint32_t numMicroops;
    uint32_t field;
    uint32_t sizeOfElement;

  public:
    VsSegIntrlvMicroInst(ExtMachInst extMachInst, uint32_t _dstReg,
                         uint32_t _numSrcs, uint32_t _microIdx,
                         uint32_t _numMicroops, uint32_t _field,
                         uint32_t _elen, uint32_t _vlen,
                         uint32_t _sizeOfElement);

    Fault execute(ExecContext *, trace::InstRecord *) const override;

    std::string generateDisassembly(Addr,
        const loader::SymbolTable *)  const override;
};

class VCpyVsMicroInst : public VectorArithMicroInst
{
    private:
        RegId srcRegIdxArr[1];
        RegId destRegIdxArr[1];

    public:
        VCpyVsMicroInst(ExtMachInst _machInst, uint32_t _microIdx,
                        uint8_t _vsRegIdx, uint32_t _elen, uint32_t _vlen);
        Fault execute(ExecContext *, trace::InstRecord *) const override;
        std::string generateDisassembly(
                Addr pc, const loader::SymbolTable *symtab) const override;
};

class VPinVdMicroInst : public VectorArithMicroInst
{
    private:
      RegId srcRegIdxArr[4];
      RegId destRegIdxArr[1];
      uint32_t elemBits;

    public:
      VPinVdMicroInst(ExtMachInst _machInst, uint32_t _vdRegIdx,
                      uint32_t _regGroupIdx, uint32_t _numVdPins,
                      uint32_t _elemBits, uint32_t _elen, uint32_t _vlen);
      Fault execute(ExecContext *, trace::InstRecord *) const override;
      std::string
      generateDisassembly(Addr pc,
                          const loader::SymbolTable *symtab) const override;
};

} // namespace RiscvISA
} // namespace gem5


#endif // __ARCH_RISCV_INSTS_VECTOR_HH__
