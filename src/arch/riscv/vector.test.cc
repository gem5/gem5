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

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "arch/riscv/insts/vector.hh"
#include "arch/riscv/pcstate.hh"
#include "arch/riscv/regs/vector.hh"
#include "cpu/exec_context.hh"
#include "sim/faults.hh"

namespace gem5
{

// Minimal weak stubs so this test links vector.cc without pulling in the full
// ISA / SimObject / Faults graph.
[[gnu::weak]] void
FaultBase::invoke(ThreadContext *tc, const StaticInstPtr &inst)
{}

[[gnu::weak]] const char
    *StaticInstFlags::FlagsStrings[StaticInstFlags::Num_Flags] = {};

namespace RiscvISA
{

namespace
{

class TestAddrFault : public FaultBase
{
  public:
    explicit TestAddrFault(Addr va) : vaddr(va) {}

    FaultName
    name() const override
    {
        return "TestAddrFault";
    }
    void
    invoke(ThreadContext *tc, const StaticInstPtr &inst) override
    {}
    Addr
    getFaultVAddr() const
    {
        return vaddr;
    }

  private:
    Addr vaddr;
};

class TestNonAddrFault : public FaultBase
{
  public:
    FaultName
    name() const override
    {
        return "TestNonAddrFault";
    }
    void
    invoke(ThreadContext *tc, const StaticInstPtr &inst) override
    {}
};

class FakeExecContext : public ExecContext
{
  public:
    vreg_t dstReg;
    vreg_t fofReg;
    PCState pc;
    bool predicate = true;
    bool memAccPredicate = true;

    FakeExecContext()
    {
        dstReg.zero();
        fofReg.zero();
    }

    RegVal
    getRegOperand(const StaticInst *si, int idx) override
    {
        return 0;
    }

    void
    getRegOperand(const StaticInst *si, int idx, void *val) override
    {
        const RegId reg = si->srcRegIdx(idx);
        if (reg == vecRegClass[VecFoFInternalReg]) {
            *static_cast<vreg_t *>(val) = fofReg;
        }
    }

    void *
    getWritableRegOperand(const StaticInst *si, int idx) override
    {
        if (idx == 1) {
            return &fofReg;
        }
        return &dstReg;
    }

    void
    setRegOperand(const StaticInst *si, int idx, RegVal val) override
    {}
    void
    setRegOperand(const StaticInst *si, int idx, const void *val) override
    {}

    RegVal
    readMiscRegOperand(const StaticInst *si, int idx) override
    {
        return 0;
    }
    void
    setMiscRegOperand(const StaticInst *si, int idx, RegVal val) override
    {}
    RegVal
    readMiscReg(int misc_reg) override
    {
        return 0;
    }
    void
    setMiscReg(int misc_reg, RegVal val) override
    {}

    const PCStateBase &
    pcState() const override
    {
        return pc;
    }
    void
    pcState(const PCStateBase &val) override
    {
        set(pc, val);
    }

    Fault
    initiateMemMgmtCmd(Request::Flags flags) override
    {
        return NoFault;
    }
    Fault
    writeMem(uint8_t *data, unsigned int size, Addr addr, Request::Flags flags,
             uint64_t *res, const std::vector<bool> &byte_enable) override
    {
        return NoFault;
    }

    void
    setStCondFailures(unsigned int sc_failures) override
    {}
    unsigned int
    readStCondFailures() const override
    {
        return 0;
    }
    ThreadContext *
    tcBase() const override
    {
        return nullptr;
    }

    bool
    readPredicate() const override
    {
        return predicate;
    }
    void
    setPredicate(bool val) override
    {
        predicate = val;
    }
    bool
    readMemAccPredicate() const override
    {
        return memAccPredicate;
    }
    void
    setMemAccPredicate(bool val) override
    {
        memAccPredicate = val;
    }

    uint64_t
    newHtmTransactionUid() const override
    {
        return 0;
    }
    uint64_t
    getHtmTransactionUid() const override
    {
        return 0;
    }
    bool
    inHtmTransactionalState() const override
    {
        return false;
    }
    uint64_t
    getHtmTransactionalDepth() const override
    {
        return 0;
    }

    void
    demapPage(Addr vaddr, uint64_t asn) override
    {}
    void
    armMonitor(Addr address) override
    {}
    bool
    mwait(PacketPtr pkt) override
    {
        return false;
    }
    void
    mwaitAtomic(ThreadContext *tc) override
    {}
    AddressMonitor *
    getAddrMonitor() override
    {
        return nullptr;
    }
};

class TestVleMicroInst : public VleMicroInst
{
  private:
    RegId srcRegIdxArr[1];
    RegId destRegIdxArr[2];

  public:
    TestVleMicroInst(ExtMachInst mach_inst, OpClass op_class,
                     uint32_t micro_vl, uint32_t micro_idx, uint32_t elen,
                     uint32_t vlen)
        : VleMicroInst("test_vle_micro", mach_inst, op_class, micro_vl,
                       micro_idx, elen, vlen)
    {
        setRegIdxArrays(
            reinterpret_cast<RegIdArrayPtr>(
                &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
            reinterpret_cast<RegIdArrayPtr>(
                &std::remove_pointer_t<decltype(this)>::destRegIdxArr));
        _numSrcRegs = 0;
        _numDestRegs = 0;
        setDestRegIdx(_numDestRegs++, vecRegClass[mach_inst.vd + micro_idx]);
        if (op_class == SimdUnitStrideFaultOnlyFirstLoadOp) {
            setDestRegIdx(_numDestRegs++, vecRegClass[VecFoFInternalReg]);
        }
    }

    Fault
    execute(ExecContext *xc, trace::InstRecord *trace_data) const override
    {
        return NoFault;
    }

    void
    initSlotFor(ExecContext *xc) const
    {
        initFoFSlot(xc);
    }

    uint32_t
    faultIdxFor(ExecContext *xc) const
    {
        return readFoFFaultIdx(xc);
    }
};

class TestVlSegMicroInst : public VlSegMicroInst
{
  private:
    RegId srcRegIdxArr[1];
    RegId destRegIdxArr[2];

  public:
    TestVlSegMicroInst(ExtMachInst mach_inst, OpClass op_class,
                       uint32_t micro_vl, uint32_t micro_idx,
                       uint32_t num_microops, uint32_t field,
                       uint32_t num_fields, uint32_t elen, uint32_t vlen)
        : VlSegMicroInst("test_vlseg_micro", mach_inst, op_class, micro_vl,
                         micro_idx, num_microops, field, num_fields, elen,
                         vlen)
    {
        setRegIdxArrays(
            reinterpret_cast<RegIdArrayPtr>(
                &std::remove_pointer_t<decltype(this)>::srcRegIdxArr),
            reinterpret_cast<RegIdArrayPtr>(
                &std::remove_pointer_t<decltype(this)>::destRegIdxArr));
        _numSrcRegs = 0;
        _numDestRegs = 0;
        setDestRegIdx(
            _numDestRegs++,
            vecRegClass[VecMemInternalReg0 + micro_idx * num_fields + field]);
        if (op_class == SimdUnitStrideSegmentedFaultOnlyFirstLoadOp) {
            setDestRegIdx(_numDestRegs++, vecRegClass[VecFoFInternalReg]);
        }
    }

    Fault
    execute(ExecContext *xc, trace::InstRecord *trace_data) const override
    {
        return NoFault;
    }

    void
    initSlotFor(ExecContext *xc) const
    {
        initFoFSlot(xc);
    }

    uint32_t
    faultIdxFor(ExecContext *xc) const
    {
        return readFoFFaultIdx(xc);
    }
};

ExtMachInst
makeVectorLoadMachInst(uint32_t width, uint32_t nf, uint32_t vl,
                       uint32_t vd = 8)
{
    ExtMachInst inst = 0;
    inst.width = width;
    inst.nf = nf;
    inst.vl = vl;
    inst.vd = vd;
    inst.vm = 1;
    inst.vtype8.vsew = 0;
    inst.vtype8.vlmul = 0;
    return inst;
}

} // anonymous namespace

// Minimal weak stubs so this test links vector.cc without pulling in the full
// ISA / SimObject graph.
[[gnu::weak]] bool
getFaultVAddr(Fault fault, Addr &va)
{
    if (auto *addr_fault = dynamic_cast<TestAddrFault *>(fault.get())) {
        va = addr_fault->getFaultVAddr();
        return true;
    }
    return false;
}

[[gnu::weak]] Fault
updateVPUStatus(ExecContext *xc, ExtMachInst mach_inst, bool set_dirty,
                bool check_vill)
{
    return NoFault;
}

} // namespace RiscvISA
} // namespace gem5

using namespace gem5;
using namespace gem5::RiscvISA;

TEST(RiscvFoFVector, PackUnpackSlot)
{
    const uint32_t cases[] = {0u, 1u, 5u, 16u, 65536u, 0xffffffffu};
    for (uint32_t idx : cases) {
        uint64_t untrimmed = packVlFFSlot(idx, false);
        EXPECT_EQ(unpackVlFFFaultIdx(untrimmed), idx);
        EXPECT_FALSE(unpackVlFFTrimVl(untrimmed));

        uint64_t trimmed = packVlFFSlot(idx, true);
        EXPECT_EQ(unpackVlFFFaultIdx(trimmed), idx);
        EXPECT_TRUE(unpackVlFFTrimVl(trimmed));
        EXPECT_NE(trimmed, untrimmed);
    }
}

TEST(RiscvFoFVector, InternalRegLayout)
{
    // VlSeg/VsSeg rely on NumVecInternalRegs == 8 for EMUL * NFIELDS checks.
    EXPECT_EQ(NumVecInternalRegs, 8u);
    EXPECT_EQ(VecFoFInternalReg, NumVecStandardRegs + NumVecInternalRegs);
    EXPECT_EQ(NumVecRegs, VecFoFInternalReg + 1);
    EXPECT_EQ(vecRegClass.numRegs(), NumVecRegs);
    EXPECT_EQ(VecRegNames[VecFoFInternalReg], "vtmp_fof");
}

TEST(RiscvFoFVector, TrimVlMicroOpSources)
{
    ExtMachInst zero_vl = makeVectorLoadMachInst(0b000, 0, 0);
    VlFFTrimVlMicroOp trim_zero(zero_vl, 0, 0, 64, 128);
    EXPECT_EQ(trim_zero.numSrcRegs(), 0);
    EXPECT_EQ(trim_zero.numDestRegs(), 0);

    ExtMachInst multi_vl = makeVectorLoadMachInst(0b000, 0, 64);
    VlFFTrimVlMicroOp trim_four(multi_vl, 64, 4, 64, 128);
    EXPECT_EQ(trim_four.numSrcRegs(), 1);
    EXPECT_EQ(trim_four.numDestRegs(), 0);
    EXPECT_EQ(trim_four.srcRegIdx(0), vecRegClass[VecFoFInternalReg]);
}

TEST(RiscvFoFVector, CalcVlUnitStride)
{
    ExtMachInst mach_inst = makeVectorLoadMachInst(0b000, 0, 64);
    VlFFTrimVlMicroOp trim(mach_inst, 64, 4, 64, 128);

    vreg_t fof;
    fof.zero();
    auto slots = fof.as<uint64_t>();

    // No faults across all 4 micro-ops.
    for (int i = 0; i < 4; ++i) {
        slots[i] = packVlFFSlot(16, false);
    }
    EXPECT_EQ(trim.calcVl(fof), 64u);

    // Partial fault on micro-op 0 must stop scanning subsequent slots.
    slots[0] = packVlFFSlot(5, true);
    EXPECT_EQ(trim.calcVl(fof), 5u);

    // Whole-micro-op fault on micro-op 1 trims vl to micro-op 0's elements.
    slots[0] = packVlFFSlot(16, false);
    slots[1] = packVlFFSlot(0, true);
    EXPECT_EQ(trim.calcVl(fof), 16u);

    // Partial fault on micro-op 2 accumulates micro-ops 0, 1, and 2's prefix.
    slots[1] = packVlFFSlot(16, false);
    slots[2] = packVlFFSlot(7, true);
    slots[3] = packVlFFSlot(0, true);
    EXPECT_EQ(trim.calcVl(fof), 39u);

    // Zero micro-ops always produces vl = 0.
    VlFFTrimVlMicroOp trim_empty(makeVectorLoadMachInst(0b000, 0, 0), 0, 0, 64,
                                 128);
    EXPECT_EQ(trim_empty.calcVl(fof), 0u);
}

TEST(RiscvFoFVector, CalcVlSegmented)
{
    // vlseg2e8ff with LMUL=2 -> nf=1 (2 fields), 4 load micro-ops of 16 bytes.
    ExtMachInst mach_inst = makeVectorLoadMachInst(0b000, 1, 32);
    VlFFTrimVlMicroOp trim(mach_inst, 32, 4, 64, 128);

    vreg_t fof;
    fof.zero();
    auto slots = fof.as<uint64_t>();

    for (int i = 0; i < 4; ++i) {
        slots[i] = packVlFFSlot(16, false);
    }
    EXPECT_EQ(trim.calcVl(fof), 32u);

    // 5 raw bytes = 2 complete 2-byte segments + 1 incomplete trailing byte.
    slots[0] = packVlFFSlot(5, true);
    EXPECT_EQ(trim.calcVl(fof), 2u);

    // 16 + 3 = 19 raw bytes = 9 complete 2-byte segments.
    slots[0] = packVlFFSlot(16, false);
    slots[1] = packVlFFSlot(3, true);
    EXPECT_EQ(trim.calcVl(fof), 9u);

    // Whole-micro-op fault on slot 2 -> 32 raw bytes = 16 complete segments.
    slots[1] = packVlFFSlot(16, false);
    slots[2] = packVlFFSlot(0, true);
    EXPECT_EQ(trim.calcVl(fof), 16u);
}

TEST(RiscvFoFVector, VleElementZeroFaultDoesNotPoisonLaterExecution)
{
    // Regression test for issue #3847: a speculative/squashed element-0 fault
    // on a shared StaticInst must never poison a subsequent execution.
    ExtMachInst mach_inst = makeVectorLoadMachInst(0b000, 0, 16);
    TestVleMicroInst load(mach_inst, SimdUnitStrideFaultOnlyFirstLoadOp, 16, 0,
                          64, 128);
    VlFFTrimVlMicroOp trim(mach_inst, 16, 1, 64, 128);

    FakeExecContext speculative_ctx;
    load.initSlotFor(&speculative_ctx);
    Fault null_fault = std::make_shared<TestAddrFault>(0x0);
    Fault res_spec = load.handleMemFault(null_fault, 0x0, &speculative_ctx);
    EXPECT_EQ(res_spec, null_fault);

    FakeExecContext real_ctx;
    load.initSlotFor(&real_ctx);
    Fault res_real = load.handleMemFault(NoFault, 0x1000, &real_ctx);
    EXPECT_EQ(res_real, NoFault);
    EXPECT_EQ(load.faultIdxFor(&real_ctx), 16u);
    EXPECT_EQ(trim.calcVl(real_ctx.fofReg), 16u);
}

TEST(RiscvFoFVector, VlePartialFaultIsolatedPerExecContext)
{
    // Two independent ExecContexts sharing one StaticInst (overlapping
    // in-flight DynInsts or sequential invocations) must keep distinct state.
    ExtMachInst mach_inst = makeVectorLoadMachInst(0b000, 0, 16);
    TestVleMicroInst load(mach_inst, SimdUnitStrideFaultOnlyFirstLoadOp, 16, 0,
                          64, 128);
    VlFFTrimVlMicroOp trim(mach_inst, 16, 1, 64, 128);

    FakeExecContext ctx_a;
    load.initSlotFor(&ctx_a);
    Fault guard_fault = std::make_shared<TestAddrFault>(0x1005);
    EXPECT_EQ(load.handleMemFault(guard_fault, 0x1000, &ctx_a), NoFault);
    EXPECT_EQ(load.faultIdxFor(&ctx_a), 5u);

    FakeExecContext ctx_b;
    load.initSlotFor(&ctx_b);
    EXPECT_EQ(load.handleMemFault(NoFault, 0x2000, &ctx_b), NoFault);
    EXPECT_EQ(load.faultIdxFor(&ctx_b), 16u);

    // ctx_b must not overwrite ctx_a, and ctx_a must not leak into ctx_b.
    EXPECT_EQ(load.faultIdxFor(&ctx_a), 5u);
    EXPECT_EQ(trim.calcVl(ctx_a.fofReg), 5u);
    EXPECT_EQ(trim.calcVl(ctx_b.fofReg), 16u);
}

TEST(RiscvFoFVector, TimingSyncFinishTranslationNotClobbered)
{
    // In TimingSimpleCPU SE mode, translateTiming() invokes
    // finishTranslation() synchronously inside initiateMemRead(), recording a
    // suppressed fault into vtmp_fof, and then initiateMemRead() returns
    // NoFault to initiateAcc().  A subsequent handleMemFault(NoFault, ...)
    // must not clobber the trimmed slot back to microVl.
    ExtMachInst mach_inst = makeVectorLoadMachInst(0b000, 0, 16);
    TestVleMicroInst load(mach_inst, SimdUnitStrideFaultOnlyFirstLoadOp, 16, 0,
                          64, 128);
    VlFFTrimVlMicroOp trim(mach_inst, 16, 1, 64, 128);

    FakeExecContext ctx;
    load.initSlotFor(&ctx);
    Fault guard_fault = std::make_shared<TestAddrFault>(0x1005);
    EXPECT_EQ(load.handleMemFault(guard_fault, 0x1000, &ctx), NoFault);
    EXPECT_EQ(load.handleMemFault(NoFault, 0x1000, &ctx), NoFault);
    EXPECT_EQ(load.faultIdxFor(&ctx), 5u);
    EXPECT_EQ(trim.calcVl(ctx.fofReg), 5u);
}

TEST(RiscvFoFVector, VleMultiMicroopClampingAndNonFoF)
{
    ExtMachInst mach_inst = makeVectorLoadMachInst(0b000, 0, 32);
    TestVleMicroInst load_m1(mach_inst, SimdUnitStrideFaultOnlyFirstLoadOp, 16,
                             1, 64, 128);

    // Micro-op 1 faulting at its own byte 0 (arch element 16) is suppressed.
    FakeExecContext ctx;
    Fault fault_m1 = std::make_shared<TestAddrFault>(0x2000);
    EXPECT_EQ(load_m1.handleMemFault(fault_m1, 0x2000, &ctx), NoFault);
    EXPECT_EQ(load_m1.faultIdxFor(&ctx), 0u);
    EXPECT_TRUE(unpackVlFFTrimVl(ctx.fofReg.as<uint64_t>()[1]));

    // Out-of-range fault address is clamped to microVl.
    Fault far_fault = std::make_shared<TestAddrFault>(0x3000);
    EXPECT_EQ(load_m1.handleMemFault(far_fault, 0x2000, &ctx), NoFault);
    EXPECT_EQ(load_m1.faultIdxFor(&ctx), 16u);

    // Non-address faults must never be suppressed.
    Fault non_addr = std::make_shared<TestNonAddrFault>();
    EXPECT_EQ(load_m1.handleMemFault(non_addr, 0x2000, &ctx), non_addr);

    // Regular (non-FoF) unit-stride load never suppresses faults.
    TestVleMicroInst regular_load(mach_inst, SimdUnitStrideLoadOp, 16, 0, 64,
                                  128);
    Fault mid_fault = std::make_shared<TestAddrFault>(0x1004);
    EXPECT_EQ(regular_load.handleMemFault(mid_fault, 0x1000, &ctx), mid_fault);
    EXPECT_EQ(regular_load.faultIdxFor(&ctx), 16u);
}

TEST(RiscvFoFVector, VlSegFoFHandleMemFault)
{
    // vlseg2e8ff with LMUL=2, VLEN=128: 2 micro-ops x 2 fields = 4 load uops.
    ExtMachInst mach_inst = makeVectorLoadMachInst(0b000, 1, 32);
    TestVlSegMicroInst u00(mach_inst,
                           SimdUnitStrideSegmentedFaultOnlyFirstLoadOp, 16, 0,
                           2, 0, 2, 64, 128);
    TestVlSegMicroInst u01(mach_inst,
                           SimdUnitStrideSegmentedFaultOnlyFirstLoadOp, 16, 0,
                           2, 1, 2, 64, 128);
    TestVlSegMicroInst u10(mach_inst,
                           SimdUnitStrideSegmentedFaultOnlyFirstLoadOp, 16, 1,
                           2, 0, 2, 64, 128);
    TestVlSegMicroInst u11(mach_inst,
                           SimdUnitStrideSegmentedFaultOnlyFirstLoadOp, 16, 1,
                           2, 1, 2, 64, 128);
    VlFFTrimVlMicroOp trim(mach_inst, 32, 4, 64, 128);

    // Segment 0, field 0 (byte 0) and field 1 (byte 1) must BOTH trap.
    FakeExecContext trap_ctx;
    Fault f_seg0_f0 = std::make_shared<TestAddrFault>(0x1000);
    Fault f_seg0_f1 = std::make_shared<TestAddrFault>(0x1001);
    EXPECT_EQ(u00.handleMemFault(f_seg0_f0, 0x1000, &trap_ctx), f_seg0_f0);
    EXPECT_EQ(u00.handleMemFault(f_seg0_f1, 0x1000, &trap_ctx), f_seg0_f1);

    // Segment 1, field 0 (byte 2) suppresses and trims to 1 complete segment.
    FakeExecContext seg1_ctx;
    Fault f_seg1 = std::make_shared<TestAddrFault>(0x1002);
    EXPECT_EQ(u00.handleMemFault(f_seg1, 0x1000, &seg1_ctx), NoFault);
    EXPECT_EQ(u00.faultIdxFor(&seg1_ctx), 2u);
    EXPECT_EQ(trim.calcVl(seg1_ctx.fofReg), 1u);

    // Simulate all 4 load micro-ops writing into one pinned vtmp_fof register
    // with a partial fault at byte 3 of micro-op (1, 0) -> (16+16+3)/2 = 17.
    FakeExecContext pinned_ctx;
    u00.initSlotFor(&pinned_ctx);
    EXPECT_EQ(u00.handleMemFault(NoFault, 0x2000, &pinned_ctx), NoFault);
    u01.initSlotFor(&pinned_ctx);
    EXPECT_EQ(u01.handleMemFault(NoFault, 0x2010, &pinned_ctx), NoFault);
    u10.initSlotFor(&pinned_ctx);
    Fault f_u10 = std::make_shared<TestAddrFault>(0x2023);
    EXPECT_EQ(u10.handleMemFault(f_u10, 0x2020, &pinned_ctx), NoFault);
    u11.initSlotFor(&pinned_ctx);
    Fault f_u11 = std::make_shared<TestAddrFault>(0x2030);
    EXPECT_EQ(u11.handleMemFault(f_u11, 0x2030, &pinned_ctx), NoFault);

    EXPECT_EQ(u00.faultIdxFor(&pinned_ctx), 16u);
    EXPECT_EQ(u01.faultIdxFor(&pinned_ctx), 16u);
    EXPECT_EQ(u10.faultIdxFor(&pinned_ctx), 3u);
    EXPECT_EQ(u11.faultIdxFor(&pinned_ctx), 0u);
    EXPECT_EQ(trim.calcVl(pinned_ctx.fofReg), 17u);
}
