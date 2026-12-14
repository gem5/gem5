/*
 * Copyright (c) 2026 The gem5 Contributors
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

#include "arch/riscv/decoder.hh"
#include "arch/riscv/insts/vector.hh"
#include "arch/riscv/insts/zcmt.hh"
#include "arch/riscv/isa.hh"
#include "arch/riscv/pcstate.hh"
#include "arch/riscv/regs/rmisc.hh"
#include "arch/riscv/types.hh"
#include "cpu/static_inst.hh"
#include "params/RiscvDecoder.hh"
#include "params/RiscvISA.hh"

namespace gem5
{

const char *StaticInstFlags::FlagsStrings[StaticInstFlags::Num_Flags] = {};

namespace RiscvISA
{

// Minimal test stubs for symbols referenced by decoder.cc so this unit test
// builds standalone without linking the full generated ISA decoder.
float
getVflmul(uint32_t vlmul_encoding)
{
    int vlmul = sext<3>(vlmul_encoding);
    return std::pow(2.0f, vlmul);
}

ZcmtSecondFetchInst::ZcmtSecondFetchInst(ExtMachInst _machInst, Addr entry)
    : RiscvStaticInst("zcmt_stub", _machInst, No_OpClass), jvtEntry(entry)
{}

Fault
ZcmtSecondFetchInst::execute(ExecContext *, trace::InstRecord *) const
{
    return NoFault;
}

std::string
ZcmtSecondFetchInst::generateDisassembly(Addr,
                                         const loader::SymbolTable *) const
{
    return "zcmt_stub";
}

std::unique_ptr<PCStateBase>
ZcmtSecondFetchInst::branchTarget(const PCStateBase &pc) const
{
    return std::unique_ptr<PCStateBase>(pc.clone());
}

static VTYPE testArchVtype = rmisc_reg::VtypeInit;

ISA::ISA(const Params &p)
    : BaseISA(p, "riscv"),
      _rvType(RV64),
      vlen(p.vlen),
      elen(p.elen),
      _privilegeModeSet(p.privilege_mode_set),
      _wfiResumeOnPending(p.wfi_resume_on_pending)
{}

void
ISA::clear()
{}
RegVal
ISA::readMiscRegNoEffect(RegIndex) const
{
    return 0;
}
RegVal
ISA::readMiscReg(RegIndex)
{
    return 0;
}
void
ISA::setMiscRegNoEffect(RegIndex, RegVal)
{}
void
ISA::setMiscReg(RegIndex, RegVal)
{}
void
ISA::copyRegsFrom(ThreadContext *)
{}
void
ISA::serialize(CheckpointOut &) const
{}
void
ISA::unserialize(CheckpointIn &)
{}
bool
ISA::inUserMode() const
{
    return true;
}
bool
ISA::reportsExtension(std::string_view) const
{
    return false;
}
VTYPE
ISA::getArchVtype() const
{
    return testArchVtype;
}
void
ISA::handleLockedRead(const RequestPtr &)
{}
bool
ISA::handleLockedWrite(const RequestPtr &, Addr)
{
    return true;
}
void
ISA::handleLockedSnoop(PacketPtr, Addr)
{}
void
ISA::globalClearExclusive()
{}
void
ISA::resetThread()
{}
Addr
ISA::getFaultHandlerAddr(RegIndex, uint64_t, bool) const
{
    return 0;
}

StaticInstPtr
Decoder::decodeInst(ExtMachInst mach_inst)
{
    return nullptr;
}

namespace
{

class RecordingInst : public RiscvStaticInst
{
  public:
    ExtMachInst recordedEmi;

    explicit RecordingInst(ExtMachInst emi)
        : RiscvStaticInst("rec", emi, No_OpClass), recordedEmi(emi)
    {}

    Fault
    execute(ExecContext *, trace::InstRecord *) const override
    {
        return NoFault;
    }

    std::string
    generateDisassembly(Addr, const loader::SymbolTable *) const override
    {
        return "rec";
    }
};

class TestDecoder : public Decoder
{
  public:
    using Decoder::Decoder;

    ExtMachInst lastEmi = 0;

  protected:
    StaticInstPtr
    decodeInst(ExtMachInst mach_inst) override
    {
        lastEmi = mach_inst;
        return new RecordingInst(mach_inst);
    }
};

// Encoding helpers for 32-bit RISC-V instructions.
constexpr uint32_t
encVsetvli(uint32_t zimm11)
{
    // opcode=0x57, funct3=7, bit31=0
    return ((zimm11 & 0x7ff) << 20) | (7u << 12) | 0x57u;
}

constexpr uint32_t
encVsetivli(uint32_t zimm10)
{
    // opcode=0x57, funct3=7, bit31=1, bit30=1
    return (3u << 30) | ((zimm10 & 0x3ff) << 20) | (7u << 12) | 0x57u;
}

constexpr uint32_t
encVsetvl()
{
    // opcode=0x57, funct3=7, bit31=1, bit30=0
    return (1u << 31) | (7u << 12) | 0x57u;
}

constexpr uint32_t
encVaddVv()
{
    // opcode=0x57, funct3=0 (OPIVV)
    return 0x57u;
}

constexpr uint32_t
encAddi()
{
    // opcode=0x13 (OP-IMM)
    return 0x13u;
}

constexpr uint32_t
encFlw()
{
    // opcode=0x07, width=2 (scalar FP load)
    return (2u << 12) | 0x07u;
}

constexpr uint32_t
encVle8()
{
    // opcode=0x07, width=0 (vector unit-stride 8-bit load)
    return (0u << 12) | 0x07u;
}

constexpr uint32_t
encVse32()
{
    // opcode=0x27, width=6 (vector unit-stride 32-bit store)
    return (6u << 12) | 0x27u;
}

class RiscvDecoderVtypeTest : public ::testing::Test
{
  protected:
    std::unique_ptr<ISA> isa;
    std::unique_ptr<TestDecoder> decoder;

    void
    SetUp() override
    {
        testArchVtype = rmisc_reg::VtypeInit;

        RiscvISAParams isa_p{};
        isa_p.name = "test_isa";
        isa_p.vlen = 256;
        isa_p.elen = 64;
        isa_p.privilege_mode_set = enums::PrivilegeModeSet::M;
        isa_p.wfi_resume_on_pending = false;
        isa = std::make_unique<ISA>(isa_p);

        RiscvDecoderParams dec_p{};
        dec_p.name = "test_decoder";
        dec_p.isa = isa.get();
        decoder = std::make_unique<TestDecoder>(dec_p);
    }

    ExtMachInst
    feedAndDecode(uint32_t raw_inst, Addr addr = 0x1000)
    {
        PCState pc(addr);
        decoder->reset();
        std::memcpy(decoder->moreBytesPtr(), &raw_inst, sizeof(raw_inst));
        decoder->moreBytes(pc, addr);
        EXPECT_TRUE(decoder->instReady());
        StaticInstPtr si = decoder->decode(pc);
        EXPECT_NE(si.get(), nullptr);
        auto *rec = dynamic_cast<RecordingInst *>(si.get());
        EXPECT_NE(rec, nullptr);
        return rec->recordedEmi;
    }
};

TEST_F(RiscvDecoderVtypeTest, VsetvliSpeculativeNestedRollbackAndCommit)
{
    // vsetvli e32, m2, ta, ma (zimm = 0xD1)
    const uint32_t vt_e32_m2 = (1u << 7) | (1u << 6) | (2u << 3) | 1u;
    // vsetvli e8, m4, tu, mu (zimm = 0x02)
    const uint32_t vt_e8_m4 = (0u << 3) | 2u;

    feedAndDecode(encVsetvli(vt_e32_m2), 0x1000);
    decoder->setLastDecodeSeqNum(10);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(vt_e32_m2));
    EXPECT_EQ(decoder->vtypeHistorySize(), 1u);

    ExtMachInst emi1 = feedAndDecode(encVaddVv(), 0x1004);
    EXPECT_EQ(emi1.vtype8, vt_e32_m2 & 0x3f);
    EXPECT_EQ(emi1.vill, 0u);

    feedAndDecode(encVsetvli(vt_e8_m4), 0x1008);
    decoder->setLastDecodeSeqNum(12);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(vt_e8_m4));
    EXPECT_EQ(decoder->vtypeHistorySize(), 2u);

    ExtMachInst emi2 = feedAndDecode(encVaddVv(), 0x100c);
    EXPECT_EQ(emi2.vtype8, vt_e8_m4 & 0x3f);
    EXPECT_EQ(emi2.vill, 0u);

    // Partial squash at seqNum 11: rolls back seq 12, preserves seq 10.
    decoder->squash(11, false);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(vt_e32_m2));
    EXPECT_EQ(decoder->vtypeHistorySize(), 1u);

    ExtMachInst emi3 = feedAndDecode(encVaddVv(), 0x1010);
    EXPECT_EQ(emi3.vtype8, vt_e32_m2 & 0x3f);
    EXPECT_EQ(emi3.vill, 0u);

    // Commit seq 10 prunes the remaining history entry.
    decoder->commit(10);
    EXPECT_EQ(decoder->vtypeHistorySize(), 0u);
}

TEST_F(RiscvDecoderVtypeTest, VsetivliAndIllegalVtype)
{
    // vsetivli e16, mf2 (vsew=1, vlmul=7)
    const uint32_t vt_e16_mf2 = (1u << 3) | 7u;
    feedAndDecode(encVsetivli(vt_e16_mf2), 0x2000);
    decoder->setLastDecodeSeqNum(20);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(vt_e16_mf2));

    ExtMachInst emi_ok = feedAndDecode(encVaddVv(), 0x2004);
    EXPECT_EQ(emi_ok.vtype8, vt_e16_mf2 & 0x3f);
    EXPECT_EQ(emi_ok.vill, 0u);

    // Illegal vsetvli: vsew=4 (128-bit > ELEN=64) -> vill=1
    const uint32_t vt_illegal = (4u << 3) | 0u;
    feedAndDecode(encVsetvli(vt_illegal), 0x2008);
    decoder->setLastDecodeSeqNum(22);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(rmisc_reg::VtypeInit));

    ExtMachInst emi_vill = feedAndDecode(encVaddVv(), 0x200c);
    EXPECT_EQ(emi_vill.vill, 1u);
    EXPECT_EQ(emi_vill.vtype8, 0u);
}

TEST_F(RiscvDecoderVtypeTest, VsetvlResolveSyncAndOlderSquash)
{
    const uint32_t vt_e32_m1 = (2u << 3) | 0u;
    const uint32_t vt_e64_m4 = (3u << 3) | 2u;

    feedAndDecode(encVsetvli(vt_e32_m1), 0x3000);
    decoder->setLastDecodeSeqNum(10);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(vt_e32_m1));

    // Dynamic vsetvl stalls decode; setLastDecodeSeqNum records oldVtype.
    feedAndDecode(encVsetvl(), 0x3004);
    decoder->setLastDecodeSeqNum(15);
    EXPECT_EQ(decoder->vtypeHistorySize(), 2u);

    // Execute resolves exact vtype.
    decoder->resolveSync(15, vt_e64_m4);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(vt_e64_m4));

    ExtMachInst emi_after = feedAndDecode(encVaddVv(), 0x3008);
    EXPECT_EQ(emi_after.vtype8, vt_e64_m4 & 0x3f);
    EXPECT_EQ(emi_after.vill, 0u);

    // Older branch at seq 12 mispredicts: vsetvl at seq 15 must roll back.
    decoder->squash(12, false);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(vt_e32_m1));
    EXPECT_EQ(decoder->vtypeHistorySize(), 1u);
}

TEST_F(RiscvDecoderVtypeTest, FullSquashResyncsFromArch)
{
    const uint32_t vt_arch = (1u << 3) | 1u; // e16, m2
    const uint32_t vt_spec = (3u << 3) | 3u; // e64, m8

    testArchVtype = vt_arch;
    feedAndDecode(encVsetvli(vt_spec), 0x4000);
    decoder->setLastDecodeSeqNum(30);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(vt_spec));
    EXPECT_EQ(decoder->vtypeHistorySize(), 1u);

    // Full squash clears history and resyncs from isa->getArchVtype()
    // on the next decode.
    decoder->squash(0, true);
    EXPECT_EQ(decoder->vtypeHistorySize(), 0u);

    ExtMachInst emi = feedAndDecode(encVaddVv(), 0x4004);
    EXPECT_EQ(decoder->getSpeculativeVtype(), VTYPE(vt_arch));
    EXPECT_EQ(emi.vtype8, vt_arch & 0x3f);
    EXPECT_EQ(emi.vill, 0u);
}

TEST_F(RiscvDecoderVtypeTest, VectorVsScalarOpcodeStamping)
{
    const uint32_t vt_e32_m2 = (2u << 3) | 1u;
    feedAndDecode(encVsetvli(vt_e32_m2), 0x5000);
    decoder->setLastDecodeSeqNum(40);

    // Scalar ALU & scalar FP load must have vtype8==0, vill==0.
    ExtMachInst emi_addi = feedAndDecode(encAddi(), 0x5004);
    EXPECT_EQ(emi_addi.vtype8, 0u);
    EXPECT_EQ(emi_addi.vill, 0u);

    ExtMachInst emi_flw = feedAndDecode(encFlw(), 0x5008);
    EXPECT_EQ(emi_flw.vtype8, 0u);
    EXPECT_EQ(emi_flw.vill, 0u);

    // Vector load, vector store, and vector ALU must be stamped.
    ExtMachInst emi_vle8 = feedAndDecode(encVle8(), 0x500c);
    EXPECT_EQ(emi_vle8.vtype8, vt_e32_m2 & 0x3f);
    EXPECT_EQ(emi_vle8.vill, 0u);

    ExtMachInst emi_vse32 = feedAndDecode(encVse32(), 0x5010);
    EXPECT_EQ(emi_vse32.vtype8, vt_e32_m2 & 0x3f);
    EXPECT_EQ(emi_vse32.vill, 0u);

    // vsetvli itself must not be stamped with old vtype8/vill.
    ExtMachInst emi_vset = feedAndDecode(encVsetvli(vt_e32_m2), 0x5014);
    EXPECT_EQ(emi_vset.vtype8, 0u);
    EXPECT_EQ(emi_vset.vill, 0u);
}

TEST(RiscvComputeNewVtypeTest, EdgeCases)
{
    // Valid e64, m1 with ELEN=64
    EXPECT_EQ(computeNewVtype((3u << 3) | 0u, 64), VTYPE((3u << 3) | 0u));
    // Valid e32, mf2 with ELEN=64 (32 <= 0.5 * 64)
    EXPECT_EQ(computeNewVtype((2u << 3) | 7u, 64), VTYPE((2u << 3) | 7u));
    // Invalid e64, mf2 with ELEN=64 (64 > 0.5 * 64) -> vill=1
    EXPECT_EQ(computeNewVtype((3u << 3) | 7u, 64),
              VTYPE(rmisc_reg::VtypeInit));
    // Invalid e64, m1 with ELEN=32 (64 > 32) -> vill=1
    EXPECT_EQ(computeNewVtype((3u << 3) | 0u, 32),
              VTYPE(rmisc_reg::VtypeInit));
    // Reserved vlmul=4 -> vill=1
    EXPECT_EQ(computeNewVtype((0u << 3) | 4u, 64),
              VTYPE(rmisc_reg::VtypeInit));
    // Reserved vsew=4 -> vill=1
    EXPECT_EQ(computeNewVtype((4u << 3) | 0u, 64),
              VTYPE(rmisc_reg::VtypeInit));
    // Non-zero upper reserved bit -> vill=1
    EXPECT_EQ(computeNewVtype((1ULL << 8) | (2u << 3), 64),
              VTYPE(rmisc_reg::VtypeInit));
}

} // namespace

} // namespace RiscvISA

} // namespace gem5
