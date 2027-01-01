/*
 * Copyright (c) 2001-2005 The Regents of The University of Michigan
 * Copyright (c) 2007 MIPS Technologies, Inc.
 * Copyright (c) 2020 Barkhausen Institut
 * Copyright (c) 2021 Huawei International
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

#include "arch/riscv/tlb.hh"

#include <string>
#include <vector>

#include "arch/riscv/faults.hh"
#include "arch/riscv/memflags.hh"
#include "arch/riscv/mmu.hh"
#include "arch/riscv/pagetable.hh"
#include "arch/riscv/pagetable_walker.hh"
#include "arch/riscv/pma_checker.hh"
#include "arch/riscv/pmp.hh"
#include "arch/riscv/pra_constants.hh"
#include "arch/riscv/reg_abi.hh"
#include "arch/riscv/utility.hh"
#include "base/inifile.hh"
#include "base/logging.hh"
#include "base/str.hh"
#include "base/trace.hh"
#include "cpu/thread_context.hh"
#include "debug/TLB.hh"
#include "debug/TLBVerbose.hh"
#include "mem/packet_access.hh"
#include "mem/page_table.hh"
#include "params/RiscvTLB.hh"
#include "sim/full_system.hh"
#include "sim/process.hh"
#include "sim/pseudo_inst.hh"
#include "sim/system.hh"

namespace gem5
{

using namespace RiscvISA;

///////////////////////////////////////////////////////////////////////
//
//  RISC-V TLB
//

static constexpr unsigned VpnBits = 48;

static Addr
buildKey(Addr vpn, uint16_t asid)
{
    // Note ASID is 16 bits
    // The VPN in sv39 is up to 39-12=27 bits
    // The VPN in sv48 is up to 48-12=36 bits
    // The VPN in sv57 is up to 57-12=45 bits
    // So, shifting the ASID into the top 16 bits is safe.
    gem5_assert(bits(vpn, 63, VpnBits) == 0,
                "VPN %#x exceeds the %u-bit TLB key field for ASID %#x", vpn,
                VpnBits, asid);
    return (static_cast<Addr>(asid) << VpnBits) | vpn;
}

TLB::TLB(const Params &p)
    : BaseTLB(p),
      size(p.size),
      tlb(size),
      lruSeq(0),
      stats(this),
      pma(p.pma_checker),
      pmp(p.pmp)
{
    for (size_t x = 0; x < size; x++) {
        tlb[x].trieHandle = NULL;
        freeList.push_back(&tlb[x]);
    }

    walker = p.walker;
    walker->setTLB(this);
}

Walker *
TLB::getWalker()
{
    return walker;
}

void
TLB::setPMP(PMP *_pmp)
{
    pmp = _pmp;
    walker->setPMP(_pmp);
}

void
TLB::evictLRU()
{
    // Find the entry with the lowest (and hence least recently updated)
    // sequence number.

    size_t lru = 0;
    for (size_t i = 1; i < size; i++) {
        if (tlb[i].lruSeq < tlb[lru].lruSeq)
            lru = i;
    }

    remove(lru);
}

TlbEntry *
TLB::lookup(Addr vpn, uint16_t asid, BaseMMU::Mode mode, bool hidden)
{
    TlbEntry *entry = trie.lookup(buildKey(vpn, asid));

    DPRINTF(TLBVerbose, "lookup(vpn=%#x, asid=%#x, key=%#x): "
                        "%s ppn=%#x (%#x) %s\n",
            vpn, asid, buildKey(vpn, asid), entry ? "hit" : "miss",
            entry ? entry->paddr : 0, entry ? entry->size() : 0,
            hidden ? "hidden" : "");

    if (!hidden) {
        if (entry)
            entry->lruSeq = nextSeq();

        if (mode == BaseMMU::Write)
            stats.writeAccesses++;
        else
            stats.readAccesses++;

        if (!entry) {
            if (mode == BaseMMU::Write)
                stats.writeMisses++;
            else
                stats.readMisses++;
        }
        else {
            if (mode == BaseMMU::Write)
                stats.writeHits++;
            else
                stats.readHits++;
        }
    }

    return entry;
}

TlbEntry *
TLB::insert(Addr vpn, const TlbEntry &entry)
{
    DPRINTF(TLB, "insert(vpn=%#x, asid=%#x, key=%#x): "
                 "vaddr=%#x paddr=%#x pte=%#x size=%#x\n",
        vpn, entry.asid, buildKey(vpn, entry.asid), entry.vaddr, entry.paddr,
        entry.pte, entry.size());

    // If somebody beat us to it, just use that existing entry.
    TlbEntry *newEntry = lookup(vpn, entry.asid, BaseMMU::Read, true);
    if (newEntry) {
        // update PTE flags (maybe we set the dirty/writable flag)
        newEntry->pte = entry.pte;
        newEntry->gpte = entry.gpte;
        assert(newEntry->vaddr == entry.vaddr);
        assert(newEntry->asid == entry.asid);
        assert(newEntry->logBytes == entry.logBytes);
        return newEntry;
    }

    if (freeList.empty())
        evictLRU();

    newEntry = freeList.front();
    freeList.pop_front();

    Addr key = buildKey(vpn, entry.asid);
    *newEntry = entry;
    newEntry->trieKey = key;
    newEntry->lruSeq = nextSeq();
    newEntry->trieHandle = trie.insert(
        key, TlbEntryTrie::MaxBits - entry.logBytes + PageShift, newEntry
    );
    return newEntry;
}

void
TLB::demapPage(Addr vaddr, uint64_t asid)
{
    warn("TLB::demapPage without ThreadContext is not fully supported for "
         "RISC-V. Flushing all.\n");
    flushAll();
}

void
TLB::demapPage(ThreadContext *tc, Addr vaddr, uint64_t asid, bool is_gvma,
               bool is_vvma)
{
    // Note: vaddr is Reg[rs1] and asid is Reg[rs2]
    // The definition of this instruction is
    // if vaddr=x0 and asid=x0, then flush all
    // if vaddr=x0 and asid!=x0 then flush all with matching asid
    // if vaddr!=x0 and asid=x0 then flush all leaf PTEs that match vaddr
    // if vaddr!=x0 and asid!=x0 then flush the leaf PTE that matches vaddr
    //    in the given asid.
    // No effect if vaddr is not valid
    // Currently, we assume if the values of the registers are 0 then it was
    // referencing x0.

    asid &= 0xFFFF;

    DPRINTF(TLB, "flush(vaddr=%#x, asid=%#x)\n", vaddr, asid);
    if (vaddr == 0 && asid == 0) {
        DPRINTF(TLB, "Flushing all TLB entries\n");
        flushAll();
    } else {
        if (vaddr != 0 && asid != 0) {
            bool is_virt = tc->readMiscReg(MISCREG_VIRT) == 1;
            RegIndex satp_reg = MISCREG_SATP;
            if (is_gvma) {
                satp_reg = MISCREG_HGATP;
            } else if (is_vvma || is_virt) {
                satp_reg = MISCREG_VSATP;
            }
            SATP satp = tc->readMiscReg(satp_reg);
            Addr vpn = getVPNFromVAddr(vaddr, satp.mode);
            TlbEntry *entry = lookup(vpn, asid, BaseMMU::Read, true);
            if (entry) {
                remove(entry - tlb.data());
            }
        }
        else {
            for (size_t i = 0; i < size; i++) {
                if (tlb[i].trieHandle) {
                    Addr mask = ~(tlb[i].size() - 1);
                    if ((vaddr == 0 || (vaddr & mask) == tlb[i].vaddr) &&
                        (asid == 0 || tlb[i].asid == asid))
                        remove(i);
                }
            }
        }
    }
}

void
TLB::flushAll()
{
    DPRINTF(TLB, "flushAll()\n");
    for (size_t i = 0; i < size; i++) {
        if (tlb[i].trieHandle)
            remove(i);
    }
}

void
TLB::remove(size_t idx)
{
    DPRINTF(TLB, "remove(vpn=%#x, asid=%#x): ppn=%#x pte=%#x size=%#x\n",
        tlb[idx].vaddr, tlb[idx].asid, tlb[idx].paddr, tlb[idx].pte,
        tlb[idx].size());

    assert(tlb[idx].trieHandle);
    trie.remove(tlb[idx].trieHandle);
    tlb[idx].trieHandle = NULL;
    freeList.push_back(&tlb[idx]);
}

Fault
TLB::checkPermissions(ThreadContext *tc, MemAccessInfo mem_access, Addr vaddr,
                      BaseMMU::Mode mode, PTE pte, Addr gvaddr,
                      XlateStage stage)
{
    MISA misa = tc->readMiscReg(MISCREG_ISA);
    STATUS status = tc->readMiscReg(MISCREG_STATUS);
    PrivilegeMode priv = stage == XlateStage::GSTAGE ?
        PRV_U : mem_access.priv;

    bool sum = status.sum;
    bool mxr = status.mxr;
    bool gpf = stage == GSTAGE;
    bool virt = mem_access.virt;

    bool pf = false;

    if (misa.rvh && mem_access.virt && stage == FIRST_STAGE) {
        STATUS vsstatus = tc->readMiscReg(MISCREG_VSSTATUS);
        sum = vsstatus.sum;
        mxr |= vsstatus.mxr;
    }


    if (mem_access.hlvx) {
        if (!pte.x) {
            pf = true; DPRINTF(TLB, "HLVX with no exec perm, raising PF\n");
        }
    } else if (mode == BaseMMU::VsPteRead && !pte.r) {
        pf = true;
        DPRINTF(TLB, "G-stage PTE has no read perm, raising PF\n");
    } else if (mode == BaseMMU::Read && !pte.r) {
        if (mxr && pte.x) {
            DPRINTF(TLBVerbose, "MXR bit on, load from exec page success\n");
        }
        else {
            pf = true; DPRINTF(TLB, "PTE has no read perm, raising PF\n");
        }
    } else if ((mode == BaseMMU::Write || mode == BaseMMU::VsPteWrite) &&
               !pte.w) {
        pf = true; DPRINTF(TLB, "PTE has no write perm, raising PF\n");
    } else if (mode == BaseMMU::Execute && !pte.x) {
        pf = true; DPRINTF(TLB, "PTE has no exec perm, raising PF\n");
    }

    if (!pf) {
        // check pte.u
        if (priv == PRV_U && !pte.u) {
            pf = true; DPRINTF(TLB, "PTE not user accessible, raising PF\n");
        }
        else if (priv == PRV_S && pte.u &&
                (mode == BaseMMU::Execute || sum == 0)) {
            pf = true; DPRINTF(TLB, "PTE only user accessible, raising PF\n");
        }
    }

    return pf ? createPagefault(vaddr, mode, gvaddr, gpf, virt) : NoFault;
}

Fault
TLB::createPagefault(Addr vaddr, BaseMMU::Mode mode, Addr gvaddr, bool gpf,
                     bool virt, RegVal tinst)
{
    ExceptionCode code;
    if (mode == BaseMMU::Read || mode == BaseMMU::VsPteRead) {
        code = gpf ? ExceptionCode::LOAD_GUEST_PAGE :
                     ExceptionCode::LOAD_PAGE;
    } else if (mode == BaseMMU::Write || mode == BaseMMU::VsPteWrite) {
        code = gpf ? ExceptionCode::STORE_GUEST_PAGE :
                     ExceptionCode::STORE_PAGE;
    } else {
        code = gpf ? ExceptionCode::INST_GUEST_PAGE :
                     ExceptionCode::INST_PAGE;
    }

    if (gpf) { assert(virt); }
    return std::make_shared<AddressFault>(vaddr, code, gvaddr, virt, tinst);
}

Addr
TLB::hiddenTranslateWithTLB(Addr vaddr, uint16_t asid, Addr xmode,
                            BaseMMU::Mode mode)
{
    TlbEntry *e = lookup(getVPNFromVAddr(vaddr, xmode), asid, mode, true);
    assert(e != nullptr);
    return e->paddr << PageShift | (vaddr & mask(e->logBytes));
}

Fault
TLB::doTranslate(const RequestPtr &req, ThreadContext *tc,
                 BaseMMU::Translation *translation, BaseMMU::Mode mode,
                 bool &delayed)
{
    delayed = false;

    MemAccessInfo memaccess = getMemAccessInfo(tc, mode, req->getArchFlags());
    Addr vaddr = req->getVaddr();

    MISA misa = tc->readMiscReg(MISCREG_ISA);

    SATP satp = (misa.rvh && memaccess.virt) ?
        tc->readMiscReg(MISCREG_VSATP) :
        tc->readMiscReg(MISCREG_SATP);

    Addr vpn = getVPNFromVAddr(vaddr, satp.mode);

    TlbEntry *e = nullptr;
    if (!memaccess.bypassTLB()) {
        // A VPN wider than 48 bits here requires vsatp to be Bare.
        // If hgatp is also Bare, translate() treats the request as
        // physical. Otherwise even Sv57x4 admits only 59 GPA bits,
        // so walkGStage() faults before insertion or the second lookup.
        if (!bits(vpn, 63, VpnBits)) {
            e = lookup(vpn, satp.asid, mode, false);
        }
        if (!e) {
            Fault fault = walker->start(tc, translation, req, mode);
            // Atomic translations have translation == nullptr
            // so the if body is reachable only in timing
            if (translation != nullptr) {
                // If there has been a fault already, do not
                // mark the translation as delayed as that
                // will block its deletion
                if (fault != NoFault) {
                    delayed = false;
                } else {
                    delayed = true;
                }
                return fault;
            }
            else if (fault != NoFault) {
                return fault;
            }
            e = lookup(vpn, satp.asid, mode, true);
            assert(e != nullptr);
        }
    }
    else {
        // Don't lookup and don't insert when bypassing the TLB.
        // We get the translation result back in memory pointed to by
        // TlbEntry *e which is not inserted!
        e = new TlbEntry();
        Fault fault = walker->start(tc, translation, req, mode, e);

        if (translation != nullptr || fault != NoFault) {
            // This gets ignored in atomic mode.
            delayed = true;
            return fault;
        }
    }

    Fault fault;
    bool needs_dirty = false;
    if (memaccess.bypassTLB()) {
        fault = NoFault;
    }
    else {
        // With hgatp.mode == Bare, virtual accesses are walked in a single
        // stage, so the VS-stage PTE is in pte and gpte is unused, as for
        // non-virtual accesses.
        SATP hgatp = (misa.rvh && memaccess.virt)
                         ? tc->readMiscReg(MISCREG_HGATP)
                         : (RegVal)0;
        if (memaccess.virt && hgatp.mode != AddrXlateMode::BARE) {
            if (satp.mode != AddrXlateMode::BARE) {
                fault = checkPermissions(
                    tc, memaccess, vaddr, mode, e->gpte);
                needs_dirty = !e->gpte.d && mode == BaseMMU::Write;
            } else {
                fault = NoFault;
            }

            if (fault == NoFault && !needs_dirty) {
                fault = checkPermissions(tc, memaccess, vaddr, mode, e->pte, 0,
                                         XlateStage::GSTAGE);
            }
        } else {
            fault = checkPermissions(
                tc, memaccess, vaddr, mode, e->pte);
        }
        needs_dirty |= !e->pte.d && mode == BaseMMU::Write;
    }

    if (fault != NoFault) {
        if (memaccess.bypassTLB()) {
            delete e;
        }
        return fault;
    }

    // Rewalk writable entries whose memory PTE still needs D set.
    if (needs_dirty) {
        DPRINTF(TLB, "Dirty bit not set, repeating PT walk\n");
        fault = walker->start(tc, translation, req, mode);
        // Atomic translations have translation == nullptr
        // so the if body is reachable only in timing
        if (translation != nullptr) {
            // If there has been a fault already, do not
            // mark the translation as delayed as that
            // will block its deletion
            if (fault != NoFault) {
                delayed = false;
            } else {
                delayed = true;
            }

            if (memaccess.bypassTLB())
                delete e;
            return fault;
        }
        else if (fault != NoFault) {
            if (memaccess.bypassTLB())
                delete e;
            return fault;
        }
    }

    Addr paddr = ((e->paddr >> (e->logBytes - PageShift)) << e->logBytes)
        | (vaddr & mask(e->logBytes));

    DPRINTF(TLBVerbose, "translate(vaddr=%#x, vpn=%#x, asid=%#x): %#x\n",
            vaddr, vpn, satp.asid, paddr);
    req->setPaddr(paddr);

    if (memaccess.bypassTLB())
        delete e;

    return NoFault;
}

MemAccessInfo
TLB::getMemAccessInfo(ThreadContext *tc, BaseMMU::Mode mode,
        const Request::ArchFlagsType arch_flags)
{
    MISA misa = tc->readMiscReg(MISCREG_ISA);
    STATUS status = tc->readMiscReg(MISCREG_STATUS);
    HSTATUS hstatus = tc->readMiscReg(MISCREG_HSTATUS);
    PrivilegeMode priv = (PrivilegeMode)tc->readMiscReg(MISCREG_PRV);
    ISA* isa = dynamic_cast<ISA*>(tc->getIsaPtr());
    assert(isa);

    bool nmie = !isa->reportsExtension("Smrnmi") ||
                tc->readMiscRegNoEffect(MISCREG_NMIE);
    bool in_mprv = nmie && (status.mprv == 1);
    bool virt = misa.rvh ? virtualizationEnabled(tc) : false;
    bool force_virt = false;
    bool hlvx = false;
    bool lr = false;

    if (mode != BaseMMU::Execute && in_mprv) {
        priv = (PrivilegeMode)(RegVal)status.mpp;
        if (misa.rvh && status.mpv && priv != PRV_M) {
            virt = true;
        }
    }

    if (misa.rva) {
        if (arch_flags & XlateFlags::LR) {
            lr = true;
        }
    }

    if (misa.rvh) {
        if (arch_flags & XlateFlags::FORCE_VIRT) {
            priv = (PrivilegeMode)(RegVal)hstatus.spvp;
            virt = true;
            force_virt = true;
        }
        if (arch_flags & XlateFlags::HLVX) {
            hlvx = true;
        }
    }
    return MemAccessInfo(priv, virt, force_virt, hlvx, lr);
}

Fault
TLB::translate(const RequestPtr &req, ThreadContext *tc,
               BaseMMU::Translation *translation, BaseMMU::Mode mode,
               bool &delayed)
{
    delayed = false;

    if (FullSystem) {
        MemAccessInfo memaccess = getMemAccessInfo(
            tc, mode, req->getArchFlags());
        PrivilegeMode pmode = memaccess.priv;
        MISA misa = tc->readMiscRegNoEffect(MISCREG_ISA);
        SATP satp = (misa.rvh && memaccess.virt) ?
            tc->readMiscReg(MISCREG_VSATP) :
            tc->readMiscReg(MISCREG_SATP);

        Fault fault = NoFault;

        fault = pma->checkVAddrAlignment(req, mode);

        if (!misa.rvs || pmode == PrivilegeMode::PRV_M ||
            satp.mode == AddrXlateMode::BARE) {

            // In H-Extension there is the case for VS mode
            // that SATP's mode is BARE but we still have
            // to check if we need to perform G-stage (2nd stage)
            // translation. The request is PHYSICAL only if
            // HGATP's mode is also BARE, else we perform
            // the G-stage translation.
            if (misa.rvh && memaccess.virt) {
                SATP hgatp = tc->readMiscReg(MISCREG_HGATP);
                if (hgatp.mode == AddrXlateMode::BARE) {
                    req->setFlags(Request::PHYSICAL);
                }
            }
            else {
                req->setFlags(Request::PHYSICAL);
            }
        }

        if (fault == NoFault) {
            if (req->getFlags() & Request::PHYSICAL) {
                /**
                 * we simply set the virtual address to physical address.
                 */
                req->setPaddr(getValidAddr(req->getVaddr(), tc, mode));
            } else {
                fault = doTranslate(req, tc, translation, mode, delayed);
            }
        }

        // according to the RISC-V tests, negative physical addresses trigger
        // an illegal address exception.
        // TODO where is that written in the manual?
        if (!delayed && fault == NoFault && bits(req->getPaddr(), 63)) {
            ExceptionCode code;
            if (mode == BaseMMU::Read)
                code = ExceptionCode::LOAD_ACCESS;
            else if (mode == BaseMMU::Write)
                code = ExceptionCode::STORE_ACCESS;
            else
                code = ExceptionCode::INST_ACCESS;
            fault = std::make_shared<AddressFault>(req->getVaddr(), code);
        }

        if (!delayed && fault == NoFault) {
            fault = finalizePhysical(req, tc, mode);
        }

        if (!delayed && fault == NoFault) {
            // do pmp check if any checking condition is met.
            // timingFault will be NoFault if pmp checks are
            // passed, otherwise an address fault will be returned.
            fault = pmp->pmpCheck(req, mode, pmode, tc);
        }

        if (!delayed && fault == NoFault) {
            fault = pma->check(req, mode);
        }
        return fault;
    } else {
        // In the O3 CPU model, sometimes a memory access will be speculatively
        // executed along a branch that will end up not being taken where the
        // address is invalid.  In that case, return a fault rather than trying
        // to translate it (which will cause a panic).  Since RISC-V allows
        // unaligned memory accesses, this should only happen if the request's
        // length is long enough to wrap around from the end of the memory to
        // the start.
        assert(req->getSize() > 0);
        if (req->getVaddr() + req->getSize() - 1 < req->getVaddr())
            return std::make_shared<GenericPageTableFault>(req->getVaddr());

        Process * p = tc->getProcessPtr();

        /*
         * In RV32 Linux, as vaddr >= 0x80000000 is legal in userspace
         * (except for COMPAT mode for RV32 Userspace in RV64 Linux), we
         * need to ignore the upper bits beyond 32 bits.
         */
        Addr vaddr = getValidAddr(req->getVaddr(), tc, mode);
        Addr paddr;

        if (!p->pTable->translate(vaddr, paddr))
            return std::make_shared<GenericPageTableFault>(req->getVaddr());

        req->setPaddr(paddr);
        return finalizePhysical(req, tc, mode);
    }
}

Fault
TLB::translateAtomic(const RequestPtr &req, ThreadContext *tc,
                     BaseMMU::Mode mode)
{
    bool delayed;
    return translate(req, tc, nullptr, mode, delayed);
}

void
TLB::translateTiming(const RequestPtr &req, ThreadContext *tc,
                     BaseMMU::Translation *translation, BaseMMU::Mode mode)
{
    bool delayed;
    assert(translation);
    Fault fault = translate(req, tc, translation, mode, delayed);
    if (!delayed)
        translation->finish(fault, req, tc, mode);
    else
        translation->markDelayed();
}

Fault
TLB::translateFunctional(const RequestPtr &req, ThreadContext *tc,
                         BaseMMU::Mode mode)
{
    const Addr vaddr = getValidAddr(req->getVaddr(), tc, mode);
    Addr paddr = vaddr;

    if (FullSystem) {
        MMU *mmu = static_cast<MMU *>(tc->getMMUPtr());

        MemAccessInfo memaccess = getMemAccessInfo(
            tc, mode, req->getArchFlags());
        PrivilegeMode pmode = memaccess.priv;
        MISA misa = tc->readMiscRegNoEffect(MISCREG_ISA);
        SATP satp = memaccess.virt ? tc->readMiscReg(MISCREG_VSATP)
                                   : tc->readMiscReg(MISCREG_SATP);
        SATP hgatp = memaccess.virt ? tc->readMiscReg(MISCREG_HGATP) : 0;
        if (misa.rvs && pmode != PrivilegeMode::PRV_M &&
            (satp.mode != AddrXlateMode::BARE ||
             hgatp.mode != AddrXlateMode::BARE)) {
            Walker *walker = mmu->getDataWalker();
            unsigned logBytes;
            Fault fault = walker->startFunctional(tc, paddr, logBytes, mode,
                                                  req->getArchFlags());
            if (fault != NoFault)
                return fault;

            Addr masked_addr = vaddr & mask(logBytes);
            paddr |= masked_addr;
        }
    }
    else {
        Process *process = tc->getProcessPtr();
        const auto *pte = process->pTable->lookup(vaddr);

        if (!pte && mode != BaseMMU::Execute) {
            // Check if we just need to grow the stack.
            if (process->fixupFault(vaddr)) {
                // If we did, lookup the entry for the new page.
                pte = process->pTable->lookup(vaddr);
            }
        }

        if (!pte)
            return std::make_shared<GenericPageTableFault>(req->getVaddr());

        paddr = pte->paddr | process->pTable->pageOffset(vaddr);
    }

    DPRINTF(TLB, "Translated (functional) %#x -> %#x.\n", vaddr, paddr);
    req->setPaddr(paddr);
    return NoFault;
}

Fault
TLB::finalizePhysical(const RequestPtr &req,
                      ThreadContext *tc, BaseMMU::Mode mode) const
{
    const Addr paddr = req->getPaddr();
    const auto &m5opRange = tc->getSystemPtr()->m5opRange();

    if (m5opRange.contains(paddr)) {
        const bool rv32 =
            static_cast<ISA *>(tc->getIsaPtr())->rvType() == RV32;
        uint8_t func;

        req->setFlags(Request::STRICT_ORDER);
        pseudo_inst::decodeAddrOffset(paddr - m5opRange.start(), func);
        req->setLocalAccessor(
            [func, mode, rv32](ThreadContext *tc, PacketPtr pkt) -> Cycles {
                uint64_t ret = 0;
                if (rv32) {
                    pseudo_inst::pseudoInst<RegABI32>(tc, func, ret);
                } else {
                    pseudo_inst::pseudoInst<RegABI64>(tc, func, ret);
                }

                if (mode == BaseMMU::Read) {
                    pkt->setUintX(ret, ByteOrder::little);
                }

                return Cycles(1);
            });
    }

    return NoFault;
}

void
TLB::serialize(CheckpointOut &cp) const
{
    // Only store the entries in use.
    uint32_t _size = size - freeList.size();
    SERIALIZE_SCALAR(_size);
    SERIALIZE_SCALAR(lruSeq);

    uint32_t _count = 0;
    for (uint32_t x = 0; x < size; x++) {
        if (tlb[x].trieHandle != NULL)
            tlb[x].serializeSection(cp, csprintf("Entry%d", _count++));
    }
}

void
TLB::unserialize(CheckpointIn &cp)
{
    // Do not allow to restore with a smaller tlb.
    uint32_t _size;
    UNSERIALIZE_SCALAR(_size);
    if (_size > size) {
        fatal("TLB size less than the one in checkpoint!");
    }

    UNSERIALIZE_SCALAR(lruSeq);

    for (uint32_t x = 0; x < _size; x++) {
        // Old entries lack the VS PTE and may contain an artificial W=0.
        if (!cp.entryExists(csprintf("%s.Entry%d", currentSection(), x),
                            "gpte")) {
            continue;
        }

        TlbEntry *newEntry = freeList.front();
        freeList.pop_front();

        newEntry->unserializeSection(cp, csprintf("Entry%d", x));

        // Backward compatibility for the checkpoints without trieKey.
        if (newEntry->trieKey == 0) {
            Addr vpn = getVPNFromVAddr(newEntry->vaddr, AddrXlateMode::SV39);
            newEntry->trieKey = buildKey(vpn, newEntry->asid);
        }

        newEntry->trieHandle = trie.insert(
            newEntry->trieKey,
            TlbEntryTrie::MaxBits - newEntry->logBytes + PageShift, newEntry);
    }
}

TLB::TlbStats::TlbStats(statistics::Group *parent)
  : statistics::Group(parent),
    ADD_STAT(readHits, statistics::units::Count::get(), "read hits"),
    ADD_STAT(readMisses, statistics::units::Count::get(), "read misses"),
    ADD_STAT(readAccesses, statistics::units::Count::get(), "read accesses"),
    ADD_STAT(writeHits, statistics::units::Count::get(), "write hits"),
    ADD_STAT(writeMisses, statistics::units::Count::get(), "write misses"),
    ADD_STAT(writeAccesses, statistics::units::Count::get(), "write accesses"),
    ADD_STAT(hits, statistics::units::Count::get(),
             "Total TLB (read and write) hits", readHits + writeHits),
    ADD_STAT(misses, statistics::units::Count::get(),
             "Total TLB (read and write) misses", readMisses + writeMisses),
    ADD_STAT(accesses, statistics::units::Count::get(),
             "Total TLB (read and write) accesses",
             readAccesses + writeAccesses)
{
}

Port *
TLB::getTableWalkerPort()
{
    return &walker->getPort("port");
}

} // namespace gem5
