/*
 * Copyright (c) 2021 Advanced Micro Devices, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived from this
 * software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include "arch/amdgpu/common/pagetable_walker.hh"

#include <memory>

#include "arch/amdgpu/common/faults.hh"
#include "dev/amdgpu/amdgpu_device.hh"
#include "mem/abstract_mem.hh"
#include "mem/packet_access.hh"

namespace gem5
{

namespace AMDGPU
{

/*
 * Functional/atomic mode methods
 */
Fault
Walker::startFunctional(Addr base, Addr &addr, unsigned &logBytes,
                        BaseMMU::Mode mode, bool &_isSystem, uint16_t vmid)
{
    GenericPTE gpte;
    Addr vaddr = addr;
    Fault fault = startFunctional(base, vaddr, gpte, logBytes, mode, vmid);
    _isSystem = isSystem(gpte);
    addr = ((getPPN(gpte) << PageShift) + (vaddr & mask(logBytes)));

    return fault;
}

Fault
Walker::startFunctional(Addr base, Addr vaddr, GenericPTE &pte,
                        unsigned &logBytes, BaseMMU::Mode mode, uint16_t vmid)
{
    DPRINTF(GPUPTWalker,
            "Vega walker walker: %p funcState: %p "
            "funcState->walker %p\n",
            this, &funcState, funcState.getWalker());
    funcState.initState(mode, base, vaddr, true, vmid);
    return funcState.startFunctional(base, vaddr, pte, logBytes);
}

Fault
Walker::WalkerState::startFunctional(Addr base, Addr vaddr, GenericPTE &pte,
                                     unsigned &logBytes)
{
    Fault fault = NoFault;
    DPRINTF(GPUPTWalker,
            "Vega walker starting with addr: %#lx "
            "logical: %#lx\n",
            vaddr, vaddr >> PageShift);

    assert(!started);
    started = true;

    do {
        DPRINTF(GPUPTWalker, "Sending functional read to %#lx\n",
                read->getAddr());

        auto devmem = walker->system->getDeviceMemory(read);
        assert(devmem);
        devmem->access(read);

        fault = stepWalk();
        assert(fault == NoFault || read == NULL);

        state = nextState;
    } while (read);

    logBytes = entry.logBytes;
    pte = entry.pte;

    return fault;
}

/*
 * Timing mode methods
 */
void
Walker::startTiming(PacketPtr pkt, Addr base, Addr vaddr, BaseMMU::Mode mode,
                    uint16_t vmid)
{
    DPRINTF(GPUPTWalker,
            "Vega walker starting with addr: %#lx "
            "logical: %#lx\n",
            vaddr, vaddr >> PageShift);

    WalkerState *newState = new WalkerState(this, pkt);

    newState->initState(mode, base, vaddr, false, vmid);
    currStates.push_back(newState);
    DPRINTF(GPUPTWalker, "There are %ld walker states\n", currStates.size());

    newState->startWalk();
}

void
Walker::WalkerState::initState(BaseMMU::Mode _mode, Addr baseAddr, Addr vaddr,
                               bool is_functional, uint16_t vmid)
{
    DPRINTF(GPUPTWalker, "Walker::WalkerState::initState\n");
    DPRINTF(GPUPTWalker, "Walker::WalkerState::initState %p\n", this);
    DPRINTF(GPUPTWalker, "Walker::WalkerState::initState %d\n", state);
    assert(state == Ready);

    started = false;
    mode = _mode;
    timing = !is_functional;
    enableNX = true;
    dataSize = 8; // 64-bit PDEs / PTEs

    // The number of page-table levels is programmed by the driver into
    // GCVM_CONTEXTx_CNTL.PAGE_TABLE_DEPTH. This should be either 3 (4-level
    // page table) in gfx9 or 4 (5-level page table) in gfx1250. gem5 does
    // not support arbitrary values of this register. This depth check is
    // intended to switch between the 4-level and 5-level page table layouts.
    uint32_t depth = 0;
    if (walker->gpuDevice) {
        depth = walker->gpuDevice->getVM().getPageTableDepth(vmid);
    }

    Addr logical_addr = vaddr >> PageShift;
    State rootState = (depth >= 4) ? PDE3 : PDE2;
    // Each directory level indexes 9 bits of the page number; the root level's
    // index is the page number shifted past all lower levels.
    int rootShift = (rootState == PDE3) ? (4 * 9) : (3 * 9);
    Addr rootAddr = (((baseAddr >> 6) << 3) + (logical_addr >> rootShift))
                    << 3;

    state = rootState;
    nextState = rootState;

    DPRINTF(GPUPTWalker,
            "Setup walk with base %#lx depth %d root %s addr %#lx\n", baseAddr,
            depth, (rootState == PDE3) ? "PDE3" : "PDE2", rootAddr);

    // Start populating the VegaTlbEntry response
    entry.vaddr = logical_addr;

    // Prepare the read packet that will be used at each level
    Request::Flags flags = Request::PHYSICAL;

    RequestPtr request = std::make_shared<Request>(rootAddr, dataSize, flags,
                                                   walker->deviceRequestorId);

    read = new Packet(request, MemCmd::ReadReq);
    read->allocate();
}

void
Walker::WalkerState::startWalk()
{
    if (!started) {
        // Read the first PDE to begin
        DPRINTF(GPUPTWalker, "Sending timing read to %#lx\n", read->getAddr());

        started = true;
        sendPackets();
    } else {
        // This is mostly the same as stepWalk except we update the state and
        // send the new timing read request.
        timingFault = stepWalk();
        assert(timingFault == NoFault || read == NULL);

        state = nextState;

        if (read) {
            DPRINTF(GPUPTWalker, "Sending timing read to %#lx\n",
                    read->getAddr());
            sendPackets();
        } else {
            // Set physical page address in entry
            entry.paddr = walker->getPPN(entry.pte) << PageShift;
            entry.paddr += entry.vaddr & mask(entry.logBytes);

            // Insert to TLB
            assert(walker);
            assert(walker->tlb);
            walker->tlb->insert(entry.vaddr, entry);

            // Send translation return event
            walker->walkerResponse(this, entry, tlbPkt);
        }
    }
}

Fault
Walker::WalkerState::stepWalk()
{
    assert(state != Ready && state != Waiting && read);
    Fault fault = NoFault;
    uint64_t pte = read->getLE<uint64_t>();

    auto gpte = static_cast<CommonPTE>(pte);
    bool uncacheable = !gpte.c;
    Addr nextRead = 0;
    bool doEndWalk = false;

    walkStateMachine(pte, nextRead, doEndWalk, fault);

    if (doEndWalk) {
        DPRINTF(GPUPTWalker, "ending walk\n");
        endWalk();
    } else {
        PacketPtr oldRead = read;

        // If we didn't return, we're setting up another read.
        Request::Flags flags = oldRead->req->getFlags();
        flags.set(Request::UNCACHEABLE, uncacheable);
        RequestPtr request = std::make_shared<Request>(
            nextRead, oldRead->getSize(), flags, walker->deviceRequestorId);

        read = new Packet(request, MemCmd::ReadReq);
        read->allocate();

        delete oldRead;
    }

    return fault;
}

void
Walker::WalkerState::walkStateMachine(GenericPTE &gpte, Addr &nextRead,
                                      bool &doEndWalk, Fault &fault)
{
    CommonPTE pte = static_cast<CommonPTE>(gpte);

    Addr vaddr = entry.vaddr;
    bool badNX = pte.x && mode == BaseMMU::Execute && enableNX;
    Addr part1 = 0;
    Addr part2 = 0;
    bool translateFurther = false;

    switch (state) {
        case PDE3:
            if (walker->pBit(gpte)) {
                DPRINTF(GPUPTWalker, "Treating PDE3 as PTE: %#016x frag: %d\n",
                        (uint64_t)pte, pte.fragment);
                entry.pte = pte;
                int fragment = pte.fragment;
                entry.logBytes = PageShift + std::min(4 * 9, fragment);
                entry.vaddr <<= PageShift;
                entry.vaddr = entry.vaddr & ~mask(entry.logBytes);
                doEndWalk = true;
            }

            // Read the pde2Addr
            part1 = ((((uint64_t)pte) >> 6) << 3);
            part2 = offsetFunc(vaddr, 4 * 9, 3 * 9);
            nextRead = ((part1 + part2) << 3) & mask(48);
            DPRINTF(GPUPTWalker,
                    "Got PDE3 entry %#016x. write:%s->%#016x va:%#016x\n",
                    (uint64_t)pte, pte.w == 0 ? "yes" : "no", nextRead, vaddr);
            nextState = PDE2;
            break;
        case PDE2:
            if (walker->pBit(gpte)) {
                DPRINTF(GPUPTWalker, "Treating PDE2 as PTE: %#016x frag: %d\n",
                        (uint64_t)pte, pte.fragment);
                entry.pte = pte;
                int fragment = pte.fragment;
                entry.logBytes = PageShift + std::min(3 * 9, fragment);
                entry.vaddr <<= PageShift;
                entry.vaddr = entry.vaddr & ~mask(entry.logBytes);
                doEndWalk = true;
            }

            // Read the pde1Addr
            part1 = ((((uint64_t)pte) >> 6) << 3);
            part2 = offsetFunc(vaddr, 3 * 9, 2 * 9);
            nextRead = ((part1 + part2) << 3) & mask(48);
            DPRINTF(GPUPTWalker,
                    "Got PDE2 entry %#016x. write:%s->%#016x va:%#016x\n",
                    (uint64_t)pte, pte.w == 0 ? "yes" : "no", nextRead, vaddr);
            nextState = PDE1;
            break;
        case PDE1:
            if (walker->pBit(gpte)) {
                DPRINTF(GPUPTWalker, "Treating PDE1 as PTE: %#016x frag: %d\n",
                        (uint64_t)pte, pte.fragment);
                entry.pte = pte;
                int fragment = pte.fragment;
                entry.logBytes = PageShift + std::min(2 * 9, fragment);
                entry.vaddr <<= PageShift;
                entry.vaddr = entry.vaddr & ~mask(entry.logBytes);
                doEndWalk = true;
            }

            // Read the pde0Addr
            part1 = ((((uint64_t)pte) >> 6) << 3);
            part2 = offsetFunc(vaddr, 2 * 9, 9);
            nextRead = ((part1 + part2) << 3) & mask(48);
            DPRINTF(GPUPTWalker,
                    "Got PDE1 entry %#016x. write:%s->%#016x va: %#016x\n",
                    (uint64_t)pte, pte.w == 0 ? "yes" : "no", nextRead, vaddr);
            nextState = PDE0;
            break;
        case PDE0:
            if (walker->haveFBit()) {
                translateFurther = blockFragmentSize && !walker->fBit(gpte);
            }

            if (walker->pBit(gpte) || translateFurther) {
                DPRINTF(GPUPTWalker, "Treating PDE0 as PTE: %#016x frag: %d\n",
                        (uint64_t)pte, pte.fragment);
                entry.pte = pte;
                int fragment = pte.fragment;
                entry.logBytes = PageShift + std::min(9, fragment);
                entry.vaddr <<= PageShift;
                entry.vaddr = entry.vaddr & ~mask(entry.logBytes);
                doEndWalk = true;
            }
            // Read the PteAddr
            part1 = ((((uint64_t)pte) >> 6) << 3);
            if (walker->haveFBit() && walker->fBit(gpte)) {
                // For F bit we want to use the blockFragmentSize in the
                // previous PDE and the blockFragmentSize in this PTE for
                // offset function.
                part2 = offsetFunc(vaddr, blockFragmentSize,
                                   walker->getBlockFragmentSize(gpte));
            } else {
                part2 = offsetFunc(vaddr, 9, 0);
            }
            nextRead = ((part1 + part2) << 3) & mask(48);
            DPRINTF(GPUPTWalker,
                    "Got PDE0 entry %#016x. write:%s->%#016x va:%#016x\n",
                    (uint64_t)pte, pte.w == 0 ? "yes" : "no", nextRead, vaddr);
            nextState = PTE;
            break;
        case PTE:
            DPRINTF(GPUPTWalker, " PTE entry %#016x. write: %s va: %#016x\n",
                    (uint64_t)pte, pte.w == 0 ? "yes" : "no", vaddr);
            entry.pte = pte;
            entry.logBytes = PageShift;
            entry.vaddr <<= PageShift;
            entry.vaddr = entry.vaddr & ~mask(entry.logBytes);
            doEndWalk = true;
            break;
        default:
            panic("Unknown page table walker state %d!\n");
    }

    if (badNX || !pte.v) {
        doEndWalk = true;
        fault = pageFault(pte.v);
        // Intentionally send back to TLBs which have more information for
        // better error message prints instead of fatal()ing here.
        warn("Page fault on virtual address %#016x", vaddr);
        nextState = state;
    }
}

void
Walker::WalkerState::endWalk()
{
    nextState = Ready;
    delete read;
    read = NULL;
    walker->currStates.remove(this);
}

/**
 * Port related methods
 */
void
Walker::WalkerState::sendPackets()
{
    // If we're already waiting for the port to become available, just return.
    if (retrying) {
        return;
    }
    [[maybe_unused]] auto addr = read->getAddr();
    if (!walker->sendTiming(this, read)) {
        DPRINTF(GPUPTWalker, "Timing request for %#lx failed\n", addr);

        retrying = true;
    }
    // No lines after sendTiming because the state might be freed
    // else {
    //     DPRINTF(GPUPTWalker, "Timing request for %#lx successful\n",
    //             addr);
    // }
}

bool
Walker::sendTiming(WalkerState *sending_walker, PacketPtr pkt)
{
    auto walker_state = new WalkerSenderState(sending_walker);
    pkt->pushSenderState(walker_state);

    // If hit, send the response pkt immediately.
    PWCEntry *entry = pwc.findEntry(pkt->getAddr());
    if (entry != nullptr) {
        DPRINTF(GPUPTWalker, "PTE found in buffer, skipping timing request.");
        pkt->setLE<uint64_t>(entry->pteEntry);

        recvTimingResp(pkt);

        return true;
    }

    if (port.sendTimingReq(pkt)) {
        DPRINTF(GPUPTWalker, "Sending timing read to %#lx from walker %p\n",
                pkt->getAddr(), sending_walker);

        return true;
    } else {
        (void)pkt->popSenderState();
        delete walker_state;
    }

    return false;
}

bool
Walker::WalkerPort::recvTimingResp(PacketPtr pkt)
{
    walker->recvTimingResp(pkt);

    return true;
}

void
Walker::recvTimingResp(PacketPtr pkt)
{
    WalkerSenderState *senderState =
        safe_cast<WalkerSenderState *>(pkt->popSenderState());

    DPRINTF(GPUPTWalker, "Got response for %#lx from walker %p -- %#lx\n",
            pkt->getAddr(), senderState->senderWalk, pkt->getLE<uint64_t>());
    // on PWC miss, add the entry to PWC
    if (enable_pwc && pwc.findEntry(pkt->getAddr()) == nullptr) {
        pwc.insert(pkt->getAddr(), pkt->getLE<uint64_t>());
    }

    senderState->senderWalk->startWalk();

    delete senderState;
}

void
Walker::invalidatePWC()
{
    for (auto &i : pwc) {
        if (i.valid) {
            pwc.invalidate(&i);
        }
    }
}

void
Walker::WalkerPort::recvReqRetry()
{
    walker->recvReqRetry();
}

void
Walker::recvReqRetry()
{
    std::list<WalkerState *>::iterator iter;
    for (iter = currStates.begin(); iter != currStates.end();) {
        WalkerState *walkerState = *(iter);
        // retry() might finish the walk, thus the current iterator
        // might be invalid after retry(). Need to update iter now
        iter++;
        if (walkerState->isRetrying()) {
            walkerState->retry();
        }
    }
}

void
Walker::walkerResponse(WalkerState *state, VegaTlbEntry &entry, PacketPtr pkt)
{
    tlb->walkerResponse(entry, pkt);

    delete state;
}

/*
 *  Helper methods
 */
bool
Walker::WalkerState::isRetrying()
{
    return retrying;
}

void
Walker::WalkerState::retry()
{
    retrying = false;
    sendPackets();
}

Fault
Walker::WalkerState::pageFault(bool present)
{
    DPRINTF(GPUPTWalker, "Raising page fault.\n");
    ExceptionCode code;
    if (mode == BaseMMU::Read) {
        code = ExceptionCode::LOAD_PAGE;
    } else if (mode == BaseMMU::Write) {
        code = ExceptionCode::STORE_PAGE;
    } else {
        code = ExceptionCode::INST_PAGE;
    }
    if (mode == BaseMMU::Execute && !enableNX) {
        mode = BaseMMU::Read;
    }
    return std::make_shared<PageFault>(entry.vaddr, code, present, mode, true);
}

uint64_t
Walker::WalkerState::offsetFunc(Addr logicalAddr, int top, int lsb)
{
    // top can be up to 4 * 9 (36) for the PDB3 root level, so use 64-bit math.
    assert(top <= 48);
    assert(lsb < 48);
    return ((logicalAddr & ((1ULL << top) - 1)) >> lsb);
}

uint64_t
Walker::getPPN(GenericPTE pte)
{
    if (getGfxVersion() == GfxVersion::gfx1250) {
        Gfx12PTE g12pte = static_cast<Gfx12PTE>(pte);

        return g12pte.ppn;
    }

    Gfx9PTE g9pte = static_cast<Gfx9PTE>(pte);

    return g9pte.ppn;
}

uint64_t
Walker::getBlockFragmentSize(GenericPTE gpte)
{
    if (getGfxVersion() == GfxVersion::gfx1250) {
        Gfx12PDE g12pde = static_cast<Gfx12PDE>(gpte);

        return g12pde.blockFragmentSize;
    }

    Gfx9PDE g9pde = static_cast<Gfx9PDE>(gpte);

    return g9pde.blockFragmentSize;
}

int
Walker::getMtype(GenericPTE gpte)
{
    if (getGfxVersion() == GfxVersion::gfx1250) {
        Gfx12PTE g12pte = static_cast<Gfx12PTE>(gpte);

        return g12pte.m;
    }

    Gfx9PTE g9pte = static_cast<Gfx9PTE>(gpte);

    return g9pte.m;
}

bool
Walker::isSystem(GenericPTE gpte)
{
    CommonPTE cpte = static_cast<CommonPTE>(gpte);

    return cpte.s;
}

bool
Walker::haveFBit()
{
    if (getGfxVersion() != GfxVersion::gfx1250) {
        return true;
    }

    return false;
}

bool
Walker::fBit(GenericPTE gpte)
{
    if (getGfxVersion() != GfxVersion::gfx1250) {
        Gfx9PTE g9pte = static_cast<Gfx9PTE>(gpte);

        return g9pte.f;
    }

    return false;
}

bool
Walker::pBit(GenericPTE gpte)
{
    if (getGfxVersion() == GfxVersion::gfx1250) {
        Gfx12PDE g12pde = static_cast<Gfx12PDE>(gpte);

        return g12pde.p;
    }

    Gfx9PDE g9pde = static_cast<Gfx9PDE>(gpte);

    return g9pde.p;
}

GfxVersion
Walker::getGfxVersion()
{
    assert(gpuDevice);
    return gpuDevice->getGfxVersion();
}

/**
 * gem5 methods
 */
Port &
Walker::getPort(const std::string &if_name, PortID idx)
{
    if (if_name == "port") {
        return port;
    } else {
        return ClockedObject::getPort(if_name, idx);
    }
}

} // namespace AMDGPU
} // namespace gem5
