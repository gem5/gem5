/*
 * Copyright (c) 2010-2014, 2025 Arm Limited
 * Copyright (c) 2012-2013 AMD
 * Copyright (c) 2022-2023 The University of Edinburgh
 * Copyright (c) 2026 Google LLC
 * All rights reserved.
 *
 * The license below extends only to copyright in the software and shall
 * not be construed as granting a license to any other intellectual
 * property including but not limited to intellectual property relating
 * to a hardware implementation of the functionality of the software
 * licensed hereunder.  You may use the software subject to the license
 * terms below provided that you ensure that this notice is replicated
 * unmodified and in its entirety in all distributions of the software,
 * modified or unmodified, in source code or in binary form.
 *
 * Copyright (c) 2004-2006 The Regents of The University of Michigan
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

#include "cpu/o3/fetch.hh"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <deque>
#include <iterator>
#include <list>
#include <map>
#include <queue>
#include <utility>

#include "arch/generic/tlb.hh"
#include "base/logging.hh"
#include "base/types.hh"
#include "cpu/base.hh"
#include "cpu/exetrace.hh"
#include "cpu/nop_static_inst.hh"
#include "cpu/o3/cpu.hh"
#include "cpu/o3/dyn_inst.hh"
#include "cpu/o3/limits.hh"
#include "debug/Activity.hh"
#include "debug/Drain.hh"
#include "debug/Fetch.hh"
#include "debug/O3CPU.hh"
#include "mem/packet.hh"
#include "params/BaseO3CPU.hh"
#include "sim/byteswap.hh"
#include "sim/core.hh"
#include "sim/cur_tick.hh"
#include "sim/eventq.hh"
#include "sim/full_system.hh"
#include "sim/system.hh"

namespace gem5
{

namespace o3
{

// clang-format off
std::string Fetch::FetchStatGroup::statusStrings[ThreadStatusMax] = {
    "running",
    "idle",
    "squashing",
    "blocked",
    "fetching",
    "trapPending",
    "quiescePending",
    "itlbWait",
    "icacheWaitResponse",
    "icacheWaitRetry",
    "icacheAccessComplete",
    "ftqWait",
    "noGoodAddr",
};

std::string Fetch::FetchStatGroup::statusDefinitions[ThreadStatusMax] = {
    "Number of cycles fetch has run and was not squashing or blocked",
    "Number of cycles fetch was idle",
    "Number of cycles fetch has spent squashing",
    "Number of cycles fetch has spent blocked",
    "Not in use",
    "Number of cycles fetch is waiting for a trap to be processed",
    "Number of cycles fetch is waiting for a quiesce instr. to be processed",
    "Number of cycles fetch is waiting for the ITLB to respond translation",
    "Number of cycles fetch is waiting for the Icache to respond",
    "Number of cycles fetch is waiting for the Icache to retry",
    "Number of cycles fetch is resuming after Icache access",
    "Number of cycles fetch is waiting for the FTQ to become ready",
    "Number of cycles fetch is in a 'NoGoodAddr' state",
};
// clang-format on

Fetch::IcachePort::IcachePort(Fetch *_fetch, CPU *_cpu) :
        RequestPort(_cpu->name() + ".icache_port"), fetch(_fetch)
{}

Fetch::Fetch(CPU *_cpu, const BaseO3CPUParams &params)
    : fetchPolicy(params.smtFetchPolicy),
      cpu(_cpu),
      bac(nullptr),
      ftq(nullptr),
      instBuffer(_cpu->name() + ".fetch.instBuffer", params.numThreads,
                 params.fetchBufferSize),
      decoupledFrontEnd(params.decoupledFrontEnd),
      decodeToFetchDelay(params.decodeToFetchDelay),
      renameToFetchDelay(params.renameToFetchDelay),
      iewToFetchDelay(params.iewToFetchDelay),
      commitToFetchDelay(params.commitToFetchDelay),
      fetchWidth(params.fetchWidth),
      decodeWidth(params.decodeWidth),
      retryPkt(NULL),
      retryTid(InvalidThreadID),
      cacheBlkSize(cpu->cacheLineSize()),
      fetchBufferSize(params.fetchBufferSize),
      fetchBufferMask(fetchBufferSize - 1),
      fetchQueueSize(params.fetchQueueSize),
      numThreads(params.numThreads),
      numFetchingThreads(params.smtNumFetchingThreads),
      icachePort(this, _cpu),
      finishTranslationEvent(this),
      maxFTPerCycle(params.maxFTPerCycle),
      maxTakenPredPerCycle(params.maxTakenPredPerCycle),
      fetchLineBufferEntries(params.fetchLineBufferEntries),
      fetchStats(_cpu, this)
{
    fatal_if(fetchLineBufferEntries == 0,
             "fetchLineBufferEntries must be >= 1\n");
    warn_if(!decoupledFrontEnd && fetchLineBufferEntries > 1,
            "fetchLineBufferEntries (%u) > 1 is ignored without "
            "decoupledFrontEnd\n",
            fetchLineBufferEntries);
    if (numThreads > MaxThreads)
        fatal("numThreads (%d) is larger than compiled limit (%d),\n"
              "\tincrease MaxThreads in src/cpu/o3/limits.hh\n",
              numThreads, static_cast<int>(MaxThreads));
    if (fetchWidth > MaxWidth)
        fatal("fetchWidth (%d) is larger than compiled limit (%d),\n"
             "\tincrease MaxWidth in src/cpu/o3/limits.hh\n",
             fetchWidth, static_cast<int>(MaxWidth));
    if (fetchBufferSize > cacheBlkSize)
        fatal("fetch buffer size (%u bytes) is greater than the cache "
              "block size (%u bytes)\n", fetchBufferSize, cacheBlkSize);
    if (cacheBlkSize % fetchBufferSize)
        fatal("cache block (%u bytes) is not a multiple of the "
              "fetch buffer (%u bytes)\n", cacheBlkSize, fetchBufferSize);
    if (decoupledFrontEnd && (numThreads > 1)) {
        fatal("Decoupled front-end was not tested with multiple threads.");
    }

    for (int i = 0; i < MaxThreads; i++) {
        fetchStatus[i] = Idle;
        decoder[i] = nullptr;
        pc[i].reset(params.isa[0]->newPCState());
        fetchOffset[i] = 0;
        macroop[i] = nullptr;
        delayedCommit[i] = false;
        stalls[i] = {false, false};
        lastIcacheStall[i] = 0;
        issuePipelinedIfetch[i] = false;
    }

    for (ThreadID tid = 0; tid < numThreads; tid++) {
        decoder[tid] = params.decoder[tid];
    }

    // Get the size of an instruction.
    instSize = decoder[0]->moreBytesSize();
}

std::string Fetch::name() const { return cpu->name() + ".fetch"; }

void
Fetch::regProbePoints()
{
    ppFetch = new ProbePointArg<DynInstPtr>(cpu->getProbeManager(), "Fetch");
    ppFetchRequestSent = new ProbePointArg<RequestPtr>(cpu->getProbeManager(),
                                                       "FetchRequest");

}

Fetch::FetchStatGroup::FetchStatGroup(CPU *cpu, Fetch *fetch)
    : statistics::Group(cpu, "fetch"),
      ADD_STAT(status, statistics::units::Cycle::get(), "Fetch status cycles"),
      ADD_STAT(predictedBranches, statistics::units::Count::get(),
               "Number of branches that fetch has predicted taken"),
      ADD_STAT(
          miscStallCycles, statistics::units::Cycle::get(),
          "Number of cycles fetch has spent waiting on interrupts, or bad "
          "addresses, or out of MSHRs"),
      ADD_STAT(pendingDrainCycles, statistics::units::Cycle::get(),
               "Number of cycles fetch has spent waiting on pipes to drain"),
      ADD_STAT(noActiveThreadStallCycles, statistics::units::Cycle::get(),
               "Number of stall cycles due to no active thread to fetch from"),
      ADD_STAT(cacheLines, statistics::units::Count::get(),
               "Number of cache lines fetched"),
      ADD_STAT(icacheSquashes, statistics::units::Count::get(),
               "Number of outstanding Icache misses that were squashed"),
      ADD_STAT(tlbSquashes, statistics::units::Count::get(),
               "Number of outstanding ITLB misses that were squashed"),
      ADD_STAT(nisnDist, statistics::units::Count::get(),
               "Number of instructions fetched each cycle (Total)"),
      ADD_STAT(idleRate, statistics::units::Ratio::get(),
               "Ratio of cycles fetch was idle"),
      ADD_STAT(ftNumber, statistics::units::Count::get(),
               "Number of fetch targets processed each cycle (Total)")
{
    status.init(ThreadStatusMax).flags(statistics::pdf | statistics::nozero);
    for (int i = 0; i < ThreadStatusMax; ++i) {
        status.subname(i, statusStrings[i]);
        status.subdesc(i, statusDefinitions[i]);
    }
    predictedBranches.prereq(predictedBranches);
    cacheLines.prereq(cacheLines);
    miscStallCycles.prereq(miscStallCycles);
    pendingDrainCycles.prereq(pendingDrainCycles);
    noActiveThreadStallCycles.prereq(noActiveThreadStallCycles);
    icacheSquashes.prereq(icacheSquashes);
    tlbSquashes.prereq(tlbSquashes);
    ftNumber.init(0, fetch->maxFTPerCycle, 1);
    nisnDist
        .init(/* base value */ 0,
              /* last value */ fetch->fetchWidth,
              /* bucket size */ 1)
        .flags(statistics::pdf);
    idleRate.prereq(idleRate);
    idleRate = status[Idle] / cpu->baseStats.numCycles;
}
void
Fetch::setTimeBuffer(TimeBuffer<TimeStruct> *time_buffer)
{
    timeBuffer = time_buffer;

    // Create wires to get information from proper places in time buffer.
    fromDecode = timeBuffer->getWire(-decodeToFetchDelay);
    fromRename = timeBuffer->getWire(-renameToFetchDelay);
    fromIEW = timeBuffer->getWire(-iewToFetchDelay);
    fromCommit = timeBuffer->getWire(-commitToFetchDelay);

    // Create a wire to send information to BAC. There is no delay between
    // the BAC and fetch stage as the BAC stage does the PC updated
    // functionality and holds the branch predictor.
    toBAC = timeBuffer->getWire(0);
}

void
Fetch::setActiveThreads(std::list<ThreadID> *at_ptr)
{
    activeThreads = at_ptr;
}

void
Fetch::setBACandFTQPtr(BAC *bac_ptr, FTQ *ftq_ptr)
{
    // Set pointer to the fetch target queue
    bac = bac_ptr;
    ftq = ftq_ptr;
}

void
Fetch::setFetchQueue(TimeBuffer<FetchStruct> *ftb_ptr)
{
    // Create wire to write information to proper place in fetch time buf.
    toDecode = ftb_ptr->getWire(0);
}

void
Fetch::startupStage()
{
    assert(bac != nullptr);
    assert(ftq != nullptr);
    assert(priorityList.empty());
    resetStage();

    // Fetch needs to start fetching instructions at the very beginning,
    // so it must start up in active state.
    switchToActive();
}

void
Fetch::clearLineBuffer(ThreadID tid)
{
    truncateLineBufferFrom(tid, lineBuffer[tid].begin());
    // A retry packet is always owned by a WaitRetry entry of its thread.
    assert(retryTid != tid);
}

void
Fetch::cancelRetryIfOwned(ThreadID tid, const LineBufferEntry &entry)
{
    if (entry.state == LineEntryState::WaitRetry && retryTid == tid &&
        retryPkt && retryPkt->req == entry.req) {
        delete retryPkt;
        retryPkt = nullptr;
        retryTid = InvalidThreadID;
    }
}

void
Fetch::truncateLineBufferFrom(ThreadID tid,
                              std::deque<LineBufferEntry>::iterator first)
{
    for (auto entry_it = first; entry_it != lineBuffer[tid].end();
         ++entry_it) {
        cancelRetryIfOwned(tid, *entry_it);
    }
    lineBuffer[tid].erase(first, lineBuffer[tid].end());
}

bool
Fetch::hasPendingLineBuffer(ThreadID tid) const
{
    for (const auto &entry : lineBuffer[tid]) {
        if (entry.state != LineEntryState::Ready &&
            entry.state != LineEntryState::Faulted) {
            return true;
        }
    }
    return false;
}

void
Fetch::clearStates(ThreadID tid)
{
    fetchStatus[tid] = Running;
    set(pc[tid], cpu->pcState(tid));
    fetchOffset[tid] = 0;
    macroop[tid] = NULL;
    delayedCommit[tid] = false;
    clearLineBuffer(tid);
    stalls[tid].decode = false;
    stalls[tid].drain = false;
    instBuffer.invalidateAll(tid);
    fetchQueue[tid].clear();

    // TODO not sure what to do with priorityList for now
    // priorityList.push_back(tid);

    // Clear out any of this thread's instructions being sent to decode.
    for (int i = -cpu->fetchQueue.getPast();
         i <= cpu->fetchQueue.getFuture(); ++i) {
        FetchStruct& fetch_struct = cpu->fetchQueue[i];
        removeCommThreadInsts(tid, fetch_struct);
    }
}

void
Fetch::resetStage()
{
    numInst = 0;
    interruptPending = false;
    if (retryPkt) {
        delete retryPkt;
        retryPkt = nullptr;
    }
    retryTid = InvalidThreadID;
    cacheBlocked = false;

    priorityList.clear();

    // Setup PC and nextPC with initial state.
    for (ThreadID tid = 0; tid < numThreads; ++tid) {
        fetchStatus[tid] = Running;
        set(pc[tid], cpu->pcState(tid));
        fetchOffset[tid] = 0;
        macroop[tid] = NULL;

        delayedCommit[tid] = false;
        lineBuffer[tid].clear();

        stalls[tid].decode = false;
        stalls[tid].drain = false;

        instBuffer.invalidateAll(tid);

        fetchQueue[tid].clear();

        priorityList.push_back(tid);
    }

    wroteToTimeBuffer = false;
    _status = Inactive;
}

void
Fetch::processCacheCompletion(PacketPtr pkt)
{
    ThreadID tid = cpu->contextToThread(pkt->req->contextId());

    DPRINTF(Fetch, "[tid:%i] Waking up from cache miss.\n", tid);
    assert(!cpu->switchedOut());

    auto &lb = lineBuffer[tid];
    auto it =
        std::find_if(lb.begin(), lb.end(), [pkt](const LineBufferEntry &e) {
            return e.req == pkt->req;
        });

    // Drop the response if its request was squashed, a trap is pending, or
    // fetch is no longer waiting on this demand access.
    if (it == lb.end() || fetchStatus[tid] == TrapPending ||
        (it->isDemand && fetchStatus[tid] != IcacheWaitResponse)) {
        if (it != lb.end()) {
            truncateLineBufferFrom(tid, it);
        }
        ++fetchStats.icacheSquashes;
        delete pkt;
        return;
    }
    assert(it->state == LineEntryState::InFlight);

    if (!it->isDemand) {
        // Keep the lookahead block until fetch demands it.
        const uint8_t *data = pkt->getConstPtr<uint8_t>();
        it->data.assign(data, data + fetchBufferSize);
        it->state = LineEntryState::Ready;
        pkt->req->setAccessLatency();
        cpu->ppInstAccessComplete->notify(pkt);
        delete pkt;
        return;
    }

    // Fetch is stalled on this block, which is always the head entry.
    assert(it == lb.begin());
    instBuffer.insert(tid, it->blockPC, pkt->getConstPtr<uint8_t>());
    lb.pop_front();

    // Wake up the CPU (if it went to sleep and was waiting on
    // this completion event).
    cpu->wakeCPU();

    DPRINTF(Activity, "[tid:%i] Activating fetch due to cache completion\n",
            tid);

    switchToActive();

    // Only switch to IcacheAccessComplete if we're not stalled as well.
    if (checkStall(tid)) {
        fetchStatus[tid] = Blocked;
    } else {
        fetchStatus[tid] = IcacheAccessComplete;
    }

    pkt->req->setAccessLatency();
    cpu->ppInstAccessComplete->notify(pkt);
    delete pkt;
}

void
Fetch::drainResume()
{
    instBuffer.flushAll();
    for (ThreadID i = 0; i < numThreads; ++i) {
        lineBuffer[i].clear();
        stalls[i].decode = false;
        stalls[i].drain = false;
    }
}

void
Fetch::drainSanityCheck() const
{
    assert(isDrained());
    assert(retryPkt == NULL);
    assert(retryTid == InvalidThreadID);
    assert(!cacheBlocked);
    assert(!interruptPending);

    for (ThreadID i = 0; i < numThreads; ++i) {
        assert(!hasPendingLineBuffer(i));
        assert(fetchStatus[i] == Idle || stalls[i].drain);
    }
}

bool
Fetch::isDrained() const
{
    /* Make sure that threads are either idle of that the commit stage
     * has signaled that draining has completed by setting the drain
     * stall flag. This effectively forces the pipeline to be disabled
     * until the whole system is drained (simulation may continue to
     * drain other components).
     */
    for (ThreadID i = 0; i < numThreads; ++i) {
        // Verify fetch queues and in-flight line buffer entries are drained
        if (!fetchQueue[i].empty() || hasPendingLineBuffer(i)) {
            return false;
        }

        // Return false if not idle or drain stalled
        if (fetchStatus[i] != Idle) {
            if (fetchStatus[i] == Blocked && stalls[i].drain)
                continue;
            else
                return false;
        }
    }

    // The cache has refused a request and is going to call recvReqRetry(),
    // also if the request has been squashed since.
    if (cacheBlocked) {
        return false;
    }

    /* The pipeline might start up again in the middle of the drain
     * cycle if the finish translation event is scheduled, so make
     * sure that's not the case.
     */
    return !finishTranslationEvent.scheduled();
}

void
Fetch::takeOverFrom()
{
    assert(cpu->getInstPort().isConnected());
    resetStage();
    switchToActive();
}

void
Fetch::drainStall(ThreadID tid)
{
    assert(cpu->isDraining());
    assert(!stalls[tid].drain);
    DPRINTF(Drain, "%i: Thread drained.\n", tid);
    stalls[tid].drain = true;
}

void
Fetch::wakeFromQuiesce()
{
    DPRINTF(Fetch, "Waking up from quiesce\n");
    // Hopefully this is safe
    // @todo: Allow other threads to wake from quiesce.
    fetchStatus[0] = Running;
}

void
Fetch::switchToActive()
{
    if (_status == Inactive) {
        DPRINTF(Activity, "Activating stage.\n");

        cpu->activateStage(CPU::FetchIdx);

        _status = Active;
    }
}

void
Fetch::switchToInactive()
{
    if (_status == Active) {
        DPRINTF(Activity, "Deactivating stage.\n");

        cpu->deactivateStage(CPU::FetchIdx);

        _status = Inactive;
    }
}

void
Fetch::deactivateThread(ThreadID tid)
{
    // Update priority list
    auto thread_it = std::find(priorityList.begin(), priorityList.end(), tid);
    if (thread_it != priorityList.end()) {
        priorityList.erase(thread_it);
    }
}

bool
Fetch::ftqReady(ThreadID tid, bool &status_change)
{
    if (!decoupledFrontEnd) {
        return true;
    }
    // If the FTQ is empty, wait until it is available.
    // Need at least two cycles for now.
    if (!ftq->isHeadReady(tid)) {
        fetchStatus[tid] = FtqWait;
        status_change = true;
        return false;
    }
    return true;
}

bool
Fetch::fetchCacheLine(Addr vaddr, ThreadID tid, Addr pc, bool is_demand)
{
    Fault fault = NoFault;

    assert(!cpu->switchedOut());

    // @todo: not sure if these should block translation.
    //AlphaDep
    if (cacheBlocked) {
        DPRINTF(Fetch, "[tid:%i] Can't fetch cache line, cache blocked\n",
                tid);
        return false;
    } else if (checkInterrupt(pc) && !delayedCommit[tid]) {
        // Hold off fetch from getting new instructions when:
        // Cache is blocked, or
        // while an interrupt is pending and we're not in PAL mode, or
        // fetch is switched out.
        DPRINTF(Fetch, "[tid:%i] Can't fetch cache line, interrupt pending\n",
                tid);
        return false;
    }

    // Align the fetch address to the start of a fetch buffer segment.
    Addr fetchBufferBlockPC = fetchBufferAlignPC(vaddr);

    DPRINTF(Fetch, "[tid:%i] Fetching cache line %#x for addr %#x%s\n", tid,
            fetchBufferBlockPC, vaddr, is_demand ? "" : " (lookahead)");

    // Setup the request to do a read of the first instruction's address.
    // Set the appropriate read size and flags as well.
    // Build request here.
    RequestPtr mem_req = std::make_shared<Request>(
        fetchBufferBlockPC, fetchBufferSize,
        Request::INST_FETCH, cpu->instRequestorId(), pc,
        cpu->thread[tid]->contextId());

    mem_req->taskId(cpu->taskId());

    LineBufferEntry entry;
    entry.blockPC = fetchBufferBlockPC;
    entry.req = mem_req;
    entry.isDemand = is_demand;
    lineBuffer[tid].push_back(std::move(entry));

    // Initiate translation of the icache block. The translation may finish
    // (and drop the new entry) before translateTiming() returns.
    if (is_demand) {
        fetchStatus[tid] = ItlbWait;
    }
    FetchTranslation *trans = new FetchTranslation(this);
    cpu->mmu->translateTiming(mem_req, cpu->thread[tid]->getTC(),
                              trans, BaseMMU::Execute);
    return true;
}

InstructionBuffer::Entry *
Fetch::consumeReadyLineBuffer(ThreadID tid, Addr block_pc)
{
    if (!lineBuffer[tid].empty() &&
        lineBuffer[tid].front().blockPC == block_pc &&
        lineBuffer[tid].front().state == LineEntryState::Ready) {
        LineBufferEntry &head = lineBuffer[tid].front();
        InstructionBuffer::Entry *inserted =
            instBuffer.insert(tid, head.blockPC, head.data.data());
        lineBuffer[tid].pop_front();
        return inserted;
    }
    return nullptr;
}

InstructionBuffer::Entry *
Fetch::lookupOrRequestLineBuffer(ThreadID tid, Addr fetch_addr, Addr pc_addr,
                                 bool &status_change)
{
    auto &lb = lineBuffer[tid];
    const Addr block_pc = fetchBufferAlignPC(fetch_addr);

    // Lookahead entries ahead of the demanded block are off-path.
    while (!lb.empty() && lb.front().blockPC != block_pc) {
        cancelRetryIfOwned(tid, lb.front());
        lb.pop_front();
    }
    // Refetch a faulted lookahead block on demand to raise its fault.
    if (!lb.empty() && lb.front().state == LineEntryState::Faulted) {
        lb.pop_front();
        assert(lb.empty());
    }

    if (!lb.empty()) {
        LineBufferEntry &head = lb.front();
        if (head.state == LineEntryState::Ready) {
            return consumeReadyLineBuffer(tid, block_pc);
        }
        // Promote the outstanding lookahead request to the demand request.
        // Retarget its PC from the block address to the demand PC so that a
        // translation fault reports the precise address.
        head.isDemand = true;
        head.req->setPC(pc_addr);
        if (head.state == LineEntryState::Translating) {
            fetchStatus[tid] = ItlbWait;
        } else {
            // Invalidate the previous block when promoting an already-sent
            // lookahead request so N>1 matches N=1 demand invalidation.
            instBuffer.invalidateAll(tid);
            if (head.state == LineEntryState::WaitRetry) {
                fetchStatus[tid] = IcacheWaitRetry;
            } else {
                fetchStatus[tid] = IcacheWaitResponse;
            }
        }
        status_change = true;
        return nullptr;
    }

    DPRINTF(Fetch,
            "[tid:%i] Attempting to translate and read "
            "instruction, starting at PC %#x.\n",
            tid, pc_addr);

    // Timing responses never arrive inside sendTimingReq(), so the new
    // demand block cannot be ready yet.
    fetchCacheLine(fetch_addr, tid, pc_addr);
    return nullptr;
}

void
Fetch::finishTranslation(const Fault &fault, const RequestPtr &mem_req)
{
    ThreadID tid = cpu->contextToThread(mem_req->contextId());

    assert(!cpu->switchedOut());

    auto &lb = lineBuffer[tid];
    auto it = std::find_if(
        lb.begin(), lb.end(), [&mem_req](const LineBufferEntry &e) {
            return e.req == mem_req && e.state == LineEntryState::Translating;
        });

    // Wake up CPU if it was idle. Not for a lookahead request: no stage
    // waits for it, and it is issued in a tick in which possibly no stage is
    // active. Waking the CPU then would count the cycles it was idle again
    // and run this tick a second time.
    if (it == lb.end() || it->isDemand) {
        cpu->wakeCPU();
    }

    if (it == lb.end() || fetchStatus[tid] == TrapPending ||
        (it->isDemand && fetchStatus[tid] != ItlbWait)) {
        DPRINTF(Fetch, "[tid:%i] Ignoring itlb completed after squash\n",
                tid);
        if (it != lb.end()) {
            truncateLineBufferFrom(tid, it);
        }
        ++fetchStats.tlbSquashes;
        return;
    }

    // A lookahead block that faults or leaves physical memory becomes a
    // Faulted tombstone: lookahead stops there, and the demand fetch of the
    // block raises the fault (or NoGoodAddr) precisely.
    if (!it->isDemand &&
        (fault != NoFault || !cpu->system->isMemAddr(mem_req->getPaddr()))) {
        it->state = LineEntryState::Faulted;
        it->req = nullptr;
        truncateLineBufferFrom(tid, std::next(it));
        return;
    }

    // If translation was successful, attempt to read the icache block.
    if (fault == NoFault) {
        // Check that we're not going off into random memory
        // If we have, just wait around for commit to squash something and put
        // us on the right track
        if (!cpu->system->isMemAddr(mem_req->getPaddr())) {
            warn("Address %#x is outside of physical memory, stopping fetch\n",
                    mem_req->getPaddr());
            fetchStatus[tid] = NoGoodAddr;
            clearLineBuffer(tid);
            return;
        }

        // Another request holds the I-cache retry slot. Drop this one; a
        // demand block is requested again by fetch().
        if (cacheBlocked) {
            DPRINTF(Fetch,
                    "[tid:%i] Cache blocked, dropping translated "
                    "request\n",
                    tid);
            const bool was_demand = it->isDemand;
            truncateLineBufferFrom(tid, it);
            if (was_demand) {
                fetchStatus[tid] = Running;
                _status = updateFetchStatus();
            }
            return;
        }

        // Build packet here.
        PacketPtr data_pkt = new Packet(mem_req, MemCmd::ReadReq);
        data_pkt->dataDynamic(new uint8_t[fetchBufferSize]);

        if (it->isDemand) {
            instBuffer.invalidateAll(tid);
        }

        DPRINTF(Fetch, "Fetch: Doing instruction read.\n");

        fetchStats.cacheLines++;

        // Access the cache.
        if (!icachePort.sendTimingReq(data_pkt)) {
            assert(retryPkt == NULL);
            assert(retryTid == InvalidThreadID);
            DPRINTF(Fetch, "[tid:%i] Out of MSHRs!\n", tid);

            it->state = LineEntryState::WaitRetry;
            if (it->isDemand) {
                fetchStatus[tid] = IcacheWaitRetry;
            }
            retryPkt = data_pkt;
            retryTid = tid;
            cacheBlocked = true;
        } else {
            DPRINTF(Fetch, "[tid:%i] Doing Icache access.\n", tid);
            it->state = LineEntryState::InFlight;
            if (it->isDemand) {
                DPRINTF(Activity,
                        "[tid:%i] Activity: Waiting on I-cache "
                        "response.\n",
                        tid);
                lastIcacheStall[tid] = curTick();
                fetchStatus[tid] = IcacheWaitResponse;
            }
            // Notify Fetch Request probe when a packet containing a fetch
            // request is successfully sent
            ppFetchRequestSent->notify(mem_req);
        }
    } else {
        // Don't send an instruction to decode if we can't handle it.
        if (!(numInst < fetchWidth) ||
                !(fetchQueue[tid].size() < fetchQueueSize)) {
            assert(!finishTranslationEvent.scheduled());
            finishTranslationEvent.setFault(fault);
            finishTranslationEvent.setReq(mem_req);
            cpu->schedule(finishTranslationEvent,
                          cpu->clockEdge(Cycles(1)));
            return;
        }
        DPRINTF(Fetch, "[tid:%i] Got back req with addr %#x\n", tid,
                mem_req->getVaddr());
        // Translation faulted, icache request won't be sent.
        clearLineBuffer(tid);

        // Send the fault to commit.  This thread will not do anything
        // until commit handles the fault.  The only other way it can
        // wake up is if a squash comes along and changes the PC.
        const PCStateBase &fetch_pc = *pc[tid];

        DPRINTF(Fetch, "[tid:%i] Translation faulted, building noop.\n", tid);
        // We will use a nop in order to carry the fault.
        DynInstPtr instruction = buildInst(tid, nopStaticInstPtr, nullptr,
                fetch_pc, fetch_pc, false);
        instruction->setNotAnInst();

        instruction->setPredTarg(fetch_pc);
        instruction->fault = fault;
        wroteToTimeBuffer = true;

        DPRINTF(Activity, "Activity this cycle.\n");
        cpu->activityThisCycle();

        fetchStatus[tid] = TrapPending;

        DPRINTF(Fetch, "[tid:%i] Blocked, need to handle the trap.\n", tid);
        DPRINTF(Fetch, "[tid:%i] fault (%s) detected @ PC %s.\n",
                tid, fault->name(), *pc[tid]);
    }
    _status = updateFetchStatus();
}

void
Fetch::squashFromDecode(const PCStateBase &new_pc, const DynInstPtr squashInst,
                        const InstSeqNum seq_num, ThreadID tid)
{
    DPRINTF(Fetch, "[tid:%i] Squashing from decode.\n", tid);

    doSquash(new_pc, squashInst, tid);

    // Tell the CPU to remove any instructions that are in flight between
    // fetch and decode.
    cpu->removeInstsUntil(seq_num, tid);
}

void
Fetch::squashFromCommit(const PCStateBase &new_pc, const InstSeqNum seq_num,
                        DynInstPtr squashInst, ThreadID tid,
                        bool clear_fetch_buffer)
{
    DPRINTF(Fetch, "[tid:%i] Squash from commit.\n", tid);

    doSquash(new_pc, squashInst, tid, clear_fetch_buffer);

    // Tell the CPU to remove any instructions that are not in the ROB.
    cpu->removeInstsNotInROB(tid);
}

void
Fetch::doSquash(const PCStateBase &new_pc, const DynInstPtr squashInst,
                ThreadID tid, bool clear_fetch_buffer)
{
    DPRINTF(Fetch, "[tid:%i] Squashing, setting PC to: %s.\n",
            tid, new_pc);

    set(pc[tid], new_pc);
    fetchOffset[tid] = 0;
    if (squashInst && squashInst->pcState().instAddr() == new_pc.instAddr() &&
        !squashInst->isLastMicroop())
        macroop[tid] = squashInst->macroop;
    else
        macroop[tid] = NULL;
    decoder[tid]->reset();

    // Clear the icache miss if it's outstanding.
    if (fetchStatus[tid] == IcacheWaitResponse) {
        DPRINTF(Fetch, "[tid:%i] Squashing outstanding Icache miss.\n", tid);
    } else if (fetchStatus[tid] == ItlbWait) {
        DPRINTF(Fetch, "[tid:%i] Squashing outstanding ITLB miss.\n", tid);
    }
    clearLineBuffer(tid);

    fetchStatus[tid] = Squashing;

    // Commit::squashAll (trap, squash-after, and TC-write squashes) sets
    // clearFetchBuffer; ordinary branch squashes retain the active block.
    if (clear_fetch_buffer) {
        instBuffer.invalidateAll(tid);
    }

    // Empty fetch queue
    fetchQueue[tid].clear();

    // microops are being squashed, it is not known wheather the
    // youngest non-squashed microop was  marked delayed commit
    // or not. Setting the flag to true ensures that the
    // interrupts are not handled when they cannot be, though
    // some opportunities to handle interrupts may be missed.
    delayedCommit[tid] = true;

    fetchStats.status[Squashing]++;
}

void
Fetch::bacResteer(const PCStateBase &new_pc, ThreadID tid)
{
    DPRINTF(Fetch, "[tid:%i] Resteer BAC to PC: %s\n", tid, new_pc);

    toBAC->fetchInfo[tid].squash = true;
    set(toBAC->fetchInfo[tid].nextPC, new_pc);
    // Also invalidate FTQ. Shall be fixed from BAC.
    ftq->invalidate(tid);
    // Drop outstanding and ready lookahead line-buffer entries (and any
    // retryPkt they own); they follow the invalidated FTQ path.
    clearLineBuffer(tid);
}

bool
Fetch::checkStall(ThreadID tid) const
{
    bool ret_val = false;

    if (stalls[tid].drain) {
        assert(cpu->isDraining());
        DPRINTF(Fetch,"[tid:%i] Drain stall detected.\n",tid);
        ret_val = true;
    }

    return ret_val;
}

Fetch::FetchStatus
Fetch::updateFetchStatus()
{
    //Check Running
    for (ThreadID tid : *activeThreads) {
        if (fetchStatus[tid] == Running ||
            fetchStatus[tid] == Squashing ||
            fetchStatus[tid] == IcacheAccessComplete) {

            if (_status == Inactive) {
                DPRINTF(Activity, "[tid:%i] Activating stage.\n",tid);

                if (fetchStatus[tid] == IcacheAccessComplete) {
                    DPRINTF(Activity, "[tid:%i] Activating fetch due to cache"
                            "completion\n",tid);
                }

                cpu->activateStage(CPU::FetchIdx);
            }

            return Active;
        }
    }

    // Stage is switching from active to inactive, notify CPU of it.
    if (_status == Active) {
        DPRINTF(Activity, "Deactivating stage.\n");

        cpu->deactivateStage(CPU::FetchIdx);
    }

    return Inactive;
}

void
Fetch::tick()
{
    bool status_change = false;

    wroteToTimeBuffer = false;

    for (ThreadID i = 0; i < numThreads; ++i) {
        issuePipelinedIfetch[i] = false;
    }

    for (ThreadID tid : *activeThreads) {
        // Check the signals for each thread to determine the proper status
        // for each thread.
        bool updated_status = checkSignalsAndUpdate(tid);
        status_change = status_change || updated_status;
    }

    DPRINTF(Fetch, "Running stage.\n");

    if (FullSystem) {
        if (fromCommit->commitInfo[0].interruptPending) {
            interruptPending = true;
        }

        if (fromCommit->commitInfo[0].clearInterrupt) {
            interruptPending = false;
        }
    }

    for (threadFetched = 0; threadFetched < numFetchingThreads;
         threadFetched++) {
        // Fetch each of the actively fetching threads.
        fetch(status_change);
    }

    // Record number of instructions fetched this cycle for distribution.
    fetchStats.nisnDist.sample(numInst);

    if (status_change) {
        // Change the fetch stage status if there was a status change.
        _status = updateFetchStatus();
    }

    // Issue the next I-cache request if possible.
    for (ThreadID i = 0; i < numThreads; ++i) {
        if (decoupledFrontEnd && fetchLineBufferEntries > 1) {
            pipelineLineBuffer(i);
        } else if (issuePipelinedIfetch[i]) {
            pipelineIcacheAccesses(i);
        }
    }

    // Send instructions enqueued into the fetch queue to decode.
    // Limit rate by fetchWidth.  Stall if decode is stalled.
    unsigned insts_to_decode = 0;
    unsigned available_insts = 0;

    for (auto tid : *activeThreads) {
        if (!stalls[tid].decode) {
            available_insts += fetchQueue[tid].size();
        }
    }

    // Pick a random thread to start trying to grab instructions from
    auto tid_itr = activeThreads->begin();
    std::advance(tid_itr,
            rng->random<uint8_t>(0, activeThreads->size() - 1));

    while (available_insts != 0 && insts_to_decode < decodeWidth) {
        ThreadID tid = *tid_itr;
        if (!stalls[tid].decode && !fetchQueue[tid].empty()) {
            const auto& inst = fetchQueue[tid].front();
            toDecode->insts[toDecode->size++] = inst;
            DPRINTF(Fetch, "[tid:%i] [sn:%llu] Sending instruction to decode "
                    "from fetch queue. Fetch queue size: %i.\n",
                    tid, inst->seqNum, fetchQueue[tid].size());

            wroteToTimeBuffer = true;
            fetchQueue[tid].pop_front();
            insts_to_decode++;
            available_insts--;
        }

        tid_itr++;
        // Wrap around if at end of active threads list
        if (tid_itr == activeThreads->end())
            tid_itr = activeThreads->begin();
    }

    // If there was activity this cycle, inform the CPU of it.
    if (wroteToTimeBuffer) {
        DPRINTF(Activity, "Activity this cycle.\n");
        cpu->activityThisCycle();
    }

    // Reset the number of the instruction we've fetched.
    numInst = 0;
}

bool
Fetch::checkSignalsAndUpdate(ThreadID tid)
{
    // Update the per thread stall statuses.
    if (fromDecode->decodeBlock[tid]) {
        stalls[tid].decode = true;
    }

    if (fromDecode->decodeUnblock[tid]) {
        assert(stalls[tid].decode);
        assert(!fromDecode->decodeBlock[tid]);
        stalls[tid].decode = false;
    }

    // Check squash signals from commit.
    if (fromCommit->commitInfo[tid].squash) {
        DPRINTF(Fetch, "[tid:%i] Squashing from commit with PC = %s\n", tid,
                *fromCommit->commitInfo[tid].pc);

        squashFromCommit(*fromCommit->commitInfo[tid].pc,
                         fromCommit->commitInfo[tid].doneSeqNum,
                         fromCommit->commitInfo[tid].squashInst, tid,
                         fromCommit->commitInfo[tid].clearFetchBuffer);

        return true;
    }
    if (fromCommit->commitInfo[tid].trapPending) {
        fetchStatus[tid] = TrapPending;

        return true;
    }

    // Check squash signals from decode.
    if (fromDecode->decodeInfo[tid].squash &&
        (fetchStatus[tid] != Squashing)) {
        // Squash unless we're already squashing

        DPRINTF(Fetch, "[tid:%i] Squashing from decode with PC = %s\n", tid,
                *fromDecode->decodeInfo[tid].nextPC);

        squashFromDecode(*fromDecode->decodeInfo[tid].nextPC,
                         fromDecode->decodeInfo[tid].squashInst,
                         fromDecode->decodeInfo[tid].doneSeqNum, tid);

        return true;
    }

    if (checkStall(tid) && fetchStatus[tid] != IcacheWaitResponse &&
        fetchStatus[tid] != IcacheWaitRetry && fetchStatus[tid] != ItlbWait &&
        fetchStatus[tid] != FtqWait && fetchStatus[tid] != QuiescePending) {
        DPRINTF(Fetch, "[tid:%i] Setting to blocked\n",tid);

        fetchStatus[tid] = Blocked;

        return true;
    }

    if (fetchStatus[tid] == Blocked ||
        fetchStatus[tid] == Squashing) {
        // Switch status to running if fetch isn't being told to block or
        // squash this cycle.
        // With a decoupled front-end we can only switch to running if the FTQ
        // is not empty otherwise we need to wait to fillup.
        if (decoupledFrontEnd && ftq->isEmpty(tid)) {
            fetchStatus[tid] = FtqWait;
        } else {
            DPRINTF(Fetch, "[tid:%i] Done squashing, switching to running.\n",
                    tid);

            fetchStatus[tid] = Running;
        }
        return true;
    }

    // Check if the FTQ in has filled up and we can witch to running
    // otherwise continue waiting to fill up.
    if (fetchStatus[tid] == FtqWait && !ftq->isEmpty(tid)) {
        DPRINTF(Fetch, "[tid:%i] FTQ is refilled -> running\n", tid);
        fetchStatus[tid] = Running;
        return true;
    }

    // If we've reached this point, we have not gotten any signals that
    // cause fetch to change its status. Fetch remains the same as before.
    return false;
}

DynInstPtr
Fetch::buildInst(ThreadID tid, StaticInstPtr staticInst,
        StaticInstPtr curMacroop, const PCStateBase &this_pc,
        const PCStateBase &next_pc, bool trace)
{
    // Get a sequence number.
    InstSeqNum seq = cpu->getAndIncrementInstSeq();

    DynInst::Arrays arrays;
    arrays.numSrcs = staticInst->numSrcRegs();
    arrays.numDests = staticInst->numDestRegs();

    // Create a new DynInst from the instruction fetched.
    DynInstPtr instruction = new (arrays) DynInst(
            arrays, staticInst, curMacroop, this_pc, next_pc, seq, cpu);
    instruction->setTid(tid);

    instruction->setThreadState(cpu->thread[tid]);

    DPRINTF(Fetch, "[tid:%i] Instruction PC %s created [sn:%lli].\n",
            tid, this_pc, seq);

    DPRINTF(Fetch, "[tid:%i] Instruction is: %s\n", tid,
            instruction->staticInst->disassemble(this_pc.instAddr()));

#if TRACING_ON
    if (trace) {
        instruction->traceData = cpu->getTracer()->getInstRecord(
            curTick(), cpu->tcBase(tid), instruction.get(),
            instruction->staticInst, this_pc, curMacroop);
    }
#else
    instruction->traceData = NULL;
#endif

    // Add instruction to the CPU's list of instructions.
    instruction->setInstListIt(cpu->addInst(instruction));

    // Write the instruction to the first slot in the queue
    // that heads to decode.
    assert(numInst < fetchWidth);
    fetchQueue[tid].push_back(instruction);
    assert(fetchQueue[tid].size() <= fetchQueueSize);
    DPRINTF(Fetch, "[tid:%i] Fetch queue entry created (%i/%i).\n",
            tid, fetchQueue[tid].size(), fetchQueueSize);
    //toDecode->insts[toDecode->size++] = instruction;

    // Keep track of if we can take an interrupt at this boundary
    delayedCommit[tid] = instruction->isDelayedCommit();

    return instruction;
}

void
Fetch::fetch(bool &status_change)
{
    //////////////////////////////////////////
    // Start actual fetch
    //////////////////////////////////////////
    ThreadID tid = getFetchingThread();

    assert(!cpu->switchedOut());

    if (tid == InvalidThreadID) {
        // Breaks looping condition in tick()
        threadFetched = numFetchingThreads;

        if (numThreads == 1) {  // @todo Per-thread stats
            profileStall(0);
        }

        return;
    }

    // Check if the FTQ is ready and process the head of the fetch target.
    // In the non decoupled front-end ftqReady() will always return true;
    if (!ftqReady(tid, status_change)) {
        DPRINTF(Fetch, "[tid:%i] FTQ not ready\n", tid);

        // No fetch target. We don't know what to fetch.
        fetchStats.status[FtqWait]++;
        return;
    }

    DPRINTF(Fetch, "[tid:%i] Attempting to fetch from\n", tid);

    // The current PC.
    PCStateBase &this_pc = *pc[tid];
    Addr pcOffset = fetchOffset[tid];
    Addr fetchAddr = (this_pc.instAddr() + pcOffset) & decoder[tid]->pcMask();

    bool inRom = isRomMicroPC(this_pc.microPC());

    FetchTargetPtr curFT = ftq->readHead(tid);

    if (decoupledFrontEnd) {
        assert(ftqReady(tid, status_change));

        if (!curFT->inRange(this_pc.instAddr())) {
            DPRINTF(Fetch, "[tid:%i] PC:%#x not within fetch target: %s\n",
                    tid, this_pc, curFT->toString());
            bacResteer(this_pc, tid);
            fetchStats.status[FtqWait]++;
            return;
        }
    }

    InstructionBuffer::Entry *entry = nullptr;

    // If returning from the delay of a cache miss, then update the status
    // to running, otherwise do the cache access.  Possibly move this up
    // to tick() function.
    if (fetchStatus[tid] == IcacheAccessComplete) {
        DPRINTF(Fetch, "[tid:%i] Icache miss is complete.\n", tid);

        fetchStatus[tid] = Running;
        status_change = true;
    } else if (fetchStatus[tid] == Running) {
        // Align the fetch PC so its at the start of a fetch buffer segment.
        Addr fetchBufferBlockPC = fetchBufferAlignPC(fetchAddr);

        entry = instBuffer.lookup(tid, fetchBufferBlockPC);

        // If buffer missed and we have no remaining ucode from a macro-op,
        // then take the block from the line buffer or fetch it from icache.
        if (!entry && !inRom && !macroop[tid]) {
            entry = lookupOrRequestLineBuffer(
                tid, fetchAddr, this_pc.instAddr(), status_change);
        }

        if (!entry && !inRom && !macroop[tid]) {
            if (fetchStatus[tid] == IcacheWaitResponse) {
                cpu->fetchStats[tid]->icacheStallCycles++;
                fetchStats.status[IcacheWaitResponse]++;
            }
            else if (fetchStatus[tid] == ItlbWait)
                fetchStats.status[ItlbWait]++;
            else if (fetchStatus[tid] == FtqWait) {
                fetchStats.status[FtqWait]++;
            } else {
                ++fetchStats.miscStallCycles;
            }
            return;
        } else if (checkInterrupt(this_pc.instAddr()) && !delayedCommit[tid]) {
            // Stall CPU if an interrupt is posted and we're not issuing
            // an delayed commit micro-op currently (delayed commit
            // instructions are not interruptable by interrupts, only faults)
            ++fetchStats.miscStallCycles;
            DPRINTF(Fetch, "[tid:%i] Fetch is stalled!\n", tid);
            return;
        }
    } else {
        if (fetchStatus[tid] == Idle) {
            fetchStats.status[Idle]++;
            DPRINTF(Fetch, "[tid:%i] Fetch is idle!\n", tid);
        }

        // Status is Idle, so fetch should do nothing.
        return;
    }

    fetchStats.status[Running]++;
    std::unique_ptr<PCStateBase> next_pc(this_pc.clone());

    StaticInstPtr staticInst = NULL;
    StaticInstPtr curMacroop = macroop[tid];

    // If the read of the first instruction was successful, then grab the
    // instructions from the rest of the cache line and put them into the
    // queue heading to decode.

    DPRINTF(Fetch, "[tid:%i] Adding instructions to queue to "
            "decode.\n", tid);

    // Need to keep track of whether or not a predicted branch
    // ended this fetch block.
    bool predictedBranch = false;
    bool mispredict = false;
    unsigned num_ft = 0;
    unsigned num_taken = 0;

    // Need to halt fetch if quiesce instruction detected
    bool quiesce = false;

    const unsigned numInsts = fetchBufferSize / instSize;
    unsigned blkOffset = entry ? ((fetchAddr - entry->pc) / instSize) : 0;

    auto *dec_ptr = decoder[tid];
    const Addr pc_mask = dec_ptr->pcMask();

    // Loop through instruction memory from the cache.
    // Keep issuing while fetchWidth is available and branch is not
    // predicted taken
    while (numInst < fetchWidth && fetchQueue[tid].size() < fetchQueueSize
           && !predictedBranch && !quiesce) {

        // For the decoupled front-end also check if the FTQ
        // and the fetch target are still valid.
        if (decoupledFrontEnd && (!ftq->isReady(tid) || !curFT)) {
            break;
        }
        if (decoupledFrontEnd) {
            DPRINTF(Fetch, "Fetch from %s. PC=%s\n", curFT->toString(),
                    this_pc);
        }
        assert(!curFT || curFT->inRange(this_pc.instAddr()));

        // We need to process more memory if we aren't going to get a
        // StaticInst from the rom, the current macroop, or what's already
        // in the decoder.
        bool needMem = !inRom && !curMacroop && !dec_ptr->instReady();
        fetchAddr = (this_pc.instAddr() + pcOffset) & pc_mask;
        Addr fetchBufferBlockPC = fetchBufferAlignPC(fetchAddr);

        if (needMem) {
            if (!entry) {
                entry = instBuffer.lookup(tid, fetchBufferBlockPC);
                if (!entry) {
                    entry = consumeReadyLineBuffer(tid, fetchBufferBlockPC);
                }
                if (!entry) {
                    break;
                }
                blkOffset = (fetchAddr - entry->pc) / instSize;
            }

            if (fetchBufferBlockPC != entry->pc) {
                DPRINTF(Fetch, "[tid:%i] Done with buffer block PC %#x.\n",
                        tid, entry->pc);

                entry = consumeReadyLineBuffer(tid, fetchBufferBlockPC);
                if (!entry) {
                    break;
                }

                DPRINTF(Fetch,
                        "[tid:%i] Crossed boundary to ready block PC %#x in "
                        "buffer. Continuing fetch.\n",
                        tid, entry->pc);
                blkOffset = (fetchAddr - entry->pc) / instSize;
            }

            if (blkOffset >= numInsts) {
                // We need to process more memory, but we've run out of the
                // current block.
                break;
            }

            memcpy(dec_ptr->moreBytesPtr(),
                   entry->data.data() + blkOffset * instSize, instSize);
            decoder[tid]->moreBytes(this_pc, fetchAddr);

            if (dec_ptr->needMoreBytes()) {
                blkOffset++;
                fetchAddr += instSize;
                pcOffset += instSize;
            }
        }

        // Extract as many instructions and/or microops as we can from
        // the memory we've processed so far.
        do {
            if (!(curMacroop || inRom)) {
                if (dec_ptr->instReady()) {
                    staticInst = dec_ptr->decode(this_pc);

                    // Increment stat of fetched instructions.
                    cpu->fetchStats[tid]->numInsts++;

                    if (staticInst->isMacroop()) {
                        curMacroop = staticInst;
                    } else {
                        pcOffset = 0;
                    }
                } else {
                    // We need more bytes for this instruction so blkOffset and
                    // pcOffset will be updated
                    break;
                }
            }
            // Whether we're moving to a new macroop because we're at the
            // end of the current one, or the branch predictor incorrectly
            // thinks we are...
            bool newMacro = false;
            if (curMacroop || inRom) {
                if (inRom) {
                    staticInst = dec_ptr->fetchRomMicroop(
                            this_pc.microPC(), curMacroop);
                } else {
                    staticInst = curMacroop->fetchMicroop(this_pc.microPC());
                }
                newMacro |= staticInst->isLastMicroop();
            }

            DynInstPtr instruction = buildInst(
                    tid, staticInst, curMacroop, this_pc, *next_pc, true);

            ppFetch->notify(instruction);
            numInst++;

            instruction->fetchTick = curTick();

            set(next_pc, this_pc);

            // If we're branching after this instruction, quit fetching
            // from the same block.
            predictedBranch |= this_pc.branching();

            // Get the next PC from the BAC stage.
            predictedBranch |= bac->updatePC(instruction, *next_pc, curFT);

            if (instruction->isControl()) {
                cpu->fetchStats[tid]->numBranches++;
            }
            if (predictedBranch) {
                DPRINTF(Fetch, "Branch detected with PC = %s -> targ: %s, \n",
                        this_pc, *next_pc);
                ++fetchStats.predictedBranches;
            }

            newMacro |= this_pc.instAddr() != next_pc->instAddr();

            // Move to the next instruction, unless we have a branch.
            set(this_pc, *next_pc);
            inRom = isRomMicroPC(this_pc.microPC());

            if (newMacro) {
                fetchAddr = this_pc.instAddr() & pc_mask;
                blkOffset = entry ? ((fetchAddr - entry->pc) / instSize) : 0;
                pcOffset = 0;
                curMacroop = NULL;
            }

            // Check if the PC exceed the fetch target.
            // The pointer is null in the non-decoupled case.
            if (curFT && !curFT->inRange(this_pc.instAddr())) {
                DPRINTF(Fetch, "Run out of fetch target: %s. Get next one\n",
                        curFT->toString());
                curFT = nullptr;
            }

            if (instruction->isQuiesce()) {
                DPRINTF(Fetch,
                        "Quiesce instruction encountered, halting fetch!\n");
                fetchStatus[tid] = QuiescePending;
                status_change = true;
                quiesce = true;
                break;
            }
            // If the current FT is consumed, try pop the head and read the
            // next one until we reach the maximum bandwidth configure.
            if (decoupledFrontEnd && !curFT) {
                num_ft++;
                if (predictedBranch) {
                    num_taken++;
                }

                DPRINTF(Fetch, "Update FTQ head\n");
                if (ftq->popHead(tid)) {
                    if ((num_ft < maxFTPerCycle) &&
                        (num_taken < maxTakenPredPerCycle)) {
                        curFT = ftq->readHead(tid);
                        // The next fetch target may not contain the PC. On
                        // x86 it can start inside the last instruction and
                        // end there, if the BTB knows a branch at one of
                        // its bytes. Then stop for this cycle. The next one
                        // starts by checking the PC and resteers the BAC.
                        if (curFT && !curFT->inRange(this_pc.instAddr())) {
                            curFT = nullptr;
                        }
                    }
                } else {
                    // Poping the head FT was not successful. The BPU predicted
                    // something wrong. Squash the FTQ.
                    mispredict = true;
                }
                break;
            }
        } while ((curMacroop || dec_ptr->instReady()) &&
                 numInst < fetchWidth &&
                 fetchQueue[tid].size() < fetchQueueSize);

        // Re-evaluate whether the next instruction to fetch is in micro-op ROM
        // or not.
        inRom = isRomMicroPC(this_pc.microPC());
    }

    if (predictedBranch) {
        DPRINTF(Fetch, "[tid:%i] Done fetching, predicted branch "
                "instruction encountered.\n", tid);
    } else if (numInst >= fetchWidth) {
        DPRINTF(Fetch, "[tid:%i] Done fetching, reached fetch bandwidth "
                "for this cycle.\n", tid);
    } else if (blkOffset >= fetchBufferSize) {
        DPRINTF(Fetch, "[tid:%i] Done fetching, reached the end of the"
                "fetch buffer.\n", tid);
    } else if (decoupledFrontEnd && !curFT) {
        DPRINTF(Fetch,
                "[tid:%i] Done fetching, reached end of the fetch target.\n",
                tid);
    }
    fetchStats.ftNumber.sample(num_ft);

    // is mispredict detected, we are squashing the ftq
    if (decoupledFrontEnd && mispredict) {
        DPRINTF(Fetch, "Mispredict detected, squashing the FTQ.\n");
        bacResteer(this_pc, tid);
    }

    macroop[tid] = curMacroop;
    fetchOffset[tid] = pcOffset;

    if (numInst > 0) {
        wroteToTimeBuffer = true;
    }

    // pipeline a fetch if we're crossing a fetch buffer boundary and not in
    // a state that would preclude fetching
    fetchAddr = (this_pc.instAddr() + pcOffset) & pc_mask;
    Addr fetchBufferBlockPC = fetchBufferAlignPC(fetchAddr);
    issuePipelinedIfetch[tid] =
        !instBuffer.contains(tid, fetchBufferBlockPC) &&
        fetchStatus[tid] != IcacheWaitResponse &&
        fetchStatus[tid] != ItlbWait && fetchStatus[tid] != FtqWait &&
        fetchStatus[tid] != IcacheWaitRetry &&
        fetchStatus[tid] != QuiescePending && !curMacroop;
}

void
Fetch::recvReqRetry()
{
    // Find the line buffer entry that owns retryPkt.
    auto retry_entry = [this]() {
        auto &lb = lineBuffer[retryTid];
        auto it = std::find_if(
            lb.begin(), lb.end(), [this](const LineBufferEntry &e) {
                return e.state == LineEntryState::WaitRetry &&
                       e.req == retryPkt->req;
            });
        assert(it != lb.end());
        return it;
    };

    // If a trap is pending to execute, discard the retry
    if (retryPkt != NULL && fetchStatus[retryTid] == TrapPending) {
        truncateLineBufferFrom(retryTid, retry_entry());
    }

    if (retryPkt != NULL) {
        assert(cacheBlocked);
        assert(retryTid != InvalidThreadID);
        auto it = retry_entry();
        assert(!it->isDemand || fetchStatus[retryTid] == IcacheWaitRetry);

        if (icachePort.sendTimingReq(retryPkt)) {
            it->state = LineEntryState::InFlight;
            if (it->isDemand) {
                fetchStatus[retryTid] = IcacheWaitResponse;
            }
            // Notify Fetch Request probe when a retryPkt is successfully sent.
            // Note that notify must be called before retryPkt is set to NULL.
            ppFetchRequestSent->notify(retryPkt->req);
            retryPkt = NULL;
            retryTid = InvalidThreadID;
            cacheBlocked = false;
        }
    } else {
        assert(retryTid == InvalidThreadID);
        // Access has been squashed since it was sent out.  Just clear
        // the cache being blocked.
        cacheBlocked = false;
        // A drain may have waited for this only, with the CPU asleep.
        if (cpu->isDraining()) {
            cpu->wakeCPU();
        }
    }
}

///////////////////////////////////////
//                                   //
//  SMT FETCH POLICY MAINTAINED HERE //
//                                   //
///////////////////////////////////////
ThreadID
Fetch::getFetchingThread()
{
    if (numThreads > 1) {
        switch (fetchPolicy) {
          case SMTFetchPolicy::RoundRobin:
            return roundRobin();
          case SMTFetchPolicy::IQCount:
            return iqCount();
          case SMTFetchPolicy::LSQCount:
            return lsqCount();
          case SMTFetchPolicy::Branch:
            return branchCount();
          default:
            return InvalidThreadID;
        }
    } else {
        auto thread = activeThreads->begin();
        if (thread == activeThreads->end()) {
            return InvalidThreadID;
        }

        ThreadID tid = *thread;

        if (fetchStatus[tid] == Running ||
            fetchStatus[tid] == IcacheAccessComplete ||
            fetchStatus[tid] == Idle) {
            return tid;
        } else {
            return InvalidThreadID;
        }
    }
}


ThreadID
Fetch::roundRobin()
{
    auto pri_iter = priorityList.begin();
    auto end      = priorityList.end();

    ThreadID high_pri;

    while (pri_iter != end) {
        high_pri = *pri_iter;

        assert(high_pri <= numThreads);

        if (fetchStatus[high_pri] == Running ||
            fetchStatus[high_pri] == IcacheAccessComplete ||
            fetchStatus[high_pri] == Idle) {

            priorityList.erase(pri_iter);
            priorityList.push_back(high_pri);

            return high_pri;
        }

        pri_iter++;
    }

    return InvalidThreadID;
}

ThreadID
Fetch::iqCount()
{
    //sorted from lowest->highest
    std::priority_queue<unsigned, std::vector<unsigned>,
                        std::greater<unsigned> > PQ;
    std::map<unsigned, ThreadID> threadMap;

    for (ThreadID tid : *activeThreads) {
        unsigned iqCount = fromIEW->iewInfo[tid].iqCount;

        //we can potentially get tid collisions if two threads
        //have the same iqCount, but this should be rare.
        PQ.push(iqCount);
        threadMap[iqCount] = tid;
    }

    while (!PQ.empty()) {
        ThreadID high_pri = threadMap[PQ.top()];

        if (fetchStatus[high_pri] == Running ||
            fetchStatus[high_pri] == IcacheAccessComplete ||
            fetchStatus[high_pri] == Idle)
            return high_pri;
        else
            PQ.pop();

    }

    return InvalidThreadID;
}

ThreadID
Fetch::lsqCount()
{
    //sorted from lowest->highest
    std::priority_queue<unsigned, std::vector<unsigned>,
                        std::greater<unsigned> > PQ;
    std::map<unsigned, ThreadID> threadMap;

    for (ThreadID tid : *activeThreads) {
        unsigned ldstqCount = fromIEW->iewInfo[tid].ldstqCount;

        //we can potentially get tid collisions if two threads
        //have the same iqCount, but this should be rare.
        PQ.push(ldstqCount);
        threadMap[ldstqCount] = tid;
    }

    while (!PQ.empty()) {
        ThreadID high_pri = threadMap[PQ.top()];

        if (fetchStatus[high_pri] == Running ||
            fetchStatus[high_pri] == IcacheAccessComplete ||
            fetchStatus[high_pri] == Idle)
            return high_pri;
        else
            PQ.pop();
    }

    return InvalidThreadID;
}

ThreadID
Fetch::branchCount()
{
    panic("Branch Count Fetch policy unimplemented\n");
    return InvalidThreadID;
}

void
Fetch::pipelineIcacheAccesses(ThreadID tid)
{
    if (!issuePipelinedIfetch[tid]) {
        return;
    }

    // The next PC to access.
    const PCStateBase &this_pc = *pc[tid];

    if (isRomMicroPC(this_pc.microPC())) {
        return;
    }

    Addr pcOffset = fetchOffset[tid];
    Addr fetchAddr = (this_pc.instAddr() + pcOffset) & decoder[tid]->pcMask();

    // Align the fetch PC so its at the start of a fetch buffer segment.
    Addr fetchBufferBlockPC = fetchBufferAlignPC(fetchAddr);

    // Unless buffer already got the block or a request is already
    // outstanding, fetch it from icache.
    if (!instBuffer.contains(tid, fetchBufferBlockPC) &&
        lineBuffer[tid].empty()) {
        DPRINTF(Fetch, "[tid:%i] Issuing a pipelined I-cache access, "
                "starting at PC %s.\n", tid, this_pc);

        fetchCacheLine(fetchAddr, tid, this_pc.instAddr());
    }
}

void
Fetch::pipelineLineBuffer(ThreadID tid)
{
    if (cacheBlocked || stalls[tid].drain || cpu->isDraining() ||
        macroop[tid]) {
        return;
    }
    if (fetchStatus[tid] != Running &&
        fetchStatus[tid] != IcacheAccessComplete &&
        fetchStatus[tid] != IcacheWaitResponse &&
        fetchStatus[tid] != ItlbWait && fetchStatus[tid] != Blocked) {
        return;
    }
    if (lineBuffer[tid].size() >= fetchLineBufferEntries ||
        !ftq->isHeadReady(tid)) {
        return;
    }

    const PCStateBase &this_pc = *pc[tid];
    if (isRomMicroPC(this_pc.microPC())) {
        return;
    }

    // Walk ready FTQ targets in fetch order, skipping the active block in
    // instBuffer, and issue the first block past the queued prefix.
    const Addr pc_mask = decoder[tid]->pcMask();
    const Addr cur_block_pc =
        fetchBufferAlignPC((this_pc.instAddr() + fetchOffset[tid]) & pc_mask);
    bool has_prev = instBuffer.contains(tid, cur_block_pc);
    Addr prev_blk = cur_block_pc;
    bool first_ft = true;
    size_t slot = 0;

    for (const FetchTargetPtr &ft : ftq->entries(tid)) {
        if (first_ft && !ft->inRange(this_pc.instAddr())) {
            return;
        }
        const Addr start_blk =
            first_ft ? cur_block_pc
                     : fetchBufferAlignPC(ft->startAddress() & pc_mask);
        Addr end_blk = fetchBufferAlignPC(ft->endAddress() & pc_mask);
        if (first_ft) {
            end_blk = std::max(end_blk, start_blk);
            first_ft = false;
        }
        if (end_blk < start_blk) {
            return;
        }

        const uint64_t num_blocks =
            (end_blk - start_blk) / fetchBufferSize + 1;
        for (uint64_t b = 0; b < num_blocks; ++b) {
            const Addr blk = start_blk + b * fetchBufferSize;
            if (has_prev && blk == prev_blk) {
                continue;
            }
            has_prev = true;
            prev_blk = blk;

            if (slot < lineBuffer[tid].size()) {
                const LineBufferEntry &entry = lineBuffer[tid][slot++];
                if (entry.blockPC != blk ||
                    entry.state == LineEntryState::Faulted) {
                    return;
                }
                continue;
            }
            fetchCacheLine(blk, tid, blk, /*is_demand=*/false);
            return;
        }
    }
}

void
Fetch::profileStall(ThreadID tid)
{
    DPRINTF(Fetch,"There are no more threads available to fetch from.\n");

    // @todo Per-thread stats

    if (stalls[tid].drain) {
        ++fetchStats.pendingDrainCycles;
        DPRINTF(Fetch, "Fetch is waiting for a drain!\n");
    } else if (activeThreads->empty()) {
        ++fetchStats.noActiveThreadStallCycles;
        DPRINTF(Fetch, "Fetch has no active thread!\n");
    } else if (fetchStatus[tid] == Blocked) {
        fetchStats.status[Blocked]++;
        DPRINTF(Fetch, "[tid:%i] Fetch is blocked!\n", tid);
    } else if (fetchStatus[tid] == Squashing) {
        fetchStats.status[Squashing]++;
        DPRINTF(Fetch, "[tid:%i] Fetch is squashing!\n", tid);
    } else if (fetchStatus[tid] == IcacheWaitResponse) {
        cpu->fetchStats[tid]->icacheStallCycles++;
        fetchStats.status[IcacheWaitResponse]++;
        DPRINTF(Fetch, "[tid:%i] Fetch is waiting cache response!\n",
                tid);
    } else if (fetchStatus[tid] == ItlbWait) {
        fetchStats.status[ItlbWait]++;
        DPRINTF(Fetch, "[tid:%i] Fetch is waiting ITLB walk to "
                "finish!\n", tid);
    } else if (fetchStatus[tid] == FtqWait) {
        fetchStats.status[FtqWait]++;
        DPRINTF(Fetch, "[tid:%i] Fetch is waiting for the BPU to fill FTQ!\n",
                tid);
    } else if (fetchStatus[tid] == TrapPending) {
        fetchStats.status[TrapPending]++;
        DPRINTF(Fetch, "[tid:%i] Fetch is waiting for a pending trap!\n",
                tid);
    } else if (fetchStatus[tid] == QuiescePending) {
        fetchStats.status[QuiescePending]++;
        DPRINTF(Fetch, "[tid:%i] Fetch is waiting for a pending quiesce "
                "instruction!\n", tid);
    } else if (fetchStatus[tid] == IcacheWaitRetry) {
        fetchStats.status[IcacheWaitRetry]++;
        DPRINTF(Fetch, "[tid:%i] Fetch is waiting for an I-cache retry!\n",
                tid);
    } else if (fetchStatus[tid] == NoGoodAddr) {
        fetchStats.status[NoGoodAddr]++;
        DPRINTF(Fetch, "[tid:%i] Fetch predicted non-executable address\n",
                tid);
    } else {
        DPRINTF(Fetch, "[tid:%i] Unexpected fetch stall reason "
            "(Status: %i)\n",
            tid, fetchStatus[tid]);
    }
}

bool
Fetch::IcachePort::recvTimingResp(PacketPtr pkt)
{
    DPRINTF(O3CPU, "Fetch unit received timing\n");
    // We shouldn't ever get a cacheable block in Modified state
    assert(pkt->req->isUncacheable() ||
           !(pkt->cacheResponding() && !pkt->hasSharers()));
    fetch->processCacheCompletion(pkt);

    return true;
}

void
Fetch::IcachePort::recvReqRetry()
{
    fetch->recvReqRetry();
}

} // namespace o3
} // namespace gem5
