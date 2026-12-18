/*
 * Copyright (c) 2011-2012, 2014, 2017-2019, 2021 ARM Limited
 * Copyright (c) 2013 Advanced Micro Devices, Inc.
 * All rights reserved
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
 * Copyright (c) 2005-2006 The Regents of The University of Michigan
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

#include "cpu/o3/lsq.hh"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <list>
#include <memory>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

#include "arch/generic/mmu.hh"
#include "base/amo.hh"
#include "base/intmath.hh"
#include "base/logging.hh"
#include "base/stats/group.hh"
#include "base/stats/units.hh"
#include "base/trace.hh"
#include "base/types.hh"
#include "cpu/inst_seq.hh"
#include "cpu/o3/cpu.hh"
#include "cpu/o3/dyn_inst.hh"
#include "cpu/o3/dyn_inst_ptr.hh"
#include "cpu/o3/iew.hh"
#include "cpu/o3/limits.hh"
#include "cpu/o3/lsq_occupancy.hh"
#include "cpu/o3/lsq_unit.hh"
#include "cpu/o3/vec_mem_pack.hh"
#include "cpu/thread_context.hh"
#include "cpu/utils.hh"
#include "debug/Drain.hh"
#include "debug/Fetch.hh"
#include "debug/HtmCpu.hh"
#include "debug/LSQ.hh"
#include "debug/Writeback.hh"
#include "enums/SMTQueuePolicy.hh"
#include "mem/packet.hh"
#include "mem/port.hh"
#include "mem/request.hh"
#include "params/BaseO3CPU.hh"
#include "sim/cur_tick.hh"

namespace gem5
{

namespace o3
{

LSQ::DcachePort::DcachePort(LSQ *_lsq, CPU *_cpu) :
    RequestPort(_cpu->name() + ".dcache_port"), lsq(_lsq), cpu(_cpu),
    dcachePortStats(_cpu)
{}

LSQ::DcachePort::DcachePortStats::DcachePortStats(CPU* _cpu)
    : statistics::Group(_cpu),
      ADD_STAT(numRecvResp, statistics::units::Count::get(),
              "Number of received responses"),
      ADD_STAT(numRecvRespBytes, statistics::units::Byte::get(),
              "Number of received response bytes"),
      ADD_STAT(recvRespAvgBW,
               statistics::units::Rate<statistics::units::Byte,
                                       statistics::units::Cycle>::get(),
               "Average bandwidth of received responses"),
      ADD_STAT(recvRespAvgSize,
               statistics::units::Rate<statistics::units::Byte,
                                       statistics::units::Count>::get(),
               "Average packet size per received response"),
      ADD_STAT(recvRespAvgRate,
               statistics::units::Rate<statistics::units::Count,
                                       statistics::units::Cycle>::get(),
               "Average rate of received responses per cycle"),
      ADD_STAT(recvRespAvgRetryRate,
               statistics::units::Rate<statistics::units::Count,
                                       statistics::units::Count>::get(),
               "Average retry rate per received response"),
      ADD_STAT(numSendRetryResp, statistics::units::Count::get(),
               "Number of retry responses sent")
{
    recvRespAvgBW.precision(2);
    recvRespAvgBW = numRecvRespBytes / _cpu->baseStats.numCycles;

    recvRespAvgSize.precision(2);
    recvRespAvgSize = numRecvRespBytes / numRecvResp;

    recvRespAvgRate.precision(2);
    recvRespAvgRate = numRecvResp / _cpu->baseStats.numCycles;

    recvRespAvgRetryRate.precision(2);
    recvRespAvgRetryRate = numSendRetryResp / numRecvResp;
}

LSQ::LSQ(CPU *cpu_ptr, IEW *iew_ptr, const BaseO3CPUParams &params)
    : cpu(cpu_ptr),
      iewStage(iew_ptr),
      _cacheBlocked(false),
      cacheStorePorts(params.cacheStorePorts),
      usedStorePorts(0),
      cacheLoadPorts(params.cacheLoadPorts),
      usedLoadPorts(0),
      waitingForStaleTranslation(false),
      staleTranslationWaitTxnId(0),
      lsqPolicy(params.smtLSQPolicy),
      LQEntries(params.LQEntries),
      SQEntries(params.SQEntries),
      vecMemPackWidth(params.vecMemPackWidth),
      maxLQEntries(maxLSQAllocation(lsqPolicy, LQEntries, params.numThreads,
                                    params.smtLSQThreshold)),
      maxSQEntries(maxLSQAllocation(lsqPolicy, SQEntries, params.numThreads,
                                    params.smtLSQThreshold)),
      dcachePort(this, cpu_ptr),
      numThreads(params.numThreads),
      recvRespThrottling(params.recvRespThrottling),
      recvRespMaxCachelines(params.recvRespMaxCachelines),
      recvRespBufferSize(params.recvRespBufferSize),
      recvRespBytes(0),
      recvRespCachelines(0),
      recvRespLastCachelineAddr(0),
      recvRespLastActiveCycle(0),
      retryRespEvent([this] { sendRetryResp(); }, name())
{
    assert(numThreads > 0 && numThreads <= MaxThreads);

    // 0 is not a valid grain (and is no longer a "use default" sentinel).
    fatal_if(vecMemPackWidth.has_value() && *vecMemPackWidth == 0,
             "vecMemPackWidth must be greater than zero");
    fatal_if(vecMemPackWidth.has_value() && !isPowerOf2(*vecMemPackWidth),
             "vecMemPackWidth must be a power of two, got %u",
             *vecMemPackWidth);

    //**********************************************
    //************ Handle SMT Parameters ***********
    //**********************************************

    /* Run SMT olicy checks. */
        if (lsqPolicy == SMTQueuePolicy::Dynamic) {
        DPRINTF(LSQ, "LSQ sharing policy set to Dynamic\n");
    } else if (lsqPolicy == SMTQueuePolicy::Partitioned) {
        DPRINTF(Fetch, "LSQ sharing policy set to Partitioned: "
                "%i entries per LQ | %i entries per SQ\n",
                maxLQEntries,maxSQEntries);
    } else if (lsqPolicy == SMTQueuePolicy::Threshold) {

        assert(params.smtLSQThreshold > params.LQEntries);
        assert(params.smtLSQThreshold > params.SQEntries);

        DPRINTF(LSQ, "LSQ sharing policy set to Threshold: "
                "%i entries per LQ | %i entries per SQ\n",
                maxLQEntries,maxSQEntries);
    } else {
        panic("Invalid LSQ sharing policy. Options are: Dynamic, "
                    "Partitioned, Threshold");
    }

    for (const LSQOpDesc *desc : params.lsqOpDescs) {
        fatal_if(desc->opClasses.empty(),
                 "%s: %s does not list any op class.\n", name(), desc->name());
        fatal_if(desc->entries == 0,
                 "%s: %s must occupy at least one LSQ entry.\n", name(),
                 desc->name());
        fatal_if(desc->entries > std::max(maxLQEntries, maxSQEntries),
                 "%s: %s reserves %u entries, but each thread has at most "
                 "%u LQ and %u SQ entries.\n",
                 name(), desc->name(), desc->entries, maxLQEntries,
                 maxSQEntries);
        for (OpClass op_class : desc->opClasses) {
            fatal_if(opDescs[op_class],
                     "%s: op class %s is described by both %s and %s.\n",
                     name(), enums::OpClassStrings[op_class],
                     opDescs[op_class]->name(), desc->name());
            opDescs[op_class] = desc;
        }
    }

    thread.reserve(numThreads);
    for (ThreadID tid = 0; tid < numThreads; tid++) {
        thread.emplace_back(
            std::make_unique<LSQUnit>(maxLQEntries, maxSQEntries));
        thread[tid]->init(cpu, iew_ptr, params, this, tid);
        thread[tid]->setDcachePort(&dcachePort);
    }
}

LSQ::~LSQ() = default;

std::string
LSQ::name() const
{
    return iewStage->name() + ".lsq";
}

unsigned
LSQ::splitGrain(const DynInstPtr &inst) const
{
    return vecMemSplitGrain(vecMemPackWidth.value_or(cpu->cacheLineSize()),
                            cpu->cacheLineSize(), inst->opClass());
}

void
LSQ::setActiveThreads(std::list<ThreadID> *at_ptr)
{
    activeThreads = at_ptr;
    assert(activeThreads != 0);
}

void
LSQ::drainSanityCheck() const
{
    assert(isDrained());

    for (ThreadID tid = 0; tid < numThreads; tid++)
        thread[tid]->drainSanityCheck();
}

bool
LSQ::isDrained() const
{
    bool drained(true);

    if (!lqEmpty()) {
        DPRINTF(Drain, "Not drained, LQ not empty.\n");
        drained = false;
    }

    if (!sqEmpty()) {
        DPRINTF(Drain, "Not drained, SQ not empty.\n");
        drained = false;
    }

    return drained;
}

void
LSQ::takeOverFrom()
{
    usedStorePorts = 0;
    _cacheBlocked = false;

    for (ThreadID tid = 0; tid < numThreads; tid++) {
        thread[tid]->takeOverFrom();
    }
}

void
LSQ::tick()
{
    // Re-issue loads which got blocked on the per-cycle load ports limit.
    if (usedLoadPorts == cacheLoadPorts && !_cacheBlocked)
        iewStage->cacheUnblocked();

    usedLoadPorts = 0;
    usedStorePorts = 0;
}

bool
LSQ::cacheBlocked() const
{
    return _cacheBlocked;
}

void
LSQ::cacheBlocked(bool v)
{
    _cacheBlocked = v;
}

bool
LSQ::cachePortAvailable(bool is_load) const
{
    bool ret;
    if (is_load) {
        ret  = usedLoadPorts < cacheLoadPorts;
    } else {
        ret  = usedStorePorts < cacheStorePorts;
    }
    return ret;
}

void
LSQ::cachePortBusy(bool is_load)
{
    assert(cachePortAvailable(is_load));
    if (is_load) {
        usedLoadPorts++;
    } else {
        usedStorePorts++;
    }
}

void
LSQ::insertLoad(const DynInstPtr &load_inst)
{
    ThreadID tid = load_inst->threadNumber;

    thread[tid]->insertLoad(load_inst);
}

void
LSQ::insertStore(const DynInstPtr &store_inst)
{
    ThreadID tid = store_inst->threadNumber;

    thread[tid]->insertStore(store_inst);
}

Fault
LSQ::executeLoad(const DynInstPtr &inst)
{
    ThreadID tid = inst->threadNumber;

    return thread[tid]->executeLoad(inst);
}

Fault
LSQ::executeStore(const DynInstPtr &inst)
{
    ThreadID tid = inst->threadNumber;

    return thread[tid]->executeStore(inst);
}

void
LSQ::commitLoads(InstSeqNum &youngest_inst, ThreadID tid)
{ thread.at(tid)->commitLoads(youngest_inst); }

void
LSQ::commitStores(InstSeqNum &youngest_inst, ThreadID tid)
{ thread.at(tid)->commitStores(youngest_inst); }

void
LSQ::writebackStores()
{
    for (ThreadID tid : *activeThreads) {
        if (numStoresToWB(tid) > 0) {
            DPRINTF(Writeback,"[tid:%i] Writing back stores. %i stores "
                "available for Writeback.\n", tid, numStoresToWB(tid));
        }

        thread[tid]->writebackStores();
    }
}

void
LSQ::squash(const InstSeqNum &squashed_num, ThreadID tid)
{ thread.at(tid)->squash(squashed_num); }

bool
LSQ::violation()
{
    /* Answers: Does Anybody Have a Violation?*/
    for (ThreadID tid : *activeThreads) {
        if (thread[tid]->violation()) {
            return true;
        }
    }

    return false;
}

bool
LSQ::violation(ThreadID tid)
{ return thread.at(tid)->violation(); }

DynInstPtr
LSQ::getMemDepViolator(ThreadID tid)
{ return thread.at(tid)->getMemDepViolator(); }

int
LSQ::getLoadHead(ThreadID tid)
{ return thread.at(tid)->getLoadHead(); }

InstSeqNum
LSQ::getLoadHeadSeqNum(ThreadID tid)
{ return thread.at(tid)->getLoadHeadSeqNum(); }

int
LSQ::getStoreHead(ThreadID tid)
{ return thread.at(tid)->getStoreHead(); }

InstSeqNum
LSQ::getStoreHeadSeqNum(ThreadID tid)
{ return thread.at(tid)->getStoreHeadSeqNum(); }

int
LSQ::getCount(ThreadID tid)
{ return thread.at(tid)->getCount(); }

int
LSQ::numLoads(ThreadID tid)
{ return thread.at(tid)->numLoads(); }

int
LSQ::numStores(ThreadID tid)
{ return thread.at(tid)->numStores(); }

int
LSQ::numHtmStarts(ThreadID tid) const
{
    if (tid == InvalidThreadID)
        return 0;
    else
        return thread[tid]->numHtmStarts();
}
int
LSQ::numHtmStops(ThreadID tid) const
{
    if (tid == InvalidThreadID)
        return 0;
    else
        return thread[tid]->numHtmStops();
}

void
LSQ::resetHtmStartsStops(ThreadID tid)
{
    if (tid != InvalidThreadID) {
        thread[tid]->resetHtmStartsStops();
    }
}

uint64_t
LSQ::getLatestHtmUid(ThreadID tid) const
{
    if (tid == InvalidThreadID)
        return 0;
    else
        return thread[tid]->getLatestHtmUid();
}

void
LSQ::setLastRetiredHtmUid(ThreadID tid, uint64_t htmUid)
{
    if (tid != InvalidThreadID) {
        thread[tid]->setLastRetiredHtmUid(htmUid);
    }
}

void
LSQ::recvReqRetry()
{
    iewStage->cacheUnblocked();
    cacheBlocked(false);

    for (ThreadID tid : *activeThreads) {
        thread[tid]->recvRetry();
    }
}

void
LSQ::completeDataAccess(PacketPtr pkt)
{
    LSQRequest *request = dynamic_cast<LSQRequest*>(pkt->senderState);
    thread[cpu->contextToThread(request->contextId())]->completeDataAccess(
        pkt);
}

void
LSQ::sendRetryResp()
{
    dcachePort.sendRetryResp();
}

bool
LSQ::recvTimingResp(PacketPtr pkt)
{
    if (pkt->isError())
        DPRINTF(LSQ, "Got error packet back for address: %#X\n",
                pkt->getAddr());

    LSQRequest *request = dynamic_cast<LSQRequest*>(pkt->senderState);
    panic_if(!request, "Got packet back with unknown sender state\n");

    thread[cpu->contextToThread(request->contextId())]->recvTimingResp(pkt);

    if (pkt->isInvalidate()) {
        // This response also contains an invalidate; e.g. this can be the case
        // if cmd is ReadRespWithInvalidate.
        //
        // The calling order between completeDataAccess and checkSnoop matters.
        // By calling checkSnoop after completeDataAccess, we ensure that the
        // fault set by checkSnoop is not lost. Calling writeback (more
        // specifically inst->completeAcc) in completeDataAccess overwrites
        // fault, and in case this instruction requires squashing (as
        // determined by checkSnoop), the ReExec fault set by checkSnoop would
        // be lost otherwise.

        DPRINTF(LSQ, "received invalidation with response for addr:%#x\n",
                pkt->getAddr());

        for (ThreadID tid = 0; tid < numThreads; tid++) {
            thread[tid]->checkSnoop(pkt);
        }
    }
    // Update the LSQRequest state (this may delete the request)
    request->packetReplied();

    if (waitingForStaleTranslation) {
        checkStaleTranslations();
    }

    return true;
}

void
LSQ::recvTimingSnoopReq(PacketPtr pkt)
{
    DPRINTF(LSQ, "received pkt for addr:%#x %s\n", pkt->getAddr(),
            pkt->cmdString());

    // must be a snoop
    if (pkt->isInvalidate()) {
        DPRINTF(LSQ, "received invalidation for addr:%#x\n",
                pkt->getAddr());
        for (ThreadID tid = 0; tid < numThreads; tid++) {
            thread[tid]->checkSnoop(pkt);
        }
    } else if (pkt->req && pkt->req->isTlbiExtSync()) {
        DPRINTF(LSQ, "received TLBI Ext Sync\n");
        assert(!waitingForStaleTranslation);

        waitingForStaleTranslation = true;
        staleTranslationWaitTxnId = pkt->req->getExtraData();

        for (auto& unit : thread) {
            unit->startStaleTranslationFlush();
        }

        // In case no units have pending ops, just go ahead
        checkStaleTranslations();
    }
}

int
LSQ::getCount()
{
    unsigned total = 0;

    for (ThreadID tid : *activeThreads) {
        total += getCount(tid);
    }

    return total;
}

int
LSQ::numLoads()
{
    unsigned total = 0;

    for (ThreadID tid : *activeThreads) {
        total += numLoads(tid);
    }

    return total;
}

int
LSQ::numStores()
{
    unsigned total = 0;

    for (ThreadID tid : *activeThreads) {
        total += thread[tid]->numStores();
    }

    return total;
}

unsigned
LSQ::numFreeLoadEntries()
{
    unsigned total = 0;

    for (ThreadID tid : *activeThreads) {
        total += thread[tid]->numFreeLoadEntries();
    }

    return total;
}

unsigned
LSQ::numFreeStoreEntries()
{
    unsigned total = 0;

    for (ThreadID tid : *activeThreads) {
        total += thread[tid]->numFreeStoreEntries();
    }

    return total;
}

unsigned
LSQ::numFreeLoadEntries(ThreadID tid)
{ return thread[tid]->numFreeLoadEntries(); }

unsigned
LSQ::numFreeStoreEntries(ThreadID tid)
{ return thread[tid]->numFreeStoreEntries(); }

bool
LSQ::isFull()
{
    for (ThreadID tid : *activeThreads) {
        if (!(thread[tid]->lqFull() || thread[tid]->sqFull())) {
            return false;
        }
    }

    return true;
}

bool
LSQ::isFull(ThreadID tid)
{
    //@todo: Change to Calculate All Entries for
    //Dynamic Policy
    if (lsqPolicy == SMTQueuePolicy::Dynamic)
        return isFull();
    else
        return thread[tid]->lqFull() || thread[tid]->sqFull();
}

bool
LSQ::isEmpty() const
{
    return lqEmpty() && sqEmpty();
}

bool
LSQ::lqEmpty() const
{
    for (ThreadID tid : *activeThreads) {
        if (!thread[tid]->lqEmpty()) {
            return false;
        }
    }

    return true;
}

bool
LSQ::sqEmpty() const
{
    for (ThreadID tid : *activeThreads) {
        if (!thread[tid]->sqEmpty()) {
            return false;
        }
    }

    return true;
}

bool
LSQ::lqFull()
{
    for (ThreadID tid : *activeThreads) {
        if (!thread[tid]->lqFull()) {
            return false;
        }
    }

    return true;
}

bool
LSQ::lqFull(ThreadID tid)
{
    //@todo: Change to Calculate All Entries for
    //Dynamic Policy
    if (lsqPolicy == SMTQueuePolicy::Dynamic)
        return lqFull();
    else
        return thread[tid]->lqFull();
}

bool
LSQ::sqFull()
{
    for (ThreadID tid : *activeThreads) {
        if (!thread[tid]->sqFull()) {
            return false;
        }
    }

    return true;
}

bool
LSQ::sqFull(ThreadID tid)
{
     //@todo: Change to Calculate All Entries for
    //Dynamic Policy
    if (lsqPolicy == SMTQueuePolicy::Dynamic)
        return sqFull();
    else
        return thread[tid]->sqFull();
}

unsigned
LSQ::reservedEntries(const DynInstPtr &inst) const
{
    assert(inst->isMemRef());

    const LSQOpDesc *desc = opDescs[inst->opClass()];
    if (!desc) {
        return 1;
    }

    // The queue depends on the instruction rather than on its op class,
    // e.g. atomics of a load op class use the SQ, so the constructor can
    // only check the reservation against the larger queue.
    const bool uses_sq = inst->isStore() || inst->isAtomic();
    const unsigned capacity = uses_sq ? maxSQEntries : maxLQEntries;
    fatal_if(desc->entries > capacity,
             "%s: %s reserves %u entries for op class %s, but '%s' uses the "
             "%s, which only has %u entries per thread.\n",
             name(), desc->name(), desc->entries,
             enums::OpClassStrings[inst->opClass()],
             inst->staticInst->disassemble(inst->pcState().instAddr()),
             uses_sq ? "SQ" : "LQ", capacity);

    return desc->entries;
}

bool
LSQ::canInsert(const DynInstPtr &inst)
{
    // The instruction goes into its own thread's queue whatever the SMT
    // policy, so only that queue needs room. With the Dynamic policy every
    // thread has a full-size queue, and free entries in another thread's
    // queue cannot hold the instruction.
    const unsigned entries = reservedEntries(inst);
    LSQUnit &unit = *thread[inst->threadNumber];
    return inst->isStore() || inst->isAtomic() ? unit.canInsertStore(entries)
                                               : unit.canInsertLoad(entries);
}

unsigned
LSQ::requiredEntries(const DynInstPtr &inst, const LSQRequest &request)
{
    const unsigned reserved = reservedEntries(inst);
    const LSQOpDesc *desc = opDescs[inst->opClass()];
    if (!desc || !desc->policy) {
        return reserved;
    }

    segmentBuffer.clear();
    request.segments(segmentBuffer);
    if (segmentBuffer.empty()) {
        return reserved;
    }

    const MemAccessInfo info{
        .segments = segmentBuffer,
        .lineSize = cpu->cacheLineSize(),
        .opClass = inst->opClass(),
        .isLoad = inst->isLoad(),
        .isAtomic = inst->isAtomic(),
        .flags = request._flags,
    };
    return std::max(desc->policy->occupiedEntries(info), 1u);
}

bool
LSQ::isStalled()
{
    for (ThreadID tid : *activeThreads) {
        if (!thread[tid]->isStalled()) {
            return false;
        }
    }

    return true;
}

bool
LSQ::isStalled(ThreadID tid)
{
    if (lsqPolicy == SMTQueuePolicy::Dynamic)
        return isStalled();
    else
        return thread[tid]->isStalled();
}

bool
LSQ::hasStoresToWB()
{
    for (ThreadID tid : *activeThreads) {
        if (hasStoresToWB(tid))
            return true;
    }

    return false;
}

bool
LSQ::hasStoresToWB(ThreadID tid)
{ return thread.at(tid)->hasStoresToWB(); }

int
LSQ::numStoresToWB(ThreadID tid)
{ return thread.at(tid)->numStoresToWB(); }

bool
LSQ::willWB()
{
    for (ThreadID tid : *activeThreads) {
        if (willWB(tid))
            return true;
    }

    return false;
}

bool
LSQ::willWB(ThreadID tid)
{ return thread.at(tid)->willWB(); }

void
LSQ::dumpInsts() const
{
    for (ThreadID tid : *activeThreads) {
        thread[tid]->dumpInsts();
    }
}

void
LSQ::dumpInsts(ThreadID tid) const
{ thread.at(tid)->dumpInsts(); }

Fault
LSQ::buildRequest(const DynInstPtr &inst, bool isLoad, uint8_t *data,
                  unsigned int size, Addr addr, Request::Flags flags,
                  uint64_t *res, AtomicOpFunctorPtr amo_op,
                  const std::vector<bool> &byte_enable)
{
    // This comming request can be either load, store or atomic.
    // Atomic request has a corresponding pointer to its atomic memory
    // operation
    [[maybe_unused]] bool isAtomic = !isLoad && amo_op;

    ThreadID tid = cpu->contextToThread(inst->contextId());
    const unsigned split_grain = splitGrain(inst);
    bool needs_burst = transferNeedsBurst(addr, size, split_grain);
    LSQRequest* request = nullptr;

    // Atomic requests that access data across cache line boundary are
    // currently not allowed since the cache does not guarantee corresponding
    // atomic memory operations to be executed atomically across a cache line.
    // For ISAs such as x86 that supports cross-cache-line atomic instructions,
    // the cache needs to be modified to perform atomic update to both cache
    // lines. For now, such cross-line update is not supported.
    assert(!isAtomic || (isAtomic && !needs_burst));

    const bool htm_cmd = isLoad && (flags & Request::HTM_CMD);
    const bool tlbi_cmd = isLoad && (flags & Request::TLBI_CMD);

    if (inst->translationStarted()) {
        request = inst->savedRequest;
        assert(request);
    } else {
        if (htm_cmd || tlbi_cmd) {
            assert(addr == 0x0lu);
            assert(size == 8);
            request =
                new UnsquashableDirectRequest(thread[tid].get(), inst, flags);
        } else if (needs_burst) {
            request = new SplitDataRequest(thread[tid].get(), inst, isLoad,
                                           addr, size, flags, data, res);
        } else {
            request = new SingleDataRequest(thread[tid].get(), inst, isLoad,
                                            addr, size, flags, data, res,
                                            std::move(amo_op));
        }
        assert(request);
        request->_byteEnable = byte_enable;
    }

    return pushRequest(inst, request, isLoad, data);
}

Fault
LSQ::buildRequest(const DynInstPtr &inst, bool isLoad, uint8_t *data,
                  const std::vector<Addr> &addrs,
                  const std::vector<unsigned int> &sizes, Request::Flags flags,
                  uint64_t *res, const std::vector<bool> &byte_enable)
{
    ThreadID tid = cpu->contextToThread(inst->contextId());
    LSQRequest *request = nullptr;

    // The checker only verifies the first request of an access
    fatal_if(cpu->checker,
             "Non-contiguous memory accesses do not support the checker\n");

    if (inst->translationStarted()) {
        request = inst->savedRequest;
        assert(request && request->isNonContiguous());
    } else {
        request = new NonContiguousDataRequest(thread[tid].get(), inst, isLoad,
                                               addrs, sizes, flags, data, res);
        request->_byteEnable = byte_enable;
    }

    return pushRequest(inst, request, isLoad, data);
}

Fault
LSQ::pushRequest(const DynInstPtr &inst, LSQRequest *request, bool isLoad,
                 uint8_t *data)
{
    assert(request);
    ThreadID tid = cpu->contextToThread(inst->contextId());

    // Kept for tracing, as the request may be freed by then
    const Addr addr = request->_addr;
    const unsigned int size = request->_size;
    const Request::Flags flags = request->_flags;

    if (!inst->translationStarted()) {
        inst->setRequest();
        request->taskId(cpu->taskId());

        // There might be fault from a previous execution attempt if this is
        // a strictly ordered load
        inst->getFault() = NoFault;

        const bool htm_cmd = isLoad && (flags & Request::HTM_CMD);
        const bool tlbi_cmd = isLoad && (flags & Request::TLBI_CMD);

        if (!htm_cmd && !tlbi_cmd &&
            !thread[tid]->resizeEntries(inst,
                                        requiredEntries(inst, *request))) {
            // There are not enough free entries for the access. Drop the
            // request and replay the instruction once entries are released.
            if (isLoad) {
                thread[tid]->loadQueue[inst->lqIdx].setRequest(nullptr);
            } else {
                thread[tid]->storeQueue[inst->sqIdx].setRequest(nullptr);
            }
            request->discard();
            inst->clearRequest();
            inst->waitingForLSQEntries(true);
            iewStage->rescheduleMemInst(inst);
            inst->clearIssued();
            return NoFault;
        }

        request->initiateTranslation();

        if (vecMemPackWidth.has_value() && isVecMemPackable(inst->opClass())) {
            thread[tid]->recordVecMemPack(request->_reqs.size());
        }
    }

    /* This is the place were instructions get the effAddr. */
    if (request->isTranslationComplete()) {
        if (request->isMemAccessRequired()) {
            if (request->isNonContiguous()) {
                auto nc_request =
                    static_cast<NonContiguousDataRequest *>(request);
                inst->effAddr = nc_request->spanStart();
                inst->effSize =
                    nc_request->spanEnd() - nc_request->spanStart();
            } else {
                inst->effAddr = request->getVaddr();
                inst->effSize = size;
            }
            inst->effAddrValid(true);

            if (cpu->checker) {
                inst->reqToVerify = std::make_shared<Request>(*request->req());
            }
            Fault fault;
            if (isLoad)
                fault = read(request, inst->lqIdx);
            else
                fault = write(request, data, inst->sqIdx);
            // inst->getFault() may have the first-fault of a
            // multi-access split request at this point.
            // Overwrite that only if we got another type of fault
            // (e.g. re-exec).
            if (fault != NoFault)
                inst->getFault() = fault;
        } else {
            inst->setMemAccPredicate(false);
            if (isLoad) {
                inst->setExecuted();
            } else {
                if (inst->sqIdx >= 0) {
                    thread[tid]->storeQueue[inst->sqIdx].setRequest(nullptr);
                }
                request->discard();
                inst->clearRequest();
            }
        }
    }

    if (inst->traceData)
        inst->traceData->setMem(addr, size, flags);

    return inst->getFault();
}

Fault
LSQ::pushRequest(const DynInstPtr &inst, bool is_load,
                 const MultiFragmentRequest &multi, const uint8_t *data)
{
    panic_if(!multi.valid(), "invalid O3 multi-fragment request");
    panic_if(!is_load && !data,
             "O3 multi-fragment store requires source data");

    ThreadID tid = cpu->contextToThread(inst->contextId());
    LSQRequest *request = nullptr;
    if (inst->translationStarted()) {
        request = inst->savedRequest;
        assert(request);
    } else {
        request = new MultiDataRequest(thread[tid].get(), inst, is_load, multi,
                                       data);
        inst->setRequest();
        request->taskId(cpu->taskId());
        inst->getFault() = NoFault;
        request->initiateTranslation();
    }

    if (request->isTranslationComplete()) {
        if (request->isMemAccessRequired()) {
            inst->effAddr = request->getVaddr();
            inst->effSize = multi.dataSize;
            inst->effAddrValid(true);
            Fault fault = is_load ? read(request, inst->lqIdx)
                                  : write(request, nullptr, inst->sqIdx);
            if (fault != NoFault) {
                inst->getFault() = fault;
            }
        } else {
            inst->setMemAccPredicate(false);
        }
    }

    if (inst->traceData) {
        inst->traceData->setMem(multi.fragments.front().addr, multi.dataSize,
                                multi.flags);
    }
    return inst->getFault();
}

void
SingleDataRequest::finish(const Fault &fault, const RequestPtr &request,
                          gem5::ThreadContext *tc, BaseMMU::Mode mode)
{
    _fault.push_back(fault);
    numInTranslationFragments = 0;
    numTranslatedFragments = 1;
    /* If the instruction has been squahsed, let the request know
     * as it may have to self-destruct. */
    if (_inst->isSquashed()) {
        squashTranslation();
    } else {
        _inst->strictlyOrdered(request->isStrictlyOrdered());

        flags.set(Flag::TranslationFinished);
        if (fault == NoFault) {
            _inst->physEffAddr = request->getPaddr();
            _inst->memReqFlags = request->getFlags();
            if (request->isCondSwap()) {
                assert(_res);
                request->setExtraData(*_res);
            }
            setState(State::Request);
        } else {
            setState(State::Fault);
        }

        LSQRequest::_inst->fault = fault;
        LSQRequest::_inst->translationCompleted(true);
    }
}

void
SplitDataRequest::finish(const Fault &fault, const RequestPtr &req,
                         gem5::ThreadContext *tc, BaseMMU::Mode mode)
{
    int i;
    for (i = 0; i < _reqs.size() && _reqs[i] != req; i++);
    assert(i < _reqs.size());
    _fault[i] = fault;

    numInTranslationFragments--;
    numTranslatedFragments++;

    if (fault == NoFault)
        _mainReq->setFlags(req->getFlags());

    if (numTranslatedFragments == _reqs.size()) {
        if (_inst->isSquashed()) {
            squashTranslation();
        } else {
            _inst->strictlyOrdered(_mainReq->isStrictlyOrdered());
            flags.set(Flag::TranslationFinished);
            _inst->translationCompleted(true);

            for (i = 0; i < _fault.size() && _fault[i] == NoFault; i++);
            if (i > 0) {
                _inst->physEffAddr = LSQRequest::req()->getPaddr();
                _inst->memReqFlags = _mainReq->getFlags();
                if (_mainReq->isCondSwap()) {
                    assert (i == _fault.size());
                    assert(_res);
                    _mainReq->setExtraData(*_res);
                }
                if (i == _fault.size()) {
                    _inst->fault = NoFault;
                    setState(State::Request);
                } else {
                  _inst->fault = _fault[i];
                  setState(State::PartialFault);
                }
            } else {
                _inst->fault = _fault[0];
                setState(State::Fault);
            }
        }

    }
}

void
SingleDataRequest::initiateTranslation()
{
    assert(_reqs.size() == 0);

    addReq(_addr, _size, _byteEnable);

    if (_reqs.size() > 0) {
        _reqs.back()->setReqInstSeqNum(_inst->seqNum);
        _reqs.back()->taskId(_taskId);
        _inst->translationStarted(true);
        setState(State::Translation);
        flags.set(Flag::TranslationStarted);

        _inst->savedRequest = this;
        sendFragmentToTranslation(0);
    } else {
        _inst->setMemAccPredicate(false);
    }
}

PacketPtr
SplitDataRequest::mainPacket()
{
    return _mainPacket;
}

RequestPtr
SplitDataRequest::mainReq()
{
    return _mainReq;
}

void
SplitDataRequest::initiateTranslation()
{
    const unsigned grain = _port.splitGrain(_inst);
    Addr base_addr = _addr;
    Addr next_addr = addrBlockAlign(_addr + grain, grain);
    Addr final_addr = addrBlockAlign(_addr + _size, grain);
    uint32_t size_so_far = 0;

    _mainReq = std::make_shared<Request>(base_addr,
                _size, _flags, _inst->requestorId(),
                _inst->pcState().instAddr(), _inst->contextId());
    _mainReq->setByteEnable(_byteEnable);

    // Paddr is not used in _mainReq. However, we will accumulate the flags
    // from the sub requests into _mainReq by calling setFlags() in finish().
    // setFlags() assumes that paddr is set so flip the paddr valid bit here to
    // avoid a potential assert in setFlags() when we call it from  finish().
    _mainReq->setPaddr(0);

    /* Get the pre-fix, possibly unaligned. */
    auto it_start = _byteEnable.begin();
    auto it_end = _byteEnable.begin() + (next_addr - base_addr);
    addReq(base_addr, next_addr - base_addr,
                     std::vector<bool>(it_start, it_end));
    size_so_far = next_addr - base_addr;

    /* We are block aligned now, reading whole blocks. */
    base_addr = next_addr;
    while (base_addr != final_addr) {
        auto it_start = _byteEnable.begin() + size_so_far;
        auto it_end = _byteEnable.begin() + size_so_far + grain;
        addReq(base_addr, grain, std::vector<bool>(it_start, it_end));
        size_so_far += grain;
        base_addr += grain;
    }

    /* Deal with the tail. */
    if (size_so_far < _size) {
        auto it_start = _byteEnable.begin() + size_so_far;
        auto it_end = _byteEnable.end();
        addReq(base_addr, _size - size_so_far,
                         std::vector<bool>(it_start, it_end));
    }

    if (_reqs.size() > 0) {
        /* Setup the requests and send them to translation. */
        for (auto& r: _reqs) {
            r->setReqInstSeqNum(_inst->seqNum);
            r->taskId(_taskId);
        }

        _inst->translationStarted(true);
        setState(State::Translation);
        flags.set(Flag::TranslationStarted);
        _inst->savedRequest = this;
        numInTranslationFragments = 0;
        numTranslatedFragments = 0;
        _fault.resize(_reqs.size());

        for (uint32_t i = 0; i < _reqs.size(); i++) {
            sendFragmentToTranslation(i);
        }
    } else {
        _inst->setMemAccPredicate(false);
    }
}

LSQRequest::LSQRequest(LSQUnit *port, const DynInstPtr &inst, bool isLoad)
    : _state(State::NotIssued),
      _port(*port),
      _inst(inst),
      _data(nullptr),
      _res(nullptr),
      _addr(0),
      _size(0),
      _flags(0),
      _numOutstandingPackets(0),
      _amo_op(nullptr)
{
    flags.set(Flag::IsLoad, isLoad);
    // A prefetch has no destination register, so keep it off the load
    // writeback path. HTM prefetches are excluded: their response may
    // signal a transaction abort handled in completeDataAccess().
    flags.set(Flag::WriteBackToRegister,
              _inst->isStoreConditional() || _inst->isAtomic() ||
                  (_inst->isLoad() &&
                   !((_inst->isDataPrefetch() || _inst->isInstPrefetch()) &&
                     !_inst->inHtmTransactionalState())));
    flags.set(Flag::IsAtomic, _inst->isAtomic());
    install();
}

LSQRequest::LSQRequest(LSQUnit *port, const DynInstPtr &inst, bool isLoad,
                       const Addr &addr, const uint32_t &size,
                       const Request::Flags &flags_, PacketDataPtr data,
                       uint64_t *res, AtomicOpFunctorPtr amo_op,
                       bool stale_translation)
    : _state(State::NotIssued),
      numTranslatedFragments(0),
      numInTranslationFragments(0),
      _port(*port),
      _inst(inst),
      _data(data),
      _res(res),
      _addr(addr),
      _size(size),
      _flags(flags_),
      _numOutstandingPackets(0),
      _amo_op(std::move(amo_op)),
      _hasStaleTranslation(stale_translation)
{
    flags.set(Flag::IsLoad, isLoad);
    // See the comment on WriteBackToRegister in the constructor above.
    flags.set(Flag::WriteBackToRegister,
              _inst->isStoreConditional() || _inst->isAtomic() ||
                  (_inst->isLoad() &&
                   !((_inst->isDataPrefetch() || _inst->isInstPrefetch()) &&
                     !_inst->inHtmTransactionalState())));
    flags.set(Flag::IsAtomic, _inst->isAtomic());
    install();
}

void
LSQRequest::install()
{
    if (isLoad()) {
        _port.loadQueue[_inst->lqIdx].setRequest(this);
    } else {
        // Store, StoreConditional, and Atomic requests are pushed
        // to this storeQueue
        _port.storeQueue[_inst->sqIdx].setRequest(this);
    }
}

bool
LSQRequest::squashed() const
{ return _inst->isSquashed(); }

void
LSQRequest::addReq(Addr addr, unsigned size,
                   const std::vector<bool> &byte_enable)
{
    unsigned inactive_tail_size = inactiveTailSize(byte_enable.begin(),
                                                   byte_enable.end());

    if (inactive_tail_size != byte_enable.size()) {
        auto req = new Request(
                addr, size-inactive_tail_size, _flags, _inst->requestorId(),
                _inst->pcState().instAddr(), _inst->contextId(),
                std::move(_amo_op));

        req->setByteEnable(
                std::vector<bool>(byte_enable.begin(),
                                  byte_enable.end()-inactive_tail_size));

        /* If the request is marked as NO_ACCESS, setup a local access */
        if (_flags.isSet(Request::NO_ACCESS)) {
            req->setLocalAccessor(
                [this, req](gem5::ThreadContext *tc, PacketPtr pkt) -> Cycles
                {
                    if ((req->isHTMStart() || req->isHTMCommit())) {
                        auto& inst = this->instruction();
                        assert(inst->inHtmTransactionalState());
                        pkt->setHtmTransactional(
                            inst->getHtmTransactionUid());
                    }
                    return Cycles(1);
                }
            );
        }

        _reqs.emplace_back(req);
    }
}

LSQRequest::~LSQRequest()
{
    assert(!isAnyOutstandingRequest());
    _inst->savedRequest = nullptr;

    for (auto r: _packets)
        delete r;
};

ContextID
LSQRequest::contextId() const
{
    return _inst->contextId();
}

void
LSQRequest::segments(std::vector<MemSegment> &out) const
{
    appendSegment(out, _addr, _size, _byteEnable);
}

void
LSQRequest::sendFragmentToTranslation(int i)
{
    numInTranslationFragments++;
    _port.getMMUPtr()->translateTiming(req(i), _inst->thread->getTC(),
            this, isLoad() ? BaseMMU::Read : BaseMMU::Write);
}

void
SingleDataRequest::markAsStaleTranslation()
{
    // If this element has been translated and is currently being requested,
    // then it may be stale
    if ((!flags.isSet(Flag::Complete)) &&
        (!flags.isSet(Flag::Discarded)) &&
        (flags.isSet(Flag::TranslationStarted))) {
        _hasStaleTranslation = true;
    }

    DPRINTF(LSQ, "SingleDataRequest %d 0x%08x isBlocking:%d\n",
        (int)_state, (uint32_t)flags, _hasStaleTranslation);
}

void
SplitDataRequest::markAsStaleTranslation()
{
    // If this element has been translated and is currently being requested,
    // then it may be stale
    if ((!flags.isSet(Flag::Complete)) &&
        (!flags.isSet(Flag::Discarded)) &&
        (flags.isSet(Flag::TranslationStarted))) {
        _hasStaleTranslation = true;
    }

    DPRINTF(LSQ, "SplitDataRequest %d 0x%08x isBlocking:%d\n",
        (int)_state, (uint32_t)flags, _hasStaleTranslation);
}

bool
SingleDataRequest::recvTimingResp(PacketPtr pkt)
{
    assert(_numOutstandingPackets == 1);
    flags.set(Flag::Complete);
    assert(pkt == _packets.front());
    _port.completeDataAccess(pkt);
    _hasStaleTranslation = false;
    return true;
}

bool
SplitDataRequest::recvTimingResp(PacketPtr pkt)
{
    uint32_t pktIdx = 0;
    while (pktIdx < _packets.size() && pkt != _packets[pktIdx])
        pktIdx++;
    assert(pktIdx < _packets.size());
    numReceivedPackets++;
    if (numReceivedPackets == _packets.size()) {
        flags.set(Flag::Complete);
        /* Assemble packets. */
        PacketPtr resp = isLoad()
            ? Packet::createRead(_mainReq)
            : Packet::createWrite(_mainReq);
        if (isLoad())
            resp->dataStatic(_inst->memData);
        else
            resp->dataStatic(_data);
        resp->senderState = this;
        _port.completeDataAccess(resp);
        delete resp;
    }
    _hasStaleTranslation = false;
    return true;
}

void
SingleDataRequest::buildPackets()
{
    /* Retries do not create new packets. */
    if (_packets.size() == 0) {
        _packets.push_back(
                isLoad()
                    ?  Packet::createRead(req())
                    :  Packet::createWrite(req()));
        _packets.back()->dataStatic(_inst->memData);
        _packets.back()->senderState = this;

        // hardware transactional memory
        // If request originates in a transaction (not necessarily a HtmCmd),
        // then the packet should be marked as such.
        if (_inst->inHtmTransactionalState()) {
            _packets.back()->setHtmTransactional(
                _inst->getHtmTransactionUid());

            DPRINTF(HtmCpu,
              "HTM %s pc=0x%lx - vaddr=0x%lx - paddr=0x%lx - htmUid=%u\n",
              isLoad() ? "LD" : "ST",
              _inst->pcState().instAddr(),
              _packets.back()->req->hasVaddr() ?
                  _packets.back()->req->getVaddr() : 0lu,
              _packets.back()->getAddr(),
              _inst->getHtmTransactionUid());
        }
    }
    assert(_packets.size() == 1);
}

void
SplitDataRequest::buildPackets()
{
    /* Extra data?? */
    Addr base_address = _addr;

    if (_packets.size() == 0) {
        /* New stuff */
        if (isLoad()) {
            _mainPacket = Packet::createRead(_mainReq);
            _mainPacket->dataStatic(_inst->memData);

            // hardware transactional memory
            // If request originates in a transaction,
            // packet should be marked as such
            if (_inst->inHtmTransactionalState()) {
                _mainPacket->setHtmTransactional(
                    _inst->getHtmTransactionUid());
                DPRINTF(HtmCpu,
                  "HTM LD.0 pc=0x%lx-vaddr=0x%lx-paddr=0x%lx-htmUid=%u\n",
                  _inst->pcState().instAddr(),
                  _mainPacket->req->hasVaddr() ?
                      _mainPacket->req->getVaddr() : 0lu,
                  _mainPacket->getAddr(),
                  _inst->getHtmTransactionUid());
            }
        }
        for (int i = 0; i < _reqs.size() && _fault[i] == NoFault; i++) {
            RequestPtr req = _reqs[i];
            PacketPtr pkt = isLoad() ? Packet::createRead(req)
                                     : Packet::createWrite(req);
            ptrdiff_t offset = req->getVaddr() - base_address;
            if (isLoad()) {
                pkt->dataStatic(_inst->memData + offset);
            } else {
                uint8_t* req_data = new uint8_t[req->getSize()];
                std::memcpy(req_data,
                        _inst->memData + offset,
                        req->getSize());
                pkt->dataDynamic(req_data);
            }
            pkt->senderState = this;
            _packets.push_back(pkt);

            // hardware transactional memory
            // If request originates in a transaction,
            // packet should be marked as such
            if (_inst->inHtmTransactionalState()) {
                _packets.back()->setHtmTransactional(
                    _inst->getHtmTransactionUid());
                DPRINTF(HtmCpu,
                  "HTM %s.%d pc=0x%lx-vaddr=0x%lx-paddr=0x%lx-htmUid=%u\n",
                  isLoad() ? "LD" : "ST",
                  i+1,
                  _inst->pcState().instAddr(),
                  _packets.back()->req->hasVaddr() ?
                      _packets.back()->req->getVaddr() : 0lu,
                  _packets.back()->getAddr(),
                  _inst->getHtmTransactionUid());
            }
        }
    }
    assert(_packets.size() > 0);
}

void
SingleDataRequest::sendPacketToCache()
{
    assert(_numOutstandingPackets == 0);
    if (lsqUnit()->trySendPacket(isLoad(), _packets.at(0)))
        _numOutstandingPackets = 1;
}

void
SplitDataRequest::sendPacketToCache()
{
    /* Try to send the packets. */
    while (numReceivedPackets + _numOutstandingPackets < _packets.size() &&
            lsqUnit()->trySendPacket(isLoad(),
                _packets.at(numReceivedPackets + _numOutstandingPackets))) {
        _numOutstandingPackets++;
    }
}

Cycles
SingleDataRequest::handleLocalAccess(gem5::ThreadContext *thread,
                                     PacketPtr pkt)
{
    return pkt->req->localAccessor(thread, pkt);
}

Cycles
SplitDataRequest::handleLocalAccess(gem5::ThreadContext *thread,
                                    PacketPtr mainPkt)
{
    Cycles delay(0);
    unsigned offset = 0;

    for (auto r: _reqs) {
        PacketPtr pkt =
            new Packet(r, isLoad() ? MemCmd::ReadReq : MemCmd::WriteReq);
        pkt->dataStatic(mainPkt->getPtr<uint8_t>() + offset);
        Cycles d = r->localAccessor(thread, pkt);
        if (d > delay)
            delay = d;
        offset += r->getSize();
        delete pkt;
    }
    return delay;
}

MultiDataRequest::MultiDataRequest(LSQUnit *port, const DynInstPtr &inst,
                                   bool is_load,
                                   const MultiFragmentRequest &request,
                                   const uint8_t *data)
    : LSQRequest(port, inst, is_load, request.fragments.front().addr,
                 request.dataSize, request.flags, nullptr, nullptr),
      _multi(request)
{
    flags.set(Flag::IsSplit);
    if (data) {
        _initialData.assign(data, data + request.dataSize);
    } else {
        _initialData.resize(request.dataSize, 0);
    }
}

MultiDataRequest::~MultiDataRequest()
{
    delete _mainPacket;
}

void
MultiDataRequest::markAsStaleTranslation()
{
    if (!isComplete() && !flags.isSet(Flag::Discarded) &&
        flags.isSet(Flag::TranslationStarted)) {
        _hasStaleTranslation = true;
    }
}

void
MultiDataRequest::initiateTranslation()
{
    assert(_reqs.empty());
    const unsigned line_size = _port.cacheLineSize();
    assert(isPowerOf2(line_size));

    _mainReq = std::make_shared<Request>(
        _multi.fragments.front().addr, _multi.dataSize, _multi.flags,
        _inst->requestorId(), _inst->pcState().instAddr(), _inst->contextId());
    _mainReq->setPaddr(0);

    for (unsigned fragment_idx = 0; fragment_idx < _multi.fragments.size();
         ++fragment_idx) {
        const auto &fragment = _multi.fragments[fragment_idx];
        Addr addr = fragment.addr;
        unsigned remaining = fragment.size;
        size_t offset = fragment.dataOffset;
        while (remaining) {
            const unsigned line_left = line_size - (addr & (line_size - 1));
            const unsigned size = std::min(remaining, line_left);
            addReq(addr, size, std::vector<bool>(size, true));
            _dataOffsets.push_back(offset);
            _fragmentIndices.push_back(fragment_idx);
            if (fragment.addressFault != NoFault) {
                break;
            }
            addr += size;
            offset += size;
            remaining -= size;
        }
        if (fragment.addressFault != NoFault) {
            break;
        }
    }

    assert(!_reqs.empty());
    assert(_reqs.size() == _dataOffsets.size());
    for (auto &req : _reqs) {
        req->setReqInstSeqNum(_inst->seqNum);
        req->taskId(_taskId);
    }

    _inst->translationStarted(true);
    setState(State::Translation);
    flags.set(Flag::TranslationStarted);
    _inst->savedRequest = this;
    numInTranslationFragments = 0;
    numTranslatedFragments = 0;
    _fault.resize(_reqs.size());
    for (unsigned i = 0; i < _reqs.size(); ++i) {
        const Fault fault = _multi.fragments[_fragmentIndices[i]].addressFault;
        if (fault == NoFault) {
            sendFragmentToTranslation(i);
        } else {
            ++numInTranslationFragments;
            finish(fault, _reqs[i], _inst->thread->getTC(),
                   isLoad() ? BaseMMU::Read : BaseMMU::Write);
        }
    }
}

void
MultiDataRequest::finish(const Fault &fault, const RequestPtr &req,
                         gem5::ThreadContext *tc, BaseMMU::Mode mode)
{
    unsigned idx = 0;
    while (idx < _reqs.size() && _reqs[idx] != req) {
        ++idx;
    }
    assert(idx < _reqs.size());
    _fault[idx] = fault;
    --numInTranslationFragments;
    ++numTranslatedFragments;
    if (fault == NoFault) {
        _mainReq->setFlags(req->getFlags());
    }
    if (numTranslatedFragments != _reqs.size()) {
        return;
    }

    if (_inst->isSquashed()) {
        squashTranslation();
        return;
    }

    _inst->strictlyOrdered(_mainReq->isStrictlyOrdered());
    flags.set(Flag::TranslationFinished);
    _inst->translationCompleted(true);

    unsigned first_fault = 0;
    while (first_fault < _fault.size() && _fault[first_fault] == NoFault) {
        ++first_fault;
    }
    if (first_fault == _fault.size()) {
        _inst->fault = NoFault;
        setState(State::Request);
    } else {
        _faultFragment = _fragmentIndices[first_fault];
        _inst->fault = _fault[first_fault];
        if (_faultFragment > 0) {
            setState(State::PartialFault);
        } else {
            setState(State::Fault);
        }
        _inst->setMultiFragmentFault(_initialData.data(), _initialData.size(),
                                     _faultFragment, _fault[first_fault]);
    }
    if (first_fault > 0) {
        _inst->physEffAddr = _reqs.front()->getPaddr();
        _inst->memReqFlags = _mainReq->getFlags();
    }
}

void
MultiDataRequest::buildPackets()
{
    if (!_packets.empty()) {
        return;
    }

    if (isLoad()) {
        if (!_initialData.empty()) {
            std::memcpy(_inst->memData, _initialData.data(), _multi.dataSize);
        } else {
            std::memset(_inst->memData, 0, _multi.dataSize);
        }
        _mainPacket = Packet::createRead(_mainReq);
        _mainPacket->dataStatic(_inst->memData);
    } else {
        _mainPacket = Packet::createWrite(_mainReq);
        _mainPacket->dataStatic(_initialData.data());
    }
    _mainPacket->senderState = this;

    for (unsigned i = 0; i < _reqs.size(); ++i) {
        if (_fault[i] != NoFault) {
            break;
        }
        PacketPtr pkt = isLoad() ? Packet::createRead(_reqs[i])
                                 : Packet::createWrite(_reqs[i]);
        if (isLoad()) {
            pkt->dataStatic(_inst->memData + _dataOffsets[i]);
        } else {
            auto *bytes = new uint8_t[_reqs[i]->getSize()];
            std::memcpy(bytes, _initialData.data() + _dataOffsets[i],
                        _reqs[i]->getSize());
            pkt->dataDynamic(bytes);
        }
        pkt->senderState = this;
        _packets.push_back(pkt);
    }
    assert(!_packets.empty());
}

void
MultiDataRequest::sendPacketToCache()
{
    while (
        numReceivedPackets + _numOutstandingPackets < _packets.size() &&
        lsqUnit()->trySendPacket(
            isLoad(), _packets[numReceivedPackets + _numOutstandingPackets])) {
        ++_numOutstandingPackets;
    }
}

bool
MultiDataRequest::recvTimingResp(PacketPtr pkt)
{
    const auto it = std::find(_packets.begin(), _packets.end(), pkt);
    assert(it != _packets.end());
    const unsigned idx = std::distance(_packets.begin(), it);
    DPRINTF(LSQ,
            "MultiDataResponse sn=%llu idx=%u fragment=%u "
            "offset=%llu addr=%#x size=%u first=%#x\n",
            _inst->seqNum, idx, _fragmentIndices[idx],
            static_cast<unsigned long long>(_dataOffsets[idx]), pkt->getAddr(),
            pkt->getSize(),
            pkt->getSize() ? pkt->getConstPtr<uint8_t>()[0] : 0);
    ++numReceivedPackets;
    if (numReceivedPackets == _packets.size()) {
        flags.set(Flag::Complete);
        if (isPartialFault()) {
            if (isLoad()) {
                _inst->setMultiFragmentFault(_inst->memData, _multi.dataSize,
                                             _faultFragment, _inst->fault);
            }
        } else if (!isLoad()) {
            _inst->completeAcc(_mainPacket);
        }
        _port.completeDataAccess(_mainPacket);
    }
    _hasStaleTranslation = false;
    return true;
}

Cycles
MultiDataRequest::handleLocalAccess(gem5::ThreadContext *thread, PacketPtr pkt)
{
    return pkt->req->localAccessor(thread, pkt);
}

bool
MultiDataRequest::isCacheBlockHit(Addr block_addr, Addr cache_block_mask)
{
    for (const auto &req : _reqs) {
        if (req->hasPaddr() &&
            (req->getPaddr() & cache_block_mask) == block_addr) {
            return true;
        }
    }
    return false;
}

RequestPtr
MultiDataRequest::mainReq()
{
    return _mainReq;
}

PacketPtr
MultiDataRequest::mainPacket()
{
    return _mainPacket;
}

bool
SingleDataRequest::isCacheBlockHit(Addr blockAddr, Addr blockMask)
{ return ((LSQRequest::_reqs[0]->getPaddr() & blockMask) == blockAddr); }

/**
 * Caches may probe into the load-store queue to enforce memory ordering
 * guarantees. This method supports probes by providing a mechanism to compare
 * snoop messages with requests tracked by the load-store queue.
 *
 * Consistency models must enforce ordering constraints. TSO, for instance,
 * must prevent memory reorderings except stores which are reordered after
 * loads. The reordering restrictions negatively impact performance by
 * cutting down on memory level parallelism. However, the core can regain
 * performance by generating speculative loads. Speculative loads may issue
 * without affecting correctness if precautions are taken to handle invalid
 * memory orders. The load queue must squash under memory model violations.
 * Memory model violations may occur when block ownership is granted to
 * another core or the block cannot be accurately monitored by the load queue.
 */
bool
SplitDataRequest::isCacheBlockHit(Addr blockAddr, Addr blockMask)
{
    bool is_hit = false;
    for (auto &r: _reqs) {
       /**
        * The load-store queue handles partial faults which complicates this
        * method. Physical addresses must be compared between requests and
        * snoops. Some requests will not have a valid physical address, since
        * partial faults may have outstanding translations. Therefore, the
        * existence of a valid request address must be checked before
        * comparing block hits. We assume no pipeline squash is needed if a
        * valid request address does not exist.
        */
        if (r->hasPaddr() && (r->getPaddr() & blockMask) == blockAddr) {
            is_hit = true;
            break;
        }
    }
    return is_hit;
}

namespace
{

/** Lowest address of a fragment list, checked before it is dereferenced
 * in the base-class initialization of NonContiguousDataRequest. */
Addr
lowestFragAddr(const std::vector<Addr> &addrs,
               const std::vector<unsigned int> &sizes)
{
    assert(!addrs.empty() && addrs.size() == sizes.size());
    return *std::min_element(addrs.begin(), addrs.end());
}

} // anonymous namespace

NonContiguousDataRequest::NonContiguousDataRequest(
    LSQUnit *port, const DynInstPtr &inst, bool isLoad,
    const std::vector<Addr> &addrs, const std::vector<unsigned int> &sizes,
    const Request::Flags &flags_, PacketDataPtr data, uint64_t *res)
    : SplitDataRequest(port, inst, isLoad, lowestFragAddr(addrs, sizes),
                       std::accumulate(sizes.begin(), sizes.end(), 0u), flags_,
                       data, res),
      _fragAddrs(addrs),
      _fragSizes(sizes),
      _spanEnd(0)
{
    panic_if(_inst->isAtomic() ||
                 flags_.isSet(Request::LLSC | Request::NO_ACCESS |
                              Request::STORE_NO_DATA | Request::HTM_CMD |
                              Request::TLBI_CMD),
             "Unsupported non-contiguous memory access by [sn:%lli] PC %s\n",
             _inst->seqNum, _inst->pcState());
    flags.set(Flag::IsNonContiguous);

    uint32_t offset = 0;
    for (size_t i = 0; i < _fragAddrs.size(); i++) {
        assert(_fragSizes[i] > 0);
        _fragOffsets.push_back(offset);
        offset += _fragSizes[i];
        _spanEnd = std::max(_spanEnd, _fragAddrs[i] + _fragSizes[i]);
    }
}

void
NonContiguousDataRequest::initiateTranslation()
{
    assert(_reqs.size() == 0);
    assert(_byteEnable.size() == _size);

    auto cacheLineSize = _port.cacheLineSize();

    // _mainReq follows the packed layout, so its vaddr is only nominal.
    // See SplitDataRequest::initiateTranslation() for why paddr is set.
    _mainReq = std::make_shared<Request>(
        _addr, _size, _flags, _inst->requestorId(),
        _inst->pcState().instAddr(), _inst->contextId());
    _mainReq->setByteEnable(_byteEnable);
    _mainReq->setPaddr(0);

    /* Cut every fragment at cache-line boundaries, in fragment order. */
    for (size_t i = 0; i < _fragAddrs.size(); i++) {
        for (uint32_t done = 0; done < _fragSizes[i];) {
            Addr addr = _fragAddrs[i] + done;
            uint32_t size = std::min<Addr>(
                addrBlockAlign(addr + cacheLineSize, cacheLineSize) - addr,
                _fragSizes[i] - done);
            uint32_t offset = _fragOffsets[i] + done;
            auto it_start = _byteEnable.begin() + offset;
            auto num_reqs = _reqs.size();
            addReq(addr, size, std::vector<bool>(it_start, it_start + size));
            /* addReq() skips chunks without any enabled byte. */
            if (_reqs.size() > num_reqs) {
                _reqOffsets.push_back(offset);
            }
            done += size;
        }
    }

    /* From here on, as in SplitDataRequest::initiateTranslation(). */
    if (_reqs.size() > 0) {
        /* Setup the requests and send them to translation. */
        for (auto &r : _reqs) {
            r->setReqInstSeqNum(_inst->seqNum);
            r->taskId(_taskId);
        }

        _inst->translationStarted(true);
        setState(State::Translation);
        flags.set(Flag::TranslationStarted);
        _inst->savedRequest = this;
        numInTranslationFragments = 0;
        numTranslatedFragments = 0;
        _fault.resize(_reqs.size());

        for (uint32_t i = 0; i < _reqs.size(); i++) {
            sendFragmentToTranslation(i);
        }
    } else {
        _inst->setMemAccPredicate(false);
    }
}

void
NonContiguousDataRequest::buildPackets()
{
    /* As SplitDataRequest::buildPackets(), but the data of every packet is
     * at the packed offset of its request rather than at its vaddr offset.
     */
    if (_packets.size() == 0) {
        if (isLoad()) {
            _mainPacket = Packet::createRead(_mainReq);
            _mainPacket->dataStatic(_inst->memData);

            // hardware transactional memory
            // If request originates in a transaction,
            // packet should be marked as such
            if (_inst->inHtmTransactionalState()) {
                _mainPacket->setHtmTransactional(
                    _inst->getHtmTransactionUid());
            }
        }
        for (size_t i = 0; i < _reqs.size() && _fault[i] == NoFault; i++) {
            RequestPtr req = _reqs[i];
            PacketPtr pkt =
                isLoad() ? Packet::createRead(req) : Packet::createWrite(req);
            if (isLoad()) {
                pkt->dataStatic(_inst->memData + _reqOffsets[i]);
            } else {
                uint8_t *req_data = new uint8_t[req->getSize()];
                std::memcpy(req_data, _inst->memData + _reqOffsets[i],
                            req->getSize());
                pkt->dataDynamic(req_data);
            }
            pkt->senderState = this;
            _packets.push_back(pkt);

            // hardware transactional memory
            // If request originates in a transaction,
            // packet should be marked as such
            if (_inst->inHtmTransactionalState()) {
                _packets.back()->setHtmTransactional(
                    _inst->getHtmTransactionUid());
            }
        }
    }
    assert(_packets.size() > 0);
}

std::vector<NonContiguousDataRequest::Fragment>
NonContiguousDataRequest::fragments(const DynInstPtr &inst,
                                    const LSQRequest *req)
{
    if (!req || !req->isNonContiguous()) {
        return {Fragment{inst->effAddr, inst->effSize, 0}};
    }

    auto nc_req = static_cast<const NonContiguousDataRequest *>(req);
    std::vector<Fragment> frags;
    for (size_t i = 0; i < nc_req->_fragAddrs.size(); i++) {
        frags.push_back(Fragment{nc_req->_fragAddrs[i], nc_req->_fragSizes[i],
                                 nc_req->_fragOffsets[i]});
    }
    return frags;
}

bool
NonContiguousDataRequest::overlaps(const DynInstPtr &a, const DynInstPtr &b,
                                   unsigned shift)
{
    auto blocks_overlap = [shift](Addr a_addr, Addr a_size, Addr b_addr,
                                  Addr b_size) {
        return (a_addr >> shift) <= ((b_addr + b_size - 1) >> shift) &&
               (b_addr >> shift) <= ((a_addr + a_size - 1) >> shift);
    };

    const LSQRequest *a_req = a->savedRequest;
    const LSQRequest *b_req = b->savedRequest;
    if (!(a_req && a_req->isNonContiguous()) &&
        !(b_req && b_req->isNonContiguous())) {
        return blocks_overlap(a->effAddr, a->effSize, b->effAddr, b->effSize);
    }

    const auto a_frags = fragments(a, a_req);
    const auto b_frags = fragments(b, b_req);
    for (const auto &fa : a_frags) {
        for (const auto &fb : b_frags) {
            if (blocks_overlap(fa.addr, fa.size, fb.addr, fb.size)) {
                return true;
            }
        }
    }
    return false;
}

size_t
NonContiguousDataRequest::forwardedBytes(const DynInstPtr &load_inst,
                                         const LSQRequest *load_req,
                                         const DynInstPtr &store_inst,
                                         const LSQRequest *store_req,
                                         const uint8_t *store_data,
                                         std::vector<uint8_t> &data)
{
    const auto load_frags = fragments(load_inst, load_req);
    const auto store_frags = fragments(store_inst, store_req);

    Addr load_size = 0;
    for (const auto &l : load_frags) {
        load_size = std::max(load_size, l.offset + l.size);
    }
    data.assign(load_size, 0);
    std::vector<bool> provided(load_size, false);

    // Visit the store fragments in order, so that the bytes of later
    // fragments overwrite those of earlier ones.
    for (const auto &s : store_frags) {
        for (const auto &l : load_frags) {
            Addr start = std::max(s.addr, l.addr);
            Addr end = std::min(s.addr + s.size, l.addr + l.size);
            if (start >= end) {
                continue;
            }
            Addr dst = l.offset + (start - l.addr);
            if (store_data) {
                std::memcpy(data.data() + dst,
                            store_data + s.offset + (start - s.addr),
                            end - start);
            }
            std::fill(provided.begin() + dst,
                      provided.begin() + dst + (end - start), true);
        }
    }
    return std::count(provided.begin(), provided.end(), true);
}

bool
LSQ::DcachePort::throttleReadResp(PacketPtr pkt)
{
    // Check if tick is unaligned to correct +1 curCycle delta
    bool is_unaligned_tick = curTick() % cpu->clockPeriod() != 0;
    Cycles current_cycle = cpu->curCycle() - Cycles(is_unaligned_tick);

    // Reset counters/flags on new cycle
    if (current_cycle > lsq->recvRespLastActiveCycle) {
        lsq->recvRespBytes = 0;
        lsq->recvRespCachelines = 0;
        lsq->recvRespLastCachelineAddr = 0;
    }

    lsq->recvRespLastActiveCycle = current_cycle;

    Addr cacheline_addr = addrBlockAlign(pkt->getAddr(), cpu->cacheLineSize());

    bool throttle_cycle = false;

    // Check limits
    bool is_new_cacheline = cacheline_addr != lsq->recvRespLastCachelineAddr;
    bool max_cachelines = (lsq->recvRespCachelines + is_new_cacheline)
                          > lsq->recvRespMaxCachelines;
    int free_buf_size = lsq->recvRespBufferSize - lsq->recvRespBytes;
    bool max_bytes = pkt->getSize() > free_buf_size;

    // No pending response and either per cycle limit reached
    if (lsq->recvRespPendBytes == 0 && (max_cachelines || max_bytes)) {
        // If the buffer size is an exclusive limit try to saturate it and save
        // any remaining bytes for later
        if (max_bytes && !max_cachelines) {
            lsq->recvRespBytes += free_buf_size;
            assert(lsq->recvRespBytes <= lsq->recvRespBufferSize);

            lsq->recvRespPendBytes = pkt->getSize() - free_buf_size;
        }

        // Throttle this cycle
        throttle_cycle = true;
        DPRINTF(LSQ, "throttling ReadResp: max_cachelines=%d max_bytes=%d\n",
                max_cachelines, max_bytes);

    // Still processing previous response
    } else if (lsq->recvRespPendBytes > 0) {
        DPRINTF(LSQ, "recvRespPendBytes=%u\n", lsq->recvRespPendBytes);

        // Shouldn't have processed anything this cycle yet
        assert(lsq->recvRespBytes == 0 && lsq->recvRespCachelines == 0);

        // Throttle if pending bytes are greater than buffer size
        throttle_cycle = lsq->recvRespPendBytes > lsq->recvRespBufferSize;

        // Process as much pending bytes as possible this cycle
        lsq->recvRespBytes += (throttle_cycle) ? lsq->recvRespBufferSize
                                               : lsq->recvRespPendBytes;
        lsq->recvRespPendBytes -= lsq->recvRespBytes;

    // No pending response and no limit reached
    } else {
        // Process whole response
        lsq->recvRespBytes += pkt->getSize();
    }

    // Got new cacheline on this cycle. Count and save for later (assumes
    // we cannot get previous cachelines again this cycle)
    if (is_new_cacheline) {
        lsq->recvRespCachelines++;
        lsq->recvRespLastCachelineAddr = cacheline_addr;
    }

    // Throttling this cycle
    if (throttle_cycle) {
        Tick next_cycle = cpu->cyclesToTicks(current_cycle + Cycles(1));

        // Sanity checks
        assert(next_cycle > curTick());
        assert(!(lsq->retryRespEvent.scheduled()));

        // Schedule retry on next cycle
        cpu->schedule(lsq->retryRespEvent, next_cycle);
        DPRINTF(LSQ, "retryRespEvent scheduled for tick=%lu\n", next_cycle);

        dcachePortStats.numSendRetryResp++;
    }

    return throttle_cycle;
}

bool
LSQ::DcachePort::recvTimingResp(PacketPtr pkt)
{
    if (lsq->recvRespThrottling && pkt->cmd == MemCmd::ReadResp) {
        if (throttleReadResp(pkt)) {
            return false;
        }
    }

    dcachePortStats.numRecvResp++;
    dcachePortStats.numRecvRespBytes += pkt->getSize();

    return lsq->recvTimingResp(pkt);
}

void
LSQ::DcachePort::recvTimingSnoopReq(PacketPtr pkt)
{
    for (ThreadID tid = 0; tid < cpu->numThreads; tid++) {
        if (cpu->getCpuAddrMonitor(tid)->doMonitor(pkt)) {
            cpu->wakeup(tid);
        }
    }
    lsq->recvTimingSnoopReq(pkt);
}

void
LSQ::DcachePort::recvReqRetry()
{
    lsq->recvReqRetry();
}

UnsquashableDirectRequest::UnsquashableDirectRequest(
    LSQUnit *port, const DynInstPtr &inst, const Request::Flags &flags_)
    : SingleDataRequest(port, inst, true, 0x0lu, 8, flags_, nullptr, nullptr,
                        nullptr)
{
}

void
UnsquashableDirectRequest::initiateTranslation()
{
    // Special commands are implemented as loads to avoid significant
    // changes to the cpu and memory interfaces
    // The virtual and physical address uses a dummy value of 0x00
    // Address translation does not really occur thus the code below

    assert(_reqs.size() == 0);

    addReq(_addr, _size, _byteEnable);

    if (_reqs.size() > 0) {
        _reqs.back()->setReqInstSeqNum(_inst->seqNum);
        _reqs.back()->taskId(_taskId);
        _reqs.back()->setPaddr(_addr);
        _reqs.back()->setInstCount(_inst->getCpuPtr()->totalInsts());

        _inst->strictlyOrdered(_reqs.back()->isStrictlyOrdered());
        _inst->fault = NoFault;
        _inst->physEffAddr = _reqs.back()->getPaddr();
        _inst->memReqFlags = _reqs.back()->getFlags();
        _inst->savedRequest = this;

        flags.set(Flag::TranslationStarted);
        flags.set(Flag::TranslationFinished);

        _inst->translationStarted(true);
        _inst->translationCompleted(true);

        setState(State::Request);
    } else {
        panic("unexpected behaviour in initiateTranslation()");
    }
}

void
UnsquashableDirectRequest::markAsStaleTranslation()
{
    // HTM/TLBI operations do not translate,
    // so cannot have stale translations
    _hasStaleTranslation = false;
}

void
UnsquashableDirectRequest::finish(const Fault &fault, const RequestPtr &req,
                                  gem5::ThreadContext *tc, BaseMMU::Mode mode)
{
    panic("unexpected behaviour - finish()");
}

void
LSQ::checkStaleTranslations()
{
    assert(waitingForStaleTranslation);

    DPRINTF(LSQ, "Checking pending TLBI sync\n");
    // Check if all thread queues are complete
    for (const auto& unit : thread) {
        if (unit->checkStaleTranslations()) {
            return;
        }
    }
    DPRINTF(LSQ, "No threads have blocking TLBI sync\n");

    // All thread queues have committed their sync operations
    // => send a RubyRequest to the sequencer
    auto req = Request::createMemManagement(
        Request::TLBI_EXT_SYNC_COMP,
        cpu->dataRequestorId());
    req->setExtraData(staleTranslationWaitTxnId);
    PacketPtr pkt = Packet::createRead(req);

    // TODO - reserve some credit for these responses?
    if (!dcachePort.sendTimingReq(pkt)) {
        panic("Couldn't send TLBI_EXT_SYNC_COMP message");
    }

    waitingForStaleTranslation = false;
    staleTranslationWaitTxnId = 0;
}

Fault
LSQ::read(LSQRequest* request, ssize_t load_idx)
{
    assert(request->req()->contextId() == request->contextId());
    ThreadID tid = cpu->contextToThread(request->req()->contextId());

    return thread.at(tid)->read(request, load_idx);
}

Fault
LSQ::write(LSQRequest* request, uint8_t *data, ssize_t store_idx)
{
    ThreadID tid = cpu->contextToThread(request->req()->contextId());

    return thread.at(tid)->write(request, data, store_idx);
}

} // namespace o3
} // namespace gem5
