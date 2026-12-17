/*
 * Copyright (c) 2022-2023 The University of Edinburgh
 * Copyright (c) 2025 Arm Limited
 * Copyright (c) 2026 Google LLC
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

#ifndef __CPU_O3_FTQ_HH__
#define __CPU_O3_FTQ_HH__

#include <list>
#include <string>

#include "arch/generic/pcstate.hh"
#include "base/statistics.hh"
#include "base/types.hh"
#include "cpu/inst_seq.hh"
#include "cpu/o3/limits.hh"
#include "cpu/pred/bpred_unit.hh"
#include "sim/probe/probe.hh"

namespace gem5
{

struct BaseO3CPUParams;

namespace o3
{

class CPU;

struct DerivO3CPUParams;

// Fetch target sequence type. Basically the same as the instruction sequence
// number but since the fetch target is generated before instructions.
typedef InstSeqNum FTSeqNum;

/** The fetch target class.
 * A fetch target is used to cary branch prediction information from the
 * decoupled branch predictor to the fetch stage. It is similar to a basic
 * block in that it contains a continous block of instructios and typically
 * ends with a branch. The fetch target may not contain a branch if the
 * block exceeds the maximum size of the fetch target. In this case the
 * next fetch target will start with the susequent address of the current
 * fetch targets end.
 * A fetch target may also span multiple 'surprise' branches which
 * are branches that are never taken and thus not in the BTB and therfore
 * invisible to the branch predictor which will treat these branches as
 * ordinary instructions.
 */
class FetchTarget
{
  public:
    FetchTarget(const ThreadID _tid, const PCStateBase &_start_pc,
                FTSeqNum _seqNum);

  private:
    /** Start address of the fetch target */
    std::unique_ptr<PCStateBase> startPC;

    /** End address of the fetch target */
    std::unique_ptr<PCStateBase> endPC;

    /** Predicted target address of the fetch target.
     *  Only valid when the ft ends with branch. */
    std::unique_ptr<PCStateBase> predPC;

    /* Fetch targets sequence number */
    const FTSeqNum ftSeqNum;

    /** The thread this FT belongs to. */
    const ThreadID tid;

    /** Whether the exit instruction is a branch */
    bool is_branch;

    /** If the exit branch is predicted taken */
    bool taken;

  public:
    /** Anchor point to attach a branch predictor history.
     * Will carry information while FT is waiting in th FTQ. */
    branch_prediction::BPredUnit::PredictorHistory *bpuHistory;

    /* Start address of the basic block */
    Addr
    startAddress()
    {
        return startPC->instAddr();
    }

    /* End address of the basic block */
    Addr
    endAddress()
    {
        return (endPC) ? endPC->instAddr() : MaxAddr;
    }

    /* Fetch Target size (number of bytes) */
    unsigned
    size()
    {
        return endAddress() - startAddress();
    }

    bool
    inRange(Addr addr)
    {
        return addr >= startAddress() && addr <= endAddress();
    }

    bool
    isExitInst(Addr addr)
    {
        return addr == endAddress();
    }

    bool
    isExitBranch(Addr addr)
    {
        return (addr == endAddress()) && is_branch;
    }

    bool
    hasExceeded(Addr addr)
    {
        return addr > endAddress();
    }

    /** Returns the fetch target number. */
    FTSeqNum
    ftNum()
    {
        return ftSeqNum;
    }

    /** Returns the thread ID. */
    ThreadID
    getTid()
    {
        return tid;
    }

    /** Set the predicted target of the exit branch. */
    void
    setPredTarg(const PCStateBase &pred_pc)
    {
        set(predPC, pred_pc);
    }

    /** Read the predicted target of the exit branch. */
    const PCStateBase &
    readPredTarg()
    {
        assert(predPC != nullptr);
        return *predPC;
    }

    /** Read the start address PC */
    const PCStateBase &
    readStartPC()
    {
        assert(startPC != nullptr);
        return *startPC;
    }

    /** Read the exit/end address PC */
    const PCStateBase &
    readEndPC()
    {
        assert(endPC != nullptr);
        return *endPC;
    }

    /** Check if the exit branch was predicted taken. */
    bool
    predTaken()
    {
        return taken;
    }

    /** Complete a fetch target with the exit instruction */
    void finalize(const PCStateBase &exit_pc, bool _is_branch, bool pred_taken,
                  const PCStateBase &pred_pc);

    /** Print the fetch target for debugging. */
    std::string toString();
};

typedef std::shared_ptr<FetchTarget> FetchTargetPtr;

/**
 * FTQ class.
 */
class FTQ
{
  public:
    /** FTQ constructor.
     *  @param _cpu   The cpu object pointer.
     *  @param params The cpu params incl. several FTQ-specific parameters.
     */
    FTQ(CPU *_cpu, const BaseO3CPUParams &params);

    std::string name() const;

  private:
    /** Possible FTQ statuses. */
    enum Status
    {
        Invalid,
        Valid,
        Full,
        Locked
    };

    /** Per-thread FTQ status. */
    std::array<Status, MaxThreads> ftqStatus;

    /** Pointer to the CPU. */
    CPU *cpu;

    /** Number of fetch targets in the FTQ. (per thread) */
    const unsigned numEntries;

    /** Probe points to attach the FDP prefetcher. */
    ProbePointArg<FetchTargetPtr> *ppFTQInsert;
    ProbePointArg<FetchTargetPtr> *ppFTQRemove;

    /** FTQ List of Fetch targets */
    std::array<std::list<FetchTargetPtr>, MaxThreads> ftq;

  public:
    /** Registers probes. */
    void regProbePoints();

    /** Reset the FTQ state */
    void resetState(ThreadID tid);

    /** Returns the number of free entries in a specific FTQ paritition. */
    unsigned numFreeEntries(ThreadID tid);

    /** Returns the size of the ftq for a specific partition*/
    unsigned size(ThreadID tid);

    /** Returns whether or not a specific thread's queue is full. */
    bool isFull(ThreadID tid);

    /** Returns whether or not a specific thread's queue is empty. */
    bool isEmpty(ThreadID tid) const;

    /** Returns a read-only view of the thread's fetch target queue. */
    const std::list<FetchTargetPtr> &
    entries(ThreadID tid) const
    {
        return ftq[tid];
    }

    /** Invalidates all fetch targets in the FTQ.
     * Requires squash to recover. */
    void invalidate(ThreadID tid);

    /** Returns if the FTQ is in a ready state and its safe to consmume
     * fetch targets. */
    bool isReady(ThreadID tid);

    /** Locks the fetch target queue for a given thread. Locking is different
     * from invalidating in that the head/front fetch targets are still
     * valid and accessible. However, all other FTs are invalid and the
     * FTQ must be squashed to recover. */
    void lock(ThreadID tid);

    /** Check if the FTQ is locked. */
    bool isLocked(ThreadID tid);

    /** Iterates forward over all fetch targets in the FTQ from head/front to
     * tail/back and applies a given function. */
    void forAllForward(ThreadID tid, std::function<void(FetchTargetPtr &)> f);

    /** Iterates backward over all fetch targets in the FTQ from tail/back to
     * head/front and applies a given function. */
    void forAllBackward(ThreadID tid, std::function<void(FetchTargetPtr &)> f);

    /** Pushes a fetch target into the back/tail of the FTQ.
     *  @param fetchTarget Pointer to the fetch target to be inserted.
     */
    void insert(ThreadID tid, FetchTargetPtr fetchTarget);

    /** Squashes all fetch targets in the FTQ for a specific thread. */
    void squash(ThreadID tid);

    /** Sanity check to verify that the fetch targets in the ftq do not
     * have a valid `bpu_history`. It should be set to `nullptr` on squash.
     */
    void squashSanityCheck(ThreadID tid);

    /** Is the head entry ready for the fetch stage to be consumed. */
    bool isHeadReady(ThreadID tid);

    /** Returns a pointer to the head fetch target of a specific thread within
     *  the FTQ.
     *  @return Pointer to the FetchTarget that is at the head of the FTQ.
     */
    FetchTargetPtr readHead(ThreadID tid);

    /** Pops the head fetch target once its fully processed.
     * In case there is still a branch history attached to the
     * head fetch target the FTQ goes into invalid state.
     * @return Whether or not the update was successful.
     */
    bool popHead(ThreadID tid);

    /** Print the all fetch targets in the FTQ for debugging. */
    void printFTQ(ThreadID tid);

  private:
    struct FTQStats : public statistics::Group
    {
        FTQStats(CPU *cpu, unsigned numFTQEntries);

        statistics::Scalar inserts;
        statistics::Scalar removals;
        statistics::Scalar squashes;
        statistics::Scalar locks;

        statistics::Distribution occupancy;
    } stats;
};

} // namespace o3
} // namespace gem5

#endif //__CPU_O3_FTQ_HH__
