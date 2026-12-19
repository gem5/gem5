/*
 * Copyright (c) 2011-2012, 2014 ARM Limited
 * Copyright (c) 2010,2022-2023 The University of Edinburgh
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
 * Copyright (c) 2004-2005 The Regents of The University of Michigan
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

#ifndef __CPU_PRED_BPRED_UNIT_HH__
#define __CPU_PRED_BPRED_UNIT_HH__

#include <deque>

#include "base/statistics.hh"
#include "base/types.hh"
#include "cpu/inst_seq.hh"
#include "cpu/pred/branch_type.hh"
#include "cpu/pred/btb.hh"
#include "cpu/pred/conditional.hh"
#include "cpu/pred/indirect.hh"
#include "cpu/pred/ras.hh"
#include "cpu/static_inst.hh"
#include "enums/TargetProvider.hh"
#include "params/BranchPredictor.hh"
#include "sim/probe/pmu.hh"
#include "sim/sim_object.hh"

namespace gem5
{

namespace branch_prediction
{

/**
 * Basically a wrapper class to hold both the branch predictor
 * and the BTB.
 */
class BPredUnit : public SimObject
{
    /** Branch Predictor Unit (BPU) interface functions */
  public:
    typedef BranchPredictorParams Params;
    typedef enums::TargetProvider TargetProvider;

    /**
     * @param params The params object, that has the size of the BP and BTB.
     */
    BPredUnit(const Params &p);

    void regProbePoints() override;

    /** Perform sanity checks after a drain. */
    void drainSanityCheck() const;

    /**
     * Predicts whether or not the instruction is a taken branch, and the
     * target of the branch if it is taken.
     * @param inst The branch instruction.
     * @param seqNum The sequence number of the instruction.
     * @param PC The predicted PC is passed back through this parameter.
     * @param tid The thread id.
     * @return Returns if the branch is taken or not.
     */
    Prediction predict(const StaticInstPtr &inst, const InstSeqNum &seqNum,
                       PCStateBase &pc, ThreadID tid);

    /**
     * Tells the branch predictor to commit any updates until the given
     * sequence number.
     * @param done_sn The sequence number to commit any older updates up until.
     * @param tid The thread id.
     */
    void update(const InstSeqNum &done_sn, ThreadID tid);

    /**
     * Squashes all outstanding updates until a given sequence number.
     * @param squashed_sn The sequence number to squash any younger updates up
     * until.
     * @param tid The thread id.
     */
    void squash(const InstSeqNum &squashed_sn, ThreadID tid);

    /**
     * Squashes all outstanding updates until a given sequence number, and
     * corrects that sn's update with the proper address and taken/not taken.
     * @param squashed_sn The sequence number to squash any younger updates up
     * until.
     * @param corr_target The correct branch target.
     * @param actually_taken The correct branch direction.
     * @param tid The thread id.
     * @param from_commit Indicate whether the squash is comming from commit
     *              or from decode. Its optional and used for statistics.
     */
    void squash(const InstSeqNum &squashed_sn, const PCStateBase &corr_target,
                bool actually_taken, ThreadID tid, bool from_commit=true);

    /** *******************************************************
     * Interface functions to the conditional branch predictor
     *
     */
    /**
     * Looks up a given PC in the BTB to see if a matching entry exists.
     * @param tid The thread id.
     * @param pc The PC to look up.
     * @return Whether the BTB contains the given PC.
     */
    bool BTBValid(ThreadID tid, Addr pc)
    {
        return btb->valid(tid, pc);
    }

    /**
     * Looks up a given PC in the BTB to get the predicted target. The PC may
     * be changed or deleted in the future, so it needs to be used immediately,
     * and/or copied for use later.
     * @param tid The thread id.
     * @param pc The PC to look up.
     * @return The target of the branch and the lookup latency.
     */
    const BTBLookupResult
    BTBLookup(ThreadID tid, PCStateBase &pc)
    {
        return btb->lookup(tid, pc.instAddr());
    }

    /**
     * Looks up a given PC in the BTB to get current static instruction
     * information. This is necessary in a decoupled frontend as
     * the information does not usually exist at that this point.
     * Only for instructions (branches) that hit in the BTB this information
     * is available as the BTB stores them together with the target.
     * @param tid The thread id.
     * @param pc The PC to look up.
     * @return The static instruction info of the given PC if existant.
     */
    const StaticInstPtr
    BTBGetInst(ThreadID tid, Addr pc)
    {
        return btb->getInst(tid, pc);
    }

    /**
     * Updates the BTB with the target of a branch.
     * @param tid The thread id.
     * @param pc The branch's PC that will be updated.
     * @param target The branch's target that will be added to the BTB.
     */
    void
    BTBUpdate(ThreadID tid, Addr pc, const PCStateBase &target)
    {
        ++stats.BTBUpdates;
        return btb->update(tid, pc, target);
    }

    void dump();

    /** Branch Predictor Unit (BPU) history object `PredictorHistory`
     * This class holds all information needed to manage the speculative
     * state of a in-flight branch prediction.
     * In case of the default (coupled/synchronous) front-end, the branch
     * predictor is queried whenever the a branch is decoded by the fetch
     * unit. In case of the decoupled front-end, the branch predictor is
     * queried whenever a branch is detected using the BTB.
     *
     * Lifetime of a PredictorHistory (coupled front-end):
     *
     *   + ------------------------------------------- +
     *   | FETCH:                                      |
     *   |  - The fetch unit pre-decodes a branch.     |
     *   |  - The BPU is queried to make a prediction  |
     *   |    using the `predict` function             |
     *   |  - A PredictorHistory object is created.    |
     *   + ------------------------------------------- +
     *                          |
     *                          |
     *   + ------------------------------------------- +
     *   | DECODE:                                     |
     *   |  - The branch is decoded and the target for |
     *   |    direct branches is available.            |
     *   + ------------------------------------------- +
     *                          |
     *                 ( target correct ? ) ----------------+
     *                          |                           |
     *         +-------------------------------------+      |
     *         | Squash all predictions made AFTER   |      |
     *         | this branch using `squashHistories`.|      |
     *         | Will revert all speculative history |      |
     *         | updates and delete the history      |      |
     *         | history updates of those branches.  |      |
     *         | It also corrects the target of the  |      |
     *         | mispredicted branch using the       |      |
     *         | `squash` function.                  |      |
     *         +-------------------------------------+      |
     *                          |                           |
     *                          | <-------------------------+
     *                          |
     *  + --------------------------------------------+
     *  | COMMIT:                                     |
     *  |  - The branch is resolved and the correct   |
     *  |    branch direction and target is known.    |
     *  + --------------------------------------------+
     *                          |
     *              ( prediction correct ? ) ----------------+
     *                          |                           |
     *         +-------------------------------------+      |
     *         | Squash all predictions made AFTER   |      |
     *         | this branch using `squashHistories`.|      |
     *         | Will revert all speculative history |      |
     *         | updates and delete the history      |      |
     *         | history updates of those branches.  |      |
     *         | It also corrects the target and     |      |
     *         | the direction of the mispredicted   |      |
     *         | branch using the `squash` function. |      |
     *         +-------------------------------------+      |
     *                          |                           |
     *                          | <-------------------------+
     *                          |
     *         +-------------------------------------+
     *         | Update the internal state (counter) |
     *         | of the BPU using the `update`       |
     *         | function.                           |
     *         +-------------------------------------+
     *
     */

    struct PredictorHistory
    {
        /**
         * Makes a predictor history struct that contains any
         * information needed to update the predictor, BTB, and RAS.
         */
        PredictorHistory(ThreadID _tid, InstSeqNum sn, Addr _pc,
                         const StaticInstPtr &inst)
            : seqNum(sn),
              tid(_tid),
              pc(_pc),
              inst(inst),
              type(getBranchType(inst)),
              call(inst->isCall()),
              uncond(!inst->isCondCtrl()),
              predTaken(false),
              actuallyTaken(false),
              condPred(false),
              overridden(false),
              btbHit(false),
              targetProvider(TargetProvider::NoTarget),
              resteered(false),
              mispredict(false),
              target(nullptr),
              bpHistory(nullptr),
              indirectHistory(nullptr),
              rasHistory(nullptr)
        {}

        ~PredictorHistory()
        {
            assert(bpHistory == nullptr);
            assert(indirectHistory == nullptr);
            assert(rasHistory == nullptr);
        }

        PredictorHistory (const PredictorHistory&) = delete;
        PredictorHistory& operator= (const PredictorHistory&) = delete;

        bool
        operator==(const PredictorHistory &entry) const
        {
            return this->seqNum == entry.seqNum;
        }

        /** The sequence number for the predictor history entry. */
        InstSeqNum seqNum;

        /** The thread id. */
        const ThreadID tid;

        /** The PC associated with the sequence number. */
        const Addr pc;

        /** The branch instrction */
        const StaticInstPtr inst;

        /** The type of the branch */
        const BranchType type;

        /** Whether or not the instruction was a call. */
        const bool call;

        /** Was unconditional control */
        const bool uncond;

        /** Whether or not it was predicted taken. */
        bool predTaken;

        /** To record the actual outcome of the branch */
        bool actuallyTaken;

        /** The prediction of the conditional predictor */
        bool condPred;

        /** Whether the overriding predictor was the provider */
        bool overridden;

        /** Was BTB hit at prediction time */
        bool btbHit;

        /** Which component provided the target */
        TargetProvider targetProvider;

        /** Resteered */
        bool resteered;

        /** The branch was corrected hence was mispredicted. */
        bool mispredict;

        /** The predicted target */
        std::unique_ptr<PCStateBase> target;

        /**
         * Pointer to the history objects passed back from the branch
         * predictor subcomponents.
         * It is used to update or restore state.
         * Respectively for conditional, indirect and RAS.
         */
        void *bpHistory = nullptr;

        void *overridingBpHistory = nullptr;

        void *indirectHistory = nullptr;

        void *rasHistory = nullptr;
    };

    /**
     * Pushes a `PredictorHistory` object into the branch predictor history
     * queue. This is used by the decoupled front-end to move predictions
     * histories from the fetch target back to the branch predictor.
     * @param tid The thread id.
     * @param bpu_history The history to be inserted.
     */
    void insertPredictorHistory(ThreadID tid, PredictorHistory *&bpu_history);

    /**
     * Internal prediction function.
     */
    Prediction predict(const StaticInstPtr &inst, const InstSeqNum &seqNum,
                       PCStateBase &pc, ThreadID tid,
                       PredictorHistory *&bpu_history);

    /**
     * Squashes a particular branch instance. Reverts
     * all speculative updated state and deletes the history object
     * @param tid The thread id.
     * @param bpu_history The history to be squashed.
     */
    void squashHistory(ThreadID tid, PredictorHistory* &bpu_history);


    /**
     * Commit a particular branch
     * @param tid The thread id.
     * @param bpu_history The history of the branch to be commited.
     */
    void commitBranch(ThreadID tid, PredictorHistory *&bpu_history);

    /**
     * Special function for the decoupled front-end. In it there can be
     * branches which are not detected by the BPU in the first place as it
     * requires a BTB hit. This function will generate a placeholder for
     * such a branch once it is pre-decoded in the fetch stage. It will
     * only create the branch history object but not update any internal state
     * of the BPU.
     * If the branch turns to be wrong then decode or commit will
     * be able to use the normal squash functionality to correct the branch.
     * Note that not all branch predictors implement this functionality.
     * @param tid The thread id.
     * @param pc The branch's PC.
     * @param uncond Whether or not this branch is an unconditional branch.
     * @param bp_history Pointer that will be set to an branch history object.
     */
    void branchPlaceholder(ThreadID tid, Addr pc, bool uncond,
                           PredictorHistory *&bpu_history);

    /**
     * Handle a BTB-miss unconditional call, return, or indirect branch once
     * predecoded in the decoupled front end: update the RAS, query the
     * indirect predictor, and advance speculative histories if taken.
     */
    void handleBTBMissUncond(ThreadID tid, const PCStateBase &pc,
                             PredictorHistory *hist);

    /** Returns true when an indirect branch predictor is configured. */
    bool
    hasIndirectPred() const
    {
        return iPred != nullptr;
    }

    /**
     *  Update the BTB with the correct target of a branch.
     * @param tid The thread id.
     * @param bpu_history The history of the branch to be updated.
     */
    void updateBTB(ThreadID tid, PredictorHistory *&bpu_history);

    /**
     * Stat collection for overriding
     */
    void updateStatsOverriding(bool prediction, bool actuallyTaken,
                               bool overridden);

  protected:
    /** Pop/push the RAS for a taken or predecoded call/return instruction. */
    void handleRAS(ThreadID tid, const PCStateBase &pc,
                   PredictorHistory *hist);

    /** Number of the threads for which the branch history is maintained. */
    const unsigned numThreads;

    /** Requires the BTB to hit for returns and indirect branches. For an
     * advanced front-end there is no other way than a BTB hit to know
     * that the branch exists in the first place. Furthermore, the BPU needs
     * to know the branch type to make the correct RAS operations.
     * This info is only available from the BTB.
     * Low-end CPUs predecoding might be used to identify branches. */
    const bool requiresBTBHit;

    /** Update the BTB at squash time instead of commit. This can be useful
     * to update the BTB earlier to avoid BTB misses on subsequent branches.
     * However, it can also lead to BTB pollution if the branch is on the
     * false path and will be squashed later. */
    const bool updateBTBAtSquash;

    /** Number of bits to shift instructions by for predictor addresses. */
    const unsigned instShiftAmt;

    /**
     * The per-thread predictor history. This is used to update the predictor
     * as instructions are committed, or restore it to the proper state after
     * a squash.
     */
    std::vector<std::deque<PredictorHistory *>> predHist;

    /** The BTB. */
    BranchTargetBuffer * btb;

    /** The return address stack. */
    ReturnAddrStack * ras;

    /** The conditional branch predictor. */
    ConditionalPredictor * cPred;

    /** The overriding conditional branch predictor. */
    ConditionalPredictor *overridingCPred;

    /** The indirect target predictor. */
    IndirectPredictor * iPred;

    /** Statistics */
    struct BPredUnitStats : public statistics::Group
    {
        BPredUnitStats(BPredUnit *bp);

        std::unordered_set<Addr> uniqueBranches;

        void preDumpStats() override;
        void resetStats() override;

        /** Stats per branch type */
        statistics::Vector2d lookups;
        statistics::Vector2d squashes;
        statistics::Vector2d corrected;
        statistics::Vector2d earlyResteers;
        statistics::Vector2d committed;
        statistics::Vector2d mispredicted;
        statistics::Vector2d mispredictDueToPredictor;
        statistics::Vector2d mispredictDueToBTBMiss;

        /** Target prediction per branch type */
        statistics::Vector2d targetProvider;
        statistics::Vector2d targetWrong;

        /** Additional scalar stats for conditional branches */
        statistics::Scalar condPredicted;
        statistics::Scalar condPredictedTaken;
        statistics::Scalar condIncorrect;
        statistics::Scalar predTakenBTBMiss;

        /** Additional scalar stats for the overriding predictor */
        statistics::Scalar condWrongBasePred;
        statistics::Scalar condWrongOverridden;
        statistics::Scalar condCorrectBasePred;
        statistics::Scalar condCorrectOverridden;

        /** BTB stats. */
        statistics::Scalar BTBUniqueBranches;
        statistics::Scalar BTBLookups;
        statistics::Scalar BTBUpdates;
        statistics::Scalar BTBHits;
        statistics::Formula BTBHitRatio;
        statistics::Scalar BTBMispredicted;

        /** Indirect stats */
        statistics::Scalar indirectLookups;
        statistics::Scalar indirectHits;
        statistics::Scalar indirectMisses;
        statistics::Scalar indirectMispredicted;

    } stats;

  protected:

    /**
     * @{
     * @name PMU Probe points.
     */

    /**
     * Helper method to instantiate probe points belonging to this
     * object.
     *
     * @param name Name of the probe point.
     * @return A unique_ptr to the new probe point.
     */
    probing::PMUUPtr pmuProbePoint(const char *name);


    /**
     * Branches seen by the branch predictor
     *
     * @note This counter includes speculative branches.
     */
    probing::PMUUPtr ppBranches;

    /** Miss-predicted branches */
    probing::PMUUPtr ppMisses;

    /** @} */
};

} // namespace branch_prediction
} // namespace gem5

#endif // __CPU_PRED_BPRED_UNIT_HH__
