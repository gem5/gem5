/*
 * Copyright 2026 Google LLC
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

#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "arch/generic/pcstate.hh"
#include "base/stats/info.hh"
#include "base/stats/types.hh"
#include "base/types.hh"
#include "cpu/pred/branch_type.hh"
#include "cpu/pred/ras.hh"
#include "enums/BranchType.hh"
#include "params/ReturnAddrStack.hh"
#include "sim/root.hh"

namespace gem5
{

// base/statistics.cc references Root::_root in statistics::resolve(), which
// this unit test does not call; provide a weak definition so ras.test links
// without pulling sim/root.cc and its transitive dependencies.
[[gnu::weak]] Root *Root::_root = nullptr;

namespace enums
{

// GTest binaries omit pybind-backed enum .cc files; satisfy DPRINTF(RAS).
[[gnu::weak]] const char *BranchTypeStrings[Num_BranchType] = {
    "NoBranch",   "Return",       "CallDirect",   "CallIndirect",
    "DirectCond", "DirectUncond", "IndirectCond", "IndirectUncond",
};

} // namespace enums

namespace branch_prediction
{

namespace
{

using PCState = GenericISA::SimplePCState<4>;

constexpr unsigned kNumEntries = 8;
constexpr unsigned kNumThreads = 2;
constexpr unsigned kLargeNumEntries = 32;

constexpr Addr kRetA = 0x1004;
constexpr Addr kRetB = 0x2004;
constexpr Addr kRetC = 0x3004;
constexpr Addr kRetD = 0x5004;
constexpr Addr kSpeculativeA = 0x9004;
constexpr Addr kSpeculativeB = 0x9014;

std::unique_ptr<ReturnAddrStack>
makeRAS(unsigned num_entries = kNumEntries)
{
    ReturnAddrStackParams params;
    params.name = "ras";
    params.eventq_index = 0;
    params.numEntries = num_entries;
    params.numThreads = kNumThreads;
    return std::make_unique<ReturnAddrStack>(params);
}

std::optional<statistics::Counter>
statValue(const ReturnAddrStack &ras, const std::string &name)
{
    const statistics::Info *info = ras.resolveStat(name);
    if (info == nullptr) {
        return std::nullopt;
    }
    const auto *scalar = dynamic_cast<const statistics::ScalarInfo *>(info);
    if (scalar == nullptr) {
        return std::nullopt;
    }
    return scalar->value();
}

std::optional<Addr>
popAddr(ReturnAddrStack &ras, ThreadID tid, void *&hist)
{
    const PCStateBase *top_pc = ras.pop(tid, hist);
    if (top_pc == nullptr) {
        return std::nullopt;
    }
    return top_pc->instAddr();
}

void
releaseAll(ReturnAddrStack &ras, ThreadID tid,
           std::initializer_list<void **> hists)
{
    for (void **hist : hists) {
        if (*hist != nullptr) {
            ras.commit(tid, /*misp=*/false, BranchType::CallDirect, *hist);
        }
    }
}

void
releaseAll(ReturnAddrStack &ras, ThreadID tid, std::vector<void *> &hists)
{
    for (void *&hist : hists) {
        if (hist != nullptr) {
            ras.commit(tid, /*misp=*/false, BranchType::CallDirect, hist);
        }
    }
}

Addr
entryRetAddr(unsigned call_index)
{
    return 0x10004 + 0x10 * static_cast<Addr>(call_index);
}

TEST(ReturnAddrStackTest, PushPopIsLifoAndSquashRestoresPop)
{
    std::unique_ptr<ReturnAddrStack> ras = makeRAS();
    void *h1 = nullptr;
    void *h2 = nullptr;
    void *h3 = nullptr;
    void *h4 = nullptr;
    void *h5 = nullptr;

    ras->push(0, PCState(kRetA), h1);
    ras->push(0, PCState(kRetB), h2);

    EXPECT_EQ(popAddr(*ras, 0, h3), kRetB);
    ras->squash(0, h3);
    EXPECT_EQ(h3, nullptr);

    EXPECT_EQ(popAddr(*ras, 0, h3), kRetB);
    EXPECT_EQ(popAddr(*ras, 0, h4), kRetA);
    EXPECT_EQ(popAddr(*ras, 0, h5), std::nullopt);

    releaseAll(*ras, 0, {&h1, &h2, &h3, &h4, &h5});
}

TEST(ReturnAddrStackTest, CoroutineSwapPopBeforePushAndSquashRestore)
{
    std::unique_ptr<ReturnAddrStack> ras = makeRAS();
    void *h1 = nullptr;
    void *h2 = nullptr;
    void *hs = nullptr;
    ras->push(0, PCState(kRetA), h1);
    ras->push(0, PCState(kRetB), h2);

    // Coroutine swap: pop caller return address first, then push link address
    // on the same RASHistory.
    EXPECT_EQ(popAddr(*ras, 0, hs), kRetB);
    ras->push(0, PCState(kRetD), hs);

    ras->squash(0, hs);
    EXPECT_EQ(hs, nullptr);

    void *hp1 = nullptr;
    void *hp2 = nullptr;
    void *hp3 = nullptr;
    EXPECT_EQ(popAddr(*ras, 0, hp1), kRetB);
    EXPECT_EQ(popAddr(*ras, 0, hp2), kRetA);
    EXPECT_EQ(popAddr(*ras, 0, hp3), std::nullopt);

    releaseAll(*ras, 0, {&h1, &h2, &hp1, &hp2, &hp3});
}

TEST(ReturnAddrStackTest,
     SquashAfterFullStackWrapAroundRestoresTosButNotOverwrittenOldestEntries)
{
    std::unique_ptr<ReturnAddrStack> ras = makeRAS(kLargeNumEntries);
    std::vector<void *> call_hists(kLargeNumEntries, nullptr);
    for (unsigned i = 0; i < kLargeNumEntries; ++i) {
        ras->push(0, PCState(entryRetAddr(i)), call_hists[i]);
    }

    // Two speculative wrong-path calls wrap around the full 32-entry circular
    // stack and overwrite the two oldest slots.
    void *spec1 = nullptr;
    void *spec2 = nullptr;
    ras->push(0, PCState(kSpeculativeA), spec1);
    ras->push(0, PCState(kSpeculativeB), spec2);

    // Like hardware RAS repair that checkpoints only the TOS pointer and the
    // popped entry, squashing a push restores TOS but does not recover the
    // oldest entry that the push overwrote.
    ras->squash(0, spec2);
    ras->squash(0, spec1);
    EXPECT_EQ(spec2, nullptr);
    EXPECT_EQ(spec1, nullptr);

    // The 30 newest architectural entries are intact.
    std::vector<void *> pop_hists(kLargeNumEntries, nullptr);
    for (unsigned i = 0; i < kLargeNumEntries - 2; ++i) {
        const Addr expected = entryRetAddr(kLargeNumEntries - 1 - i);
        EXPECT_EQ(popAddr(*ras, 0, pop_hists[i]), expected);
    }
    // The two oldest slots still hold the wrong-path return addresses.
    EXPECT_EQ(popAddr(*ras, 0, pop_hists[kLargeNumEntries - 2]),
              kSpeculativeB);
    EXPECT_EQ(popAddr(*ras, 0, pop_hists[kLargeNumEntries - 1]),
              kSpeculativeA);

    releaseAll(*ras, 0, call_hists);
    releaseAll(*ras, 0, pop_hists);
}

TEST(ReturnAddrStackTest, CommitUpdatesAccuracyStatsAndReleasesHistory)
{
    std::unique_ptr<ReturnAddrStack> ras = makeRAS();
    void *hc1 = nullptr;
    void *hc2 = nullptr;
    void *hr1 = nullptr;
    void *hr2 = nullptr;

    ras->push(0, PCState(kRetA), hc1);
    ras->push(0, PCState(kRetC), hc2);
    EXPECT_EQ(popAddr(*ras, 0, hr1), kRetC);
    EXPECT_EQ(popAddr(*ras, 0, hr2), kRetA);

    ras->commit(0, /*misp=*/false, BranchType::CallDirect, hc1);
    ras->commit(0, /*misp=*/false, BranchType::CallDirect, hc2);
    ras->commit(0, /*misp=*/false, BranchType::Return, hr1);
    ras->commit(0, /*misp=*/true, BranchType::Return, hr2);

    EXPECT_EQ(hc1, nullptr);
    EXPECT_EQ(hr1, nullptr);
    EXPECT_EQ(hr2, nullptr);
    EXPECT_EQ(statValue(*ras, "used"), 2);
    EXPECT_EQ(statValue(*ras, "correct"), 1);
    EXPECT_EQ(statValue(*ras, "incorrect"), 1);
}

TEST(ReturnAddrStackTest, ThreadsMaintainIndependentStacks)
{
    std::unique_ptr<ReturnAddrStack> ras = makeRAS();
    void *h0 = nullptr;
    void *h1 = nullptr;
    void *hp0 = nullptr;
    void *hp1 = nullptr;

    ras->push(0, PCState(kRetA), h0);
    ras->push(1, PCState(kRetB), h1);
    ras->squash(1, h1);

    EXPECT_EQ(popAddr(*ras, 1, hp1), std::nullopt);
    EXPECT_EQ(popAddr(*ras, 0, hp0), kRetA);

    releaseAll(*ras, 0, {&h0, &hp0});
    releaseAll(*ras, 1, {&hp1});
}

} // anonymous namespace

} // namespace branch_prediction

} // namespace gem5
