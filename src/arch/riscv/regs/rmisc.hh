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

#ifndef __ARCH_RISCV_REGS_RMISC_HH__
#define __ARCH_RISCV_REGS_RMISC_HH__

#include <string>
#include <vector>

#include "cpu/reg_class.hh"
#include "debug/RenameableMiscRegs.hh"

namespace gem5
{

namespace RiscvISA
{

namespace rmisc_reg
{

enum : RegIndex
{
    _VlIdx = 0,
    _VtypeIdx = 1,
    // Internal scratch registers used for race-free micro-op fan-in
    // (fault-only-first vle*ff/vlseg*ff element counts and vxsat flags).
    _Vff0Idx = 2,
    _Vff1Idx,
    _Vff2Idx,
    _Vff3Idx,
    _Vff4Idx,
    _Vff5Idx,
    _Vff6Idx,
    _Vff7Idx,

    NumRegs
};

} // namespace rmisc_reg

inline constexpr RegClass renameableMiscRegClass(RenameableMiscRegClass,
                                                 RenameableMiscRegClassName,
                                                 rmisc_reg::NumRegs,
                                                 debug::RenameableMiscRegs);

namespace rmisc_reg
{

inline constexpr RegId Vl = renameableMiscRegClass[_VlIdx],
                       Vtype = renameableMiscRegClass[_VtypeIdx];

inline constexpr RegId
VffTmp(unsigned i)
{
    return renameableMiscRegClass[_Vff0Idx + i];
}

constexpr RegVal VtypeInit = (1ULL << 63); // vtype.vill = 1 at reset

const std::vector<std::string> RegNames = {"vl",   "vtype", "vff0", "vff1",
                                           "vff2", "vff3",  "vff4", "vff5",
                                           "vff6", "vff7"};

} // namespace rmisc_reg

} // namespace RiscvISA
} // namespace gem5

#endif // __ARCH_RISCV_REGS_RMISC_HH__
