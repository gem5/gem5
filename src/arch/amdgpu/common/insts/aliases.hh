/*
 * Copyright (c) 2015-2021 Advanced Micro Devices, Inc.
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

#ifndef __ARCH_AMDGPU_COMMON_INSTS_ALIASES_HH__
#define __ARCH_AMDGPU_COMMON_INSTS_ALIASES_HH__

// Include the encoding base classes for the configured GPU ISA.
#include "arch/amdgpu/vega/insts/op_encodings.hh"
#include "config/the_gpu_isa.hh"

namespace gem5
{

namespace AMDGPU
{

// To recycle the instructions in common/insts, an ISA must define the
// following static instruction types and input-format structs in its
// op_encodings/decoder headers.
using Inst_SOP1 = TheGpuISA::Inst_SOP1;
using Inst_SOP2 = TheGpuISA::Inst_SOP2;
using Inst_SOPC = TheGpuISA::Inst_SOPC;
using Inst_SOPK = TheGpuISA::Inst_SOPK;
using Inst_SOPP = TheGpuISA::Inst_SOPP;
using Inst_VOP1 = TheGpuISA::Inst_VOP1;
using Inst_VOP2 = TheGpuISA::Inst_VOP2;
using Inst_SMEM = TheGpuISA::Inst_SMEM;
using Inst_VOPC = TheGpuISA::Inst_VOPC;
using Inst_VOP3A = TheGpuISA::Inst_VOP3A;
using Inst_VOP3B = TheGpuISA::Inst_VOP3B;
using Inst_VOP3P = TheGpuISA::Inst_VOP3P;
using Inst_DS = TheGpuISA::Inst_DS;
using Inst_MUBUF = TheGpuISA::Inst_MUBUF;
using Inst_FLAT = TheGpuISA::Inst_FLAT;

using InFmt_SOP1 = TheGpuISA::InFmt_SOP1;
using InFmt_SOP2 = TheGpuISA::InFmt_SOP2;
using InFmt_SOPC = TheGpuISA::InFmt_SOPC;
using InFmt_SOPK = TheGpuISA::InFmt_SOPK;
using InFmt_SOPP = TheGpuISA::InFmt_SOPP;
using InFmt_VOP1 = TheGpuISA::InFmt_VOP1;
using InFmt_VOP2 = TheGpuISA::InFmt_VOP2;
using InFmt_SMEM = TheGpuISA::InFmt_SMEM;
using InFmt_VOPC = TheGpuISA::InFmt_VOPC;
using InFmt_VOP3A = TheGpuISA::InFmt_VOP3A;
using InFmt_VOP3B = TheGpuISA::InFmt_VOP3B;
using InFmt_VOP3P = TheGpuISA::InFmt_VOP3P;
using InFmt_DS = TheGpuISA::InFmt_DS;
using InFmt_MUBUF = TheGpuISA::InFmt_MUBUF;
using InFmt_FLAT = TheGpuISA::InFmt_FLAT;

// To recycle the instructions in common/insts, an ISA must define these
// special registers.
[[maybe_unused]] static int REG_M0 = TheGpuISA::REG_M0;
[[maybe_unused]] static int REG_2PI_RECIP = TheGpuISA::REG_2PI_RECIP;
[[maybe_unused]] static int REG_SCC = TheGpuISA::REG_SCC;
[[maybe_unused]] static int REG_VCC_LO = TheGpuISA::REG_VCC_LO;

// Number of vector lanes (wavefront size) for the configured ISA.
[[maybe_unused]] static constexpr int NumVecElemPerVecReg =
    TheGpuISA::NumVecElemPerVecReg;

} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_COMMON_INSTS_ALIASES_HH__
