/*
 * Copyright (c) 2024 Advanced Micro Devices, Inc.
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

#include "arch/amdgpu/common/dtype/mxfp_types.hh"
#include "arch/amdgpu/vega/insts/inst_util.hh"
#include "arch/amdgpu/vega/insts/instructions.hh"

namespace gem5
{

namespace AMDGPU
{

namespace VegaISA
{
// --- Inst_VOP3__V_MOV_FED_B32 class methods ---

Inst_VOP3__V_MOV_FED_B32::Inst_VOP3__V_MOV_FED_B32(InFmt_VOP3A *iFmt)
    : Inst_VOP3A(iFmt, "v_mov_fed_b32", false)
{
    setFlag(ALU);
} // Inst_VOP3__V_MOV_FED_B32

Inst_VOP3__V_MOV_FED_B32::~Inst_VOP3__V_MOV_FED_B32()
{} // ~Inst_VOP3__V_MOV_FED_B32

// --- description from .arch file ---
// D.u = S0.u;
// Introduce EDC double error upon write to dest vgpr without causing an
// ---  exception.
// Input and output modifiers not supported; this is an untyped operation.
void
Inst_VOP3__V_MOV_FED_B32::execute(GPUDynInstPtr gpuDynInst)
{
    panicUnimplemented();
} // execute
// --- Inst_VOP3__V_INTERP_P1_F32 class methods ---

Inst_VOP3__V_INTERP_P1_F32::Inst_VOP3__V_INTERP_P1_F32(InFmt_VOP3A *iFmt)
    : Inst_VOP3A(iFmt, "v_interp_p1_f32", false)
{
    setFlag(ALU);
    setFlag(F32);
} // Inst_VOP3__V_INTERP_P1_F32

Inst_VOP3__V_INTERP_P1_F32::~Inst_VOP3__V_INTERP_P1_F32()
{} // ~Inst_VOP3__V_INTERP_P1_F32

// --- description from .arch file ---
// D.f = P10 * S.f + P0; parameter interpolation (SQ translates to
// V_MAD_F32 for SP).
// CAUTION: when in HALF_LDS mode, D must not be the same GPR as S; if
// D == S then data corruption will occur.
// NOTE: In textual representations the I/J VGPR is the first source and
// the attribute is the second source; however in the VOP3 encoding the
// attribute is stored in the src0 field and the VGPR is stored in the
// src1 field.
void
Inst_VOP3__V_INTERP_P1_F32::execute(GPUDynInstPtr gpuDynInst)
{
    panicUnimplemented();
} // execute
// --- Inst_VOP3__V_INTERP_P2_F32 class methods ---

Inst_VOP3__V_INTERP_P2_F32::Inst_VOP3__V_INTERP_P2_F32(InFmt_VOP3A *iFmt)
    : Inst_VOP3A(iFmt, "v_interp_p2_f32", false)
{
    setFlag(ALU);
    setFlag(F32);
} // Inst_VOP3__V_INTERP_P2_F32

Inst_VOP3__V_INTERP_P2_F32::~Inst_VOP3__V_INTERP_P2_F32()
{} // ~Inst_VOP3__V_INTERP_P2_F32

// --- description from .arch file ---
// D.f = P20 * S.f + D.f; parameter interpolation (SQ translates to
// V_MAD_F32 for SP).
// NOTE: In textual representations the I/J VGPR is the first source and
// the attribute is the second source; however in the VOP3 encoding the
// attribute is stored in the src0 field and the VGPR is stored in the
// src1 field.
void
Inst_VOP3__V_INTERP_P2_F32::execute(GPUDynInstPtr gpuDynInst)
{
    panicUnimplemented();
} // execute
// --- Inst_VOP3__V_INTERP_MOV_F32 class methods ---

Inst_VOP3__V_INTERP_MOV_F32::Inst_VOP3__V_INTERP_MOV_F32(InFmt_VOP3A *iFmt)
    : Inst_VOP3A(iFmt, "v_interp_mov_f32", false)
{
    setFlag(ALU);
    setFlag(F32);
} // Inst_VOP3__V_INTERP_MOV_F32

Inst_VOP3__V_INTERP_MOV_F32::~Inst_VOP3__V_INTERP_MOV_F32()
{} // ~Inst_VOP3__V_INTERP_MOV_F32

// --- description from .arch file ---
// D.f = {P10,P20,P0}[S.u]; parameter load.
void
Inst_VOP3__V_INTERP_MOV_F32::execute(GPUDynInstPtr gpuDynInst)
{
    panicUnimplemented();
} // execute
// --- Inst_VOP3__V_INTERP_P1LL_F16 class methods ---

Inst_VOP3__V_INTERP_P1LL_F16::Inst_VOP3__V_INTERP_P1LL_F16(InFmt_VOP3A *iFmt)
    : Inst_VOP3A(iFmt, "v_interp_p1ll_f16", false)
{
    setFlag(ALU);
    setFlag(F16);
} // Inst_VOP3__V_INTERP_P1LL_F16

Inst_VOP3__V_INTERP_P1LL_F16::~Inst_VOP3__V_INTERP_P1LL_F16()
{} // ~Inst_VOP3__V_INTERP_P1LL_F16

// --- description from .arch file ---
// D.f32 = P10.f16 * S0.f32 + P0.f16.
// 'LL' stands for 'two LDS arguments'.
// attr_word selects the high or low half 16 bits of each LDS dword
// accessed.
// This opcode is available for 32-bank LDS only.
// NOTE: In textual representations the I/J VGPR is the first source and
// the attribute is the second source; however in the VOP3 encoding the
// attribute is stored in the src0 field and the VGPR is stored in the
// src1 field.
void
Inst_VOP3__V_INTERP_P1LL_F16::execute(GPUDynInstPtr gpuDynInst)
{
    panicUnimplemented();
} // execute
// --- Inst_VOP3__V_INTERP_P1LV_F16 class methods ---

Inst_VOP3__V_INTERP_P1LV_F16::Inst_VOP3__V_INTERP_P1LV_F16(InFmt_VOP3A *iFmt)
    : Inst_VOP3A(iFmt, "v_interp_p1lv_f16", false)
{
    setFlag(ALU);
    setFlag(F16);
} // Inst_VOP3__V_INTERP_P1LV_F16

Inst_VOP3__V_INTERP_P1LV_F16::~Inst_VOP3__V_INTERP_P1LV_F16()
{} // ~Inst_VOP3__V_INTERP_P1LV_F16

// --- description from .arch file ---
// D.f32 = P10.f16 * S0.f32 + (S2.u32 >> (attr_word * 16)).f16.
// 'LV' stands for 'One LDS and one VGPR argument'.
// S2 holds two parameters, attr_word selects the high or low word of the
// VGPR for this calculation, as well as the high or low half of the LDS
// data.
// Meant for use with 16-bank LDS.
// NOTE: In textual representations the I/J VGPR is the first source and
// the attribute is the second source; however in the VOP3 encoding the
// attribute is stored in the src0 field and the VGPR is stored in the
// src1 field.
void
Inst_VOP3__V_INTERP_P1LV_F16::execute(GPUDynInstPtr gpuDynInst)
{
    panicUnimplemented();
} // execute
// --- Inst_VOP3__V_INTERP_P2_F16 class methods ---

Inst_VOP3__V_INTERP_P2_F16::Inst_VOP3__V_INTERP_P2_F16(InFmt_VOP3A *iFmt)
    : Inst_VOP3A(iFmt, "v_interp_p2_f16", false)
{
    setFlag(ALU);
    setFlag(F16);
} // Inst_VOP3__V_INTERP_P2_F16

Inst_VOP3__V_INTERP_P2_F16::~Inst_VOP3__V_INTERP_P2_F16()
{} // ~Inst_VOP3__V_INTERP_P2_F16

// --- description from .arch file ---
// D.f16 = P20.f16 * S0.f32 + S2.f32.
// Final computation. attr_word selects LDS high or low 16bits. Used for
// both 16- and 32-bank LDS.
// Result is always written to the 16 LSBs of the destination VGPR.
// NOTE: In textual representations the I/J VGPR is the first source and
// the attribute is the second source; however in the VOP3 encoding the
// attribute is stored in the src0 field and the VGPR is stored in the
// src1 field.
void
Inst_VOP3__V_INTERP_P2_F16::execute(GPUDynInstPtr gpuDynInst)
{
    panicUnimplemented();
} // execute

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5
