/*
 * Copyright (c) 2023 Advanced Micro Devices, Inc.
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

#include "arch/amdgpu/vega/insts/vop3p.hh"

#include "arch/amdgpu/vega/insts/instructions.hh"
#include "arch/arm/insts/fplib.hh"

namespace gem5
{

namespace AMDGPU
{

namespace VegaISA
{

// --- Inst_VOP3P__V_MFMA_LOAD_SCALE class methods ---

Inst_VOP3P__V_MFMA_LOAD_SCALE::Inst_VOP3P__V_MFMA_LOAD_SCALE(InFmt_VOP3P *iFmt)
    : Inst_VOP3P(iFmt, "v_mfma_load_scale")
{
    setFlag(ALU);
} // Inst_VOP3P__V_MFMA_LOAD_SCALE

Inst_VOP3P__V_MFMA_LOAD_SCALE::~Inst_VOP3P__V_MFMA_LOAD_SCALE()
{} // ~Inst_VOP3P__V_MFMA_LOAD_SCALE

void
Inst_VOP3P__V_MFMA_LOAD_SCALE::execute(GPUDynInstPtr gpuDynInst)
{
    // This is implemented differently in gem5 to avoid needing to change a
    // large amount of code to handle a 4-dword instruction. Instead, we
    // implement a fake VOP3P instruction which is assumed to come before an
    // MFMA instruction.
    //
    // See https://www.amd.com/content/dam/amd/en/documents/instinct-tech-docs/
    //              instruction-set-architectures/
    //              amd-instinct-cdna4-instruction-set-architecture.pdf
    // section 7.2.1 for details.
    Wavefront *wf = gpuDynInst->wavefront();
    ConstVecOperandU32 src0(gpuDynInst, extData.SRC0);
    ConstVecOperandU32 src1(gpuDynInst, extData.SRC1);

    src0.readSrc();
    src1.readSrc();

    if (isVectorReg(extData.SRC0)) {
        int opsel = ((extData.OPSEL_HI & 1) << 1) | (instData.OPSEL & 1);

        for (int lane = 0; lane < NumVecElemPerVecReg; ++lane) {
            wf->setMfmaAScale(lane,
                              bits(src0[lane], opsel * 8 + 7, opsel * 8));
        }
    } else {
        for (int lane = 0; lane < NumVecElemPerVecReg; ++lane) {
            wf->setMfmaAScale(lane, bits(src0[lane], 30, 23));
        }
    }

    if (isVectorReg(extData.SRC1)) {
        int opsel = ((extData.OPSEL_HI & 2) << 1) | (instData.OPSEL & 2);

        for (int lane = 0; lane < NumVecElemPerVecReg; ++lane) {
            wf->setMfmaBScale(lane,
                              bits(src1[lane], opsel * 8 + 7, opsel * 8));
        }
    } else {
        for (int lane = 0; lane < NumVecElemPerVecReg; ++lane) {
            wf->setMfmaBScale(lane, bits(src1[lane], 30, 23));
        }
    }
}

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5
