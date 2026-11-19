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

#ifndef __ARCH_AMDGPU_VEGA_INSTS_VOP3_HH__
#define __ARCH_AMDGPU_VEGA_INSTS_VOP3_HH__

#include <cstddef>
#include <type_traits>

#include "arch/amdgpu/common/dtype/mxfp_types.hh"
#include "arch/amdgpu/vega/gpu_decoder.hh"
#include "arch/amdgpu/vega/insts/gpu_static_inst.hh"
#include "arch/amdgpu/vega/insts/op_encodings.hh"
#include "debug/VEGA.hh"

namespace gem5
{

namespace AMDGPU
{

namespace VegaISA
{

class Inst_VOP3__V_CNDMASK_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CNDMASK_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CNDMASK_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // carryin
                return 8;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CNDMASK_B32

class Inst_VOP3__V_ADD_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ADD_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ADD_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD_F32

class Inst_VOP3__V_SUB_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUB_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUB_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUB_F32

class Inst_VOP3__V_SUBREV_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUBREV_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUBREV_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUBREV_F32

class Inst_VOP3__V_MUL_LEGACY_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_LEGACY_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_LEGACY_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_LEGACY_F32

class Inst_VOP3__V_MUL_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_F32

class Inst_VOP3__V_MUL_I32_I24 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_I32_I24(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_I32_I24();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_I32_I24

class Inst_VOP3__V_MUL_HI_I32_I24 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_HI_I32_I24(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_HI_I32_I24();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_HI_I32_I24

class Inst_VOP3__V_MUL_U32_U24 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_U32_U24(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_U32_U24();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_U32_U24

class Inst_VOP3__V_MUL_HI_U32_U24 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_HI_U32_U24(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_HI_U32_U24();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_HI_U32_U24

class Inst_VOP3__V_MIN_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN_F32

class Inst_VOP3__V_MAX_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX_F32

class Inst_VOP3__V_MIN_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN_I32

class Inst_VOP3__V_MAX_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX_I32

class Inst_VOP3__V_MIN_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN_U32

class Inst_VOP3__V_MAX_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX_U32

class Inst_VOP3__V_LSHRREV_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LSHRREV_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_LSHRREV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LSHRREV_B32

class Inst_VOP3__V_ASHRREV_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ASHRREV_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ASHRREV_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ASHRREV_I32

class Inst_VOP3__V_LSHLREV_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LSHLREV_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_LSHLREV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LSHLREV_B32

class Inst_VOP3__V_AND_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_AND_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_AND_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_AND_B32

class Inst_VOP3__V_OR_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_OR_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_OR_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_OR_B32

class Inst_VOP3__V_OR3_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_OR3_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_OR3_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_OR_B32

class Inst_VOP3__V_XOR_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_XOR_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_XOR_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_XOR_B32

class Inst_VOP3__V_DOT2C_F32_BF16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_DOT2C_F32_BF16(InFmt_VOP3A *);
    ~Inst_VOP3__V_DOT2C_F32_BF16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_DOT2C_F32_BF16

class Inst_VOP3__V_MAC_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAC_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAC_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAC_F32

class Inst_VOP3__V_ADD_CO_U32 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_ADD_CO_U32(InFmt_VOP3B *);
    ~Inst_VOP3__V_ADD_CO_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            case 3: // carryout
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD_CO_U32

class Inst_VOP3__V_SUB_CO_U32 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_SUB_CO_U32(InFmt_VOP3B *);
    ~Inst_VOP3__V_SUB_CO_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            case 3: // carryout
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUB_CO_U32

class Inst_VOP3__V_SUBREV_CO_U32 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_SUBREV_CO_U32(InFmt_VOP3B *);
    ~Inst_VOP3__V_SUBREV_CO_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            case 3: // carryout
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUBREV_CO_U32

class Inst_VOP3__V_ADDC_CO_U32 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_ADDC_CO_U32(InFmt_VOP3B *);
    ~Inst_VOP3__V_ADDC_CO_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // carryin
                return 8;
            case 3: // vdst
                return 4;
            case 4: // carryout
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADDC_CO_U32

class Inst_VOP3__V_SUBB_CO_U32 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_SUBB_CO_U32(InFmt_VOP3B *);
    ~Inst_VOP3__V_SUBB_CO_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // carryin
                return 8;
            case 3: // vdst
                return 4;
            case 4: // carryout
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUBB_CO_U32

class Inst_VOP3__V_SUBBREV_CO_U32 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_SUBBREV_CO_U32(InFmt_VOP3B *);
    ~Inst_VOP3__V_SUBBREV_CO_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // carryin
                return 8;
            case 3: // vdst
                return 4;
            case 4: // carryout
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUBBREV_CO_U32

class Inst_VOP3__V_ADD_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ADD_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_ADD_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD_F16

class Inst_VOP3__V_SUB_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUB_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUB_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUB_F16

class Inst_VOP3__V_SUBREV_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUBREV_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUBREV_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUBREV_F16

class Inst_VOP3__V_MUL_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_F16

class Inst_VOP3__V_MAC_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAC_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAC_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAC_F16

class Inst_VOP3__V_ADD_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ADD_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_ADD_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD_U16

class Inst_VOP3__V_SUB_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUB_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUB_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUB_U16

class Inst_VOP3__V_SUBREV_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUBREV_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUBREV_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUBREV_U16

class Inst_VOP3__V_MUL_LO_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_LO_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_LO_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_LO_U16

class Inst_VOP3__V_LSHLREV_B16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LSHLREV_B16(InFmt_VOP3A *);
    ~Inst_VOP3__V_LSHLREV_B16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LSHLREV_B16

class Inst_VOP3__V_LSHRREV_B16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LSHRREV_B16(InFmt_VOP3A *);
    ~Inst_VOP3__V_LSHRREV_B16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LSHRREV_B16

class Inst_VOP3__V_ASHRREV_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ASHRREV_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_ASHRREV_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ASHRREV_I16

class Inst_VOP3__V_MAX_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX_F16

class Inst_VOP3__V_MIN_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN_F16

class Inst_VOP3__V_MAX_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX_U16

class Inst_VOP3__V_MAX_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX_I16

class Inst_VOP3__V_MIN_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN_U16

class Inst_VOP3__V_MIN_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN_I16

class Inst_VOP3__V_LDEXP_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LDEXP_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_LDEXP_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LDEXP_F16

class Inst_VOP3__V_ADD_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ADD_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ADD_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD_U32

class Inst_VOP3__V_SUB_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUB_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUB_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUB_U32

class Inst_VOP3__V_SUBREV_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUBREV_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUBREV_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUBREV_U32

class Inst_VOP3__V_FMAC_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FMAC_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_FMAC_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FMAC_F32

class Inst_VOP3__V_NOP : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_NOP(InFmt_VOP3A *);
    ~Inst_VOP3__V_NOP();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 0;
    }
    int
    numSrcRegOperands() override
    {
        return 0;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_NOP

class Inst_VOP3__V_MOV_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MOV_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MOV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MOV_B32

class Inst_VOP3__V_CVT_I32_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_I32_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_I32_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_I32_F64

class Inst_VOP3__V_CVT_F64_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F64_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F64_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F64_I32

class Inst_VOP3__V_CVT_F32_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F32_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F32_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F32_I32

class Inst_VOP3__V_CVT_F32_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F32_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F32_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F32_U32

class Inst_VOP3__V_CVT_U32_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_U32_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_U32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_U32_F32

class Inst_VOP3__V_CVT_I32_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_I32_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_I32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_I32_F32

class Inst_VOP3__V_MOV_FED_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MOV_FED_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MOV_FED_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MOV_FED_B32

class Inst_VOP3__V_CVT_F16_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F16_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F16_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F16_F32

class Inst_VOP3__V_CVT_F32_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F32_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F32_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F32_F16

class Inst_VOP3__V_CVT_RPI_I32_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_RPI_I32_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_RPI_I32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_RPI_I32_F32

class Inst_VOP3__V_CVT_FLR_I32_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_FLR_I32_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_FLR_I32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_FLR_I32_F32

class Inst_VOP3__V_CVT_OFF_F32_I4 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_OFF_F32_I4(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_OFF_F32_I4();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_OFF_F32_I4

class Inst_VOP3__V_CVT_F32_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F32_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F32_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F32_F64

class Inst_VOP3__V_CVT_F64_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F64_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F64_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F64_F32

class Inst_VOP3__V_CVT_F32_UBYTE0 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F32_UBYTE0(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F32_UBYTE0();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F32_UBYTE0

class Inst_VOP3__V_CVT_F32_UBYTE1 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F32_UBYTE1(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F32_UBYTE1();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F32_UBYTE1

class Inst_VOP3__V_CVT_F32_UBYTE2 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F32_UBYTE2(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F32_UBYTE2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F32_UBYTE2

class Inst_VOP3__V_CVT_F32_UBYTE3 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F32_UBYTE3(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F32_UBYTE3();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F32_UBYTE3

class Inst_VOP3__V_CVT_U32_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_U32_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_U32_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_U32_F64

class Inst_VOP3__V_CVT_F64_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F64_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F64_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F64_U32

class Inst_VOP3__V_TRUNC_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_TRUNC_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_TRUNC_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_TRUNC_F64

class Inst_VOP3__V_CEIL_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CEIL_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CEIL_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CEIL_F64

class Inst_VOP3__V_RNDNE_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RNDNE_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_RNDNE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RNDNE_F64

class Inst_VOP3__V_FLOOR_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FLOOR_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_FLOOR_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FLOOR_F64

class Inst_VOP3__V_FRACT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FRACT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_FRACT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FRACT_F32

class Inst_VOP3__V_TRUNC_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_TRUNC_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_TRUNC_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_TRUNC_F32

class Inst_VOP3__V_CEIL_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CEIL_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CEIL_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CEIL_F32

class Inst_VOP3__V_RNDNE_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RNDNE_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_RNDNE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RNDNE_F32

class Inst_VOP3__V_FLOOR_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FLOOR_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_FLOOR_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FLOOR_F32

class Inst_VOP3__V_EXP_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_EXP_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_EXP_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_EXP_F32

class Inst_VOP3__V_LOG_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LOG_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_LOG_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LOG_F32

class Inst_VOP3__V_RCP_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RCP_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_RCP_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RCP_F32

class Inst_VOP3__V_RCP_IFLAG_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RCP_IFLAG_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_RCP_IFLAG_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RCP_IFLAG_F32

class Inst_VOP3__V_RSQ_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RSQ_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_RSQ_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RSQ_F32

class Inst_VOP3__V_RCP_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RCP_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_RCP_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RCP_F64

class Inst_VOP3__V_RSQ_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RSQ_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_RSQ_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RSQ_F64

class Inst_VOP3__V_SQRT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SQRT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_SQRT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SQRT_F32

class Inst_VOP3__V_SQRT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SQRT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_SQRT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SQRT_F64

class Inst_VOP3__V_SIN_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SIN_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_SIN_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SIN_F32

class Inst_VOP3__V_COS_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_COS_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_COS_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_COS_F32

class Inst_VOP3__V_NOT_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_NOT_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_NOT_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_NOT_B32

class Inst_VOP3__V_BFREV_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_BFREV_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_BFREV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_BFREV_B32

class Inst_VOP3__V_FFBH_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FFBH_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_FFBH_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FFBH_U32

class Inst_VOP3__V_FFBL_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FFBL_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_FFBL_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FFBL_B32

class Inst_VOP3__V_FFBH_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FFBH_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_FFBH_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FFBH_I32

class Inst_VOP3__V_FREXP_EXP_I32_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FREXP_EXP_I32_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_FREXP_EXP_I32_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FREXP_EXP_I32_F64

class Inst_VOP3__V_FREXP_MANT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FREXP_MANT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_FREXP_MANT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FREXP_MANT_F64

class Inst_VOP3__V_FRACT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FRACT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_FRACT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 8;
            case 1: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FRACT_F64

class Inst_VOP3__V_FREXP_EXP_I32_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FREXP_EXP_I32_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_FREXP_EXP_I32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FREXP_EXP_I32_F32

class Inst_VOP3__V_FREXP_MANT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FREXP_MANT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_FREXP_MANT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FREXP_MANT_F32

class Inst_VOP3__V_CLREXCP : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CLREXCP(InFmt_VOP3A *);
    ~Inst_VOP3__V_CLREXCP();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 0;
    }
    int
    numSrcRegOperands() override
    {
        return 0;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CLREXCP

class Inst_VOP3__V_CVT_F16_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F16_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F16_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F16_U16

class Inst_VOP3__V_CVT_F16_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F16_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F16_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F16_I16

class Inst_VOP3__V_CVT_U16_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_U16_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_U16_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_U16_F16

class Inst_VOP3__V_CVT_I16_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_I16_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_I16_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_I16_F16

class Inst_VOP3__V_RCP_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RCP_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_RCP_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RCP_F16

class Inst_VOP3__V_SQRT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SQRT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_SQRT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SQRT_F16

class Inst_VOP3__V_RSQ_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RSQ_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_RSQ_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RSQ_F16

class Inst_VOP3__V_LOG_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LOG_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_LOG_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LOG_F16

class Inst_VOP3__V_EXP_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_EXP_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_EXP_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_EXP_F16

class Inst_VOP3__V_FREXP_MANT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FREXP_MANT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_FREXP_MANT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FREXP_MANT_F16

class Inst_VOP3__V_FREXP_EXP_I16_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FREXP_EXP_I16_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_FREXP_EXP_I16_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FREXP_EXP_I16_F16

class Inst_VOP3__V_FLOOR_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FLOOR_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_FLOOR_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FLOOR_F16

class Inst_VOP3__V_CEIL_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CEIL_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CEIL_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CEIL_F16

class Inst_VOP3__V_TRUNC_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_TRUNC_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_TRUNC_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_TRUNC_F16

class Inst_VOP3__V_RNDNE_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_RNDNE_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_RNDNE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_RNDNE_F16

class Inst_VOP3__V_FRACT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FRACT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_FRACT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FRACT_F16

class Inst_VOP3__V_SIN_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SIN_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_SIN_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SIN_F16

class Inst_VOP3__V_COS_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_COS_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_COS_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 2;
            case 1: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_COS_F16

class Inst_VOP3__V_EXP_LEGACY_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_EXP_LEGACY_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_EXP_LEGACY_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_EXP_LEGACY_F32

class Inst_VOP3__V_LOG_LEGACY_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LOG_LEGACY_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_LOG_LEGACY_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LOG_LEGACY_F32

class Inst_VOP3__V_PRNG_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_PRNG_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_PRNG_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_PRNG_B32

class Inst_VOP3__V_CVT_F32_BF16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_F32_BF16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_F32_BF16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_F32_BF16

class Inst_VOP3__V_MAD_LEGACY_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAD_LEGACY_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAD_LEGACY_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAD_LEGACY_F32

class Inst_VOP3__V_MAD_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAD_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAD_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAD_F32

class Inst_VOP3__V_MAD_I32_I24 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAD_I32_I24(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAD_I32_I24();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAD_I32_I24

class Inst_VOP3__V_MAD_U32_U24 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAD_U32_U24(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAD_U32_U24();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAD_U32_U24

class Inst_VOP3__V_CUBEID_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CUBEID_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CUBEID_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CUBEID_F32

class Inst_VOP3__V_CUBESC_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CUBESC_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CUBESC_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CUBESC_F32

class Inst_VOP3__V_CUBETC_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CUBETC_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CUBETC_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CUBETC_F32

class Inst_VOP3__V_CUBEMA_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CUBEMA_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CUBEMA_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CUBEMA_F32

class Inst_VOP3__V_BFE_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_BFE_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_BFE_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_BFE_U32

class Inst_VOP3__V_BFE_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_BFE_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_BFE_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_BFE_I32

class Inst_VOP3__V_BFI_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_BFI_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_BFI_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_BFI_B32

class Inst_VOP3__V_FMA_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FMA_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_FMA_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FMA_F32

class Inst_VOP3__V_FMA_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FMA_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_FMA_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 8;
            case 2: // src_2
                return 8;
            case 3: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FMA_F64

class Inst_VOP3__V_LERP_U8 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LERP_U8(InFmt_VOP3A *);
    ~Inst_VOP3__V_LERP_U8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LERP_U8

class Inst_VOP3__V_ALIGNBIT_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ALIGNBIT_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ALIGNBIT_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ALIGNBIT_B32

class Inst_VOP3__V_ALIGNBYTE_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ALIGNBYTE_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ALIGNBYTE_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ALIGNBYTE_B32

class Inst_VOP3__V_MIN3_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN3_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN3_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN3_F32

class Inst_VOP3__V_MIN3_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN3_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN3_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN3_I32

class Inst_VOP3__V_MIN3_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN3_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN3_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN3_U32

class Inst_VOP3__V_MAX3_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX3_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX3_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX3_F32

class Inst_VOP3__V_MAX3_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX3_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX3_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX3_I32

class Inst_VOP3__V_MAX3_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX3_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX3_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX3_U32

class Inst_VOP3__V_MED3_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MED3_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MED3_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MED3_F32

class Inst_VOP3__V_MED3_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MED3_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MED3_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MED3_I32

class Inst_VOP3__V_MED3_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MED3_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MED3_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MED3_U32

class Inst_VOP3__V_SAD_U8 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SAD_U8(InFmt_VOP3A *);
    ~Inst_VOP3__V_SAD_U8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SAD_U8

class Inst_VOP3__V_SAD_HI_U8 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SAD_HI_U8(InFmt_VOP3A *);
    ~Inst_VOP3__V_SAD_HI_U8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SAD_HI_U8

class Inst_VOP3__V_SAD_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SAD_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_SAD_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SAD_U16

class Inst_VOP3__V_SAD_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SAD_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_SAD_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SAD_U32

class Inst_VOP3__V_CVT_PK_U8_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PK_U8_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PK_U8_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PK_U8_F32

class Inst_VOP3__V_DIV_FIXUP_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_DIV_FIXUP_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_DIV_FIXUP_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_DIV_FIXUP_F32

class Inst_VOP3__V_DIV_FIXUP_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_DIV_FIXUP_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_DIV_FIXUP_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 8;
            case 2: // src_2
                return 8;
            case 3: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_DIV_FIXUP_F64

class Inst_VOP3__V_DIV_SCALE_F32 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_DIV_SCALE_F32(InFmt_VOP3B *);
    ~Inst_VOP3__V_DIV_SCALE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            case 4: // vcc
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_DIV_SCALE_F32

class Inst_VOP3__V_DIV_SCALE_F64 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_DIV_SCALE_F64(InFmt_VOP3B *);
    ~Inst_VOP3__V_DIV_SCALE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 8;
            case 2: // src_2
                return 8;
            case 3: // vdst
                return 8;
            case 4: // vcc
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_DIV_SCALE_F64

class Inst_VOP3__V_DIV_FMAS_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_DIV_FMAS_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_DIV_FMAS_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3:
                return 8;
            case 4: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_DIV_FMAS_F32

class Inst_VOP3__V_DIV_FMAS_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_DIV_FMAS_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_DIV_FMAS_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 8;
            case 2: // src_2
                return 8;
            case 3: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_DIV_FMAS_F64

class Inst_VOP3__V_MSAD_U8 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MSAD_U8(InFmt_VOP3A *);
    ~Inst_VOP3__V_MSAD_U8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MSAD_U8

class Inst_VOP3__V_QSAD_PK_U16_U8 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_QSAD_PK_U16_U8(InFmt_VOP3A *);
    ~Inst_VOP3__V_QSAD_PK_U16_U8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 8;
            case 3: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_QSAD_PK_U16_U8

class Inst_VOP3__V_MQSAD_PK_U16_U8 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MQSAD_PK_U16_U8(InFmt_VOP3A *);
    ~Inst_VOP3__V_MQSAD_PK_U16_U8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 8;
            case 3: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MQSAD_PK_U16_U8

class Inst_VOP3__V_MQSAD_U32_U8 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MQSAD_U32_U8(InFmt_VOP3A *);
    ~Inst_VOP3__V_MQSAD_U32_U8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 16;
            case 3: // vdst
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MQSAD_U32_U8

class Inst_VOP3__V_MAD_U64_U32 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_MAD_U64_U32(InFmt_VOP3B *);
    ~Inst_VOP3__V_MAD_U64_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            case 4: // carryout
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAD_U64_U32

class Inst_VOP3__V_MAD_I64_I32 : public Inst_VOP3B
{
  public:
    Inst_VOP3__V_MAD_I64_I32(InFmt_VOP3B *);
    ~Inst_VOP3__V_MAD_I64_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 2;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            case 4: // carryout
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAD_I64_I32

class Inst_VOP3__V_XAD_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_XAD_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_XAD_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_XAD_U32

class Inst_VOP3__V_LSHL_ADD_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LSHL_ADD_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_LSHL_ADD_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LSHL_ADD_U32

class Inst_VOP3__V_ADD_LSHL_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ADD_LSHL_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ADD_LSHL_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD_LSHL_U32

class Inst_VOP3__V_ADD3_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ADD3_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ADD3_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD3_U32

class Inst_VOP3__V_LSHL_OR_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LSHL_OR_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_LSHL_OR_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LSHL_OR_B32

class Inst_VOP3__V_AND_OR_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_AND_OR_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_AND_OR_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_AND_OR_B32

class Inst_VOP3__V_MAD_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAD_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAD_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // src_2
                return 2;
            case 3: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAD_F16

class Inst_VOP3__V_MAD_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAD_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAD_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // src_2
                return 2;
            case 3: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAD_U16

class Inst_VOP3__V_MAD_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAD_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAD_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // src_2
                return 2;
            case 3: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAD_I16

class Inst_VOP3__V_PERM_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_PERM_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_PERM_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    // From the VEGA ISA SPEC:
    // byte permute(byte in[8], byte sel) {
    //     if (sel>=13) then return 0xff;
    //     elsif (sel==12) then return 0x00;
    //     elsif (sel==11) then return in[7][7] * 0xff;
    //     elsif (sel==10) then return in[5][7] * 0xff;
    //     elsif (sel==9) then return in[3][7] * 0xff;
    //     elsif (sel==8) then return in[1][7] * 0xff;
    //     else return in[sel];
    //     }
    // NOTE: I interpret the in[x][7] notation to mean "the high order
    // bit of byte x".
    uint8_t
    permute(uint64_t in_dword2x, uint32_t sel)
    {
        assert(sel < 256);
        uint8_t *in = reinterpret_cast<uint8_t *>(&in_dword2x);
        DPRINTF(VEGA, "in_dword2x = 0x%08x\n", in_dword2x);
        DPRINTF(VEGA, "Selecting %x using index %d\n", in[sel], sel);
        if (sel >= 13) {
            return 0xFF;
        } else if (sel == 12) {
            return 0;
        } else if (sel == 11) {
            return (in[7] & 0x80) ? 0xFF : 0;
        } else if (sel == 10) {
            return (in[5] & 0x80) ? 0xFF : 0;
        } else if (sel == 9) {
            return (in[3] & 0x80) ? 0xFF : 0;
        } else if (sel == 8) {
            return (in[1] & 0x80) ? 0xFF : 0;
        } else {
            return in[sel];
        }
    }

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_PERM_B32

class Inst_VOP3__V_FMA_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_FMA_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_FMA_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // src_2
                return 2;
            case 3: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_FMA_F16

class Inst_VOP3__V_DIV_FIXUP_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_DIV_FIXUP_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_DIV_FIXUP_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 2;
            case 1: // src_1
                return 2;
            case 2: // src_2
                return 2;
            case 3: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_DIV_FIXUP_F16

class Inst_VOP3__V_LSHL_ADD_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LSHL_ADD_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_LSHL_ADD_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 8;
            case 3: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LSHL_ADD_U64

class Inst_VOP3__V_CVT_PKACCUM_U8_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PKACCUM_U8_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PKACCUM_U8_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PKACCUM_U8_F32

class Inst_VOP3__V_BITOP3_B16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_BITOP3_B16(InFmt_VOP3A *);
    ~Inst_VOP3__V_BITOP3_B16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_BITOP3_B16

class Inst_VOP3__V_BITOP3_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_BITOP3_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_BITOP3_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_BITOP3_B32

class Inst_VOP3__V_ASHR_PK_I8_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ASHR_PK_I8_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ASHR_PK_I8_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ASHR_PK_I8_I32

class Inst_VOP3__V_ASHR_PK_U8_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ASHR_PK_U8_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ASHR_PK_U8_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // src_2
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ASHR_PK_U8_I32

class Inst_VOP3__V_CVT_PK_F16_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PK_F16_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PK_F16_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PK_F16_F32

class Inst_VOP3__V_CVT_PK_BF16_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PK_BF16_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PK_BF16_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PK_BF16_F32

class Inst_VOP3__V_INTERP_P1_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_INTERP_P1_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_INTERP_P1_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_ij
                return 4;
            case 1: // attr
                return 32;
            case 2: // vgpr_dst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_INTERP_P1_F32

class Inst_VOP3__V_INTERP_P2_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_INTERP_P2_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_INTERP_P2_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_ij
                return 4;
            case 1: // attr
                return 32;
            case 2: // vgpr_dst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_INTERP_P2_F32

class Inst_VOP3__V_INTERP_MOV_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_INTERP_MOV_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_INTERP_MOV_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // param
                return 4;
            case 1: // attr
                return 32;
            case 2: // vgpr_dst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_INTERP_MOV_F32

class Inst_VOP3__V_INTERP_P1LL_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_INTERP_P1LL_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_INTERP_P1LL_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_ij
                return 4;
            case 1: // attr
                return 2;
            case 2: // vgpr_dst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_INTERP_P1LL_F16

class Inst_VOP3__V_INTERP_P1LV_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_INTERP_P1LV_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_INTERP_P1LV_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_ij
                return 4;
            case 1: // attr
                return 2;
            case 2: // vgpr_add
                return 2;
            case 3: // vgpr_dst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_INTERP_P1LV_F16

class Inst_VOP3__V_INTERP_P2_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_INTERP_P2_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_INTERP_P2_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_ij
                return 4;
            case 1: // attr
                return 2;
            case 2: // vgpr_add
                return 4;
            case 3: // vgpr_dst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_INTERP_P2_F16

class Inst_VOP3__V_ADD_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ADD_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_ADD_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 8;
            case 2: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD_F64

class Inst_VOP3__V_MUL_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 8;
            case 2: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_F64

class Inst_VOP3__V_MIN_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MIN_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_MIN_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 8;
            case 2: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MIN_F64

class Inst_VOP3__V_MAX_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MAX_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_MAX_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 8;
            case 2: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MAX_F64

class Inst_VOP3__V_LDEXP_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LDEXP_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_LDEXP_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LDEXP_F64

class Inst_VOP3__V_MUL_LO_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_LO_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_LO_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_LO_U32

class Inst_VOP3__V_MUL_HI_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_HI_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_HI_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_HI_U32

class Inst_VOP3__V_MUL_HI_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MUL_HI_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MUL_HI_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MUL_HI_I32

class Inst_VOP3__V_LDEXP_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LDEXP_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_LDEXP_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LDEXP_F32

class Inst_VOP3__V_READLANE_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_READLANE_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_READLANE_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vsrc_0
                return 4;
            case 1: // ssrc_1
                return 4;
            case 2: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_READLANE_B32

class Inst_VOP3__V_WRITELANE_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_WRITELANE_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_WRITELANE_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // ssrc_0
                return 4;
            case 1: // ssrc_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_WRITELANE_B32

class Inst_VOP3__V_BCNT_U32_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_BCNT_U32_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_BCNT_U32_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_BCNT_U32_B32

class Inst_VOP3__V_MBCNT_LO_U32_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MBCNT_LO_U32_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MBCNT_LO_U32_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MBCNT_LO_U32_B32

class Inst_VOP3__V_MBCNT_HI_U32_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_MBCNT_HI_U32_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_MBCNT_HI_U32_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_MBCNT_HI_U32_B32

class Inst_VOP3__V_LSHLREV_B64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LSHLREV_B64(InFmt_VOP3A *);
    ~Inst_VOP3__V_LSHLREV_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 8;
            case 2: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LSHLREV_B64

class Inst_VOP3__V_LSHRREV_B64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_LSHRREV_B64(InFmt_VOP3A *);
    ~Inst_VOP3__V_LSHRREV_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 8;
            case 2: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_LSHRREV_B64

class Inst_VOP3__V_ASHRREV_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ASHRREV_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_ASHRREV_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 8;
            case 2: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ASHRREV_I64

class Inst_VOP3__V_TRIG_PREOP_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_TRIG_PREOP_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_TRIG_PREOP_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 8;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_TRIG_PREOP_F64

class Inst_VOP3__V_BFM_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_BFM_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_BFM_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_BFM_B32

class Inst_VOP3__V_CVT_PKNORM_I16_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PKNORM_I16_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PKNORM_I16_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PKNORM_I16_F32

class Inst_VOP3__V_CVT_PKNORM_U16_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PKNORM_U16_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PKNORM_U16_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PKNORM_U16_F32

class Inst_VOP3__V_CVT_PKRTZ_F16_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PKRTZ_F16_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PKRTZ_F16_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PKRTZ_F16_F32

class Inst_VOP3__V_CVT_PK_U16_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PK_U16_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PK_U16_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PK_U16_U32

class Inst_VOP3__V_CVT_PK_I16_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PK_I16_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PK_I16_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PK_I16_I32

class Inst_VOP3__V_CVT_SR_FP8_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_SR_FP8_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_SR_FP8_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_SR_FP8_F32

class Inst_VOP3__V_CVT_SR_BF8_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_SR_BF8_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_SR_BF8_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_SR_BF8_F32

class Inst_VOP3__V_CVT_SR_BF16_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_SR_BF16_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_SR_BF16_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_SR_BF16_F32

class Inst_VOP3__V_CVT_SR_F16_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_SR_F16_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_SR_F16_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_SR_F16_F32

class Inst_VOP3__V_PERMLANE16_SWAP_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_PERMLANE16_SWAP_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_PERMLANE16_SWAP_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_PERMLANE16_SWAP_B32

class Inst_VOP3__V_PERMLANE32_SWAP_B32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_PERMLANE32_SWAP_B32(InFmt_VOP3A *);
    ~Inst_VOP3__V_PERMLANE32_SWAP_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_PERMLANE32_SWAP_B32

class Inst_VOP3__V_CVT_PK_FP8_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PK_FP8_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PK_FP8_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PK_FP8_F32

class Inst_VOP3__V_CVT_PK_BF8_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CVT_PK_BF8_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CVT_PK_BF8_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CVT_PK_BF8_F32

class Inst_VOP3__V_ADD_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ADD_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_ADD_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD_I32
class Inst_VOP3__V_PACK_B32_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_PACK_B32_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_PACK_B32_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_PACK_B32_F16

class Inst_VOP3__V_ADD_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_ADD_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_ADD_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_ADD_I16

class Inst_VOP3__V_SUB_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUB_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUB_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUB_I16

class Inst_VOP3__V_SUB_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_SUB_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_SUB_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // src_0
                return 4;
            case 1: // src_1
                return 4;
            case 2: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_SUB_I32

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_VEGA_INSTS_VOP3_HH__
