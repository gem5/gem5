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

#ifndef __ARCH_AMDGPU_VEGA_INSTS_VOP2_HH__
#define __ARCH_AMDGPU_VEGA_INSTS_VOP2_HH__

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

class Inst_VOP2__V_CNDMASK_B32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_CNDMASK_B32(InFmt_VOP2 *);
    ~Inst_VOP2__V_CNDMASK_B32();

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
            case 2: // vcc
                return 8;
            case 3: // vdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP2__V_CNDMASK_B32

class Inst_VOP2__V_ADD_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_ADD_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_ADD_F32();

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
}; // Inst_VOP2__V_ADD_F32

class Inst_VOP2__V_SUB_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUB_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUB_F32();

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
}; // Inst_VOP2__V_SUB_F32

class Inst_VOP2__V_SUBREV_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUBREV_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUBREV_F32();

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
}; // Inst_VOP2__V_SUBREV_F32

class Inst_VOP2__V_MUL_LEGACY_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MUL_LEGACY_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MUL_LEGACY_F32();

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
}; // Inst_VOP2__V_MUL_LEGACY_F32

class Inst_VOP2__V_MUL_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MUL_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MUL_F32();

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
}; // Inst_VOP2__V_MUL_F32

class Inst_VOP2__V_MUL_I32_I24 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MUL_I32_I24(InFmt_VOP2 *);
    ~Inst_VOP2__V_MUL_I32_I24();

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
}; // Inst_VOP2__V_MUL_I32_I24

class Inst_VOP2__V_MUL_HI_I32_I24 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MUL_HI_I32_I24(InFmt_VOP2 *);
    ~Inst_VOP2__V_MUL_HI_I32_I24();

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
}; // Inst_VOP2__V_MUL_HI_I32_I24

class Inst_VOP2__V_MUL_U32_U24 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MUL_U32_U24(InFmt_VOP2 *);
    ~Inst_VOP2__V_MUL_U32_U24();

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
}; // Inst_VOP2__V_MUL_U32_U24

class Inst_VOP2__V_MUL_HI_U32_U24 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MUL_HI_U32_U24(InFmt_VOP2 *);
    ~Inst_VOP2__V_MUL_HI_U32_U24();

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
}; // Inst_VOP2__V_MUL_HI_U32_U24

class Inst_VOP2__V_MIN_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MIN_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MIN_F32();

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
}; // Inst_VOP2__V_MIN_F32

class Inst_VOP2__V_MAX_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MAX_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MAX_F32();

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
}; // Inst_VOP2__V_MAX_F32

class Inst_VOP2__V_MIN_I32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MIN_I32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MIN_I32();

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
}; // Inst_VOP2__V_MIN_I32

class Inst_VOP2__V_MAX_I32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MAX_I32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MAX_I32();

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
}; // Inst_VOP2__V_MAX_I32

class Inst_VOP2__V_MIN_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MIN_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MIN_U32();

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
}; // Inst_VOP2__V_MIN_U32

class Inst_VOP2__V_MAX_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MAX_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MAX_U32();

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
}; // Inst_VOP2__V_MAX_U32

class Inst_VOP2__V_LSHRREV_B32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_LSHRREV_B32(InFmt_VOP2 *);
    ~Inst_VOP2__V_LSHRREV_B32();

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
}; // Inst_VOP2__V_LSHRREV_B32

class Inst_VOP2__V_ASHRREV_I32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_ASHRREV_I32(InFmt_VOP2 *);
    ~Inst_VOP2__V_ASHRREV_I32();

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
}; // Inst_VOP2__V_ASHRREV_I32

class Inst_VOP2__V_LSHLREV_B32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_LSHLREV_B32(InFmt_VOP2 *);
    ~Inst_VOP2__V_LSHLREV_B32();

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
}; // Inst_VOP2__V_LSHLREV_B32

class Inst_VOP2__V_AND_B32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_AND_B32(InFmt_VOP2 *);
    ~Inst_VOP2__V_AND_B32();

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
}; // Inst_VOP2__V_AND_B32

class Inst_VOP2__V_OR_B32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_OR_B32(InFmt_VOP2 *);
    ~Inst_VOP2__V_OR_B32();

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
}; // Inst_VOP2__V_OR_B32

class Inst_VOP2__V_XOR_B32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_XOR_B32(InFmt_VOP2 *);
    ~Inst_VOP2__V_XOR_B32();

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
}; // Inst_VOP2__V_XOR_B32

class Inst_VOP2__V_DOT2C_F32_BF16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_DOT2C_F32_BF16(InFmt_VOP2 *);
    ~Inst_VOP2__V_DOT2C_F32_BF16();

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
}; // Inst_VOP2__V_DOT2C_F32_BF16

class Inst_VOP2__V_MAC_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MAC_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MAC_F32();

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
}; // Inst_VOP2__V_MAC_F32

class Inst_VOP2__V_MADMK_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MADMK_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MADMK_F32();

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
}; // Inst_VOP2__V_MADMK_F32

class Inst_VOP2__V_MADAK_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MADAK_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_MADAK_F32();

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
}; // Inst_VOP2__V_MADAK_F32

class Inst_VOP2__V_ADD_CO_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_ADD_CO_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_ADD_CO_U32();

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
            case 3: // vcc
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP2__V_ADD_CO_U32

class Inst_VOP2__V_SUB_CO_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUB_CO_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUB_CO_U32();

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
            case 3: // vcc
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP2__V_SUB_CO_U32

class Inst_VOP2__V_SUBREV_CO_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUBREV_CO_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUBREV_CO_U32();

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
            case 3: // vcc
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP2__V_SUBREV_CO_U32

class Inst_VOP2__V_ADDC_CO_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_ADDC_CO_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_ADDC_CO_U32();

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
            case 2: // vcc
                return 8;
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
}; // Inst_VOP2__V_ADDC_CO_U32

class Inst_VOP2__V_SUBB_CO_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUBB_CO_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUBB_CO_U32();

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
            case 2: // vcc
                return 8;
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
}; // Inst_VOP2__V_SUBB_CO_U32

class Inst_VOP2__V_SUBBREV_CO_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUBBREV_CO_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUBBREV_CO_U32();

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
            case 2: // vcc
                return 8;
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
}; // Inst_VOP2__V_SUBBREV_CO_U32

class Inst_VOP2__V_ADD_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_ADD_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_ADD_F16();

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
}; // Inst_VOP2__V_ADD_F16

class Inst_VOP2__V_SUB_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUB_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUB_F16();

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
}; // Inst_VOP2__V_SUB_F16

class Inst_VOP2__V_SUBREV_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUBREV_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUBREV_F16();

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
}; // Inst_VOP2__V_SUBREV_F16

class Inst_VOP2__V_MUL_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MUL_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MUL_F16();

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
}; // Inst_VOP2__V_MUL_F16

class Inst_VOP2__V_MAC_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MAC_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MAC_F16();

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
}; // Inst_VOP2__V_MAC_F16

class Inst_VOP2__V_MADMK_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MADMK_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MADMK_F16();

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
}; // Inst_VOP2__V_MADMK_F16

class Inst_VOP2__V_MADAK_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MADAK_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MADAK_F16();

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
}; // Inst_VOP2__V_MADAK_F16

class Inst_VOP2__V_ADD_U16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_ADD_U16(InFmt_VOP2 *);
    ~Inst_VOP2__V_ADD_U16();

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
}; // Inst_VOP2__V_ADD_U16

class Inst_VOP2__V_SUB_U16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUB_U16(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUB_U16();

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
}; // Inst_VOP2__V_SUB_U16

class Inst_VOP2__V_SUBREV_U16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUBREV_U16(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUBREV_U16();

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
}; // Inst_VOP2__V_SUBREV_U16

class Inst_VOP2__V_MUL_LO_U16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MUL_LO_U16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MUL_LO_U16();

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
}; // Inst_VOP2__V_MUL_LO_U16

class Inst_VOP2__V_LSHLREV_B16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_LSHLREV_B16(InFmt_VOP2 *);
    ~Inst_VOP2__V_LSHLREV_B16();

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
}; // Inst_VOP2__V_LSHLREV_B16

class Inst_VOP2__V_LSHRREV_B16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_LSHRREV_B16(InFmt_VOP2 *);
    ~Inst_VOP2__V_LSHRREV_B16();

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
}; // Inst_VOP2__V_LSHRREV_B16

class Inst_VOP2__V_ASHRREV_I16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_ASHRREV_I16(InFmt_VOP2 *);
    ~Inst_VOP2__V_ASHRREV_I16();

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
}; // Inst_VOP2__V_ASHRREV_I16

class Inst_VOP2__V_MAX_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MAX_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MAX_F16();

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
}; // Inst_VOP2__V_MAX_F16

class Inst_VOP2__V_MIN_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MIN_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MIN_F16();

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
}; // Inst_VOP2__V_MIN_F16

class Inst_VOP2__V_MAX_U16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MAX_U16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MAX_U16();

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
}; // Inst_VOP2__V_MAX_U16

class Inst_VOP2__V_MAX_I16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MAX_I16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MAX_I16();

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
}; // Inst_VOP2__V_MAX_I16

class Inst_VOP2__V_MIN_U16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MIN_U16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MIN_U16();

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
}; // Inst_VOP2__V_MIN_U16

class Inst_VOP2__V_MIN_I16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_MIN_I16(InFmt_VOP2 *);
    ~Inst_VOP2__V_MIN_I16();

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
}; // Inst_VOP2__V_MIN_I16

class Inst_VOP2__V_LDEXP_F16 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_LDEXP_F16(InFmt_VOP2 *);
    ~Inst_VOP2__V_LDEXP_F16();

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
}; // Inst_VOP2__V_LDEXP_F16

class Inst_VOP2__V_ADD_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_ADD_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_ADD_U32();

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
}; // Inst_VOP2__V_ADD_U32

class Inst_VOP2__V_SUB_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUB_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUB_U32();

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
}; // Inst_VOP2__V_SUB_U32

class Inst_VOP2__V_SUBREV_U32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_SUBREV_U32(InFmt_VOP2 *);
    ~Inst_VOP2__V_SUBREV_U32();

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
}; // Inst_VOP2__V_SUBREV_U32

class Inst_VOP2__V_FMAC_F32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_FMAC_F32(InFmt_VOP2 *);
    ~Inst_VOP2__V_FMAC_F32();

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
}; // Inst_VOP2__V_FMAC_F32

class Inst_VOP2__V_FMAC_F64 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_FMAC_F64(InFmt_VOP2 *);
    ~Inst_VOP2__V_FMAC_F64();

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
}; // Inst_VOP2__V_FMAC_F64

class Inst_VOP2__V_XNOR_B32 : public Inst_VOP2
{
  public:
    Inst_VOP2__V_XNOR_B32(InFmt_VOP2 *);
    ~Inst_VOP2__V_XNOR_B32();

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
}; // Inst_VOP2__V_XNOR_B32

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_VEGA_INSTS_VOP2_HH__
