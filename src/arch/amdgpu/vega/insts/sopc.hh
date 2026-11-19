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

#ifndef __ARCH_AMDGPU_VEGA_INSTS_SOPC_HH__
#define __ARCH_AMDGPU_VEGA_INSTS_SOPC_HH__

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

class Inst_SOPC__S_CMP_EQ_I32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_EQ_I32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_EQ_I32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_EQ_I32

class Inst_SOPC__S_CMP_LG_I32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_LG_I32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_LG_I32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_LG_I32

class Inst_SOPC__S_CMP_GT_I32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_GT_I32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_GT_I32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_GT_I32

class Inst_SOPC__S_CMP_GE_I32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_GE_I32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_GE_I32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_GE_I32

class Inst_SOPC__S_CMP_LT_I32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_LT_I32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_LT_I32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_LT_I32

class Inst_SOPC__S_CMP_LE_I32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_LE_I32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_LE_I32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_LE_I32

class Inst_SOPC__S_CMP_EQ_U32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_EQ_U32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_EQ_U32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_EQ_U32

class Inst_SOPC__S_CMP_LG_U32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_LG_U32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_LG_U32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_LG_U32

class Inst_SOPC__S_CMP_GT_U32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_GT_U32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_GT_U32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_GT_U32

class Inst_SOPC__S_CMP_GE_U32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_GE_U32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_GE_U32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_GE_U32

class Inst_SOPC__S_CMP_LT_U32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_LT_U32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_LT_U32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_LT_U32

class Inst_SOPC__S_CMP_LE_U32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_LE_U32(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_LE_U32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_LE_U32

class Inst_SOPC__S_BITCMP0_B32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_BITCMP0_B32(InFmt_SOPC *);
    ~Inst_SOPC__S_BITCMP0_B32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_BITCMP0_B32

class Inst_SOPC__S_BITCMP1_B32 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_BITCMP1_B32(InFmt_SOPC *);
    ~Inst_SOPC__S_BITCMP1_B32();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_BITCMP1_B32

class Inst_SOPC__S_BITCMP0_B64 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_BITCMP0_B64(InFmt_SOPC *);
    ~Inst_SOPC__S_BITCMP0_B64();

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
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // ssrc_0
                return 8;
            case 1: // ssrc_1
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_BITCMP0_B64

class Inst_SOPC__S_BITCMP1_B64 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_BITCMP1_B64(InFmt_SOPC *);
    ~Inst_SOPC__S_BITCMP1_B64();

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
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // ssrc_0
                return 8;
            case 1: // ssrc_1
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_BITCMP1_B64

class Inst_SOPC__S_SETVSKIP : public Inst_SOPC
{
  public:
    Inst_SOPC__S_SETVSKIP(InFmt_SOPC *);
    ~Inst_SOPC__S_SETVSKIP();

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
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_SETVSKIP

class Inst_SOPC__S_SET_GPR_IDX_ON : public Inst_SOPC
{
  public:
    Inst_SOPC__S_SET_GPR_IDX_ON(InFmt_SOPC *);
    ~Inst_SOPC__S_SET_GPR_IDX_ON();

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
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // ssrc_0
                return 4;
            case 1: // simm4
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_SET_GPR_IDX_ON

class Inst_SOPC__S_CMP_EQ_U64 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_EQ_U64(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_EQ_U64();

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
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // ssrc_0
                return 8;
            case 1: // ssrc_1
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_EQ_U64

class Inst_SOPC__S_CMP_LG_U64 : public Inst_SOPC
{
  public:
    Inst_SOPC__S_CMP_LG_U64(InFmt_SOPC *);
    ~Inst_SOPC__S_CMP_LG_U64();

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
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // ssrc_0
                return 8;
            case 1: // ssrc_1
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPC__S_CMP_LG_U64

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_VEGA_INSTS_SOPC_HH__
