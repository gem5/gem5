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

#ifndef __ARCH_AMDGPU_VEGA_INSTS_VOP1_HH__
#define __ARCH_AMDGPU_VEGA_INSTS_VOP1_HH__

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

class Inst_VOP1__V_NOP : public Inst_VOP1
{
  public:
    Inst_VOP1__V_NOP(InFmt_VOP1 *);
    ~Inst_VOP1__V_NOP();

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
}; // Inst_VOP1__V_NOP

class Inst_VOP1__V_MOV_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_MOV_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_MOV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_MOV_B32

class Inst_VOP1__V_READFIRSTLANE_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_READFIRSTLANE_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_READFIRSTLANE_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vsrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP1__V_READFIRSTLANE_B32

class Inst_VOP1__V_CVT_I32_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_I32_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_I32_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_I32_F64

class Inst_VOP1__V_CVT_F64_I32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F64_I32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F64_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F64_I32

class Inst_VOP1__V_CVT_F32_I32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_I32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_I32

class Inst_VOP1__V_CVT_F32_U32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_U32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_U32

class Inst_VOP1__V_CVT_U32_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_U32_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_U32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_U32_F32

class Inst_VOP1__V_CVT_I32_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_I32_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_I32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_I32_F32

class Inst_VOP1__V_MOV_FED_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_MOV_FED_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_MOV_FED_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_MOV_FED_B32

class Inst_VOP1__V_CVT_F16_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F16_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F16_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F16_F32

class Inst_VOP1__V_CVT_F32_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_F16

class Inst_VOP1__V_CVT_RPI_I32_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_RPI_I32_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_RPI_I32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_RPI_I32_F32

class Inst_VOP1__V_CVT_FLR_I32_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_FLR_I32_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_FLR_I32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_FLR_I32_F32

class Inst_VOP1__V_CVT_OFF_F32_I4 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_OFF_F32_I4(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_OFF_F32_I4();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_OFF_F32_I4

class Inst_VOP1__V_CVT_F32_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_F64

class Inst_VOP1__V_CVT_F64_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F64_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F64_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F64_F32

class Inst_VOP1__V_CVT_F32_UBYTE0 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_UBYTE0(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_UBYTE0();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_UBYTE0

class Inst_VOP1__V_CVT_F32_UBYTE1 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_UBYTE1(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_UBYTE1();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_UBYTE1

class Inst_VOP1__V_CVT_F32_UBYTE2 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_UBYTE2(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_UBYTE2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_UBYTE2

class Inst_VOP1__V_CVT_F32_UBYTE3 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_UBYTE3(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_UBYTE3();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_UBYTE3

class Inst_VOP1__V_CVT_U32_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_U32_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_U32_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_U32_F64

class Inst_VOP1__V_CVT_F64_U32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F64_U32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F64_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F64_U32

class Inst_VOP1__V_TRUNC_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_TRUNC_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_TRUNC_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_TRUNC_F64

class Inst_VOP1__V_CEIL_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CEIL_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_CEIL_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CEIL_F64

class Inst_VOP1__V_RNDNE_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RNDNE_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_RNDNE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RNDNE_F64

class Inst_VOP1__V_FLOOR_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FLOOR_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_FLOOR_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FLOOR_F64

class Inst_VOP1__V_FRACT_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FRACT_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_FRACT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FRACT_F32

class Inst_VOP1__V_TRUNC_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_TRUNC_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_TRUNC_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_TRUNC_F32

class Inst_VOP1__V_CEIL_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CEIL_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_CEIL_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CEIL_F32

class Inst_VOP1__V_RNDNE_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RNDNE_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_RNDNE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RNDNE_F32

class Inst_VOP1__V_FLOOR_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FLOOR_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_FLOOR_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FLOOR_F32

class Inst_VOP1__V_EXP_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_EXP_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_EXP_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_EXP_F32

class Inst_VOP1__V_LOG_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_LOG_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_LOG_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_LOG_F32

class Inst_VOP1__V_RCP_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RCP_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_RCP_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RCP_F32

class Inst_VOP1__V_RCP_IFLAG_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RCP_IFLAG_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_RCP_IFLAG_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RCP_IFLAG_F32

class Inst_VOP1__V_RSQ_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RSQ_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_RSQ_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RSQ_F32

class Inst_VOP1__V_RCP_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RCP_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_RCP_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RCP_F64

class Inst_VOP1__V_RSQ_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RSQ_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_RSQ_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RSQ_F64

class Inst_VOP1__V_SQRT_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_SQRT_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_SQRT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_SQRT_F32

class Inst_VOP1__V_SQRT_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_SQRT_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_SQRT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_SQRT_F64

class Inst_VOP1__V_SIN_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_SIN_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_SIN_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_SIN_F32

class Inst_VOP1__V_COS_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_COS_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_COS_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_COS_F32

class Inst_VOP1__V_NOT_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_NOT_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_NOT_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_NOT_B32

class Inst_VOP1__V_BFREV_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_BFREV_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_BFREV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_BFREV_B32

class Inst_VOP1__V_FFBH_U32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FFBH_U32(InFmt_VOP1 *);
    ~Inst_VOP1__V_FFBH_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FFBH_U32

class Inst_VOP1__V_FFBL_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FFBL_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_FFBL_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FFBL_B32

class Inst_VOP1__V_FFBH_I32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FFBH_I32(InFmt_VOP1 *);
    ~Inst_VOP1__V_FFBH_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FFBH_I32

class Inst_VOP1__V_FREXP_EXP_I32_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FREXP_EXP_I32_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_FREXP_EXP_I32_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FREXP_EXP_I32_F64

class Inst_VOP1__V_FREXP_MANT_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FREXP_MANT_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_FREXP_MANT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FREXP_MANT_F64

class Inst_VOP1__V_FRACT_F64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FRACT_F64(InFmt_VOP1 *);
    ~Inst_VOP1__V_FRACT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FRACT_F64

class Inst_VOP1__V_FREXP_EXP_I32_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FREXP_EXP_I32_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_FREXP_EXP_I32_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FREXP_EXP_I32_F32

class Inst_VOP1__V_FREXP_MANT_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FREXP_MANT_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_FREXP_MANT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FREXP_MANT_F32

class Inst_VOP1__V_CLREXCP : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CLREXCP(InFmt_VOP1 *);
    ~Inst_VOP1__V_CLREXCP();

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
}; // Inst_VOP1__V_CLREXCP

class Inst_VOP1__V_MOV_B64 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_MOV_B64(InFmt_VOP1 *);
    ~Inst_VOP1__V_MOV_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_MOV_B64

class Inst_VOP1__V_CVT_F16_U16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F16_U16(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F16_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F16_U16

class Inst_VOP1__V_CVT_F16_I16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F16_I16(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F16_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F16_I16

class Inst_VOP1__V_CVT_U16_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_U16_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_U16_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_U16_F16

class Inst_VOP1__V_CVT_I16_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_I16_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_I16_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_I16_F16

class Inst_VOP1__V_RCP_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RCP_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_RCP_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RCP_F16

class Inst_VOP1__V_SQRT_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_SQRT_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_SQRT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_SQRT_F16

class Inst_VOP1__V_RSQ_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RSQ_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_RSQ_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RSQ_F16

class Inst_VOP1__V_LOG_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_LOG_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_LOG_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_LOG_F16

class Inst_VOP1__V_EXP_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_EXP_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_EXP_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_EXP_F16

class Inst_VOP1__V_FREXP_MANT_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FREXP_MANT_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_FREXP_MANT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FREXP_MANT_F16

class Inst_VOP1__V_FREXP_EXP_I16_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FREXP_EXP_I16_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_FREXP_EXP_I16_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FREXP_EXP_I16_F16

class Inst_VOP1__V_FLOOR_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FLOOR_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_FLOOR_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FLOOR_F16

class Inst_VOP1__V_CEIL_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CEIL_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_CEIL_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CEIL_F16

class Inst_VOP1__V_TRUNC_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_TRUNC_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_TRUNC_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_TRUNC_F16

class Inst_VOP1__V_RNDNE_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_RNDNE_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_RNDNE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_RNDNE_F16

class Inst_VOP1__V_FRACT_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_FRACT_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_FRACT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_FRACT_F16

class Inst_VOP1__V_SIN_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_SIN_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_SIN_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_SIN_F16

class Inst_VOP1__V_COS_F16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_COS_F16(InFmt_VOP1 *);
    ~Inst_VOP1__V_COS_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_COS_F16

class Inst_VOP1__V_EXP_LEGACY_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_EXP_LEGACY_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_EXP_LEGACY_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_EXP_LEGACY_F32

class Inst_VOP1__V_LOG_LEGACY_F32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_LOG_LEGACY_F32(InFmt_VOP1 *);
    ~Inst_VOP1__V_LOG_LEGACY_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_LOG_LEGACY_F32

class Inst_VOP1__V_CVT_F32_BF16 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_BF16(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_BF16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_BF16

class Inst_VOP1__V_ACCVGPR_MOV_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_ACCVGPR_MOV_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_ACCVGPR_MOV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_ACCVGPR_MOV_B32

class Inst_VOP1__V_PRNG_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_PRNG_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_PRNG_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_PRNG_B32

class Inst_VOP1__V_CVT_F32_FP8 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_FP8(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_FP8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_FP8

class Inst_VOP1__V_CVT_F32_BF8 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_F32_BF8(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_F32_BF8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_F32_BF8

class Inst_VOP1__V_CVT_PK_F32_FP8 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_PK_F32_FP8(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_PK_F32_FP8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_PK_F32_FP8

class Inst_VOP1__V_CVT_PK_F32_BF8 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_CVT_PK_F32_BF8(InFmt_VOP1 *);
    ~Inst_VOP1__V_CVT_PK_F32_BF8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_CVT_PK_F32_BF8

class Inst_VOP1__V_PERMLANE16_SWAP_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_PERMLANE16_SWAP_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_PERMLANE16_SWAP_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_PERMLANE16_SWAP_B32

class Inst_VOP1__V_PERMLANE32_SWAP_B32 : public Inst_VOP1
{
  public:
    Inst_VOP1__V_PERMLANE32_SWAP_B32(InFmt_VOP1 *);
    ~Inst_VOP1__V_PERMLANE32_SWAP_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_VOP1__V_PERMLANE32_SWAP_B32

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_VEGA_INSTS_VOP1_HH__
