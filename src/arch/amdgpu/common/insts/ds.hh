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

#ifndef __ARCH_AMDGPU_COMMON_INSTS_DS_HH__
#define __ARCH_AMDGPU_COMMON_INSTS_DS_HH__

#include <cstddef>
#include <type_traits>

#include "arch/amdgpu/common/insts/aliases.hh"
#include "arch/amdgpu/operand.hh"
#include "debug/VEGA.hh"

namespace gem5
{

namespace AMDGPU
{

class Inst_DS__DS_ADD_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_ADD_U32(InFmt_DS *);
    ~Inst_DS__DS_ADD_U32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void initiateAcc(GPUDynInstPtr gpuDynInst) override;
    void completeAcc(GPUDynInstPtr gpuDynInst) override;
    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_ADD_U32

class Inst_DS__DS_SUB_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_SUB_U32(InFmt_DS *);
    ~Inst_DS__DS_SUB_U32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_SUB_U32

class Inst_DS__DS_RSUB_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_RSUB_U32(InFmt_DS *);
    ~Inst_DS__DS_RSUB_U32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_RSUB_U32

class Inst_DS__DS_INC_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_INC_U32(InFmt_DS *);
    ~Inst_DS__DS_INC_U32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_INC_U32

class Inst_DS__DS_DEC_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_DEC_U32(InFmt_DS *);
    ~Inst_DS__DS_DEC_U32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_DEC_U32

class Inst_DS__DS_MIN_I32 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_I32(InFmt_DS *);
    ~Inst_DS__DS_MIN_I32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_I32

class Inst_DS__DS_MAX_I32 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_I32(InFmt_DS *);
    ~Inst_DS__DS_MAX_I32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_I32

class Inst_DS__DS_MIN_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_U32(InFmt_DS *);
    ~Inst_DS__DS_MIN_U32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_U32

class Inst_DS__DS_MAX_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_U32(InFmt_DS *);
    ~Inst_DS__DS_MAX_U32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_U32

class Inst_DS__DS_AND_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_AND_B32(InFmt_DS *);
    ~Inst_DS__DS_AND_B32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_AND_B32

class Inst_DS__DS_OR_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_OR_B32(InFmt_DS *);
    ~Inst_DS__DS_OR_B32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr gpuDynInst) override;
    void completeAcc(GPUDynInstPtr gpuDynInst) override;
}; // Inst_DS__DS_OR_B32

class Inst_DS__DS_XOR_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_XOR_B32(InFmt_DS *);
    ~Inst_DS__DS_XOR_B32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_XOR_B32

class Inst_DS__DS_MSKOR_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_MSKOR_B32(InFmt_DS *);
    ~Inst_DS__DS_MSKOR_B32();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MSKOR_B32

class Inst_DS__DS_WRITE_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_B32(InFmt_DS *);
    ~Inst_DS__DS_WRITE_B32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_B32

class Inst_DS__DS_WRITE2_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE2_B32(InFmt_DS *);
    ~Inst_DS__DS_WRITE2_B32();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_d1
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE2_B32

class Inst_DS__DS_WRITE2ST64_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE2ST64_B32(InFmt_DS *);
    ~Inst_DS__DS_WRITE2ST64_B32();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_d1
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE2ST64_B32

class Inst_DS__DS_CMPST_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_CMPST_B32(InFmt_DS *);
    ~Inst_DS__DS_CMPST_B32();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_CMPST_B32

class Inst_DS__DS_CMPST_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_CMPST_F32(InFmt_DS *);
    ~Inst_DS__DS_CMPST_F32();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_CMPST_F32

class Inst_DS__DS_MIN_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_F32(InFmt_DS *);
    ~Inst_DS__DS_MIN_F32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_F32

class Inst_DS__DS_MAX_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_F32(InFmt_DS *);
    ~Inst_DS__DS_MAX_F32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_F32

class Inst_DS__DS_NOP : public Inst_DS
{
  public:
    Inst_DS__DS_NOP(InFmt_DS *);
    ~Inst_DS__DS_NOP();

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
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_NOP

class Inst_DS__DS_ADD_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_ADD_F32(InFmt_DS *);
    ~Inst_DS__DS_ADD_F32();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void initiateAcc(GPUDynInstPtr gpuDynInst) override;
    void completeAcc(GPUDynInstPtr gpuDynInst) override;
    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_ADD_F32

class Inst_DS__DS_WRITE_B8 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_B8(InFmt_DS *);
    ~Inst_DS__DS_WRITE_B8();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_B8

class Inst_DS__DS_WRITE_B8_D16_HI : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_B8_D16_HI(InFmt_DS *);
    ~Inst_DS__DS_WRITE_B8_D16_HI();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_B8_D16_HI

class Inst_DS__DS_WRITE_B16 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_B16(InFmt_DS *);
    ~Inst_DS__DS_WRITE_B16();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_B16

class Inst_DS__DS_WRITE_B16_D16_HI : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_B16_D16_HI(InFmt_DS *);
    ~Inst_DS__DS_WRITE_B16_D16_HI();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_B16_D16_HI

class Inst_DS__DS_ADD_RTN_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_ADD_RTN_U32(InFmt_DS *);
    ~Inst_DS__DS_ADD_RTN_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_ADD_RTN_U32

class Inst_DS__DS_SUB_RTN_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_SUB_RTN_U32(InFmt_DS *);
    ~Inst_DS__DS_SUB_RTN_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_SUB_RTN_U32

class Inst_DS__DS_RSUB_RTN_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_RSUB_RTN_U32(InFmt_DS *);
    ~Inst_DS__DS_RSUB_RTN_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_RSUB_RTN_U32

class Inst_DS__DS_INC_RTN_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_INC_RTN_U32(InFmt_DS *);
    ~Inst_DS__DS_INC_RTN_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_INC_RTN_U32

class Inst_DS__DS_DEC_RTN_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_DEC_RTN_U32(InFmt_DS *);
    ~Inst_DS__DS_DEC_RTN_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_DEC_RTN_U32

class Inst_DS__DS_MIN_RTN_I32 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_RTN_I32(InFmt_DS *);
    ~Inst_DS__DS_MIN_RTN_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_RTN_I32

class Inst_DS__DS_MAX_RTN_I32 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_RTN_I32(InFmt_DS *);
    ~Inst_DS__DS_MAX_RTN_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_RTN_I32

class Inst_DS__DS_MIN_RTN_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_RTN_U32(InFmt_DS *);
    ~Inst_DS__DS_MIN_RTN_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_RTN_U32

class Inst_DS__DS_MAX_RTN_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_RTN_U32(InFmt_DS *);
    ~Inst_DS__DS_MAX_RTN_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_RTN_U32

class Inst_DS__DS_AND_RTN_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_AND_RTN_B32(InFmt_DS *);
    ~Inst_DS__DS_AND_RTN_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_AND_RTN_B32

class Inst_DS__DS_OR_RTN_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_OR_RTN_B32(InFmt_DS *);
    ~Inst_DS__DS_OR_RTN_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_OR_RTN_B32

class Inst_DS__DS_XOR_RTN_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_XOR_RTN_B32(InFmt_DS *);
    ~Inst_DS__DS_XOR_RTN_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_XOR_RTN_B32

class Inst_DS__DS_MSKOR_RTN_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_MSKOR_RTN_B32(InFmt_DS *);
    ~Inst_DS__DS_MSKOR_RTN_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MSKOR_RTN_B32

class Inst_DS__DS_WRXCHG_RTN_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_WRXCHG_RTN_B32(InFmt_DS *);
    ~Inst_DS__DS_WRXCHG_RTN_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRXCHG_RTN_B32

class Inst_DS__DS_WRXCHG2_RTN_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_WRXCHG2_RTN_B32(InFmt_DS *);
    ~Inst_DS__DS_WRXCHG2_RTN_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRXCHG2_RTN_B32

class Inst_DS__DS_WRXCHG2ST64_RTN_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_WRXCHG2ST64_RTN_B32(InFmt_DS *);
    ~Inst_DS__DS_WRXCHG2ST64_RTN_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRXCHG2ST64_RTN_B32

class Inst_DS__DS_CMPST_RTN_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_CMPST_RTN_B32(InFmt_DS *);
    ~Inst_DS__DS_CMPST_RTN_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_d1
                return 4;
            case 3: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_CMPST_RTN_B32

class Inst_DS__DS_CMPST_RTN_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_CMPST_RTN_F32(InFmt_DS *);
    ~Inst_DS__DS_CMPST_RTN_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_CMPST_RTN_F32

class Inst_DS__DS_MIN_RTN_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_RTN_F32(InFmt_DS *);
    ~Inst_DS__DS_MIN_RTN_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_RTN_F32

class Inst_DS__DS_MAX_RTN_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_RTN_F32(InFmt_DS *);
    ~Inst_DS__DS_MAX_RTN_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_RTN_F32

class Inst_DS__DS_WRAP_RTN_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_WRAP_RTN_B32(InFmt_DS *);
    ~Inst_DS__DS_WRAP_RTN_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRAP_RTN_B32

class Inst_DS__DS_ADD_RTN_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_ADD_RTN_F32(InFmt_DS *);
    ~Inst_DS__DS_ADD_RTN_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_ADD_RTN_F32

class Inst_DS__DS_READ_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_B32(InFmt_DS *);
    ~Inst_DS__DS_READ_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_B32

class Inst_DS__DS_READ2_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_READ2_B32(InFmt_DS *);
    ~Inst_DS__DS_READ2_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ2_B32

class Inst_DS__DS_READ2ST64_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_READ2ST64_B32(InFmt_DS *);
    ~Inst_DS__DS_READ2ST64_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ2ST64_B32

class Inst_DS__DS_READ_I8 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_I8(InFmt_DS *);
    ~Inst_DS__DS_READ_I8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_I8

class Inst_DS__DS_READ_U8 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_U8(InFmt_DS *);
    ~Inst_DS__DS_READ_U8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_U8

class Inst_DS__DS_READ_I16 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_I16(InFmt_DS *);
    ~Inst_DS__DS_READ_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_I16

class Inst_DS__DS_READ_U16 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_U16(InFmt_DS *);
    ~Inst_DS__DS_READ_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_U16

class Inst_DS__DS_READ_U16_D16 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_U16_D16(InFmt_DS *);
    ~Inst_DS__DS_READ_U16_D16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_U16_D16

class Inst_DS__DS_READ_U16_D16_HI : public Inst_DS
{
  public:
    Inst_DS__DS_READ_U16_D16_HI(InFmt_DS *);
    ~Inst_DS__DS_READ_U16_D16_HI();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_U16_D16_HI

class Inst_DS__DS_SWIZZLE_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_SWIZZLE_B32(InFmt_DS *);
    ~Inst_DS__DS_SWIZZLE_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_SWIZZLE_B32

class Inst_DS__DS_PERMUTE_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_PERMUTE_B32(InFmt_DS *);
    ~Inst_DS__DS_PERMUTE_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_PERMUTE_B32

class Inst_DS__DS_BPERMUTE_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_BPERMUTE_B32(InFmt_DS *);
    ~Inst_DS__DS_BPERMUTE_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 4;
            case 2: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_BPERMUTE_B32

class Inst_DS__DS_ADD_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_ADD_U64(InFmt_DS *);
    ~Inst_DS__DS_ADD_U64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void initiateAcc(GPUDynInstPtr gpuDynInst) override;
    void completeAcc(GPUDynInstPtr gpuDynInst) override;
    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_ADD_U64

class Inst_DS__DS_SUB_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_SUB_U64(InFmt_DS *);
    ~Inst_DS__DS_SUB_U64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_SUB_U64

class Inst_DS__DS_RSUB_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_RSUB_U64(InFmt_DS *);
    ~Inst_DS__DS_RSUB_U64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_RSUB_U64

class Inst_DS__DS_INC_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_INC_U64(InFmt_DS *);
    ~Inst_DS__DS_INC_U64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_INC_U64

class Inst_DS__DS_DEC_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_DEC_U64(InFmt_DS *);
    ~Inst_DS__DS_DEC_U64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_DEC_U64

class Inst_DS__DS_MIN_I64 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_I64(InFmt_DS *);
    ~Inst_DS__DS_MIN_I64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_I64

class Inst_DS__DS_MAX_I64 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_I64(InFmt_DS *);
    ~Inst_DS__DS_MAX_I64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_I64

class Inst_DS__DS_MIN_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_U64(InFmt_DS *);
    ~Inst_DS__DS_MIN_U64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_U64

class Inst_DS__DS_MAX_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_U64(InFmt_DS *);
    ~Inst_DS__DS_MAX_U64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_U64

class Inst_DS__DS_AND_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_AND_B64(InFmt_DS *);
    ~Inst_DS__DS_AND_B64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_AND_B64

class Inst_DS__DS_OR_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_OR_B64(InFmt_DS *);
    ~Inst_DS__DS_OR_B64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_OR_B64

class Inst_DS__DS_XOR_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_XOR_B64(InFmt_DS *);
    ~Inst_DS__DS_XOR_B64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_XOR_B64

class Inst_DS__DS_MSKOR_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_MSKOR_B64(InFmt_DS *);
    ~Inst_DS__DS_MSKOR_B64();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MSKOR_B64

class Inst_DS__DS_WRITE_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_B64(InFmt_DS *);
    ~Inst_DS__DS_WRITE_B64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_B64

class Inst_DS__DS_WRITE2_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE2_B64(InFmt_DS *);
    ~Inst_DS__DS_WRITE2_B64();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_d1
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE2_B64

class Inst_DS__DS_WRITE2ST64_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE2ST64_B64(InFmt_DS *);
    ~Inst_DS__DS_WRITE2ST64_B64();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_d1
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE2ST64_B64

class Inst_DS__DS_CMPST_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_CMPST_B64(InFmt_DS *);
    ~Inst_DS__DS_CMPST_B64();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_CMPST_B64

class Inst_DS__DS_CMPST_F64 : public Inst_DS
{
  public:
    Inst_DS__DS_CMPST_F64(InFmt_DS *);
    ~Inst_DS__DS_CMPST_F64();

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
        return 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_CMPST_F64

class Inst_DS__DS_MIN_F64 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_F64(InFmt_DS *);
    ~Inst_DS__DS_MIN_F64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_F64

class Inst_DS__DS_MAX_F64 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_F64(InFmt_DS *);
    ~Inst_DS__DS_MAX_F64();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_F64

class Inst_DS__DS_ADD_RTN_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_ADD_RTN_U64(InFmt_DS *);
    ~Inst_DS__DS_ADD_RTN_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_ADD_RTN_U64

class Inst_DS__DS_SUB_RTN_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_SUB_RTN_U64(InFmt_DS *);
    ~Inst_DS__DS_SUB_RTN_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_SUB_RTN_U64

class Inst_DS__DS_RSUB_RTN_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_RSUB_RTN_U64(InFmt_DS *);
    ~Inst_DS__DS_RSUB_RTN_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_RSUB_RTN_U64

class Inst_DS__DS_INC_RTN_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_INC_RTN_U64(InFmt_DS *);
    ~Inst_DS__DS_INC_RTN_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_INC_RTN_U64

class Inst_DS__DS_DEC_RTN_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_DEC_RTN_U64(InFmt_DS *);
    ~Inst_DS__DS_DEC_RTN_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_DEC_RTN_U64

class Inst_DS__DS_MIN_RTN_I64 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_RTN_I64(InFmt_DS *);
    ~Inst_DS__DS_MIN_RTN_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_RTN_I64

class Inst_DS__DS_MAX_RTN_I64 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_RTN_I64(InFmt_DS *);
    ~Inst_DS__DS_MAX_RTN_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_RTN_I64

class Inst_DS__DS_MIN_RTN_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_RTN_U64(InFmt_DS *);
    ~Inst_DS__DS_MIN_RTN_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_RTN_U64

class Inst_DS__DS_MAX_RTN_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_RTN_U64(InFmt_DS *);
    ~Inst_DS__DS_MAX_RTN_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_RTN_U64

class Inst_DS__DS_AND_RTN_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_AND_RTN_B64(InFmt_DS *);
    ~Inst_DS__DS_AND_RTN_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_AND_RTN_B64

class Inst_DS__DS_OR_RTN_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_OR_RTN_B64(InFmt_DS *);
    ~Inst_DS__DS_OR_RTN_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_OR_RTN_B64

class Inst_DS__DS_XOR_RTN_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_XOR_RTN_B64(InFmt_DS *);
    ~Inst_DS__DS_XOR_RTN_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_XOR_RTN_B64

class Inst_DS__DS_MSKOR_RTN_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_MSKOR_RTN_B64(InFmt_DS *);
    ~Inst_DS__DS_MSKOR_RTN_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MSKOR_RTN_B64

class Inst_DS__DS_WRXCHG_RTN_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_WRXCHG_RTN_B64(InFmt_DS *);
    ~Inst_DS__DS_WRXCHG_RTN_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRXCHG_RTN_B64

class Inst_DS__DS_WRXCHG2_RTN_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_WRXCHG2_RTN_B64(InFmt_DS *);
    ~Inst_DS__DS_WRXCHG2_RTN_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRXCHG2_RTN_B64

class Inst_DS__DS_WRXCHG2ST64_RTN_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_WRXCHG2ST64_RTN_B64(InFmt_DS *);
    ~Inst_DS__DS_WRXCHG2ST64_RTN_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRXCHG2ST64_RTN_B64

class Inst_DS__DS_CMPST_RTN_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_CMPST_RTN_B64(InFmt_DS *);
    ~Inst_DS__DS_CMPST_RTN_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_CMPST_RTN_B64

class Inst_DS__DS_CMPST_RTN_F64 : public Inst_DS
{
  public:
    Inst_DS__DS_CMPST_RTN_F64(InFmt_DS *);
    ~Inst_DS__DS_CMPST_RTN_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d1
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_CMPST_RTN_F64

class Inst_DS__DS_MIN_RTN_F64 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_RTN_F64(InFmt_DS *);
    ~Inst_DS__DS_MIN_RTN_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_RTN_F64

class Inst_DS__DS_MAX_RTN_F64 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_RTN_F64(InFmt_DS *);
    ~Inst_DS__DS_MAX_RTN_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_RTN_F64

class Inst_DS__DS_READ_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_B64(InFmt_DS *);
    ~Inst_DS__DS_READ_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_B64

class Inst_DS__DS_READ2_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_READ2_B64(InFmt_DS *);
    ~Inst_DS__DS_READ2_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ2_B64

class Inst_DS__DS_READ2ST64_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_READ2ST64_B64(InFmt_DS *);
    ~Inst_DS__DS_READ2ST64_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ2ST64_B64

class Inst_DS__DS_CONDXCHG32_RTN_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_CONDXCHG32_RTN_B64(InFmt_DS *);
    ~Inst_DS__DS_CONDXCHG32_RTN_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 8;
            case 2: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_CONDXCHG32_RTN_B64

class Inst_DS__DS_ADD_SRC2_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_ADD_SRC2_U32(InFmt_DS *);
    ~Inst_DS__DS_ADD_SRC2_U32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_ADD_SRC2_U32

class Inst_DS__DS_SUB_SRC2_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_SUB_SRC2_U32(InFmt_DS *);
    ~Inst_DS__DS_SUB_SRC2_U32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_SUB_SRC2_U32

class Inst_DS__DS_RSUB_SRC2_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_RSUB_SRC2_U32(InFmt_DS *);
    ~Inst_DS__DS_RSUB_SRC2_U32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_RSUB_SRC2_U32

class Inst_DS__DS_INC_SRC2_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_INC_SRC2_U32(InFmt_DS *);
    ~Inst_DS__DS_INC_SRC2_U32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_INC_SRC2_U32

class Inst_DS__DS_DEC_SRC2_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_DEC_SRC2_U32(InFmt_DS *);
    ~Inst_DS__DS_DEC_SRC2_U32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_DEC_SRC2_U32

class Inst_DS__DS_MIN_SRC2_I32 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_SRC2_I32(InFmt_DS *);
    ~Inst_DS__DS_MIN_SRC2_I32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_SRC2_I32

class Inst_DS__DS_MAX_SRC2_I32 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_SRC2_I32(InFmt_DS *);
    ~Inst_DS__DS_MAX_SRC2_I32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_SRC2_I32

class Inst_DS__DS_MIN_SRC2_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_SRC2_U32(InFmt_DS *);
    ~Inst_DS__DS_MIN_SRC2_U32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_SRC2_U32

class Inst_DS__DS_MAX_SRC2_U32 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_SRC2_U32(InFmt_DS *);
    ~Inst_DS__DS_MAX_SRC2_U32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_SRC2_U32

class Inst_DS__DS_AND_SRC2_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_AND_SRC2_B32(InFmt_DS *);
    ~Inst_DS__DS_AND_SRC2_B32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_AND_SRC2_B32

class Inst_DS__DS_OR_SRC2_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_OR_SRC2_B32(InFmt_DS *);
    ~Inst_DS__DS_OR_SRC2_B32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_OR_SRC2_B32

class Inst_DS__DS_XOR_SRC2_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_XOR_SRC2_B32(InFmt_DS *);
    ~Inst_DS__DS_XOR_SRC2_B32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_XOR_SRC2_B32

class Inst_DS__DS_WRITE_SRC2_B32 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_SRC2_B32(InFmt_DS *);
    ~Inst_DS__DS_WRITE_SRC2_B32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_SRC2_B32

class Inst_DS__DS_MIN_SRC2_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_SRC2_F32(InFmt_DS *);
    ~Inst_DS__DS_MIN_SRC2_F32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_SRC2_F32

class Inst_DS__DS_MAX_SRC2_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_SRC2_F32(InFmt_DS *);
    ~Inst_DS__DS_MAX_SRC2_F32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_SRC2_F32

class Inst_DS__DS_ADD_SRC2_F32 : public Inst_DS
{
  public:
    Inst_DS__DS_ADD_SRC2_F32(InFmt_DS *);
    ~Inst_DS__DS_ADD_SRC2_F32();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_ADD_SRC2_F32

class Inst_DS__DS_GWS_SEMA_RELEASE_ALL : public Inst_DS
{
  public:
    Inst_DS__DS_GWS_SEMA_RELEASE_ALL(InFmt_DS *);
    ~Inst_DS__DS_GWS_SEMA_RELEASE_ALL();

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
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_GWS_SEMA_RELEASE_ALL

class Inst_DS__DS_GWS_INIT : public Inst_DS
{
  public:
    Inst_DS__DS_GWS_INIT(InFmt_DS *);
    ~Inst_DS__DS_GWS_INIT();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_d0
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_GWS_INIT

class Inst_DS__DS_GWS_SEMA_V : public Inst_DS
{
  public:
    Inst_DS__DS_GWS_SEMA_V(InFmt_DS *);
    ~Inst_DS__DS_GWS_SEMA_V();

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
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_GWS_SEMA_V

class Inst_DS__DS_GWS_SEMA_BR : public Inst_DS
{
  public:
    Inst_DS__DS_GWS_SEMA_BR(InFmt_DS *);
    ~Inst_DS__DS_GWS_SEMA_BR();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_d0
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_GWS_SEMA_BR

class Inst_DS__DS_GWS_SEMA_P : public Inst_DS
{
  public:
    Inst_DS__DS_GWS_SEMA_P(InFmt_DS *);
    ~Inst_DS__DS_GWS_SEMA_P();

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
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_GWS_SEMA_P

class Inst_DS__DS_GWS_BARRIER : public Inst_DS
{
  public:
    Inst_DS__DS_GWS_BARRIER(InFmt_DS *);
    ~Inst_DS__DS_GWS_BARRIER();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_d0
                return 4;
            case 1: // vgpr_d0
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_GWS_BARRIER

class Inst_DS__DS_CONSUME : public Inst_DS
{
  public:
    Inst_DS__DS_CONSUME(InFmt_DS *);
    ~Inst_DS__DS_CONSUME();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_CONSUME

class Inst_DS__DS_APPEND : public Inst_DS
{
  public:
    Inst_DS__DS_APPEND(InFmt_DS *);
    ~Inst_DS__DS_APPEND();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_APPEND

class Inst_DS__DS_ORDERED_COUNT : public Inst_DS
{
  public:
    Inst_DS__DS_ORDERED_COUNT(InFmt_DS *);
    ~Inst_DS__DS_ORDERED_COUNT();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_ORDERED_COUNT

class Inst_DS__DS_ADD_SRC2_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_ADD_SRC2_U64(InFmt_DS *);
    ~Inst_DS__DS_ADD_SRC2_U64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_ADD_SRC2_U64

class Inst_DS__DS_SUB_SRC2_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_SUB_SRC2_U64(InFmt_DS *);
    ~Inst_DS__DS_SUB_SRC2_U64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_SUB_SRC2_U64

class Inst_DS__DS_RSUB_SRC2_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_RSUB_SRC2_U64(InFmt_DS *);
    ~Inst_DS__DS_RSUB_SRC2_U64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_RSUB_SRC2_U64

class Inst_DS__DS_INC_SRC2_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_INC_SRC2_U64(InFmt_DS *);
    ~Inst_DS__DS_INC_SRC2_U64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_INC_SRC2_U64

class Inst_DS__DS_DEC_SRC2_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_DEC_SRC2_U64(InFmt_DS *);
    ~Inst_DS__DS_DEC_SRC2_U64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_DEC_SRC2_U64

class Inst_DS__DS_MIN_SRC2_I64 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_SRC2_I64(InFmt_DS *);
    ~Inst_DS__DS_MIN_SRC2_I64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_SRC2_I64

class Inst_DS__DS_MAX_SRC2_I64 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_SRC2_I64(InFmt_DS *);
    ~Inst_DS__DS_MAX_SRC2_I64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_SRC2_I64

class Inst_DS__DS_MIN_SRC2_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_SRC2_U64(InFmt_DS *);
    ~Inst_DS__DS_MIN_SRC2_U64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_SRC2_U64

class Inst_DS__DS_MAX_SRC2_U64 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_SRC2_U64(InFmt_DS *);
    ~Inst_DS__DS_MAX_SRC2_U64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_SRC2_U64

class Inst_DS__DS_AND_SRC2_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_AND_SRC2_B64(InFmt_DS *);
    ~Inst_DS__DS_AND_SRC2_B64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_AND_SRC2_B64

class Inst_DS__DS_OR_SRC2_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_OR_SRC2_B64(InFmt_DS *);
    ~Inst_DS__DS_OR_SRC2_B64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_OR_SRC2_B64

class Inst_DS__DS_XOR_SRC2_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_XOR_SRC2_B64(InFmt_DS *);
    ~Inst_DS__DS_XOR_SRC2_B64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_XOR_SRC2_B64

class Inst_DS__DS_WRITE_SRC2_B64 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_SRC2_B64(InFmt_DS *);
    ~Inst_DS__DS_WRITE_SRC2_B64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_SRC2_B64

class Inst_DS__DS_MIN_SRC2_F64 : public Inst_DS
{
  public:
    Inst_DS__DS_MIN_SRC2_F64(InFmt_DS *);
    ~Inst_DS__DS_MIN_SRC2_F64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MIN_SRC2_F64

class Inst_DS__DS_MAX_SRC2_F64 : public Inst_DS
{
  public:
    Inst_DS__DS_MAX_SRC2_F64(InFmt_DS *);
    ~Inst_DS__DS_MAX_SRC2_F64();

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
        return 1;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_a
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_DS__DS_MAX_SRC2_F64

class Inst_DS__DS_WRITE_B96 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_B96(InFmt_DS *);
    ~Inst_DS__DS_WRITE_B96();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 12;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_B96

class Inst_DS__DS_WRITE_B128 : public Inst_DS
{
  public:
    Inst_DS__DS_WRITE_B128(InFmt_DS *);
    ~Inst_DS__DS_WRITE_B128();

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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_d0
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_WRITE_B128

class Inst_DS__DS_READ_B96 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_B96(InFmt_DS *);
    ~Inst_DS__DS_READ_B96();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 12;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_B96

class Inst_DS__DS_READ_B128 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_B128(InFmt_DS *);
    ~Inst_DS__DS_READ_B128();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_B128

class Inst_DS__DS_READ_B64_TR_B4 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_B64_TR_B4(InFmt_DS *);
    ~Inst_DS__DS_READ_B64_TR_B4();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_B64_TR_B4

class Inst_DS__DS_READ_B96_TR_B6 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_B96_TR_B6(InFmt_DS *);
    ~Inst_DS__DS_READ_B96_TR_B6();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 12;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_B96_TR_B6

class Inst_DS__DS_READ_B64_TR_B8 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_B64_TR_B8(InFmt_DS *);
    ~Inst_DS__DS_READ_B64_TR_B8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_B64_TR_B8

class Inst_DS__DS_READ_B64_TR_B16 : public Inst_DS
{
  public:
    Inst_DS__DS_READ_B64_TR_B16(InFmt_DS *);
    ~Inst_DS__DS_READ_B64_TR_B16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_a
                return 4;
            case 1: // vgpr_rtn
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_DS__DS_READ_B64_TR_B16

} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_COMMON_INSTS_DS_HH__
