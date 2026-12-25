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

#ifndef __ARCH_AMDGPU_VEGA_INSTS_MIMG_HH__
#define __ARCH_AMDGPU_VEGA_INSTS_MIMG_HH__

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

class Inst_MIMG__IMAGE_LOAD : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_LOAD(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_LOAD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 16;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_LOAD

class Inst_MIMG__IMAGE_LOAD_MIP : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_LOAD_MIP(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_LOAD_MIP();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 16;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_LOAD_MIP

class Inst_MIMG__IMAGE_LOAD_PCK : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_LOAD_PCK(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_LOAD_PCK();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 16;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_LOAD_PCK

class Inst_MIMG__IMAGE_LOAD_PCK_SGN : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_LOAD_PCK_SGN(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_LOAD_PCK_SGN();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 16;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_LOAD_PCK_SGN

class Inst_MIMG__IMAGE_LOAD_MIP_PCK : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_LOAD_MIP_PCK(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_LOAD_MIP_PCK();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 16;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_LOAD_MIP_PCK

class Inst_MIMG__IMAGE_LOAD_MIP_PCK_SGN : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_LOAD_MIP_PCK_SGN(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_LOAD_MIP_PCK_SGN();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 16;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_LOAD_MIP_PCK_SGN

class Inst_MIMG__IMAGE_STORE : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_STORE(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_STORE();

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
            case 0: // vgpr_d
                return 16;
            case 1: // vgpr_a
                return 16;
            case 2: // sgpr_r
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_STORE

class Inst_MIMG__IMAGE_STORE_MIP : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_STORE_MIP(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_STORE_MIP();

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
            case 0: // vgpr_d
                return 16;
            case 1: // vgpr_a
                return 16;
            case 2: // sgpr_r
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_STORE_MIP

class Inst_MIMG__IMAGE_STORE_PCK : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_STORE_PCK(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_STORE_PCK();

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
            case 0: // vgpr_d
                return 16;
            case 1: // vgpr_a
                return 16;
            case 2: // sgpr_r
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_STORE_PCK

class Inst_MIMG__IMAGE_STORE_MIP_PCK : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_STORE_MIP_PCK(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_STORE_MIP_PCK();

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
            case 0: // vgpr_d
                return 16;
            case 1: // vgpr_a
                return 16;
            case 2: // sgpr_r
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_STORE_MIP_PCK

class Inst_MIMG__IMAGE_GET_RESINFO : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GET_RESINFO(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GET_RESINFO();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 16;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GET_RESINFO

class Inst_MIMG__IMAGE_ATOMIC_SWAP : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_SWAP(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_SWAP();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_SWAP

class Inst_MIMG__IMAGE_ATOMIC_CMPSWAP : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_CMPSWAP(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_CMPSWAP();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_CMPSWAP

class Inst_MIMG__IMAGE_ATOMIC_ADD : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_ADD(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_ADD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_ADD

class Inst_MIMG__IMAGE_ATOMIC_SUB : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_SUB(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_SUB();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_SUB

class Inst_MIMG__IMAGE_ATOMIC_SMIN : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_SMIN(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_SMIN();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_SMIN

class Inst_MIMG__IMAGE_ATOMIC_UMIN : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_UMIN(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_UMIN();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_UMIN

class Inst_MIMG__IMAGE_ATOMIC_SMAX : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_SMAX(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_SMAX();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_SMAX

class Inst_MIMG__IMAGE_ATOMIC_UMAX : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_UMAX(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_UMAX();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_UMAX

class Inst_MIMG__IMAGE_ATOMIC_AND : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_AND(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_AND();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_AND

class Inst_MIMG__IMAGE_ATOMIC_OR : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_OR(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_OR();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_OR

class Inst_MIMG__IMAGE_ATOMIC_XOR : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_XOR(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_XOR();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_XOR

class Inst_MIMG__IMAGE_ATOMIC_INC : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_INC(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_INC();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_INC

class Inst_MIMG__IMAGE_ATOMIC_DEC : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_ATOMIC_DEC(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_ATOMIC_DEC();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 32;
            case 1: // sgpr_r
                return 32;
            case 2: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_ATOMIC_DEC

class Inst_MIMG__IMAGE_SAMPLE : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE

class Inst_MIMG__IMAGE_SAMPLE_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_CL

class Inst_MIMG__IMAGE_SAMPLE_D : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_D(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_D();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_D

class Inst_MIMG__IMAGE_SAMPLE_D_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_D_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_D_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_D_CL

class Inst_MIMG__IMAGE_SAMPLE_L : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_L(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_L();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_L

class Inst_MIMG__IMAGE_SAMPLE_B : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_B(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_B();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_B

class Inst_MIMG__IMAGE_SAMPLE_B_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_B_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_B_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_B_CL

class Inst_MIMG__IMAGE_SAMPLE_LZ : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_LZ(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_LZ();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_LZ

class Inst_MIMG__IMAGE_SAMPLE_C : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C

class Inst_MIMG__IMAGE_SAMPLE_C_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_CL

class Inst_MIMG__IMAGE_SAMPLE_C_D : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_D(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_D();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_D

class Inst_MIMG__IMAGE_SAMPLE_C_D_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_D_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_D_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_D_CL

class Inst_MIMG__IMAGE_SAMPLE_C_L : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_L(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_L();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_L

class Inst_MIMG__IMAGE_SAMPLE_C_B : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_B(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_B();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_B

class Inst_MIMG__IMAGE_SAMPLE_C_B_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_B_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_B_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_B_CL

class Inst_MIMG__IMAGE_SAMPLE_C_LZ : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_LZ(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_LZ();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_LZ

class Inst_MIMG__IMAGE_SAMPLE_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_O

class Inst_MIMG__IMAGE_SAMPLE_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_CL_O

class Inst_MIMG__IMAGE_SAMPLE_D_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_D_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_D_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_D_O

class Inst_MIMG__IMAGE_SAMPLE_D_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_D_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_D_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_D_CL_O

class Inst_MIMG__IMAGE_SAMPLE_L_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_L_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_L_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_L_O

class Inst_MIMG__IMAGE_SAMPLE_B_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_B_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_B_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_B_O

class Inst_MIMG__IMAGE_SAMPLE_B_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_B_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_B_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_B_CL_O

class Inst_MIMG__IMAGE_SAMPLE_LZ_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_LZ_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_LZ_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_LZ_O

class Inst_MIMG__IMAGE_SAMPLE_C_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_O

class Inst_MIMG__IMAGE_SAMPLE_C_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_CL_O

class Inst_MIMG__IMAGE_SAMPLE_C_D_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_D_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_D_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_D_O

class Inst_MIMG__IMAGE_SAMPLE_C_D_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_D_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_D_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_D_CL_O

class Inst_MIMG__IMAGE_SAMPLE_C_L_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_L_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_L_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_L_O

class Inst_MIMG__IMAGE_SAMPLE_C_B_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_B_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_B_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_B_O

class Inst_MIMG__IMAGE_SAMPLE_C_B_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_B_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_B_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_B_CL_O

class Inst_MIMG__IMAGE_SAMPLE_C_LZ_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_LZ_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_LZ_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_LZ_O

class Inst_MIMG__IMAGE_GATHER4 : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4

class Inst_MIMG__IMAGE_GATHER4_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_CL

class Inst_MIMG__IMAGE_GATHER4_L : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_L(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_L();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_L

class Inst_MIMG__IMAGE_GATHER4_B : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_B(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_B();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_B

class Inst_MIMG__IMAGE_GATHER4_B_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_B_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_B_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_B_CL

class Inst_MIMG__IMAGE_GATHER4_LZ : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_LZ(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_LZ();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_LZ

class Inst_MIMG__IMAGE_GATHER4_C : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C

class Inst_MIMG__IMAGE_GATHER4_C_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_CL

class Inst_MIMG__IMAGE_GATHER4_C_L : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_L(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_L();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_L

class Inst_MIMG__IMAGE_GATHER4_C_B : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_B(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_B();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_B

class Inst_MIMG__IMAGE_GATHER4_C_B_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_B_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_B_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_B_CL

class Inst_MIMG__IMAGE_GATHER4_C_LZ : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_LZ(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_LZ();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_LZ

class Inst_MIMG__IMAGE_GATHER4_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_O

class Inst_MIMG__IMAGE_GATHER4_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_CL_O

class Inst_MIMG__IMAGE_GATHER4_L_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_L_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_L_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_L_O

class Inst_MIMG__IMAGE_GATHER4_B_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_B_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_B_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_B_O

class Inst_MIMG__IMAGE_GATHER4_B_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_B_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_B_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_B_CL_O

class Inst_MIMG__IMAGE_GATHER4_LZ_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_LZ_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_LZ_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_LZ_O

class Inst_MIMG__IMAGE_GATHER4_C_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_O

class Inst_MIMG__IMAGE_GATHER4_C_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_CL_O

class Inst_MIMG__IMAGE_GATHER4_C_L_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_L_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_L_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_L_O

class Inst_MIMG__IMAGE_GATHER4_C_B_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_B_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_B_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_B_O

class Inst_MIMG__IMAGE_GATHER4_C_B_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_B_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_B_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_B_CL_O

class Inst_MIMG__IMAGE_GATHER4_C_LZ_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GATHER4_C_LZ_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GATHER4_C_LZ_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GATHER4_C_LZ_O

class Inst_MIMG__IMAGE_GET_LOD : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_GET_LOD(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_GET_LOD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_GET_LOD

class Inst_MIMG__IMAGE_SAMPLE_CD : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_CD(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_CD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_CD

class Inst_MIMG__IMAGE_SAMPLE_CD_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_CD_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_CD_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_CD_CL

class Inst_MIMG__IMAGE_SAMPLE_C_CD : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_CD(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_CD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_CD

class Inst_MIMG__IMAGE_SAMPLE_C_CD_CL : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_CD_CL(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_CD_CL();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_CD_CL

class Inst_MIMG__IMAGE_SAMPLE_CD_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_CD_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_CD_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_CD_O

class Inst_MIMG__IMAGE_SAMPLE_CD_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_CD_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_CD_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_CD_CL_O

class Inst_MIMG__IMAGE_SAMPLE_C_CD_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_CD_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_CD_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_CD_O

class Inst_MIMG__IMAGE_SAMPLE_C_CD_CL_O : public Inst_MIMG
{
  public:
    Inst_MIMG__IMAGE_SAMPLE_C_CD_CL_O(InFmt_MIMG *);
    ~Inst_MIMG__IMAGE_SAMPLE_C_CD_CL_O();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 1: // sgpr_r
                return 32;
            case 2: // sgpr_s
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MIMG__IMAGE_SAMPLE_C_CD_CL_O

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_VEGA_INSTS_MIMG_HH__
