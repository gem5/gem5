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

#ifndef __ARCH_AMDGPU_VEGA_INSTS_SOP1_HH__
#define __ARCH_AMDGPU_VEGA_INSTS_SOP1_HH__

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

class Inst_SOP1__S_MOV_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_MOV_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_MOV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_MOV_B32

class Inst_SOP1__S_MOV_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_MOV_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_MOV_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_MOV_B64

class Inst_SOP1__S_CMOV_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_CMOV_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_CMOV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_CMOV_B32

class Inst_SOP1__S_CMOV_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_CMOV_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_CMOV_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_CMOV_B64

class Inst_SOP1__S_NOT_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_NOT_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_NOT_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_NOT_B32

class Inst_SOP1__S_NOT_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_NOT_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_NOT_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_NOT_B64

class Inst_SOP1__S_WQM_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_WQM_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_WQM_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_WQM_B32

class Inst_SOP1__S_WQM_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_WQM_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_WQM_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_WQM_B64

class Inst_SOP1__S_BREV_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BREV_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_BREV_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BREV_B32

class Inst_SOP1__S_BREV_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BREV_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_BREV_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BREV_B64

class Inst_SOP1__S_BCNT0_I32_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BCNT0_I32_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_BCNT0_I32_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BCNT0_I32_B32

class Inst_SOP1__S_BCNT0_I32_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BCNT0_I32_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_BCNT0_I32_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BCNT0_I32_B64

class Inst_SOP1__S_BCNT1_I32_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BCNT1_I32_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_BCNT1_I32_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BCNT1_I32_B32

class Inst_SOP1__S_BCNT1_I32_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BCNT1_I32_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_BCNT1_I32_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BCNT1_I32_B64

class Inst_SOP1__S_FF0_I32_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_FF0_I32_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_FF0_I32_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_FF0_I32_B32

class Inst_SOP1__S_FF0_I32_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_FF0_I32_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_FF0_I32_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_FF0_I32_B64

class Inst_SOP1__S_FF1_I32_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_FF1_I32_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_FF1_I32_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_FF1_I32_B32

class Inst_SOP1__S_FF1_I32_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_FF1_I32_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_FF1_I32_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_FF1_I32_B64

class Inst_SOP1__S_FLBIT_I32_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_FLBIT_I32_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_FLBIT_I32_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_FLBIT_I32_B32

class Inst_SOP1__S_FLBIT_I32_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_FLBIT_I32_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_FLBIT_I32_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_FLBIT_I32_B64

class Inst_SOP1__S_FLBIT_I32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_FLBIT_I32(InFmt_SOP1 *);
    ~Inst_SOP1__S_FLBIT_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_FLBIT_I32

class Inst_SOP1__S_FLBIT_I32_I64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_FLBIT_I32_I64(InFmt_SOP1 *);
    ~Inst_SOP1__S_FLBIT_I32_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_FLBIT_I32_I64

class Inst_SOP1__S_SEXT_I32_I8 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_SEXT_I32_I8(InFmt_SOP1 *);
    ~Inst_SOP1__S_SEXT_I32_I8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_SEXT_I32_I8

class Inst_SOP1__S_SEXT_I32_I16 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_SEXT_I32_I16(InFmt_SOP1 *);
    ~Inst_SOP1__S_SEXT_I32_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_SEXT_I32_I16

class Inst_SOP1__S_BITSET0_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BITSET0_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_BITSET0_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BITSET0_B32

class Inst_SOP1__S_BITSET0_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BITSET0_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_BITSET0_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BITSET0_B64

class Inst_SOP1__S_BITSET1_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BITSET1_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_BITSET1_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BITSET1_B32

class Inst_SOP1__S_BITSET1_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_BITSET1_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_BITSET1_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_BITSET1_B64

class Inst_SOP1__S_GETPC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_GETPC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_GETPC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_GETPC_B64

class Inst_SOP1__S_SETPC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_SETPC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_SETPC_B64();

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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_SETPC_B64

class Inst_SOP1__S_SWAPPC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_SWAPPC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_SWAPPC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_SWAPPC_B64

class Inst_SOP1__S_RFE_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_RFE_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_RFE_B64();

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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_RFE_B64

class Inst_SOP1__S_AND_SAVEEXEC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_AND_SAVEEXEC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_AND_SAVEEXEC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_AND_SAVEEXEC_B64

class Inst_SOP1__S_OR_SAVEEXEC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_OR_SAVEEXEC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_OR_SAVEEXEC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_OR_SAVEEXEC_B64

class Inst_SOP1__S_XOR_SAVEEXEC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_XOR_SAVEEXEC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_XOR_SAVEEXEC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_XOR_SAVEEXEC_B64

class Inst_SOP1__S_ANDN2_SAVEEXEC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_ANDN2_SAVEEXEC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_ANDN2_SAVEEXEC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_ANDN2_SAVEEXEC_B64

class Inst_SOP1__S_ORN2_SAVEEXEC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_ORN2_SAVEEXEC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_ORN2_SAVEEXEC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_ORN2_SAVEEXEC_B64

class Inst_SOP1__S_NAND_SAVEEXEC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_NAND_SAVEEXEC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_NAND_SAVEEXEC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_NAND_SAVEEXEC_B64

class Inst_SOP1__S_NOR_SAVEEXEC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_NOR_SAVEEXEC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_NOR_SAVEEXEC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_NOR_SAVEEXEC_B64

class Inst_SOP1__S_XNOR_SAVEEXEC_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_XNOR_SAVEEXEC_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_XNOR_SAVEEXEC_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_XNOR_SAVEEXEC_B64

class Inst_SOP1__S_QUADMASK_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_QUADMASK_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_QUADMASK_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_QUADMASK_B32

class Inst_SOP1__S_QUADMASK_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_QUADMASK_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_QUADMASK_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_QUADMASK_B64

class Inst_SOP1__S_MOVRELS_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_MOVRELS_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_MOVRELS_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_MOVRELS_B32

class Inst_SOP1__S_MOVRELS_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_MOVRELS_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_MOVRELS_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // sdst
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_MOVRELS_B64

class Inst_SOP1__S_MOVRELD_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_MOVRELD_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_MOVRELD_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_MOVRELD_B32

class Inst_SOP1__S_MOVRELD_B64 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_MOVRELD_B64(InFmt_SOP1 *);
    ~Inst_SOP1__S_MOVRELD_B64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 8;
            case 1: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_MOVRELD_B64

class Inst_SOP1__S_CBRANCH_JOIN : public Inst_SOP1
{
  public:
    Inst_SOP1__S_CBRANCH_JOIN(InFmt_SOP1 *);
    ~Inst_SOP1__S_CBRANCH_JOIN();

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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_CBRANCH_JOIN

class Inst_SOP1__S_ABS_I32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_ABS_I32(InFmt_SOP1 *);
    ~Inst_SOP1__S_ABS_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_ABS_I32

class Inst_SOP1__S_MOV_FED_B32 : public Inst_SOP1
{
  public:
    Inst_SOP1__S_MOV_FED_B32(InFmt_SOP1 *);
    ~Inst_SOP1__S_MOV_FED_B32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_MOV_FED_B32

class Inst_SOP1__S_SET_GPR_IDX_IDX : public Inst_SOP1
{
  public:
    Inst_SOP1__S_SET_GPR_IDX_IDX(InFmt_SOP1 *);
    ~Inst_SOP1__S_SET_GPR_IDX_IDX();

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
            case 0: // ssrc
                return 4;
            case 1: // sdst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOP1__S_SET_GPR_IDX_IDX

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_VEGA_INSTS_SOP1_HH__
