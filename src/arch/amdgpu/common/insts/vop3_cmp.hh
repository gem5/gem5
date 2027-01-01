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

#ifndef __ARCH_AMDGPU_COMMON_INSTS_VOP3_CMP_HH__
#define __ARCH_AMDGPU_COMMON_INSTS_VOP3_CMP_HH__

#include <cstddef>
#include <type_traits>

#include "arch/amdgpu/common/insts/aliases.hh"
#include "arch/amdgpu/operand.hh"
#include "debug/VEGA.hh"

namespace gem5
{

namespace AMDGPU
{

class Inst_VOP3__V_CMP_CLASS_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_CLASS_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_CLASS_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_CLASS_F32

class Inst_VOP3__V_CMPX_CLASS_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_CLASS_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_CLASS_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_CLASS_F32

class Inst_VOP3__V_CMP_CLASS_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_CLASS_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_CLASS_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_CLASS_F64

class Inst_VOP3__V_CMPX_CLASS_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_CLASS_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_CLASS_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_CLASS_F64

class Inst_VOP3__V_CMP_CLASS_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_CLASS_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_CLASS_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_CLASS_F16

class Inst_VOP3__V_CMPX_CLASS_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_CLASS_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_CLASS_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_CLASS_F16

class Inst_VOP3__V_CMP_F_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_F_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_F_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_F_F16

class Inst_VOP3__V_CMP_LT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LT_F16

class Inst_VOP3__V_CMP_EQ_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_EQ_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_EQ_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_EQ_F16

class Inst_VOP3__V_CMP_LE_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LE_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LE_F16

class Inst_VOP3__V_CMP_GT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GT_F16

class Inst_VOP3__V_CMP_LG_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LG_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LG_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LG_F16

class Inst_VOP3__V_CMP_GE_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GE_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GE_F16

class Inst_VOP3__V_CMP_O_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_O_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_O_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_O_F16

class Inst_VOP3__V_CMP_U_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_U_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_U_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_U_F16

class Inst_VOP3__V_CMP_NGE_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NGE_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NGE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NGE_F16

class Inst_VOP3__V_CMP_NLG_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NLG_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NLG_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NLG_F16

class Inst_VOP3__V_CMP_NGT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NGT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NGT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NGT_F16

class Inst_VOP3__V_CMP_NLE_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NLE_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NLE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NLE_F16

class Inst_VOP3__V_CMP_NEQ_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NEQ_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NEQ_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NEQ_F16

class Inst_VOP3__V_CMP_NLT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NLT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NLT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NLT_F16

class Inst_VOP3__V_CMP_TRU_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_TRU_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_TRU_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_TRU_F16

class Inst_VOP3__V_CMPX_F_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_F_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_F_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_F_F16

class Inst_VOP3__V_CMPX_LT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LT_F16

class Inst_VOP3__V_CMPX_EQ_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_EQ_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_EQ_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_EQ_F16

class Inst_VOP3__V_CMPX_LE_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LE_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LE_F16

class Inst_VOP3__V_CMPX_GT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GT_F16

class Inst_VOP3__V_CMPX_LG_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LG_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LG_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LG_F16

class Inst_VOP3__V_CMPX_GE_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GE_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GE_F16

class Inst_VOP3__V_CMPX_O_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_O_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_O_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_O_F16

class Inst_VOP3__V_CMPX_U_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_U_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_U_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_U_F16

class Inst_VOP3__V_CMPX_NGE_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NGE_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NGE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NGE_F16

class Inst_VOP3__V_CMPX_NLG_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NLG_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NLG_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NLG_F16

class Inst_VOP3__V_CMPX_NGT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NGT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NGT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NGT_F16

class Inst_VOP3__V_CMPX_NLE_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NLE_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NLE_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NLE_F16

class Inst_VOP3__V_CMPX_NEQ_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NEQ_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NEQ_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NEQ_F16

class Inst_VOP3__V_CMPX_NLT_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NLT_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NLT_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NLT_F16

class Inst_VOP3__V_CMPX_TRU_F16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_TRU_F16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_TRU_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_TRU_F16

class Inst_VOP3__V_CMP_F_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_F_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_F_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_F_F32

class Inst_VOP3__V_CMP_LT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LT_F32

class Inst_VOP3__V_CMP_EQ_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_EQ_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_EQ_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_EQ_F32

class Inst_VOP3__V_CMP_LE_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LE_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LE_F32

class Inst_VOP3__V_CMP_GT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GT_F32

class Inst_VOP3__V_CMP_LG_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LG_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LG_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LG_F32

class Inst_VOP3__V_CMP_GE_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GE_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GE_F32

class Inst_VOP3__V_CMP_O_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_O_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_O_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_O_F32

class Inst_VOP3__V_CMP_U_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_U_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_U_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_U_F32

class Inst_VOP3__V_CMP_NGE_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NGE_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NGE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NGE_F32

class Inst_VOP3__V_CMP_NLG_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NLG_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NLG_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NLG_F32

class Inst_VOP3__V_CMP_NGT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NGT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NGT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NGT_F32

class Inst_VOP3__V_CMP_NLE_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NLE_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NLE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NLE_F32

class Inst_VOP3__V_CMP_NEQ_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NEQ_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NEQ_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NEQ_F32

class Inst_VOP3__V_CMP_NLT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NLT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NLT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NLT_F32

class Inst_VOP3__V_CMP_TRU_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_TRU_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_TRU_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_TRU_F32

class Inst_VOP3__V_CMPX_F_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_F_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_F_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_F_F32

class Inst_VOP3__V_CMPX_LT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LT_F32

class Inst_VOP3__V_CMPX_EQ_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_EQ_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_EQ_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_EQ_F32

class Inst_VOP3__V_CMPX_LE_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LE_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LE_F32

class Inst_VOP3__V_CMPX_GT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GT_F32

class Inst_VOP3__V_CMPX_LG_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LG_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LG_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LG_F32

class Inst_VOP3__V_CMPX_GE_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GE_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GE_F32

class Inst_VOP3__V_CMPX_O_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_O_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_O_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_O_F32

class Inst_VOP3__V_CMPX_U_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_U_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_U_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_U_F32

class Inst_VOP3__V_CMPX_NGE_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NGE_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NGE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NGE_F32

class Inst_VOP3__V_CMPX_NLG_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NLG_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NLG_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NLG_F32

class Inst_VOP3__V_CMPX_NGT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NGT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NGT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NGT_F32

class Inst_VOP3__V_CMPX_NLE_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NLE_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NLE_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NLE_F32

class Inst_VOP3__V_CMPX_NEQ_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NEQ_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NEQ_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NEQ_F32

class Inst_VOP3__V_CMPX_NLT_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NLT_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NLT_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NLT_F32

class Inst_VOP3__V_CMPX_TRU_F32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_TRU_F32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_TRU_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_TRU_F32

class Inst_VOP3__V_CMP_F_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_F_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_F_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_F_F64

class Inst_VOP3__V_CMP_LT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LT_F64

class Inst_VOP3__V_CMP_EQ_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_EQ_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_EQ_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_EQ_F64

class Inst_VOP3__V_CMP_LE_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LE_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LE_F64

class Inst_VOP3__V_CMP_GT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GT_F64

class Inst_VOP3__V_CMP_LG_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LG_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LG_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LG_F64

class Inst_VOP3__V_CMP_GE_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GE_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GE_F64

class Inst_VOP3__V_CMP_O_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_O_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_O_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_O_F64

class Inst_VOP3__V_CMP_U_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_U_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_U_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_U_F64

class Inst_VOP3__V_CMP_NGE_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NGE_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NGE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NGE_F64

class Inst_VOP3__V_CMP_NLG_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NLG_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NLG_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NLG_F64

class Inst_VOP3__V_CMP_NGT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NGT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NGT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NGT_F64

class Inst_VOP3__V_CMP_NLE_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NLE_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NLE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NLE_F64

class Inst_VOP3__V_CMP_NEQ_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NEQ_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NEQ_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NEQ_F64

class Inst_VOP3__V_CMP_NLT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NLT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NLT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NLT_F64

class Inst_VOP3__V_CMP_TRU_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_TRU_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_TRU_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_TRU_F64

class Inst_VOP3__V_CMPX_F_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_F_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_F_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_F_F64

class Inst_VOP3__V_CMPX_LT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LT_F64

class Inst_VOP3__V_CMPX_EQ_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_EQ_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_EQ_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_EQ_F64

class Inst_VOP3__V_CMPX_LE_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LE_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LE_F64

class Inst_VOP3__V_CMPX_GT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GT_F64

class Inst_VOP3__V_CMPX_LG_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LG_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LG_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LG_F64

class Inst_VOP3__V_CMPX_GE_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GE_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GE_F64

class Inst_VOP3__V_CMPX_O_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_O_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_O_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_O_F64

class Inst_VOP3__V_CMPX_U_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_U_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_U_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_U_F64

class Inst_VOP3__V_CMPX_NGE_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NGE_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NGE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NGE_F64

class Inst_VOP3__V_CMPX_NLG_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NLG_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NLG_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NLG_F64

class Inst_VOP3__V_CMPX_NGT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NGT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NGT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NGT_F64

class Inst_VOP3__V_CMPX_NLE_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NLE_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NLE_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NLE_F64

class Inst_VOP3__V_CMPX_NEQ_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NEQ_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NEQ_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NEQ_F64

class Inst_VOP3__V_CMPX_NLT_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NLT_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NLT_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NLT_F64

class Inst_VOP3__V_CMPX_TRU_F64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_TRU_F64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_TRU_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_TRU_F64

class Inst_VOP3__V_CMP_F_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_F_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_F_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_F_I16

class Inst_VOP3__V_CMP_LT_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LT_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LT_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LT_I16

class Inst_VOP3__V_CMP_EQ_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_EQ_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_EQ_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_EQ_I16

class Inst_VOP3__V_CMP_LE_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LE_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LE_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LE_I16

class Inst_VOP3__V_CMP_GT_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GT_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GT_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GT_I16

class Inst_VOP3__V_CMP_NE_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NE_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NE_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NE_I16

class Inst_VOP3__V_CMP_GE_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GE_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GE_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GE_I16

class Inst_VOP3__V_CMP_T_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_T_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_T_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_T_I16

class Inst_VOP3__V_CMP_F_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_F_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_F_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_F_U16

class Inst_VOP3__V_CMP_LT_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LT_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LT_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LT_U16

class Inst_VOP3__V_CMP_EQ_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_EQ_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_EQ_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_EQ_U16

class Inst_VOP3__V_CMP_LE_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LE_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LE_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LE_U16

class Inst_VOP3__V_CMP_GT_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GT_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GT_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GT_U16

class Inst_VOP3__V_CMP_NE_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NE_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NE_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NE_U16

class Inst_VOP3__V_CMP_GE_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GE_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GE_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GE_U16

class Inst_VOP3__V_CMP_T_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_T_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_T_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_T_U16

class Inst_VOP3__V_CMPX_F_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_F_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_F_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_F_I16

class Inst_VOP3__V_CMPX_LT_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LT_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LT_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LT_I16

class Inst_VOP3__V_CMPX_EQ_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_EQ_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_EQ_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_EQ_I16

class Inst_VOP3__V_CMPX_LE_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LE_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LE_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LE_I16

class Inst_VOP3__V_CMPX_GT_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GT_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GT_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GT_I16

class Inst_VOP3__V_CMPX_NE_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NE_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NE_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NE_I16

class Inst_VOP3__V_CMPX_GE_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GE_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GE_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GE_I16

class Inst_VOP3__V_CMPX_T_I16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_T_I16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_T_I16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_T_I16

class Inst_VOP3__V_CMPX_F_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_F_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_F_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_F_U16

class Inst_VOP3__V_CMPX_LT_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LT_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LT_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LT_U16

class Inst_VOP3__V_CMPX_EQ_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_EQ_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_EQ_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_EQ_U16

class Inst_VOP3__V_CMPX_LE_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LE_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LE_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LE_U16

class Inst_VOP3__V_CMPX_GT_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GT_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GT_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GT_U16

class Inst_VOP3__V_CMPX_NE_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NE_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NE_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NE_U16

class Inst_VOP3__V_CMPX_GE_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GE_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GE_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GE_U16

class Inst_VOP3__V_CMPX_T_U16 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_T_U16(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_T_U16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_T_U16

class Inst_VOP3__V_CMP_F_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_F_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_F_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_F_I32

class Inst_VOP3__V_CMP_LT_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LT_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LT_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LT_I32

class Inst_VOP3__V_CMP_EQ_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_EQ_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_EQ_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_EQ_I32

class Inst_VOP3__V_CMP_LE_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LE_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LE_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LE_I32

class Inst_VOP3__V_CMP_GT_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GT_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GT_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GT_I32

class Inst_VOP3__V_CMP_NE_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NE_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NE_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NE_I32

class Inst_VOP3__V_CMP_GE_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GE_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GE_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GE_I32

class Inst_VOP3__V_CMP_T_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_T_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_T_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_T_I32

class Inst_VOP3__V_CMP_F_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_F_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_F_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_F_U32

class Inst_VOP3__V_CMP_LT_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LT_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LT_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LT_U32

class Inst_VOP3__V_CMP_EQ_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_EQ_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_EQ_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_EQ_U32

class Inst_VOP3__V_CMP_LE_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LE_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LE_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LE_U32

class Inst_VOP3__V_CMP_GT_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GT_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GT_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GT_U32

class Inst_VOP3__V_CMP_NE_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NE_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NE_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NE_U32

class Inst_VOP3__V_CMP_GE_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GE_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GE_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GE_U32

class Inst_VOP3__V_CMP_T_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_T_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_T_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_T_U32

class Inst_VOP3__V_CMPX_F_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_F_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_F_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_F_I32

class Inst_VOP3__V_CMPX_LT_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LT_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LT_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LT_I32

class Inst_VOP3__V_CMPX_EQ_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_EQ_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_EQ_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_EQ_I32

class Inst_VOP3__V_CMPX_LE_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LE_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LE_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LE_I32

class Inst_VOP3__V_CMPX_GT_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GT_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GT_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GT_I32

class Inst_VOP3__V_CMPX_NE_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NE_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NE_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NE_I32

class Inst_VOP3__V_CMPX_GE_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GE_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GE_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GE_I32

class Inst_VOP3__V_CMPX_T_I32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_T_I32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_T_I32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_T_I32

class Inst_VOP3__V_CMPX_F_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_F_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_F_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_F_U32

class Inst_VOP3__V_CMPX_LT_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LT_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LT_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LT_U32

class Inst_VOP3__V_CMPX_EQ_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_EQ_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_EQ_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_EQ_U32

class Inst_VOP3__V_CMPX_LE_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LE_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LE_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LE_U32

class Inst_VOP3__V_CMPX_GT_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GT_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GT_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GT_U32

class Inst_VOP3__V_CMPX_NE_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NE_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NE_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NE_U32

class Inst_VOP3__V_CMPX_GE_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GE_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GE_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GE_U32

class Inst_VOP3__V_CMPX_T_U32 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_T_U32(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_T_U32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_T_U32

class Inst_VOP3__V_CMP_F_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_F_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_F_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_F_I64

class Inst_VOP3__V_CMP_LT_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LT_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LT_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LT_I64

class Inst_VOP3__V_CMP_EQ_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_EQ_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_EQ_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_EQ_I64

class Inst_VOP3__V_CMP_LE_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LE_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LE_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LE_I64

class Inst_VOP3__V_CMP_GT_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GT_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GT_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GT_I64

class Inst_VOP3__V_CMP_NE_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NE_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NE_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NE_I64

class Inst_VOP3__V_CMP_GE_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GE_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GE_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GE_I64

class Inst_VOP3__V_CMP_T_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_T_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_T_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_T_I64

class Inst_VOP3__V_CMP_F_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_F_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_F_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_F_U64

class Inst_VOP3__V_CMP_LT_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LT_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LT_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LT_U64

class Inst_VOP3__V_CMP_EQ_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_EQ_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_EQ_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_EQ_U64

class Inst_VOP3__V_CMP_LE_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_LE_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_LE_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_LE_U64

class Inst_VOP3__V_CMP_GT_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GT_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GT_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GT_U64

class Inst_VOP3__V_CMP_NE_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_NE_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_NE_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_NE_U64

class Inst_VOP3__V_CMP_GE_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_GE_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_GE_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_GE_U64

class Inst_VOP3__V_CMP_T_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMP_T_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMP_T_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMP_T_U64

class Inst_VOP3__V_CMPX_F_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_F_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_F_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_F_I64

class Inst_VOP3__V_CMPX_LT_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LT_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LT_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LT_I64

class Inst_VOP3__V_CMPX_EQ_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_EQ_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_EQ_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_EQ_I64

class Inst_VOP3__V_CMPX_LE_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LE_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LE_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LE_I64

class Inst_VOP3__V_CMPX_GT_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GT_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GT_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GT_I64

class Inst_VOP3__V_CMPX_NE_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NE_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NE_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NE_I64

class Inst_VOP3__V_CMPX_GE_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GE_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GE_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GE_I64

class Inst_VOP3__V_CMPX_T_I64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_T_I64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_T_I64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_T_I64

class Inst_VOP3__V_CMPX_F_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_F_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_F_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_F_U64

class Inst_VOP3__V_CMPX_LT_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LT_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LT_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LT_U64

class Inst_VOP3__V_CMPX_EQ_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_EQ_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_EQ_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_EQ_U64

class Inst_VOP3__V_CMPX_LE_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_LE_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_LE_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_LE_U64

class Inst_VOP3__V_CMPX_GT_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GT_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GT_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GT_U64

class Inst_VOP3__V_CMPX_NE_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_NE_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_NE_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_NE_U64

class Inst_VOP3__V_CMPX_GE_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_GE_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_GE_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_GE_U64

class Inst_VOP3__V_CMPX_T_U64 : public Inst_VOP3A
{
  public:
    Inst_VOP3__V_CMPX_T_U64(InFmt_VOP3A *);
    ~Inst_VOP3__V_CMPX_T_U64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 2: // sdst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_VOP3__V_CMPX_T_U64

} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_COMMON_INSTS_VOP3_CMP_HH__
