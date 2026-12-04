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

#ifndef __ARCH_AMDGPU_COMMON_INSTS_SMEM_HH__
#define __ARCH_AMDGPU_COMMON_INSTS_SMEM_HH__

#include <cstddef>
#include <type_traits>

#include "arch/amdgpu/common/insts/aliases.hh"
#include "arch/amdgpu/operand.hh"
#include "debug/VEGA.hh"

namespace gem5
{

namespace AMDGPU
{

class Inst_SMEM__S_LOAD_DWORD : public Inst_SMEM
{
  public:
    Inst_SMEM__S_LOAD_DWORD(InFmt_SMEM *);
    ~Inst_SMEM__S_LOAD_DWORD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 8;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_LOAD_DWORD

class Inst_SMEM__S_LOAD_DWORDX2 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_LOAD_DWORDX2(InFmt_SMEM *);
    ~Inst_SMEM__S_LOAD_DWORDX2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 8;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_LOAD_DWORDX2

class Inst_SMEM__S_LOAD_DWORDX4 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_LOAD_DWORDX4(InFmt_SMEM *);
    ~Inst_SMEM__S_LOAD_DWORDX4();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 8;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_LOAD_DWORDX4

class Inst_SMEM__S_LOAD_DWORDX8 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_LOAD_DWORDX8(InFmt_SMEM *);
    ~Inst_SMEM__S_LOAD_DWORDX8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 8;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_LOAD_DWORDX8

class Inst_SMEM__S_LOAD_DWORDX16 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_LOAD_DWORDX16(InFmt_SMEM *);
    ~Inst_SMEM__S_LOAD_DWORDX16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 8;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 64;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_LOAD_DWORDX16

class Inst_SMEM__S_BUFFER_LOAD_DWORD : public Inst_SMEM
{
  public:
    Inst_SMEM__S_BUFFER_LOAD_DWORD(InFmt_SMEM *);
    ~Inst_SMEM__S_BUFFER_LOAD_DWORD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 16;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_BUFFER_LOAD_DWORD

class Inst_SMEM__S_BUFFER_LOAD_DWORDX2 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_BUFFER_LOAD_DWORDX2(InFmt_SMEM *);
    ~Inst_SMEM__S_BUFFER_LOAD_DWORDX2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 16;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_BUFFER_LOAD_DWORDX2

class Inst_SMEM__S_BUFFER_LOAD_DWORDX4 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_BUFFER_LOAD_DWORDX4(InFmt_SMEM *);
    ~Inst_SMEM__S_BUFFER_LOAD_DWORDX4();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 16;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_BUFFER_LOAD_DWORDX4

class Inst_SMEM__S_BUFFER_LOAD_DWORDX8 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_BUFFER_LOAD_DWORDX8(InFmt_SMEM *);
    ~Inst_SMEM__S_BUFFER_LOAD_DWORDX8();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 16;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_BUFFER_LOAD_DWORDX8

class Inst_SMEM__S_BUFFER_LOAD_DWORDX16 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_BUFFER_LOAD_DWORDX16(InFmt_SMEM *);
    ~Inst_SMEM__S_BUFFER_LOAD_DWORDX16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // sgpr_base
                return 16;
            case 1: // offset
                return 4;
            case 2: // sgpr_dst
                return 64;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_BUFFER_LOAD_DWORDX16

class Inst_SMEM__S_STORE_DWORD : public Inst_SMEM
{
  public:
    Inst_SMEM__S_STORE_DWORD(InFmt_SMEM *);
    ~Inst_SMEM__S_STORE_DWORD();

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
            case 0: // sgpr_data
                return 4;
            case 1: // sgpr_base
                return 8;
            case 2: // offset
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_STORE_DWORD

class Inst_SMEM__S_STORE_DWORDX2 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_STORE_DWORDX2(InFmt_SMEM *);
    ~Inst_SMEM__S_STORE_DWORDX2();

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
            case 0: // sgpr_data
                return 8;
            case 1: // sgpr_base
                return 8;
            case 2: // offset
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_STORE_DWORDX2

class Inst_SMEM__S_STORE_DWORDX4 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_STORE_DWORDX4(InFmt_SMEM *);
    ~Inst_SMEM__S_STORE_DWORDX4();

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
            case 0: // sgpr_data
                return 16;
            case 1: // sgpr_base
                return 8;
            case 2: // offset
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_STORE_DWORDX4

class Inst_SMEM__S_BUFFER_STORE_DWORD : public Inst_SMEM
{
  public:
    Inst_SMEM__S_BUFFER_STORE_DWORD(InFmt_SMEM *);
    ~Inst_SMEM__S_BUFFER_STORE_DWORD();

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
            case 0: // sgpr_data
                return 4;
            case 1: // sgpr_base
                return 16;
            case 2: // offset
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_BUFFER_STORE_DWORD

class Inst_SMEM__S_BUFFER_STORE_DWORDX2 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_BUFFER_STORE_DWORDX2(InFmt_SMEM *);
    ~Inst_SMEM__S_BUFFER_STORE_DWORDX2();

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
            case 0: // sgpr_data
                return 8;
            case 1: // sgpr_base
                return 16;
            case 2: // offset
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_BUFFER_STORE_DWORDX2

class Inst_SMEM__S_BUFFER_STORE_DWORDX4 : public Inst_SMEM
{
  public:
    Inst_SMEM__S_BUFFER_STORE_DWORDX4(InFmt_SMEM *);
    ~Inst_SMEM__S_BUFFER_STORE_DWORDX4();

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
            case 0: // sgpr_data
                return 16;
            case 1: // sgpr_base
                return 16;
            case 2: // offset
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_SMEM__S_BUFFER_STORE_DWORDX4

class Inst_SMEM__S_DCACHE_INV : public Inst_SMEM
{
  public:
    Inst_SMEM__S_DCACHE_INV(InFmt_SMEM *);
    ~Inst_SMEM__S_DCACHE_INV();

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
}; // Inst_SMEM__S_DCACHE_INV

class Inst_SMEM__S_DCACHE_WB : public Inst_SMEM
{
  public:
    Inst_SMEM__S_DCACHE_WB(InFmt_SMEM *);
    ~Inst_SMEM__S_DCACHE_WB();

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
}; // Inst_SMEM__S_DCACHE_WB

class Inst_SMEM__S_DCACHE_INV_VOL : public Inst_SMEM
{
  public:
    Inst_SMEM__S_DCACHE_INV_VOL(InFmt_SMEM *);
    ~Inst_SMEM__S_DCACHE_INV_VOL();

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
}; // Inst_SMEM__S_DCACHE_INV_VOL

class Inst_SMEM__S_DCACHE_WB_VOL : public Inst_SMEM
{
  public:
    Inst_SMEM__S_DCACHE_WB_VOL(InFmt_SMEM *);
    ~Inst_SMEM__S_DCACHE_WB_VOL();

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
}; // Inst_SMEM__S_DCACHE_WB_VOL

class Inst_SMEM__S_MEMTIME : public Inst_SMEM
{
  public:
    Inst_SMEM__S_MEMTIME(InFmt_SMEM *);
    ~Inst_SMEM__S_MEMTIME();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // sgpr_dst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void initiateAcc(GPUDynInstPtr gpuDynInst) override;
    void completeAcc(GPUDynInstPtr gpuDynInst) override;
    void execute(GPUDynInstPtr) override;
}; // Inst_SMEM__S_MEMTIME

class Inst_SMEM__S_MEMREALTIME : public Inst_SMEM
{
  public:
    Inst_SMEM__S_MEMREALTIME(InFmt_SMEM *);
    ~Inst_SMEM__S_MEMREALTIME();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // sgpr_dst
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SMEM__S_MEMREALTIME

class Inst_SMEM__S_ATC_PROBE : public Inst_SMEM
{
  public:
    Inst_SMEM__S_ATC_PROBE(InFmt_SMEM *);
    ~Inst_SMEM__S_ATC_PROBE();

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
            case 0: // perm_rwx
                return 32;
            case 1: // sgpr_base
                return 8;
            case 2: // offset
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SMEM__S_ATC_PROBE

class Inst_SMEM__S_ATC_PROBE_BUFFER : public Inst_SMEM
{
  public:
    Inst_SMEM__S_ATC_PROBE_BUFFER(InFmt_SMEM *);
    ~Inst_SMEM__S_ATC_PROBE_BUFFER();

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
            case 0: // perm_rwx
                return 32;
            case 1: // sgpr_base
                return 16;
            case 2: // offset
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SMEM__S_ATC_PROBE_BUFFER

} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_COMMON_INSTS_SMEM_HH__
