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

#ifndef __ARCH_AMDGPU_COMMON_INSTS_FLAT_HH__
#define __ARCH_AMDGPU_COMMON_INSTS_FLAT_HH__

#include <cstddef>
#include <type_traits>

#include "arch/amdgpu/common/insts/aliases.hh"
#include "arch/amdgpu/operand.hh"
#include "debug/VEGA.hh"

namespace gem5
{

namespace AMDGPU
{

class Inst_FLAT__FLAT_LOAD_UBYTE : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_UBYTE(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_UBYTE();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 1 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_UBYTE

class Inst_FLAT__FLAT_LOAD_UBYTE_D16 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_UBYTE_D16(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_UBYTE_D16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 1 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_UBYTE_D16

class Inst_FLAT__FLAT_LOAD_UBYTE_D16_HI : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_UBYTE_D16_HI(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_UBYTE_D16_HI();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 1 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_UBYTE_D16_HI

class Inst_FLAT__FLAT_LOAD_SBYTE : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_SBYTE(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_SBYTE();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 1 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_SBYTE

class Inst_FLAT__FLAT_LOAD_SBYTE_D16 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_SBYTE_D16(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_SBYTE_D16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 1 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_SBYTE_D16

class Inst_FLAT__FLAT_LOAD_SBYTE_D16_HI : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_SBYTE_D16_HI(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_SBYTE_D16_HI();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 1 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 1;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_SBYTE_D16_HI

class Inst_FLAT__FLAT_LOAD_SHORT_D16 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_SHORT_D16(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_SHORT_D16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 2 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_SHORT_D16

class Inst_FLAT__FLAT_LOAD_SHORT_D16_HI : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_SHORT_D16_HI(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_SHORT_D16_HI();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 2 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_SHORT_D16_HI

class Inst_FLAT__FLAT_LOAD_USHORT : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_USHORT(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_USHORT();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 2 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_USHORT

class Inst_FLAT__FLAT_LOAD_SSHORT : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_SSHORT(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_SSHORT();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 2 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_SSHORT

class Inst_FLAT__FLAT_LOAD_DWORD : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_DWORD(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_DWORD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_DWORD

class Inst_FLAT__FLAT_LOAD_DWORDX2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_DWORDX2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_DWORDX2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_DWORDX2

class Inst_FLAT__FLAT_LOAD_DWORDX3 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_DWORDX3(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_DWORDX3();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 12 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 12;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_DWORDX3

class Inst_FLAT__FLAT_LOAD_DWORDX4 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_DWORDX4(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_DWORDX4();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 1 : 2;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return isFlat() ? 16 : 8;
            case 2: // vgpr_dst
                assert(!isFlat());
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_DWORDX4

class Inst_FLAT__FLAT_STORE_BYTE : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_STORE_BYTE(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_STORE_BYTE();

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
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 1;
            case 2: // saddr
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_STORE_BYTE

class Inst_FLAT__FLAT_STORE_BYTE_D16_HI : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_STORE_BYTE_D16_HI(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_STORE_BYTE_D16_HI();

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
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 1;
            case 2: // saddr
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_STORE_BYTE_D16_HI

class Inst_FLAT__FLAT_STORE_SHORT : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_STORE_SHORT(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_STORE_SHORT();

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
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 2;
            case 2: // saddr
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_STORE_SHORT

class Inst_FLAT__FLAT_STORE_SHORT_D16_HI : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_STORE_SHORT_D16_HI(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_STORE_SHORT_D16_HI();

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
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 2;
            case 2: // saddr
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_STORE_SHORT_D16_HI

class Inst_FLAT__FLAT_STORE_DWORD : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_STORE_DWORD(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_STORE_DWORD();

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
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // saddr
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_STORE_DWORD

class Inst_FLAT__FLAT_STORE_DWORDX2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_STORE_DWORDX2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_STORE_DWORDX2();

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
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // saddr
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_STORE_DWORDX2

class Inst_FLAT__FLAT_STORE_DWORDX3 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_STORE_DWORDX3(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_STORE_DWORDX3();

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
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 12;
            case 2: // saddr
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_STORE_DWORDX3

class Inst_FLAT__FLAT_STORE_DWORDX4 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_STORE_DWORDX4(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_STORE_DWORDX4();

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
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 16;
            case 2: // saddr
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_STORE_DWORDX4

class Inst_FLAT__FLAT_LOAD_LDS_UBYTE : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_LDS_UBYTE(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_LDS_UBYTE();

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
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // saddr
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_LDS_UBYTE

class Inst_FLAT__FLAT_LOAD_LDS_SBYTE : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_LDS_SBYTE(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_LDS_SBYTE();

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
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // saddr
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_LDS_SBYTE

class Inst_FLAT__FLAT_LOAD_LDS_USHORT : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_LDS_USHORT(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_LDS_USHORT();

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
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // saddr
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_LDS_USHORT

class Inst_FLAT__FLAT_LOAD_LDS_SSHORT : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_LDS_SSHORT(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_LDS_SSHORT();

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
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // saddr
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_LDS_SSHORT

class Inst_FLAT__FLAT_LOAD_LDS_DWORD : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_LDS_DWORD(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_LDS_DWORD();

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
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // saddr
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_LDS_DWORD

class Inst_FLAT__FLAT_ATOMIC_SWAP : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_SWAP(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_SWAP();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_SWAP

class Inst_FLAT__FLAT_ATOMIC_CMPSWAP : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_CMPSWAP(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_CMPSWAP();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_CMPSWAP

class Inst_FLAT__FLAT_ATOMIC_ADD : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_ADD(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_ADD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_ADD

class Inst_FLAT__FLAT_ATOMIC_SUB : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_SUB(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_SUB();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_SUB

class Inst_FLAT__FLAT_ATOMIC_SMIN : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_SMIN(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_SMIN();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_SMIN

class Inst_FLAT__FLAT_ATOMIC_UMIN : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_UMIN(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_UMIN();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_UMIN

class Inst_FLAT__FLAT_ATOMIC_SMAX : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_SMAX(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_SMAX();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_SMAX

class Inst_FLAT__FLAT_ATOMIC_UMAX : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_UMAX(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_UMAX();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_UMAX

class Inst_FLAT__FLAT_ATOMIC_AND : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_AND(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_AND();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_AND

class Inst_FLAT__FLAT_ATOMIC_OR : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_OR(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_OR();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_OR

class Inst_FLAT__FLAT_ATOMIC_XOR : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_XOR(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_XOR();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_XOR

class Inst_FLAT__FLAT_ATOMIC_INC : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_INC(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_INC();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_INC

class Inst_FLAT__FLAT_ATOMIC_DEC : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_DEC(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_DEC();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_DEC

class Inst_FLAT__FLAT_ATOMIC_SWAP_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_SWAP_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_SWAP_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_SWAP_X2

class Inst_FLAT__FLAT_ATOMIC_CMPSWAP_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_CMPSWAP_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_CMPSWAP_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 16;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_CMPSWAP_X2

class Inst_FLAT__FLAT_ATOMIC_ADD_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_ADD_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_ADD_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_ADD_X2

class Inst_FLAT__FLAT_ATOMIC_SUB_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_SUB_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_SUB_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_SUB_X2

class Inst_FLAT__FLAT_ATOMIC_SMIN_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_SMIN_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_SMIN_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_SMIN_X2

class Inst_FLAT__FLAT_ATOMIC_UMIN_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_UMIN_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_UMIN_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_UMIN_X2

class Inst_FLAT__FLAT_ATOMIC_SMAX_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_SMAX_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_SMAX_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_SMAX_X2

class Inst_FLAT__FLAT_ATOMIC_UMAX_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_UMAX_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_UMAX_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_UMAX_X2

class Inst_FLAT__FLAT_ATOMIC_AND_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_AND_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_AND_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_AND_X2

class Inst_FLAT__FLAT_ATOMIC_OR_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_OR_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_OR_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_OR_X2

class Inst_FLAT__FLAT_ATOMIC_XOR_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_XOR_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_XOR_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_XOR_X2

class Inst_FLAT__FLAT_ATOMIC_INC_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_INC_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_INC_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_INC_X2

class Inst_FLAT__FLAT_ATOMIC_DEC_X2 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_DEC_X2(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_DEC_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_DEC_X2

class Inst_FLAT__FLAT_ATOMIC_ADD_F32 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_ADD_F32(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_ADD_F32();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_ADD_F32

class Inst_FLAT__FLAT_ATOMIC_PK_ADD_F16 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_PK_ADD_F16(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_PK_ADD_F16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 4;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 4 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_PK_ADD_F16

class Inst_FLAT__FLAT_ATOMIC_ADD_F64 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_ADD_F64(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_ADD_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_ADD_F64

class Inst_FLAT__FLAT_ATOMIC_MIN_F64 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_MIN_F64(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_MIN_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_MIN_F64

class Inst_FLAT__FLAT_ATOMIC_MAX_F64 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_MAX_F64(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_MAX_F64();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_MAX_F64

class Inst_FLAT__FLAT_ATOMIC_PK_ADD_BF16 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_ATOMIC_PK_ADD_BF16(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_ATOMIC_PK_ADD_BF16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    } // getNumOperands

    int
    numDstRegOperands() override
    {
        return 1;
    }
    int
    numSrcRegOperands() override
    {
        return isFlat() ? 2 : 3;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_src
                return 8;
            case 2: // vgpr_dst or saddr
                return isFlat() ? 8 : 8;
            case 3: // vgpr_dst
                assert(!isFlat());
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_ATOMIC_PK_ADD_BF16

class Inst_FLAT__FLAT_LOAD_LDS_DWORDX3 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_LDS_DWORDX3(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_LDS_DWORDX3();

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
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_LDS_DWORDX3

class Inst_FLAT__FLAT_LOAD_LDS_DWORDX4 : public Inst_FLAT
{
  public:
    Inst_FLAT__FLAT_LOAD_LDS_DWORDX4(InFmt_FLAT *);
    ~Inst_FLAT__FLAT_LOAD_LDS_DWORDX4();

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
            case 0: // vgpr_addr
                return vgprIsOffset() ? 4 : 8;
            case 1: // vgpr_dst or saddr
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_FLAT__FLAT_LOAD_LDS_DWORDX4

} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_COMMON_INSTS_FLAT_HH__
