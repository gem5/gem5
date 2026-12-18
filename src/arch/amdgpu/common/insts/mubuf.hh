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

#ifndef __ARCH_AMDGPU_COMMON_INSTS_MUBUF_HH__
#define __ARCH_AMDGPU_COMMON_INSTS_MUBUF_HH__

#include <cstddef>
#include <type_traits>

#include "arch/amdgpu/common/insts/aliases.hh"
#include "arch/amdgpu/operand.hh"
#include "debug/VEGA.hh"

namespace gem5
{

namespace AMDGPU
{

class Inst_MUBUF__BUFFER_LOAD_FORMAT_X : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_FORMAT_X(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_FORMAT_X();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 4;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_FORMAT_X

class Inst_MUBUF__BUFFER_LOAD_FORMAT_XY : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_FORMAT_XY(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_FORMAT_XY();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 4;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_FORMAT_XY

class Inst_MUBUF__BUFFER_LOAD_FORMAT_XYZ : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_FORMAT_XYZ(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_FORMAT_XYZ();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 4;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 12;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_FORMAT_XYZ

class Inst_MUBUF__BUFFER_LOAD_FORMAT_XYZW : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_FORMAT_XYZW(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_FORMAT_XYZW();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 4;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_FORMAT_XYZW

class Inst_MUBUF__BUFFER_STORE_FORMAT_X : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_FORMAT_X(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_FORMAT_X();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 4;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 4;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_FORMAT_X

class Inst_MUBUF__BUFFER_STORE_FORMAT_XY : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_FORMAT_XY(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_FORMAT_XY();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 8;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 4;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_FORMAT_XY

class Inst_MUBUF__BUFFER_STORE_FORMAT_XYZ : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_FORMAT_XYZ(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_FORMAT_XYZ();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 12;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 4;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_FORMAT_XYZ

class Inst_MUBUF__BUFFER_STORE_FORMAT_XYZW : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_FORMAT_XYZW(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_FORMAT_XYZW();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 16;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 4;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_FORMAT_XYZW

class Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_X : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_X(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_X();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 4;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_X

class Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XY : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XY(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XY();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 4;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XY

class Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XYZ : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XYZ(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XYZ();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 4;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 12;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XYZ

class Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XYZW : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XYZW(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XYZW();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 4;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_FORMAT_D16_XYZW

class Inst_MUBUF__BUFFER_STORE_FORMAT_D16_X : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_FORMAT_D16_X(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_FORMAT_D16_X();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 4;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 4;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_FORMAT_D16_X

class Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XY : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XY(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XY();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 8;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 4;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XY

class Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XYZ : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XYZ(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XYZ();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 12;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 4;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XYZ

class Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XYZW : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XYZW(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XYZW();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 16;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 4;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_FORMAT_D16_XYZW

class Inst_MUBUF__BUFFER_LOAD_UBYTE : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_UBYTE(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_UBYTE();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // vgpr_d
                return 4;
            case 1: // vgpr_a
                if (instData.OFFEN && instData.IDXEN) {
                    // if we need an idx and offset from a
                    // VGPR, we'll read VGPR[VADDR] and
                    // VGPR[VADDR + 1], otherwise we just
                    // read VGPR[VADDR]
                    return 8;
                } else {
                    return 4;
                }
            case 2: // sgpr_r
                return 16;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_UBYTE

class Inst_MUBUF__BUFFER_LOAD_SBYTE : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_SBYTE(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_SBYTE();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_SBYTE

class Inst_MUBUF__BUFFER_LOAD_USHORT : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_USHORT(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_USHORT();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_USHORT

class Inst_MUBUF__BUFFER_LOAD_SSHORT : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_SSHORT(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_SSHORT();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_SSHORT

class Inst_MUBUF__BUFFER_LOAD_SHORT_D16 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_SHORT_D16(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_SHORT_D16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_SHORT_D16

class Inst_MUBUF__BUFFER_LOAD_SHORT_D16_HI : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_SHORT_D16_HI(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_SHORT_D16_HI();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_SHORT_D16_HI

class Inst_MUBUF__BUFFER_LOAD_DWORD : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_DWORD(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_DWORD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_DWORD

class Inst_MUBUF__BUFFER_LOAD_DWORDX2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_DWORDX2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_DWORDX2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_DWORDX2

class Inst_MUBUF__BUFFER_LOAD_DWORDX3 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_DWORDX3(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_DWORDX3();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 12;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_DWORDX3

class Inst_MUBUF__BUFFER_LOAD_DWORDX4 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_LOAD_DWORDX4(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_LOAD_DWORDX4();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_LOAD_DWORDX4

class Inst_MUBUF__BUFFER_STORE_BYTE : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_BYTE(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_BYTE();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 4;
            case 1: // vgpr_a
                if (instData.OFFEN && instData.IDXEN) {
                    // if we need an idx and offset from a
                    // VGPR, we'll read VGPR[VADDR] and
                    // VGPR[VADDR + 1], otherwise we just
                    // read VGPR[VADDR]
                    return 8;
                } else {
                    return 4;
                }
            case 2: // sgpr_r
                return 16;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_BYTE

class Inst_MUBUF__BUFFER_STORE_SHORT : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_SHORT(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_SHORT();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 4;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 16;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_SHORT

class Inst_MUBUF__BUFFER_STORE_DWORD : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_DWORD(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_DWORD();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 4;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 16;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_DWORD

class Inst_MUBUF__BUFFER_STORE_DWORDX2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_DWORDX2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_DWORDX2();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 8;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 16;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_DWORDX2

class Inst_MUBUF__BUFFER_STORE_DWORDX3 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_DWORDX3(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_DWORDX3();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 12;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 16;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_DWORDX3

class Inst_MUBUF__BUFFER_STORE_DWORDX4 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_DWORDX4(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_DWORDX4();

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
        return 4;
    }

    int
    getOperandSize(int opIdx) override
    {
        switch (opIdx) {
            case 0: // vgpr_s
                return 16;
            case 1: // vgpr_a
                return 8;
            case 2: // sgpr_r
                return 16;
            case 3: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_DWORDX4

class Inst_MUBUF__BUFFER_STORE_LDS_DWORD : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_STORE_LDS_DWORD(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_STORE_LDS_DWORD();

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
            case 0: // sgpr_r
                return 16;
            case 1: // sgpr_o
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_STORE_LDS_DWORD

class Inst_MUBUF__BUFFER_WBINVL1 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_WBINVL1(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_WBINVL1();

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
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_WBINVL1

class Inst_MUBUF__BUFFER_WBINVL1_VOL : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_WBINVL1_VOL(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_WBINVL1_VOL();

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
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_WBINVL1_VOL

class Inst_MUBUF__BUFFER_ATOMIC_SWAP : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_SWAP(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_SWAP();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_SWAP

class Inst_MUBUF__BUFFER_ATOMIC_CMPSWAP : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_CMPSWAP(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_CMPSWAP();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_CMPSWAP

class Inst_MUBUF__BUFFER_ATOMIC_ADD : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_ADD(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_ADD();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_ADD

class Inst_MUBUF__BUFFER_ATOMIC_SUB : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_SUB(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_SUB();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_SUB

class Inst_MUBUF__BUFFER_ATOMIC_SMIN : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_SMIN(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_SMIN();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_SMIN

class Inst_MUBUF__BUFFER_ATOMIC_UMIN : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_UMIN(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_UMIN();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_UMIN

class Inst_MUBUF__BUFFER_ATOMIC_SMAX : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_SMAX(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_SMAX();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_SMAX

class Inst_MUBUF__BUFFER_ATOMIC_UMAX : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_UMAX(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_UMAX();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_UMAX

class Inst_MUBUF__BUFFER_ATOMIC_AND : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_AND(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_AND();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_AND

class Inst_MUBUF__BUFFER_ATOMIC_OR : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_OR(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_OR();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_OR

class Inst_MUBUF__BUFFER_ATOMIC_XOR : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_XOR(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_XOR();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_XOR

class Inst_MUBUF__BUFFER_ATOMIC_INC : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_INC(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_INC();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_INC

class Inst_MUBUF__BUFFER_ATOMIC_DEC : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_DEC(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_DEC();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 32;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_DEC

class Inst_MUBUF__BUFFER_ATOMIC_PK_ADD_BF16 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_PK_ADD_BF16(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_PK_ADD_BF16();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 4;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
    void initiateAcc(GPUDynInstPtr) override;
    void completeAcc(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_PK_ADD_BF16

class Inst_MUBUF__BUFFER_ATOMIC_SWAP_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_SWAP_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_SWAP_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_SWAP_X2

class Inst_MUBUF__BUFFER_ATOMIC_CMPSWAP_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_CMPSWAP_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_CMPSWAP_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 16;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_CMPSWAP_X2

class Inst_MUBUF__BUFFER_ATOMIC_ADD_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_ADD_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_ADD_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_ADD_X2

class Inst_MUBUF__BUFFER_ATOMIC_SUB_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_SUB_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_SUB_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_SUB_X2

class Inst_MUBUF__BUFFER_ATOMIC_SMIN_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_SMIN_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_SMIN_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_SMIN_X2

class Inst_MUBUF__BUFFER_ATOMIC_UMIN_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_UMIN_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_UMIN_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_UMIN_X2

class Inst_MUBUF__BUFFER_ATOMIC_SMAX_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_SMAX_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_SMAX_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_SMAX_X2

class Inst_MUBUF__BUFFER_ATOMIC_UMAX_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_UMAX_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_UMAX_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_UMAX_X2

class Inst_MUBUF__BUFFER_ATOMIC_AND_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_AND_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_AND_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_AND_X2

class Inst_MUBUF__BUFFER_ATOMIC_OR_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_OR_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_OR_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_OR_X2

class Inst_MUBUF__BUFFER_ATOMIC_XOR_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_XOR_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_XOR_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_XOR_X2

class Inst_MUBUF__BUFFER_ATOMIC_INC_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_INC_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_INC_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_INC_X2

class Inst_MUBUF__BUFFER_ATOMIC_DEC_X2 : public Inst_MUBUF
{
  public:
    Inst_MUBUF__BUFFER_ATOMIC_DEC_X2(InFmt_MUBUF *);
    ~Inst_MUBUF__BUFFER_ATOMIC_DEC_X2();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
                return 8;
            case 1: // sgpr_r
                return 16;
            case 2: // sgpr_o
                return 4;
            case 3: // vgpr_d
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_MUBUF__BUFFER_ATOMIC_DEC_X2

} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_COMMON_INSTS_MUBUF_HH__
