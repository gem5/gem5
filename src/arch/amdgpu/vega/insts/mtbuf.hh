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

#ifndef __ARCH_AMDGPU_VEGA_INSTS_MTBUF_HH__
#define __ARCH_AMDGPU_VEGA_INSTS_MTBUF_HH__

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

class Inst_MTBUF__TBUFFER_LOAD_FORMAT_X : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_LOAD_FORMAT_X(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_LOAD_FORMAT_X();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_MTBUF__TBUFFER_LOAD_FORMAT_X

class Inst_MTBUF__TBUFFER_LOAD_FORMAT_XY : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_LOAD_FORMAT_XY(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_LOAD_FORMAT_XY();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_MTBUF__TBUFFER_LOAD_FORMAT_XY

class Inst_MTBUF__TBUFFER_LOAD_FORMAT_XYZ : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_LOAD_FORMAT_XYZ(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_LOAD_FORMAT_XYZ();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_MTBUF__TBUFFER_LOAD_FORMAT_XYZ

class Inst_MTBUF__TBUFFER_LOAD_FORMAT_XYZW : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_LOAD_FORMAT_XYZW(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_LOAD_FORMAT_XYZW();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_MTBUF__TBUFFER_LOAD_FORMAT_XYZW

class Inst_MTBUF__TBUFFER_STORE_FORMAT_X : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_STORE_FORMAT_X(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_STORE_FORMAT_X();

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
            case 0: // vgpr_d
                return 32;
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
}; // Inst_MTBUF__TBUFFER_STORE_FORMAT_X

class Inst_MTBUF__TBUFFER_STORE_FORMAT_XY : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_STORE_FORMAT_XY(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_STORE_FORMAT_XY();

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
            case 0: // vgpr_d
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
}; // Inst_MTBUF__TBUFFER_STORE_FORMAT_XY

class Inst_MTBUF__TBUFFER_STORE_FORMAT_XYZ : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_STORE_FORMAT_XYZ(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_STORE_FORMAT_XYZ();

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
            case 0: // vgpr_d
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
}; // Inst_MTBUF__TBUFFER_STORE_FORMAT_XYZ

class Inst_MTBUF__TBUFFER_STORE_FORMAT_XYZW : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_STORE_FORMAT_XYZW(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_STORE_FORMAT_XYZW();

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
            case 0: // vgpr_d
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
}; // Inst_MTBUF__TBUFFER_STORE_FORMAT_XYZW

class Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_X : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_X(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_X();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_X

class Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XY : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XY(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XY();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XY

class Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XYZ : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XYZ(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XYZ();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XYZ

class Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XYZW : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XYZW(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XYZW();

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
}; // Inst_MTBUF__TBUFFER_LOAD_FORMAT_D16_XYZW

class Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_X : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_X(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_X();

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
            case 0: // vgpr_d
                return 32;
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
}; // Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_X

class Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XY : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XY(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XY();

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
            case 0: // vgpr_d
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
}; // Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XY

class Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XYZ : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XYZ(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XYZ();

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
            case 0: // vgpr_d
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
}; // Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XYZ

class Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XYZW : public Inst_MTBUF
{
  public:
    Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XYZW(InFmt_MTBUF *);
    ~Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XYZW();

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
            case 0: // vgpr_d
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
}; // Inst_MTBUF__TBUFFER_STORE_FORMAT_D16_XYZW

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_VEGA_INSTS_MTBUF_HH__
