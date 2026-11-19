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

#ifndef __ARCH_AMDGPU_VEGA_INSTS_SOPP_HH__
#define __ARCH_AMDGPU_VEGA_INSTS_SOPP_HH__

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

class Inst_SOPP__S_NOP : public Inst_SOPP
{
  public:
    Inst_SOPP__S_NOP(InFmt_SOPP *);
    ~Inst_SOPP__S_NOP();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_NOP

class Inst_SOPP__S_ENDPGM : public Inst_SOPP
{
  public:
    Inst_SOPP__S_ENDPGM(InFmt_SOPP *);
    ~Inst_SOPP__S_ENDPGM();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_ENDPGM

class Inst_SOPP__S_BRANCH : public Inst_SOPP
{
  public:
    Inst_SOPP__S_BRANCH(InFmt_SOPP *);
    ~Inst_SOPP__S_BRANCH();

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
            case 0: // label
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_BRANCH

class Inst_SOPP__S_WAKEUP : public Inst_SOPP
{
  public:
    Inst_SOPP__S_WAKEUP(InFmt_SOPP *);
    ~Inst_SOPP__S_WAKEUP();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_WAKEUP

class Inst_SOPP__S_CBRANCH_SCC0 : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_SCC0(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_SCC0();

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
            case 0: // label
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_SCC0

class Inst_SOPP__S_CBRANCH_SCC1 : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_SCC1(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_SCC1();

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
            case 0: // label
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_SCC1

class Inst_SOPP__S_CBRANCH_VCCZ : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_VCCZ(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_VCCZ();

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
            case 0: // label
                return 2;
            case 1:
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_VCCZ

class Inst_SOPP__S_CBRANCH_VCCNZ : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_VCCNZ(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_VCCNZ();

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
            case 0: // label
                return 2;
            case 1:
                return 8;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_VCCNZ

class Inst_SOPP__S_CBRANCH_EXECZ : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_EXECZ(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_EXECZ();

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
            case 0: // label
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_EXECZ

class Inst_SOPP__S_CBRANCH_EXECNZ : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_EXECNZ(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_EXECNZ();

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
            case 0: // label
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_EXECNZ

class Inst_SOPP__S_BARRIER : public Inst_SOPP
{
  public:
    Inst_SOPP__S_BARRIER(InFmt_SOPP *);
    ~Inst_SOPP__S_BARRIER();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_BARRIER

class Inst_SOPP__S_SETKILL : public Inst_SOPP
{
  public:
    Inst_SOPP__S_SETKILL(InFmt_SOPP *);
    ~Inst_SOPP__S_SETKILL();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_SETKILL

class Inst_SOPP__S_WAITCNT : public Inst_SOPP
{
  public:
    Inst_SOPP__S_WAITCNT(InFmt_SOPP *);
    ~Inst_SOPP__S_WAITCNT();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_WAITCNT

class Inst_SOPP__S_SETHALT : public Inst_SOPP
{
  public:
    Inst_SOPP__S_SETHALT(InFmt_SOPP *);
    ~Inst_SOPP__S_SETHALT();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_SETHALT

class Inst_SOPP__S_SLEEP : public Inst_SOPP
{
  public:
    Inst_SOPP__S_SLEEP(InFmt_SOPP *);
    ~Inst_SOPP__S_SLEEP();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_SLEEP

class Inst_SOPP__S_SETPRIO : public Inst_SOPP
{
  public:
    Inst_SOPP__S_SETPRIO(InFmt_SOPP *);
    ~Inst_SOPP__S_SETPRIO();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_SETPRIO

class Inst_SOPP__S_SENDMSG : public Inst_SOPP
{
  public:
    Inst_SOPP__S_SENDMSG(InFmt_SOPP *);
    ~Inst_SOPP__S_SENDMSG();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_SENDMSG

class Inst_SOPP__S_SENDMSGHALT : public Inst_SOPP
{
  public:
    Inst_SOPP__S_SENDMSGHALT(InFmt_SOPP *);
    ~Inst_SOPP__S_SENDMSGHALT();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_SENDMSGHALT

class Inst_SOPP__S_TRAP : public Inst_SOPP
{
  public:
    Inst_SOPP__S_TRAP(InFmt_SOPP *);
    ~Inst_SOPP__S_TRAP();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_TRAP

class Inst_SOPP__S_ICACHE_INV : public Inst_SOPP
{
  public:
    Inst_SOPP__S_ICACHE_INV(InFmt_SOPP *);
    ~Inst_SOPP__S_ICACHE_INV();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_ICACHE_INV

class Inst_SOPP__S_INCPERFLEVEL : public Inst_SOPP
{
  public:
    Inst_SOPP__S_INCPERFLEVEL(InFmt_SOPP *);
    ~Inst_SOPP__S_INCPERFLEVEL();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_INCPERFLEVEL

class Inst_SOPP__S_DECPERFLEVEL : public Inst_SOPP
{
  public:
    Inst_SOPP__S_DECPERFLEVEL(InFmt_SOPP *);
    ~Inst_SOPP__S_DECPERFLEVEL();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_DECPERFLEVEL

class Inst_SOPP__S_TTRACEDATA : public Inst_SOPP
{
  public:
    Inst_SOPP__S_TTRACEDATA(InFmt_SOPP *);
    ~Inst_SOPP__S_TTRACEDATA();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_TTRACEDATA

class Inst_SOPP__S_CBRANCH_CDBGSYS : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_CDBGSYS(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_CDBGSYS();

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
            case 0: // label
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_CDBGSYS

class Inst_SOPP__S_CBRANCH_CDBGUSER : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_CDBGUSER(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_CDBGUSER();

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
            case 0: // label
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_CDBGUSER

class Inst_SOPP__S_CBRANCH_CDBGSYS_OR_USER : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_CDBGSYS_OR_USER(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_CDBGSYS_OR_USER();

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
            case 0: // label
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_CDBGSYS_OR_USER

class Inst_SOPP__S_CBRANCH_CDBGSYS_AND_USER : public Inst_SOPP
{
  public:
    Inst_SOPP__S_CBRANCH_CDBGSYS_AND_USER(InFmt_SOPP *);
    ~Inst_SOPP__S_CBRANCH_CDBGSYS_AND_USER();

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
            case 0: // label
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_CBRANCH_CDBGSYS_AND_USER

class Inst_SOPP__S_ENDPGM_SAVED : public Inst_SOPP
{
  public:
    Inst_SOPP__S_ENDPGM_SAVED(InFmt_SOPP *);
    ~Inst_SOPP__S_ENDPGM_SAVED();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_ENDPGM_SAVED

class Inst_SOPP__S_SET_GPR_IDX_OFF : public Inst_SOPP
{
  public:
    Inst_SOPP__S_SET_GPR_IDX_OFF(InFmt_SOPP *);
    ~Inst_SOPP__S_SET_GPR_IDX_OFF();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_SET_GPR_IDX_OFF

class Inst_SOPP__S_SET_GPR_IDX_MODE : public Inst_SOPP
{
  public:
    Inst_SOPP__S_SET_GPR_IDX_MODE(InFmt_SOPP *);
    ~Inst_SOPP__S_SET_GPR_IDX_MODE();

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
            case 0: // simm16
                return 2;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void execute(GPUDynInstPtr) override;
}; // Inst_SOPP__S_SET_GPR_IDX_MODE

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_VEGA_INSTS_SOPP_HH__
