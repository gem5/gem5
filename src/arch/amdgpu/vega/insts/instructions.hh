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

#ifndef __ARCH_VEGA_INSTS_INSTRUCTIONS_HH__
#define __ARCH_VEGA_INSTS_INSTRUCTIONS_HH__

// Umbrella header for the Vega instruction declarations. ISA-common
// encodings are declared under arch/amdgpu/common/insts; Vega-specific
// encodings are declared in the per-encoding headers below.
#include "arch/amdgpu/common/insts/instructions.hh"
#include "arch/amdgpu/vega/insts/exp.hh"
#include "arch/amdgpu/vega/insts/mimg.hh"
#include "arch/amdgpu/vega/insts/mtbuf.hh"
#include "arch/amdgpu/vega/insts/sop1.hh"
#include "arch/amdgpu/vega/insts/sop2.hh"
#include "arch/amdgpu/vega/insts/sopc.hh"
#include "arch/amdgpu/vega/insts/sopp.hh"
#include "arch/amdgpu/vega/insts/vinterp.hh"
#include "arch/amdgpu/vega/insts/vop1.hh"
#include "arch/amdgpu/vega/insts/vop2.hh"
#include "arch/amdgpu/vega/insts/vop3.hh"
#include "arch/amdgpu/vega/insts/vop3_cvt.hh"
#include "arch/amdgpu/vega/insts/vop3p.hh"
#include "arch/amdgpu/vega/insts/vop3p_mai.hh"

#endif // __ARCH_VEGA_INSTS_INSTRUCTIONS_HH__
