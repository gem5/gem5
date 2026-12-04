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

#ifndef __ARCH_AMDGPU_VEGA_INSTS_VOP3P_MAI_HH__
#define __ARCH_AMDGPU_VEGA_INSTS_VOP3P_MAI_HH__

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

template <const int _delta, const int M, const int N, const int K, const int B,
          typename T1, typename T2, const char **MNEMONIC>
class Inst_VOP3P_MAI__V_MFMA : public Inst_VOP3P_MAI
{

  private:
    static constexpr int gprs_a = M * K * B / 64, gprs_b = K * N * B / 64,
                         gprs_c_d = M * N * B / 64;

  public:
    Inst_VOP3P_MAI__V_MFMA(InFmt_VOP3P_MAI *iFmt)
        : Inst_VOP3P_MAI(iFmt, *MNEMONIC)
    {
        setFlag(ALU);
        setFlag(MFMA);
        if (_delta == 2) {
            setFlag(F64);
        } else if (_delta == 1) {
            setFlag(F32);
        }
    }
    ~Inst_VOP3P_MAI__V_MFMA() {}

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // src0 "A"
                return 4 * gprs_a;
            case 1: // src1 "B"
                return 4 * gprs_b;
            case 2: // src2 "C"
                return 4 * gprs_c_d;
            case 3: // dst
                return 4 * gprs_c_d;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void
    execute(GPUDynInstPtr gpuDynInst) override
    {
        int acc_cd_off = 0;
        int acc_a_off = 0;
        int acc_b_off = 0;
        if (instData.ACC_CD) {
            acc_cd_off = gpuDynInst->wavefront()->accumOffset;
        }
        if (extData.ACC) {
            int tmp_acc = extData.ACC;
            if (tmp_acc & 0x1) {
                acc_a_off = gpuDynInst->wavefront()->accumOffset;
            }
            if (tmp_acc & 0x2) {
                acc_b_off = gpuDynInst->wavefront()->accumOffset;
            }
        }

        alignas(T1) std::byte _src0[sizeof(T1) * gprs_a];
        alignas(T1) std::byte _src1[sizeof(T1) * gprs_b];
        alignas(T1) std::byte _src2[sizeof(T1) * gprs_c_d];
        alignas(T2) std::byte _vdst[sizeof(T2) * gprs_c_d];
        T1 *src0 = std::launder(reinterpret_cast<T1 *>(&_src0));
        T1 *src1 = std::launder(reinterpret_cast<T1 *>(&_src1));
        T1 *src2 = std::launder(reinterpret_cast<T1 *>(&_src2));
        T2 *vdst = std::launder(reinterpret_cast<T2 *>(&_vdst));

        // Handling of src2 is a bit tricky. The operator[] overload cannot
        // be used for dword count > 2, and the dword count here is 4. Usually
        // src2 is a VGPR/AccGPR, but it might also be constant. In order to
        // use operator[] and handle constants, check for VGPR here and set
        // a delta for each of the src2 GPRs.
        int delta = isVectorReg(extData.SRC0) ? _delta : 0;
        for (int i = 0; i < gprs_a; i++) {
            new (&src0[i])
                T1(gpuDynInst, extData.SRC0 + acc_a_off + i * delta);
            src0[i].readSrc();
        }

        delta = isVectorReg(extData.SRC1) ? _delta : 0;
        for (int i = 0; i < gprs_b; i++) {
            new (&src1[i])
                T1(gpuDynInst, extData.SRC1 + acc_b_off + i * delta);
            src1[i].readSrc();
        }

        delta = isVectorReg(extData.SRC2) ? _delta : 0;
        for (int i = 0; i < gprs_c_d; i++) {
            new (&src2[i])
                T1(gpuDynInst, extData.SRC2 + acc_cd_off + i * delta);
            src2[i].readSrc();
        }

        for (int i = 0; i < gprs_c_d; i++) {
            new (&vdst[i])
                T2(gpuDynInst, instData.VDST + acc_cd_off + i * _delta);
        }

        // These values and meanings are described in the MI300 ISA manual:
        //
        // https://www.amd.com/content/dam/amd/en/documents/instinct-tech-docs/
        //    instruction-set-architectures/
        //    amd-instinct-mi300-cdna3-instruction-set-architecture.pdf
        //
        // in section 7.1.4.2. In theory, only the M, N, K, and H values change
        // for each MFMA instruction.

        // Output layout
        constexpr int H = _delta == 2 ? 1 : 4;

        // This replaces `constexpr int B_I = std::ceil(64.0f / (N * M / H));`
        // which failed clang compiler tests as it's not a constant expression.
        constexpr float B_I_f = 64.0f / (N * M / H);
        constexpr int B_I =
            (static_cast<float>(static_cast<int>(B_I_f)) == B_I_f)
                ? static_cast<int32_t>(B_I_f)
                : static_cast<int32_t>(B_I_f) + ((B_I_f > 0) ? 1 : 0);

        constexpr int M_I = (64 / B_I) / N;
        constexpr int G = M / (H * M_I);

        float result[M][N];

        // Input layout
        constexpr int K_L = K / (64 / (M * B));

        for (int block = 0; block < B; block++) {
            // Load src2 into result. src2 is row major
            for (int i = 0; i < M; ++i) {
                for (int j = 0; j < N; ++j) {
                    int item =
                        (i % H) + H * (i / (H * M_I) + G * (block / B_I));
                    int lane = j + N * ((i / H) % M_I + M_I * (block % B_I));

                    result[i][j] = src2[item][lane];
                }
            }

            // Compute new result
            for (int i = 0; i < M; ++i) {
                for (int j = 0; j < N; ++j) {
                    for (int k = 0; k < K; ++k) {
                        // src0 is column major, src1 is row major
                        int lane_A = i + M * (block + B * (k / K_L));
                        int lane_B = j + N * (block + B * (k / K_L));
                        int item = k % K_L;
                        result[i][j] =
                            std::fma(src0[item][lane_A], src1[item][lane_B],
                                     result[i][j]);
                    }
                }
            }

            for (int i = 0; i < M; ++i) {
                for (int j = 0; j < N; ++j) {
                    int item =
                        (i % H) + H * (i / (H * M_I) + G * (block / B_I));
                    int lane = j + N * ((i / H) % M_I + M_I * (block % B_I));

                    vdst[item][lane] = result[i][j];
                }
            }
        }

        for (int i = 0; i < gprs_c_d; ++i) {
            vdst[i].write();
        }

        for (int i = 0; i < gprs_a; i++) {
            std::destroy_at(&src0[i]);
        }
        for (int i = 0; i < gprs_b; i++) {
            std::destroy_at(&src1[i]);
        }
        for (int i = 0; i < gprs_c_d; i++) {
            std::destroy_at(&src2[i]);
        }
        for (int i = 0; i < gprs_c_d; i++) {
            std::destroy_at(&vdst[i]);
        }
    } // execute
};

static const char *MNEM__V_MFMA_F32_4X4X1_16B_F32 = "v_mfma_f32_4x4x1_16b_f32";
using Inst_VOP3P_MAI__V_MFMA_F32_4X4X1_16B_F32 =
    Inst_VOP3P_MAI__V_MFMA<1, 4, 4, 1, 16, ConstVecOperandF32, VecOperandF32,
                           &MNEM__V_MFMA_F32_4X4X1_16B_F32>;

static const char *MNEM__V_MFMA_F32_32X32X1_2B_F32 =
    "v_mfma_f32_32x32x1_2b_f32";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X1_2B_F32 =
    Inst_VOP3P_MAI__V_MFMA<1, 32, 32, 1, 2, ConstVecOperandF32, VecOperandF32,
                           &MNEM__V_MFMA_F32_32X32X1_2B_F32>;

static const char *MNEM__V_MFMA_F32_32X32X2_F32 = "v_mfma_f32_32x32x2_f32";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X2_F32 =
    Inst_VOP3P_MAI__V_MFMA<1, 32, 32, 2, 1, ConstVecOperandF32, VecOperandF32,
                           &MNEM__V_MFMA_F32_32X32X2_F32>;

static const char *MNEM__V_MFMA_F32_16X16X4_F32 = "v_mfma_f32_16x16x4_f32";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X4_F32 =
    Inst_VOP3P_MAI__V_MFMA<1, 16, 16, 4, 1, ConstVecOperandF32, VecOperandF32,
                           &MNEM__V_MFMA_F32_16X16X4_F32>;

static const char *MNEM__V_MFMA_F32_16X16X1_4B_F32 =
    "v_mfma_f32_16x16x1_4b_f32";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X1_4B_F32 =
    Inst_VOP3P_MAI__V_MFMA<1, 16, 16, 1, 4, ConstVecOperandF32, VecOperandF32,
                           &MNEM__V_MFMA_F32_16X16X1_4B_F32>;

static const char *MNEM__V_MFMA_F32_16X16X8_XF32 = "v_mfma_f32_16x16x8_xf32";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X8_XF32 =
    Inst_VOP3P_MAI__V_MFMA<1, 16, 16, 8, 1, ConstVecOperandF32, VecOperandF32,
                           &MNEM__V_MFMA_F32_16X16X8_XF32>;

static const char *MNEM__V_MFMA_F32_32X32X4_XF32 = "v_mfma_f32_32x32x4_xf32";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X4_XF32 =
    Inst_VOP3P_MAI__V_MFMA<1, 32, 32, 4, 1, ConstVecOperandF32, VecOperandF32,
                           &MNEM__V_MFMA_F32_32X32X4_XF32>;

static const char *MNEM__V_MFMA_F64_4X4X4_4B_F64 = "v_mfma_f64_4x4x4_4b_f64";
using Inst_VOP3P_MAI__V_MFMA_F64_4X4X4_4B_F64 =
    Inst_VOP3P_MAI__V_MFMA<2, 4, 4, 4, 4, ConstVecOperandF64, VecOperandF64,
                           &MNEM__V_MFMA_F64_4X4X4_4B_F64>;

static const char *MNEM__V_MFMA_F64_16X16X4_F64 = "v_mfma_f64_16x16x4_f64";
using Inst_VOP3P_MAI__V_MFMA_F64_16X16X4_F64 =
    Inst_VOP3P_MAI__V_MFMA<2, 16, 16, 4, 1, ConstVecOperandF64, VecOperandF64,
                           &MNEM__V_MFMA_F64_16X16X4_F64>;

template <const int M, const int N, const int K, const int B, typename MXT1,
          typename MXT2, const char **MNEMONIC>
class Inst_VOP3P_MAI__V_MFMA_MXFP : public Inst_VOP3P_MAI
{

  private:
    // Scale GPRs needed by elements / GPR (gpr_ratio)
    static_assert(MXT1::size() == MXT2::size());
    static constexpr int gpr_ratio = 32 / MXT1::size();
    static constexpr int gprs_a = M * K * B / (64 * gpr_ratio);
    static constexpr int gprs_b = K * N * B / (64 * gpr_ratio);

    // Always F32 which has an effective gpr_ratio of 1
    static constexpr int gprs_c_d = M * N * B / 64;

  public:
    Inst_VOP3P_MAI__V_MFMA_MXFP(InFmt_VOP3P_MAI *iFmt)
        : Inst_VOP3P_MAI(iFmt, *MNEMONIC)
    {
        setFlag(ALU);
        setFlag(MFMA);
    }
    ~Inst_VOP3P_MAI__V_MFMA_MXFP() {}

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // src0 "A"
                return 4 * gprs_a;
            case 1: // src1 "B"
                return 4 * gprs_b;
            case 2: // src2 "C"
                return 4 * gprs_c_d;
            case 3: // dst
                return 4 * gprs_c_d;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void
    execute(GPUDynInstPtr gpuDynInst) override
    {
        int acc_cd_off = 0;
        int acc_a_off = 0;
        int acc_b_off = 0;
        if (instData.ACC_CD) {
            acc_cd_off = gpuDynInst->wavefront()->accumOffset;
        }
        if (extData.ACC) {
            int tmp_acc = extData.ACC;
            if (tmp_acc & 0x1) {
                acc_a_off = gpuDynInst->wavefront()->accumOffset;
            }
            if (tmp_acc & 0x2) {
                acc_b_off = gpuDynInst->wavefront()->accumOffset;
            }
        }

        // Read the MXFP types as U32 - Consider this "untyped."
        // A ConstVecOperand needs to be used for src2 as it could be an
        // inline constant. The Const version provides an operator[] overload
        // to read inline constants to each lane. The non-const type of src2
        // should be used for vdst to make it writeable.
        using T1 = ConstVecOperandU32;
        using T2 = ConstVecOperandF32;
        using T3 = VecOperandF32;

        alignas(T1) std::byte _src0[sizeof(T1) * gprs_a];
        alignas(T1) std::byte _src1[sizeof(T1) * gprs_b];
        alignas(T2) std::byte _src2[sizeof(T2) * gprs_c_d];
        alignas(T3) std::byte _vdst[sizeof(T3) * gprs_c_d];
        T1 *src0 = std::launder(reinterpret_cast<T1 *>(&_src0));
        T1 *src1 = std::launder(reinterpret_cast<T1 *>(&_src1));
        T2 *src2 = std::launder(reinterpret_cast<T2 *>(&_src2));
        T3 *vdst = std::launder(reinterpret_cast<T3 *>(&_vdst));

        // Handling of src2 is a bit tricky. The operator[] overload cannot
        // be used for dword count > 2, and the dword count here is 4. Usually
        // src2 is a VGPR/AccGPR, but it might also be constant. In order to
        // use operator[] and handle constants, check for VGPR here and set
        // a delta for each of the src2 GPRs.

        int delta = isVectorReg(extData.SRC0) ? 1 : 0;
        for (int i = 0; i < gprs_a; i++) {
            new (&src0[i])
                T1(gpuDynInst, extData.SRC0 + acc_a_off + i * delta);
            src0[i].readSrc();
        }

        delta = isVectorReg(extData.SRC1) ? 1 : 0;
        for (int i = 0; i < gprs_b; i++) {
            new (&src1[i])
                T1(gpuDynInst, extData.SRC1 + acc_b_off + i * delta);
            src1[i].readSrc();
        }

        delta = isVectorReg(extData.SRC2) ? 1 : 0;
        for (int i = 0; i < gprs_c_d; i++) {
            new (&src2[i])
                T2(gpuDynInst, extData.SRC2 + acc_cd_off + i * delta);
            src2[i].readSrc();
        }

        for (int i = 0; i < gprs_c_d; i++) {
            new (&vdst[i]) T3(gpuDynInst, instData.VDST + acc_cd_off + i);
        }

        // These values and meanings are described in the MI300 ISA manual:
        //
        // https://www.amd.com/content/dam/amd/en/documents/instinct-tech-docs/
        //    instruction-set-architectures/
        //    amd-instinct-mi300-cdna3-instruction-set-architecture.pdf
        //
        // in section 7.1.4.2. In theory, only the M, N, K, and H values change
        // for each MFMA instruction.

        // Output layout
        constexpr int H = 4;

        // This replaces `constexpr int B_I = std::ceil(64.0f / (N * M / H));`
        // which failed clang compiler tests as it's not a constant expression.
        constexpr float B_I_f = 64.0f / (N * M / H);
        constexpr int B_I =
            (static_cast<float>(static_cast<int>(B_I_f)) == B_I_f)
                ? static_cast<int32_t>(B_I_f)
                : static_cast<int32_t>(B_I_f) + ((B_I_f > 0) ? 1 : 0);
        constexpr int M_I = (64 / B_I) / N;
        constexpr int G = M / (H * M_I);

        float result[M][N];

        // Input layout
        constexpr int K_L = K / (64 / (M * B));

        for (int block = 0; block < B; block++) {
            // Load src2 into result. src2 is row major
            for (int i = 0; i < M; ++i) {
                for (int j = 0; j < N; ++j) {
                    int item =
                        (i % H) + H * (i / (H * M_I) + G * (block / B_I));
                    int lane = j + N * ((i / H) % M_I + M_I * (block % B_I));

                    result[i][j] = src2[item][lane];
                }
            }

            // Compute new result
            for (int i = 0; i < M; ++i) {
                for (int j = 0; j < N; ++j) {
                    for (int k = 0; k < K; ++k) {
                        // src0 is column major, src1 is row major
                        int lane_A = i + M * (block + B * (k / K_L));
                        int lane_B = j + N * (block + B * (k / K_L));
                        int item = k % K_L;

                        PackedReg<K_L * MXT1::size(), MXT1::size()> A_elems;
                        PackedReg<K_L * MXT2::size(), MXT2::size()> B_elems;

                        for (int i = 0; i < gprs_a; ++i) {
                            A_elems.setDword(i, src0[i][lane_A]);
                        }
                        for (int i = 0; i < gprs_b; ++i) {
                            B_elems.setDword(i, src1[i][lane_B]);
                        }

                        MXT1 item_A(A_elems.getElem(item));
                        MXT2 item_B(B_elems.getElem(item));

                        result[i][j] += item_A * item_B;
                    }
                }
            }

            for (int i = 0; i < M; ++i) {
                for (int j = 0; j < N; ++j) {
                    int item =
                        (i % H) + H * (i / (H * M_I) + G * (block / B_I));
                    int lane = j + N * ((i / H) % M_I + M_I * (block % B_I));

                    vdst[item][lane] = result[i][j];
                }
            }
        }

        for (int i = 0; i < gprs_c_d; ++i) {
            vdst[i].write();
        }

        for (int i = 0; i < gprs_a; i++) {
            std::destroy_at(&src0[i]);
        }
        for (int i = 0; i < gprs_b; i++) {
            std::destroy_at(&src1[i]);
        }
        for (int i = 0; i < gprs_c_d; i++) {
            std::destroy_at(&src2[i]);
        }
        for (int i = 0; i < gprs_c_d; i++) {
            std::destroy_at(&vdst[i]);
        }
    } // execute
};

static const char *MNEM__V_MFMA_F32_16X16X16_F16 = "v_mfma_f32_16x16x16_f16";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X16_F16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<16, 16, 16, 1, AMDGPU::mxfloat16,
                                AMDGPU::mxfloat16,
                                &MNEM__V_MFMA_F32_16X16X16_F16>;

static const char *MNEM__V_MFMA_F32_16X16X16_BF16 = "v_mfma_f32_16x16x16_bf16";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X16_BF16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<16, 16, 16, 1, AMDGPU::mxbfloat16,
                                AMDGPU::mxbfloat16,
                                &MNEM__V_MFMA_F32_16X16X16_BF16>;

static const char *MNEM__V_MFMA_F32_16X16X4_4B_F16 =
    "v_mfma_f32_16x16x4_4b_f16";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X4_4B_F16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<16, 16, 4, 4, AMDGPU::mxfloat16,
                                AMDGPU::mxfloat16,
                                &MNEM__V_MFMA_F32_16X16X4_4B_F16>;

static const char *MNEM__V_MFMA_F32_16X16X4_4B_BF16 =
    "v_mfma_f32_16x16x4_4b_bf16";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X4_4B_BF16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<16, 16, 4, 4, AMDGPU::mxbfloat16,
                                AMDGPU::mxbfloat16,
                                &MNEM__V_MFMA_F32_16X16X4_4B_BF16>;

static const char *MNEM__V_MFMA_F32_32X32X4_2B_F16 =
    "v_mfma_f32_32x32x4_2b_f16";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X4_2B_F16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<32, 32, 4, 2, AMDGPU::mxfloat16,
                                AMDGPU::mxfloat16,
                                &MNEM__V_MFMA_F32_32X32X4_2B_F16>;

static const char *MNEM__V_MFMA_F32_32X32X4_2B_BF16 =
    "v_mfma_f32_32x32x4_2b_bf16";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X4_2B_BF16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<32, 32, 4, 2, AMDGPU::mxbfloat16,
                                AMDGPU::mxbfloat16,
                                &MNEM__V_MFMA_F32_32X32X4_2B_BF16>;

static const char *NMEM__V_MFMA_F32_32X32X8_F16 = "v_mfma_f32_32x32x8_f16";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X8_F16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<32, 32, 8, 1, AMDGPU::mxfloat16,
                                AMDGPU::mxfloat16,
                                &NMEM__V_MFMA_F32_32X32X8_F16>;

static const char *MNEM__V_MFMA_F32_4X4X4_16B_F16 = "v_mfma_f32_4x4x4_16b_f16";
using Inst_VOP3P_MAI__V_MFMA_F32_4X4X4_16B_F16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<4, 4, 4, 16, AMDGPU::mxfloat16,
                                AMDGPU::mxfloat16,
                                &MNEM__V_MFMA_F32_4X4X4_16B_F16>;

static const char *MNEM__V_MFMA_F32_4X4X4_16B_BF16 =
    "v_mfma_f32_4x4x4_16b_bf16";
using Inst_VOP3P_MAI__V_MFMA_F32_4X4X4_16B_BF16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<4, 4, 4, 16, AMDGPU::mxbfloat16,
                                AMDGPU::mxbfloat16,
                                &MNEM__V_MFMA_F32_4X4X4_16B_BF16>;

static const char *MNEM__V_MFMA_F32_32X32X8_BF16 = "v_mfma_f32_32x32x8_bf16";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X8_BF16 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<32, 32, 8, 1, AMDGPU::mxbfloat16,
                                AMDGPU::mxbfloat16,
                                &MNEM__V_MFMA_F32_32X32X8_BF16>;

static const char *MNEM__V_MFMA_F32_16X16X32_BF8_BF8 =
    "v_mfma_f32_16x16x32_bf8_bf8";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X32_BF8_BF8 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<16, 16, 32, 1, AMDGPU::mxbfloat8,
                                AMDGPU::mxbfloat8,
                                &MNEM__V_MFMA_F32_16X16X32_BF8_BF8>;

static const char *MNEM__V_MFMA_F32_16X16X32_FP8_BF8 =
    "v_mfma_f32_16x16x32_fp8_bf8";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X32_FP8_BF8 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<16, 16, 32, 1, AMDGPU::mxfloat8,
                                AMDGPU::mxbfloat8,
                                &MNEM__V_MFMA_F32_16X16X32_FP8_BF8>;

static const char *MNEM__V_MFMA_F32_16X16X32_BF8_FP8 =
    "v_mfma_f32_16x16x32_bf8_fp8";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X32_BF8_FP8 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<16, 16, 32, 1, AMDGPU::mxbfloat8,
                                AMDGPU::mxfloat8,
                                &MNEM__V_MFMA_F32_16X16X32_BF8_FP8>;

static const char *MNEM__V_MFMA_F32_16X16X32_FP8_FP8 =
    "v_mfma_f32_16x16x32_fp8_fp8";
using Inst_VOP3P_MAI__V_MFMA_F32_16X16X32_FP8_FP8 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<16, 16, 32, 1, AMDGPU::mxfloat8,
                                AMDGPU::mxfloat8,
                                &MNEM__V_MFMA_F32_16X16X32_FP8_FP8>;

static const char *MNEM__V_MFMA_F32_32X32X16_BF8_BF8 =
    "v_mfma_f32_32x32x16_bf8_bf8";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X16_BF8_BF8 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<32, 32, 16, 1, AMDGPU::mxbfloat8,
                                AMDGPU::mxbfloat8,
                                &MNEM__V_MFMA_F32_32X32X16_BF8_BF8>;

static const char *MNEM__V_MFMA_F32_32X32X16_FP8_BF8 =
    "v_mfma_f32_32x32x16_fp8_bf8";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X16_FP8_BF8 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<32, 32, 16, 1, AMDGPU::mxfloat8,
                                AMDGPU::mxbfloat8,
                                &MNEM__V_MFMA_F32_32X32X16_FP8_BF8>;

static const char *MNEM__V_MFMA_F32_32X32X16_BF8_FP8 =
    "v_mfma_f32_32x32x16_bf8_fp8";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X16_BF8_FP8 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<32, 32, 16, 1, AMDGPU::mxbfloat8,
                                AMDGPU::mxfloat8,
                                &MNEM__V_MFMA_F32_32X32X16_BF8_FP8>;

static const char *MNEM__V_MFMA_F32_32X32X16_FP8_FP8 =
    "v_mfma_f32_32x32x16_fp8_fp8";
using Inst_VOP3P_MAI__V_MFMA_F32_32X32X16_FP8_FP8 =
    Inst_VOP3P_MAI__V_MFMA_MXFP<32, 32, 16, 1, AMDGPU::mxfloat8,
                                AMDGPU::mxfloat8,
                                &MNEM__V_MFMA_F32_32X32X16_FP8_FP8>;

template <const int M, const int N, const int K, const int B,
          const char **MNEMONIC>
class Inst_VOP3P_MAI__V_MFMA_I8 : public Inst_VOP3P_MAI
{

  private:
    // Only int8 exists at the moment, but make the type a parameter.
    using DT = int8_t;
    static constexpr int DT_bits = sizeof(DT) * 8;

    // Scale GPRs needed by elements / GPR (gpr_ratio)
    static constexpr int gpr_ratio = 32 / DT_bits;
    static constexpr int gprs_a = M * K * B / (64 * gpr_ratio);
    static constexpr int gprs_b = K * N * B / (64 * gpr_ratio);

    // Always F32 which has an effective gpr_ratio of 1
    static constexpr int gprs_c_d = M * N * B / 64;

  public:
    Inst_VOP3P_MAI__V_MFMA_I8(InFmt_VOP3P_MAI *iFmt)
        : Inst_VOP3P_MAI(iFmt, *MNEMONIC)
    {
        setFlag(ALU);
        setFlag(MFMA);
        setFlag(I8);
    }
    ~Inst_VOP3P_MAI__V_MFMA_I8() {}

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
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
            case 0: // src0 "A"
                return 4 * gprs_a;
            case 1: // src1 "B"
                return 4 * gprs_b;
            case 2: // src2 "C"
                return 4 * gprs_c_d;
            case 3: // dst
                return 4 * gprs_c_d;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    } // getOperandSize

    void
    execute(GPUDynInstPtr gpuDynInst) override
    {
        int acc_cd_off = 0;
        int acc_a_off = 0;
        int acc_b_off = 0;
        if (instData.ACC_CD) {
            acc_cd_off = gpuDynInst->wavefront()->accumOffset;
        }
        if (extData.ACC) {
            int tmp_acc = extData.ACC;
            if (tmp_acc & 0x1) {
                acc_a_off = gpuDynInst->wavefront()->accumOffset;
            }
            if (tmp_acc & 0x2) {
                acc_b_off = gpuDynInst->wavefront()->accumOffset;
            }
        }

        // Read the packed types as U32 - Consider this "untyped."
        // A ConstVecOperand needs to be used for src2 as it could be an
        // inline constant. The Const version provides an operator[] overload
        // to read inline constants to each lane. The non-const type of src2
        // should be used for vdst to make it writeable.
        using T1 = ConstVecOperandU32;
        using T2 = ConstVecOperandI32;
        using T3 = VecOperandI32;

        alignas(T1) std::byte _src0[sizeof(T1) * gprs_a];
        alignas(T1) std::byte _src1[sizeof(T1) * gprs_b];
        alignas(T2) std::byte _src2[sizeof(T2) * gprs_c_d];
        alignas(T3) std::byte _vdst[sizeof(T3) * gprs_c_d];
        T1 *src0 = std::launder(reinterpret_cast<T1 *>(&_src0));
        T1 *src1 = std::launder(reinterpret_cast<T1 *>(&_src1));
        T2 *src2 = std::launder(reinterpret_cast<T2 *>(&_src2));
        T3 *vdst = std::launder(reinterpret_cast<T3 *>(&_vdst));

        // Handling of src2 is a bit tricky. The operator[] overload cannot
        // be used for dword count > 2, and the dword count here is 4. Usually
        // src2 is a VGPR/AccGPR, but it might also be constant. In order to
        // use operator[] and handle constants, check for VGPR here and set
        // a delta for each of the src2 GPRs.

        int delta = isVectorReg(extData.SRC0) ? 1 : 0;
        for (int i = 0; i < gprs_a; i++) {
            new (&src0[i])
                T1(gpuDynInst, extData.SRC0 + acc_a_off + i * delta);
            src0[i].readSrc();
        }

        delta = isVectorReg(extData.SRC1) ? 1 : 0;
        for (int i = 0; i < gprs_b; i++) {
            new (&src1[i])
                T1(gpuDynInst, extData.SRC1 + acc_b_off + i * delta);
            src1[i].readSrc();
        }

        delta = isVectorReg(extData.SRC2) ? 1 : 0;
        for (int i = 0; i < gprs_c_d; i++) {
            new (&src2[i])
                T2(gpuDynInst, extData.SRC2 + acc_cd_off + i * delta);
            src2[i].readSrc();
        }

        for (int i = 0; i < gprs_c_d; i++) {
            new (&vdst[i]) T3(gpuDynInst, instData.VDST + acc_cd_off + i);
        }

        // These values and meanings are described in the MI300 ISA manual:
        //
        // https://www.amd.com/content/dam/amd/en/documents/instinct-tech-docs/
        //    instruction-set-architectures/
        //    amd-instinct-mi300-cdna3-instruction-set-architecture.pdf
        //
        // in section 7.1.4.2. In theory, only the M, N, K, and H values change
        // for each MFMA instruction.

        // Output layout
        constexpr int H = 4;

        // This replaces `constexpr int B_I = std::ceil(64.0f / (N * M / H));`
        // which failed clang compiler tests as it's not a constant expression.
        constexpr float B_I_f = 64.0f / (N * M / H);
        constexpr int B_I =
            (static_cast<float>(static_cast<int>(B_I_f)) == B_I_f)
                ? static_cast<int32_t>(B_I_f)
                : static_cast<int32_t>(B_I_f) + ((B_I_f > 0) ? 1 : 0);

        constexpr int M_I = (64 / B_I) / N;
        constexpr int G = M / (H * M_I);

        int32_t result[M][N];

        // Input layout
        constexpr int K_L = K / (64 / (M * B));

        for (int block = 0; block < B; block++) {
            // Load src2 into result. src2 is row major
            for (int i = 0; i < M; ++i) {
                for (int j = 0; j < N; ++j) {
                    int item =
                        (i % H) + H * (i / (H * M_I) + G * (block / B_I));
                    int lane = j + N * ((i / H) % M_I + M_I * (block % B_I));

                    result[i][j] = src2[item][lane];
                }
            }

            // Compute new result
            for (int i = 0; i < M; ++i) {
                for (int j = 0; j < N; ++j) {
                    for (int k = 0; k < K; ++k) {
                        // src0 is column major, src1 is row major
                        int lane_A = i + M * (block + B * (k / K_L));
                        int lane_B = j + N * (block + B * (k / K_L));
                        int item = k % K_L;

                        PackedReg<K_L * DT_bits, DT_bits> A_elems;
                        PackedReg<K_L * DT_bits, DT_bits> B_elems;

                        for (int i = 0; i < gprs_a; ++i) {
                            A_elems.setDword(i, src0[i][lane_A]);
                        }
                        for (int i = 0; i < gprs_b; ++i) {
                            B_elems.setDword(i, src1[i][lane_B]);
                        }

                        DT item_A(A_elems.getElem(item));
                        DT item_B(B_elems.getElem(item));

                        result[i][j] += int32_t(item_A) * int32_t(item_B);
                    }
                }
            }

            for (int i = 0; i < M; ++i) {
                for (int j = 0; j < N; ++j) {
                    int item =
                        (i % H) + H * (i / (H * M_I) + G * (block / B_I));
                    int lane = j + N * ((i / H) % M_I + M_I * (block % B_I));

                    vdst[item][lane] = result[i][j];
                }
            }
        }

        for (int i = 0; i < gprs_c_d; ++i) {
            vdst[i].write();
        }

        for (int i = 0; i < gprs_a; i++) {
            std::destroy_at(&src0[i]);
        }
        for (int i = 0; i < gprs_b; i++) {
            std::destroy_at(&src1[i]);
        }
        for (int i = 0; i < gprs_c_d; i++) {
            std::destroy_at(&src2[i]);
        }
        for (int i = 0; i < gprs_c_d; i++) {
            std::destroy_at(&vdst[i]);
        }
    } // execute
};

static const char *MNEM__V_MFMA_I32_32X32X4_2B_I8 = "v_mfma_i32_32x32x4_2b_i8";
using Inst_VOP3P_MAI__V_MFMA_I32_32X32X4_2B_I8 =
    Inst_VOP3P_MAI__V_MFMA_I8<32, 32, 4, 2, &MNEM__V_MFMA_I32_32X32X4_2B_I8>;

static const char *MNEM__V_MFMA_I32_16X16X4_4B_I8 = "v_mfma_i32_16x16x4_4b_i8";
using Inst_VOP3P_MAI__V_MFMA_I32_16X16X4_4B_I8 =
    Inst_VOP3P_MAI__V_MFMA_I8<16, 16, 4, 4, &MNEM__V_MFMA_I32_16X16X4_4B_I8>;

static const char *MNEM__V_MFMA_I32_4X4X4_16B_I8 = "v_mfma_i32_4x4x4_16b_i8";
using Inst_VOP3P_MAI__V_MFMA_I32_4X4X4_16B_I8 =
    Inst_VOP3P_MAI__V_MFMA_I8<4, 4, 4, 16, &MNEM__V_MFMA_I32_4X4X4_16B_I8>;

static const char *MNEM__V_MFMA_I32_16X16X16_I8 = "v_mfma_i32_16x16x16_i8";
using Inst_VOP3P_MAI__V_MFMA_I32_16X16X16_I8 =
    Inst_VOP3P_MAI__V_MFMA_I8<16, 16, 16, 1, &MNEM__V_MFMA_I32_16X16X16_I8>;

static const char *MNEM__V_MFMA_I32_32X32X16_I8 = "v_mfma_i32_32x32x16_i8";
using Inst_VOP3P_MAI__V_MFMA_I32_32X32X16_I8 =
    Inst_VOP3P_MAI__V_MFMA_I8<32, 32, 16, 1, &MNEM__V_MFMA_I32_32X32X16_I8>;

static const char *MNEM__V_MFMA_I32_16X16X32_I8 = "v_mfma_i32_16x16x32_i8";
using Inst_VOP3P_MAI__V_MFMA_I32_16X16X32_I8 =
    Inst_VOP3P_MAI__V_MFMA_I8<16, 16, 32, 1, &MNEM__V_MFMA_I32_16X16X32_I8>;

template <typename T>
constexpr int
smfmac_type_size()
{
    if constexpr (std::is_integral_v<T>) {
        return sizeof(T) * 8;
    } else {
        return T::size();
    }
}

template <const int M, const int N, const int K, typename OutT,
          typename VecOutT, typename InT1, typename InT2,
          const char **MNEMONIC>
class Inst_VOP3P_MAI__V_SMFMAC : public Inst_VOP3P_MAI
{
  private:
    // Currently fixed but useful to parameterize.
    static constexpr int InT_bits = smfmac_type_size<InT1>();
    static constexpr int B = 1;
    static constexpr int block = 0;

    // GPR ratio determines number of elements of the data type that can fit
    // in a GPR (32-bit register). The number of GPRs needed is the dimensions
    // of the matrix divided by the number of elements per wavefront. The A
    // matrix has half the number of elements due to 4:2 structured sparsity.
    static constexpr int gpr_ratio = 32 / InT_bits;
    static constexpr int gprs_a = M * K / (64 * gpr_ratio) / 2;
    static constexpr int gprs_b = K * N / (64 * gpr_ratio);

    // Current output types are F32/I32 which has an effective gpr_ratio of 1.
    // Therefore simply divide by 64.
    static constexpr int gprs_d = M * N / 64;

  public:
    Inst_VOP3P_MAI__V_SMFMAC(InFmt_VOP3P_MAI *iFmt)
        : Inst_VOP3P_MAI(iFmt, *MNEMONIC)
    {
        setFlag(ALU);
    }

    ~Inst_VOP3P_MAI__V_SMFMAC() {}

    int
    getNumOperands() override
    {
        return numDstRegOperands() + numSrcRegOperands();
    }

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
            case 0: // src0 "A"
                return 4 * gprs_a;
            case 1: // src1 "B"
                return 4 * gprs_b;
            case 2: // sparse index
                return 4;
            case 3: // dest / "C"
                return 4 * gprs_d;
            default:
                fatal("op idx %i out of bounds\n", opIdx);
                return -1;
        }
    }

    void
    execute(GPUDynInstPtr gpuDynInst) override
    {
        // Accumulation register offsets for A, B, C, and D matrix. C must
        // always be an ArchVgpr therefore no c_offset.
        int a_offset = 0;
        int b_offset = 0;
        int d_offset = 0;
        if (instData.ACC_CD) {
            d_offset = gpuDynInst->wavefront()->accumOffset;
        }
        if (extData.ACC) {
            if (extData.ACC & 0x1) {
                a_offset = gpuDynInst->wavefront()->accumOffset;
            } else if (extData.ACC & 0x2) {
                b_offset = gpuDynInst->wavefront()->accumOffset;
            }
        }

        // Inputs are always packed types. Use U32 as "untyped" 32-bits.
        using T1 = ConstVecOperandU32;
        using T2 = ConstVecOperandU32;

        alignas(T1) std::byte _src0[sizeof(T1) * gprs_a];
        alignas(T1) std::byte _src1[sizeof(T1) * gprs_b];
        alignas(VecOutT) std::byte _vdst[sizeof(VecOutT) * gprs_d];

        // src2 is always a 32-bit value. Launder the rest for dynamic size.
        T1 *src0 = std::launder(reinterpret_cast<T1 *>(&_src0));
        T1 *src1 = std::launder(reinterpret_cast<T1 *>(&_src1));
        T2 src2(gpuDynInst, extData.SRC2);
        VecOutT *vdst = std::launder(reinterpret_cast<VecOutT *>(&_vdst));

        // Use "delta" to handle SGPRs and inline constants. This ensures that
        // each GPR reads the same register index corresponding to the const
        // value or broadcast value from SGPR.
        int delta = isVectorReg(extData.SRC0) ? 1 : 0;
        for (int i = 0; i < gprs_a; i++) {
            new (&src0[i]) T1(gpuDynInst, extData.SRC0 + a_offset + i * delta);
            src0[i].readSrc();
        }

        delta = isVectorReg(extData.SRC1) ? 1 : 0;
        for (int i = 0; i < gprs_b; i++) {
            new (&src1[i]) T1(gpuDynInst, extData.SRC1 + b_offset + i * delta);
            src1[i].readSrc();
        }

        src2.readSrc();

        // This must be VGPRs. Read the dest since we are accumulating.
        for (int i = 0; i < gprs_d; i++) {
            new (&vdst[i]) VecOutT(gpuDynInst, instData.VDST + d_offset + i);
            vdst[i].read();
        }

        // These values and meanings are described in the MI300 ISA manual:
        //
        // https://www.amd.com/content/dam/amd/en/documents/instinct-tech-docs/
        //    instruction-set-architectures/
        //    amd-instinct-mi300-cdna3-instruction-set-architecture.pdf
        //
        // in section 7.1.4.2. The same are used for SMFMAC.

        // Output layout
        constexpr int H = 4;
        constexpr int B_I = (64 + (N * M / H) - 1) / (N * M / H);
        constexpr int M_I = (64 / B_I) / N;
        constexpr int G = M / (H * M_I);

        OutT result[M][N] = {};

        // Input layout
        constexpr int K_L = K / (64 / M);

        // Read in the accumulated matrix values so far.
        for (int i = 0; i < M; ++i) {
            for (int j = 0; j < N; ++j) {
                int item = (i % H) + H * (i / (H * M_I) + G * (block / B_I));
                int lane = j + N * ((i / H) % M_I + M_I * (block % B_I));

                result[i][j] = vdst[item][lane];
            }
        }

        // Compute new matrix to add to accumulated value. This is similar to
        // MFMA with the addition of some logic to read the non-zero value
        // locations from the compact A matrix.
        for (int i = 0; i < M; ++i) {
            for (int j = 0; j < N; ++j) {
                for (int k = 0; k < K; ++k) {
                    int lane_A = i + M * (block + B * (k / K_L));
                    int lane_B = j + N * (block + B * (k / K_L));
                    int item = k % K_L;

                    // There are always half as many A matrix values
                    PackedReg<K_L * InT_bits / 2, InT_bits> A_elems;
                    PackedReg<K_L * InT_bits, InT_bits> B_elems;

                    for (int d = 0; d < gprs_a; ++d) {
                        A_elems.setDword(d, src0[d][lane_A]);
                    }
                    for (int d = 0; d < gprs_b; ++d) {
                        B_elems.setDword(d, src1[d][lane_B]);
                    }

                    InT2 item_B(B_elems.getElem(item));

                    // If CBSZ[1:0] = 0, use ABID to select which indices to
                    // use. The number of bits in ABID is determined by the
                    // data type size (e.g., 8-bit types need 16-bits so there
                    // are two sets of indices possible so use ABID[0]. For
                    // 16-bit types, 8 bits of index values are needed to use
                    // ABID[0:1], etc.).
                    uint16_t idx_select = 0;
                    if (bits(instData.CBSZ, 1, 0) == 0) {
                        idx_select = bits(instData.ABID, InT_bits / 8 - 1, 0);
                    }

                    // select_size is the number of index bits consumed per
                    // ABID group (wavefront column stripe).  There are 4 bits
                    // per group of 4 K elements, and K_L elements per stripe,
                    // giving K_L / 4 groups * 4 bits = K_L bits per stripe.
                    constexpr int select_size = K_L;
                    unsigned indices =
                        bits(src2[lane_A],
                             idx_select * select_size + select_size - 1,
                             idx_select * select_size);

                    // There are 4 bits for each group of four elements in the
                    // A matrix. The bit group can be determined by zeroing
                    // out the item value.
                    int nz0 = bits(indices, (item & ~3) + 1, (item & ~3));
                    int nz1 = bits(indices, (item & ~3) + 3, (item & ~3) + 2);

                    // Assume zero unless equal to a non-zero element. The
                    // spec says that nz0 != nz1, but for this implementation
                    // we will return *something* instead of panic'ing. If the
                    // values are equal, we will only have one non-zero element
                    // in A as the others will be zeroed out by default.
                    InT2 item_A(uint32_t(0));
                    if ((item % 4) == nz0) {
                        item_A = InT2(A_elems.getElem(2 * (item >> 2)));
                    } else if ((item % 4) == nz1) {
                        item_A = InT2(A_elems.getElem(2 * (item >> 2) + 1));
                    }

                    // Note: If item_A is implicitly zero and item_B is NaN,
                    // the hardware will output 0 instead of NaN. gem5 will
                    // output NaN here. The hardware behavior could be coded
                    // into an else statement in the conditional above.
                    result[i][j] += OutT(item_A) * OutT(item_B);
                }
            }
        }

        // Accumulate new values into destination VGPRs.
        for (int i = 0; i < M; ++i) {
            for (int j = 0; j < N; ++j) {
                int item = (i % H) + H * (i / (H * M_I) + G * (block / B_I));
                int lane = j + N * ((i / H) % M_I + M_I * (block % B_I));

                vdst[item][lane] = result[i][j];
            }
        }

        for (int i = 0; i < gprs_d; ++i) {
            vdst[i].write();
        }

        for (int i = 0; i < gprs_a; i++) {
            std::destroy_at(&src0[i]);
        }
        for (int i = 0; i < gprs_b; i++) {
            std::destroy_at(&src1[i]);
        }
        for (int i = 0; i < gprs_d; i++) {
            std::destroy_at(&vdst[i]);
        }
    }
};

static const char *MNEM__V_SMFMAC_F32_16X16X64_BF8_BF8 =
    "v_smfmac_f32_16x16x64_bf8_bf8";
using Inst_VOP3P_MAI__V_SMFMAC_F32_16X16X64_BF8_BF8 =
    Inst_VOP3P_MAI__V_SMFMAC<16, 16, 64, VecElemF32, VecOperandF32,
                             AMDGPU::mxbfloat8, AMDGPU::mxbfloat8,
                             &MNEM__V_SMFMAC_F32_16X16X64_BF8_BF8>;

static const char *MNEM__V_SMFMAC_F32_16X16X64_BF8_FP8 =
    "v_smfmac_f32_16x16x64_bf8_fp8";
using Inst_VOP3P_MAI__V_SMFMAC_F32_16X16X64_BF8_FP8 =
    Inst_VOP3P_MAI__V_SMFMAC<16, 16, 64, VecElemF32, VecOperandF32,
                             AMDGPU::mxbfloat8, AMDGPU::mxfloat8,
                             &MNEM__V_SMFMAC_F32_16X16X64_BF8_FP8>;

static const char *MNEM__V_SMFMAC_F32_16X16X64_FP8_BF8 =
    "v_smfmac_f32_16x16x64_fp8_bf8";
using Inst_VOP3P_MAI__V_SMFMAC_F32_16X16X64_FP8_BF8 =
    Inst_VOP3P_MAI__V_SMFMAC<16, 16, 64, VecElemF32, VecOperandF32,
                             AMDGPU::mxfloat8, AMDGPU::mxbfloat8,
                             &MNEM__V_SMFMAC_F32_16X16X64_FP8_BF8>;

static const char *MNEM__V_SMFMAC_F32_16X16X64_FP8_FP8 =
    "v_smfmac_f32_16x16x64_fp8_fp8";
using Inst_VOP3P_MAI__V_SMFMAC_F32_16X16X64_FP8_FP8 =
    Inst_VOP3P_MAI__V_SMFMAC<16, 16, 64, VecElemF32, VecOperandF32,
                             AMDGPU::mxfloat8, AMDGPU::mxfloat8,
                             &MNEM__V_SMFMAC_F32_16X16X64_FP8_FP8>;

static const char *MNEM__V_SMFMAC_F32_32X32X32_BF8_BF8 =
    "v_smfmac_f32_32x32x32_bf8_bf8";
using Inst_VOP3P_MAI__V_SMFMAC_F32_32X32X32_BF8_BF8 =
    Inst_VOP3P_MAI__V_SMFMAC<32, 32, 32, VecElemF32, VecOperandF32,
                             AMDGPU::mxbfloat8, AMDGPU::mxbfloat8,
                             &MNEM__V_SMFMAC_F32_32X32X32_BF8_BF8>;

static const char *MNEM__V_SMFMAC_F32_32X32X32_BF8_FP8 =
    "v_smfmac_f32_32x32x32_bf8_fp8";
using Inst_VOP3P_MAI__V_SMFMAC_F32_32X32X32_BF8_FP8 =
    Inst_VOP3P_MAI__V_SMFMAC<32, 32, 32, VecElemF32, VecOperandF32,
                             AMDGPU::mxbfloat8, AMDGPU::mxfloat8,
                             &MNEM__V_SMFMAC_F32_32X32X32_BF8_FP8>;

static const char *MNEM__V_SMFMAC_F32_32X32X32_FP8_BF8 =
    "v_smfmac_f32_32x32x32_fp8_bf8";
using Inst_VOP3P_MAI__V_SMFMAC_F32_32X32X32_FP8_BF8 =
    Inst_VOP3P_MAI__V_SMFMAC<32, 32, 32, VecElemF32, VecOperandF32,
                             AMDGPU::mxfloat8, AMDGPU::mxbfloat8,
                             &MNEM__V_SMFMAC_F32_32X32X32_FP8_BF8>;

static const char *MNEM__V_SMFMAC_F32_32X32X32_FP8_FP8 =
    "v_smfmac_f32_32x32x32_fp8_fp8";
using Inst_VOP3P_MAI__V_SMFMAC_F32_32X32X32_FP8_FP8 =
    Inst_VOP3P_MAI__V_SMFMAC<32, 32, 32, VecElemF32, VecOperandF32,
                             AMDGPU::mxfloat8, AMDGPU::mxfloat8,
                             &MNEM__V_SMFMAC_F32_32X32X32_FP8_FP8>;

static const char *MNEM__V_SMFMAC_F32_16X16X32_F16 =
    "v_smfmac_f32_16x16x32_f16";
using Inst_VOP3P_MAI__V_SMFMAC_F32_16X16X32_F16 =
    Inst_VOP3P_MAI__V_SMFMAC<16, 16, 32, VecElemF32, VecOperandF32,
                             AMDGPU::mxfloat16, AMDGPU::mxfloat16,
                             &MNEM__V_SMFMAC_F32_16X16X32_F16>;

static const char *MNEM__V_SMFMAC_F32_32X32X16_F16 =
    "v_smfmac_f32_32x32x16_f16";
using Inst_VOP3P_MAI__V_SMFMAC_F32_32X32X16_F16 =
    Inst_VOP3P_MAI__V_SMFMAC<32, 32, 16, VecElemF32, VecOperandF32,
                             AMDGPU::mxfloat16, AMDGPU::mxfloat16,
                             &MNEM__V_SMFMAC_F32_32X32X16_F16>;

static const char *MNEM__V_SMFMAC_F32_16X16X32_BF16 =
    "v_smfmac_f32_16x16x32_bf16";
using Inst_VOP3P_MAI__V_SMFMAC_F32_16X16X32_BF16 =
    Inst_VOP3P_MAI__V_SMFMAC<16, 16, 32, VecElemF32, VecOperandF32,
                             AMDGPU::mxbfloat16, AMDGPU::mxbfloat16,
                             &MNEM__V_SMFMAC_F32_16X16X32_BF16>;

static const char *MNEM__V_SMFMAC_F32_32X32X16_BF16 =
    "v_smfmac_f32_32x32x16_bf16";
using Inst_VOP3P_MAI__V_SMFMAC_F32_32X32X16_BF16 =
    Inst_VOP3P_MAI__V_SMFMAC<32, 32, 16, VecElemF32, VecOperandF32,
                             AMDGPU::mxbfloat16, AMDGPU::mxbfloat16,
                             &MNEM__V_SMFMAC_F32_32X32X16_BF16>;

static const char *MNEM__V_SMFMAC_I32_16X16X64_I8 = "v_smfmac_i32_16x16x64_i8";
using Inst_VOP3P_MAI__V_SMFMAC_I32_16X16X64_I8 =
    Inst_VOP3P_MAI__V_SMFMAC<16, 16, 64, VecElemI32, VecOperandI32, VecElemI8,
                             VecElemI8, &MNEM__V_SMFMAC_I32_16X16X64_I8>;

static const char *MNEM__V_SMFMAC_I32_32X32X32_I8 = "v_smfmac_i32_32x32x32_i8";
using Inst_VOP3P_MAI__V_SMFMAC_I32_32X32X32_I8 =
    Inst_VOP3P_MAI__V_SMFMAC<32, 32, 32, VecElemI32, VecOperandI32, VecElemI8,
                             VecElemI8, &MNEM__V_SMFMAC_I32_32X32X32_I8>;

} // namespace VegaISA
} // namespace AMDGPU
} // namespace gem5

#endif // __ARCH_AMDGPU_VEGA_INSTS_VOP3P_MAI_HH__
