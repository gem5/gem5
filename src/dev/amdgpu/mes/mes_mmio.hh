/*
 * Copyright (c) 2026 Advanced Micro Devices, Inc.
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
 *
 */

#ifndef __DEV_AMDGPU_MES_MMIO_HH__
#define __DEV_AMDGPU_MES_MMIO_HH__

namespace gem5
{

// gfx12 MES MMIOs. These are dword offsets within the V12PacketProcessor.
// Full byte address = MMIO * 4 + MES base address
#define MI455X_CP_RB_DOORBELL_RANGE_LOWER 0x5a
#define MI455X_CP_RB_DOORBELL_RANGE_UPPER 0x5b
#define MI455X_CP_MEC_DOORBELL_RANGE_LOWER 0x5c
#define MI455X_CP_MEC_DOORBELL_RANGE_UPPER 0x5d
#define MI455X_CP_INT_CNTL_RING0 0x6a
#define MI455X_CP_DEBUG 0x7f
#define MI455X_CP_ME1_PIPE0_INT_CNTL 0x85
#define MI455X_CP_ME1_PIPE1_INT_CNTL 0x86
#define MI455X_CP_PFP_PRGRM_CNTR_START 0xa4
#define MI455X_CP_ME_PRGRM_CNTR_START 0xa5
#define MI455X_CP_PFP_PRGRM_CNTR_START_HI 0xb9
#define MI455X_CP_ME_PRGRM_CNTR_START_HI 0xd9
#define MI455X_SPI_GDBG_PER_VMID_CNTL 0x1d2
#define MI455X_CP_DEVICE_ID 0x4b
#define MI455X_CP_MAX_CONTEXT 0xae
#define MI455X_CP_HQD_GFX_CONTROL 0xff

#define MI455X_CP_MQD_BASE_ADDR 0x209
#define MI455X_CP_MQD_BASE_ADDR_HI 0x20a
#define MI455X_CP_HQD_ACTIVE 0x20b
#define MI455X_CP_HQD_VMID 0x20c
#define MI455X_CP_HQD_PERSISTENT_STATE 0x20d
#define MI455X_CP_HQD_PQ_BASE 0x211
#define MI455X_CP_HQD_PQ_BASE_HI 0x212
#define MI455X_CP_HQD_PQ_RPTR 0x213
#define MI455X_CP_HQD_PQ_RPTR_REPORT_ADDR 0x214
#define MI455X_CP_HQD_PQ_RPTR_REPORT_ADDR_HI 0x215
#define MI455X_CP_HQD_PQ_WPTR_POLL_ADDR 0x216
#define MI455X_CP_HQD_PQ_WPTR_POLL_ADDR_HI 0x217
#define MI455X_CP_HQD_PQ_DOORBELL_CONTROL 0x218
#define MI455X_CP_HQD_PQ_CONTROL 0x21a
#define MI455X_CP_HQD_IB_BASE_ADDR 0x21b
#define MI455X_CP_HQD_DEQUEUE_REQUEST 0x221
#define MI455X_CP_MQD_CONTROL 0x22b
#define MI455X_CP_HQD_EOP_BASE_ADDR 0x22e
#define MI455X_CP_HQD_EOP_BASE_ADDR_HI 0x22f
#define MI455X_CP_HQD_EOP_CONTROL 0x230
#define MI455X_CP_HQD_PQ_WPTR_LO 0x23f
#define MI455X_CP_HQD_PQ_WPTR_HI 0x240

} // namespace gem5

#endif // __DEV_AMDGPU_MES_MMIO_HH__
