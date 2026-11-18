/*
 * Copyright (c) 2015-2017 Advanced Micro Devices, Inc.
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

#ifndef __DEV_HSA_HSA_PACKET__
#define __DEV_HSA_HSA_PACKET__

#define _HSA_PACKET_TYPE_VENDOR_SPECIFIC 0

#include <cstdint>

namespace gem5
{

struct hsa_packet_header_bitfield_t
{
    // TODO: replace with more portable impl based on offset, length
    uint16_t type : 8;
    uint16_t barrier : 1;
    uint16_t acquire_fence_scope : 2;
    uint16_t release_fence_scope : 2;
    uint16_t reserved : 3;
};

// TODO: put an _ in front of these guys to avoud prob with hsa.h for now
struct _hsa_dispatch_packet_t
{
    uint16_t header;
    uint16_t setup;
    uint16_t workgroup_size_x;
    uint16_t workgroup_size_y;
    uint16_t workgroup_size_z;
    uint16_t reserved0;
    uint32_t grid_size_x;
    uint32_t grid_size_y;
    uint32_t grid_size_z;
    uint32_t private_segment_size;
    uint32_t group_segment_size;
    uint64_t kernel_object;
    uint64_t kernarg_address;
    uint64_t reserved1;
    uint64_t completion_signal;
};

struct _hsa_agent_dispatch_packet_t
{
    uint16_t header;
    uint16_t type;
    uint32_t reserved0;
    uint64_t return_address;
    uint64_t arg[4];
    uint64_t reserved2;
    uint64_t completion_signal;
};

struct _hsa_barrier_and_packet_t
{
    uint16_t header;
    uint16_t reserved0;
    uint32_t reserved1;
    uint64_t dep_signal[5];
    uint64_t reserved2;
    uint64_t completion_signal;
};

struct _hsa_barrier_or_packet_t
{
    uint16_t header;
    uint16_t reserved0;
    uint32_t reserved1;
    uint64_t dep_signal[5];
    uint64_t reserved2;
    uint64_t completion_signal;
};

struct _hsa_generic_vendor_pkt
{
    uint32_t padding[14];
    Addr completion_signal;
};
// All HSA AQL packets are 64 bytes. Confirm that here.
static_assert(sizeof(_hsa_generic_vendor_pkt) == 64);

// AMD vendor-specific AQL packets. The sub-type is given by the amd_format
// field of the vendor header. Only hsa_amd_ext_kernel_dispatch launches a
// kernel; the others are ignored (ESCAPE_TO_IB is an ACQUIRE_MEM that gem5
// always performs before a dispatch anyway, BARRIER_VALUE is unimplemented).
enum hsa_amd_format
{
    hsa_amd_reserved = 0,
    hsa_amd_escape_to_ib = 1,
    hsa_amd_barrier_value = 2,
    hsa_amd_ext_kernel_dispatch = 3
};

struct hsa_amd_vendor_header_t
{
    uint32_t format : 8;
    uint32_t barrier : 1;
    uint32_t acquire_fence_scope : 2;
    uint32_t release_fence_scope : 2;
    uint32_t reserved1 : 3;
    uint32_t amd_format : 8;
    uint32_t reserved2 : 8;
};
static_assert(sizeof(hsa_amd_vendor_header_t) == 4);

struct hsa_amd_vendor_packet_t
{
    struct hsa_amd_vendor_header_t header;
    uint32_t packet_specific[13];
    Addr completion_signal;
};
static_assert(sizeof(hsa_amd_vendor_packet_t) == 64);

// MI455X (gfx1250) cluster-aware kernel dispatch packet. The grid is
// expressed as cluster_count * cluster_size * workgroup_size per dimension.
struct hsa_amd_ext_kernel_dispatch_t
{
    struct hsa_amd_vendor_header_t header;
    uint16_t workgroup_size_x;
    uint16_t workgroup_size_y;
    uint16_t workgroup_size_z;
    uint16_t reserved1;
    uint32_t cluster_count_x;
    uint16_t cluster_count_y;
    uint16_t cluster_count_z;
    uint8_t cluster_size_x;
    uint8_t cluster_size_y;
    uint8_t cluster_size_z;
    uint8_t perf_hint_group_mem_carveout : 7;
    uint8_t ignored : 1;
    uint32_t private_segment_size;
    uint32_t group_segment_size;
    Addr kernel_object;
    Addr kernarg_address;
    Addr dep_signal;
    Addr completion_signal;
};
static_assert(sizeof(hsa_amd_ext_kernel_dispatch_t) == 64);

} // namespace gem5

#endif // __DEV_HSA_HSA_PACKET_HH__
