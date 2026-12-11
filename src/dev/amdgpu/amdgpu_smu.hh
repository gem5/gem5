/*
 * Copyright (c) 2025 Advanced Micro Devices, Inc.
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

#ifndef __DEV_AMDGPU_AMDGPU_SMU__
#define __DEV_AMDGPU_AMDGPU_SMU__

#include "mem/packet.hh"

namespace gem5
{

class AMDGPUDevice;

#define MI200_SMUIO_MCM_CONFIG 0x0024

// MP1 (SMU) public SMN register space. The driver reaches these indirectly
// through the NBIO PCIE_INDEX/DATA pair, so they arrive at the device as full
// SMN addresses in the [0x03b00000, 0x03c00000) window rather than as offsets
// within an MMIO aperture.
#define AMDGPU_MP1_PUBLIC_BASE 0x03b00000
#define AMDGPU_MP1_PUBLIC_MASK 0xfff00000

// gfx1250 address for smnMP1_FIRMWARE_FLAGS and fields checked by the driver.
#define MP1_SMN_FIRMWARE_FLAGS 0x03b10028
#define MP1_FIRMWARE_FLAGS_INTERRUPTS_ENABLED 0x00000001

// True for any address in the MP1 public SMN window (see above).
inline bool
isMp1PublicReg(uint64_t offset)
{
    return (offset & AMDGPU_MP1_PUBLIC_MASK) == AMDGPU_MP1_PUBLIC_BASE;
}

/**
 * Handle MMIO reads/writes to register with "SMU" prefix.
 */
class AMDGPUSmu
{
  public:
    AMDGPUSmu() = default;

    void readMMIO(PacketPtr pkt, Addr offset);
    void writeMMIO(PacketPtr pkt, Addr offset);

    void setGPUDevice(AMDGPUDevice *gpu_device);

  private:
    AMDGPUDevice *gpuDevice;
};

} // namespace gem5

#endif // __DEV_AMDGPU_AMDGPU_SMU__
