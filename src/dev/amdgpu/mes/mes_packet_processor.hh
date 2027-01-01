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

#ifndef __DEV_AMDGPU_MES_PACKET_PROCESSOR__
#define __DEV_AMDGPU_MES_PACKET_PROCESSOR__

#include "dev/amdgpu/mes/mes_queue.hh"
#include "dev/dma_virt_device.hh"
#include "params/MESPacketProcessor.hh"

namespace gem5
{

class AMDGPUDevice;

class MESPacketProcessor : public DmaVirtDevice
{
    int _ipId;
    AddrRange _mmioRange;

  protected:
    AMDGPUDevice *gpuDevice;

    Addr getGARTAddr(Addr addr) const;

  public:
    MESPacketProcessor(const MESPacketProcessorParams &p)
        : DmaVirtDevice(p), _ipId(p.ip_id), _mmioRange(p.mmio_range)
    {}

    /**
     * This method start processing a MESQueue from the current read pointer
     * to the newly communicated write pointer (i.e., wptrOffset).
     */
    virtual void process(MESQueue *q, Addr wptrOffset) = 0;

    /**
     * Update read index on doorbell rings. We use write index, however read
     * index == write index when the queue is empty. This allows us to save
     * previous read index when a queue is remapped. The remapped queue will
     * read from the previous read index rather than reset to zero.
     */
    virtual void
    updateReadIndex(Addr offset, uint64_t rd_idx)
    {}

    /**
     * Based on an offset communicated through doorbell write, the
     * micro engine scheduler identifies which queue needs processing.
     */
    virtual MESQueue *
    getQueue(Addr offset, bool gfx = false)
    {
        return nullptr;
    }

    /* gfx9 and gfx12 mostly translate through GART using this common method */
    TranslationGenPtr translate(Addr vaddr, Addr size) override;

    /**
     * Methods that implement MMIO regs. Read/Write are optional. This class
     * will return a warning if not implemented.
     */
    AddrRange
    getMMIORange() const
    {
        return _mmioRange;
    }
    virtual void
    readMMIO(PacketPtr pkt, Addr offset)
    {}
    virtual void
    writeMMIO(PacketPtr pkt, Addr mmio_offset)
    {}

    /**
     * For GPUs with multiple CPs, get the ID of this MES packet processor.
     */
    int
    getIpId() const
    {
        return _ipId;
    }

    /* Used to get handles to other IP blocks */
    void
    setGPUDevice(AMDGPUDevice *gpu_device)
    {
        gpuDevice = gpu_device;
    }

    /* Not needed by MES but must be defined as they are pure virtual */
    Tick
    write(PacketPtr pkt) override
    {
        return 0;
    }
    Tick
    read(PacketPtr pkt) override
    {
        return 0;
    }
    AddrRangeList getAddrRanges() const override;
};

} // namespace gem5

#endif // __DEV_AMDGPU_MES_PACKET_PROCESSOR__
