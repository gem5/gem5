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

#ifndef __DEV_AMDGPU_MES_V12_PACKET_PROCESSOR__
#define __DEV_AMDGPU_MES_V12_PACKET_PROCESSOR__

#include "dev/amdgpu/mes/mes_packet_processor.hh"
#include "dev/amdgpu/mes/pm4_packet_processor.hh"
#include "dev/amdgpu/mes/pm4_queues.hh"
#include "dev/amdgpu/mes/v12_defines.hh"
#include "params/V12PacketProcessor.hh"

namespace gem5
{

class V12PacketProcessor : public MESPacketProcessor
{
  public:
    V12PacketProcessor(const V12PacketProcessorParams &p);

    /* Methods that implement MMIO regs */
    void
    readMMIO(PacketPtr pkt, Addr offset) override
    {}
    void writeMMIO(PacketPtr pkt, Addr mmio_offset) override;

    /**
     * This method start processing a MESQueue from the current read pointer
     * to the newly communicated write pointer (i.e., wptrOffset).
     */
    void process(MESQueue *q, Addr wptrOffset) override;

    /**
     * Update read index on doorbell rings. We use write index, however read
     * index == write index when the queue is empty. This allows us to save
     * previous read index when a queue is remapped. The remapped queue will
     * read from the previous read index rather than reset to zero.
     */
    void
    updateReadIndex(Addr offset, uint64_t rd_idx) override
    {}

    /**
     * Based on an offset communicated through doorbell write, the
     * packet processor identifies which queue needs processing.
     */
    MESQueue *getQueue(Addr offset, bool gfx = false) override;

  private:
    /* First graphics queue and packet for checkpointing. */
    v12_compute_mqd pq;
    V12AddQueue pq_pkt;

    /* First compute queue and packet for checkpointing. */
    v12_compute_mqd kiq;
    V12AddQueue kiq_pkt;

    /* A map of V12 queues based on doorbell offset */
    std::unordered_map<uint32_t, V12Queue *> queuesMap;

    /* Tracking of SDMA doorbell -> SDMA for writeback on remove queue. */
    std::unordered_map<uint32_t, SDMAEngine *> sdmaQueues;

    /**
     * The first graphics queue, the Primary Queueu a.k.a. RB0, is always
     * mapped. All queue details are communicated through MMIOs.
     */
    void mapPq(Addr offset);

    /**
     * The first compute queue, the Kernel Interface Queueu a.k.a. KIQ, is
     * always mapped. All queue details are communicated through MMIOs.
     */
    void mapKiq(Addr offset);

    /**
     * Create a new V12Queue based on a queue descriptor and an offset.
     */
    void newQueue(v12_compute_mqd *q, Addr offset, V12AddQueue *pkt = nullptr,
                  bool gfx = false);

    /**
     * This method decodes the next packet in a V12Queue.
     */
    void decodeNext(V12Queue *q);
    /**
     * This method calls other V12 packet processing methods based on the
     * header of a V12 packet.
     */
    void decodeHeader(V12Queue *q, V12Header header);
    void decodePM4Header(V12Queue *q, PM4Header header);

    /* Packet handlers */
    void setHWResources(V12Queue *q, void *dmaBuffer, V12Header header);
    void setHWResources1(V12Queue *q, void *dmaBuffer, V12Header header);
    void queryStatus(V12Queue *q, void *dmaBuffer, V12Header header);
    void addQueue(V12Queue *q, void *dmaBuffer, V12Header header);
    void removeQueue(V12Queue *q, void *dmaBuffer, V12Header header);
    void misc(V12Queue *q, void *dmaBuffer, V12Header header);

    void debugUnknownPacket(V12Queue *q, void *dmaBuffer, V12Header header);

    /* Type-3 packet handlers */
    void pm4MapQueues(V12Queue *q, PM4MapQueues *pkt);
    void pm4UnmapQueues(V12Queue *q, PM4UnmapQueues *pkt);
    void pm4QueryStatus(V12Queue *q, PM4QueryStatus *pkt);
    void pm4QueryStatusDone(V12Queue *q, PM4QueryStatus *pkt);
    void pm4WriteData(V12Queue *q, PM4WriteData *pkt, PM4Header header);
    void pm4WriteDataDone(V12Queue *q, PM4WriteData *pkt);
    void pm4WaitRegMem(V12Queue *q, PM4WaitRegMem *pkt);
    void pm4SetUconfigReg(V12Queue *q, PM4SetUconfigReg *pkt);
    void pm4ReleaseMem(V12Queue *q, PM4ReleaseMem *pkt);
    void pm4ReleaseMemDone(V12Queue *q, PM4ReleaseMem *pkt);
    void pm4IndirectBuffer(V12Queue *q, PM4IndirectBuf *pkt);

    /* Common packet methods */
    void sendCompletion(V12Status api_status);
    void v12Completion(uint64_t *fence_value);

    /* Method associated with packets. */
    void processComputeMQD(V12AddQueue *pkt, V12Queue *q, Addr addr,
                           v12_compute_mqd *mqd, uint16_t vmid);
    void processGfxMQD(V12AddQueue *pkt, V12Queue *q, Addr addr,
                       v12_compute_mqd *mqd, uint16_t vmid);
    void processSDMAMQD(V12AddQueue *pkt, V12Queue *q, Addr addr,
                        v12_sdma_mqd *mqd, uint16_t vmid);
    void deleteQueue(uint32_t doorbell_offset);

    /* Misc methods */
    void waitRegMem(V12Misc *pkt);

    /* MMIO helpers */
    uint32_t
    getKiqDoorbellOffset()
    {
        return kiq.doorbell & 0x1ffffffc;
    }
    int getIHClientId();
};

} // namespace gem5

#endif // __DEV_AMDGPU_MES_V12_PACKET_PROCESSOR__
