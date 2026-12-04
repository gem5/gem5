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

#include "dev/amdgpu/mes/v12_packet_processor.hh"

#include "debug/V12PacketProcessor.hh"
#include "dev/amdgpu/amdgpu_device.hh"
#include "dev/amdgpu/interrupt_handler.hh"
#include "dev/amdgpu/mes/mes_mmio.hh"
#include "dev/amdgpu/sdma_engine.hh"
#include "gpu-compute/gpu_command_processor.hh"
#include "mem/packet_access.hh"

namespace gem5
{

V12PacketProcessor::V12PacketProcessor(const V12PacketProcessorParams &p)
    : MESPacketProcessor(p)
{
    memset(&kiq, 0, sizeof(v12_compute_mqd));
    memset(&pq, 0, sizeof(v12_compute_mqd));
}

void
V12PacketProcessor::decodeHeader(V12Queue *q, V12Header header)
{
    // Check for type-3 packets (PM4 packets). The following type-3 packets
    // are supported: WRITE_DATA, COPY_DATA, WAIT_REG_MEM, INVALIDATE_TLBS,
    // SET_UCONFIG_REG, RELEASE_MEM, and INDIRECT_BUFFER. Type-0 packets are
    // V12 MES packets.
    DPRINTF(V12PacketProcessor, "MES packet header is %x\n", header.u32All);

    if (header.pkt_type == 3) {
        PM4Header pm4Header;
        pm4Header.ordinal = header.u32All;

        DPRINTF(V12PacketProcessor, "MES PM4 packet opcode %d header %#x\n",
                pm4Header.opcode, pm4Header.ordinal);

        decodePM4Header(q, pm4Header);

        return;
    }

    DPRINTF(V12PacketProcessor,
            "MES v12 packet type %d opcode %d dwsize %d "
            "(%#x)\n",
            header.type, header.opcode, header.dwsize, header.u32All);

    DmaVirtCallback<uint64_t> *cb = nullptr;
    void *dmaBuffer = nullptr;

    switch (header.opcode) {
        case V12_SCH_API_SET_HW_RSRC:
            dmaBuffer = new uint32_t[header.dwsize];
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                setHWResources(q, dmaBuffer, header);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(V12SetHwResources), cb,
                        dmaBuffer);
            break;
        case V12_SCH_API_SET_HW_RSRC_1:
            dmaBuffer = new uint32_t[header.dwsize];
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                setHWResources1(q, dmaBuffer, header);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(V12SetHwResources1), cb,
                        dmaBuffer);
            break;
        case V12_SCH_API_QUERY_SCHEDULER_STATUS:
            dmaBuffer = new uint32_t[header.dwsize];
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                queryStatus(q, dmaBuffer, header);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(V12QueryStatus), cb,
                        dmaBuffer);
            break;
        case V12_SCH_API_ADD_QUEUE:
            dmaBuffer = new uint32_t[header.dwsize];
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                addQueue(q, dmaBuffer, header);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(V12AddQueue), cb,
                        dmaBuffer);
            break;
        case V12_SCH_API_REMOVE_QUEUE:
            dmaBuffer = new uint32_t[header.dwsize];
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                removeQueue(q, dmaBuffer, header);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(V12RemoveQueue), cb,
                        dmaBuffer);
            break;
        case V12_SCH_API_MISC:
            dmaBuffer = new uint32_t[header.dwsize];
            cb = new DmaVirtCallback<uint64_t>(
                [=, this](const uint64_t &) { misc(q, dmaBuffer, header); });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(V12Misc), cb,
                        dmaBuffer);
            break;
        default:
            warn("Unknown MES v12 opcode: %d. Driver may hang.\n",
                 header.opcode);

            dmaBuffer = new uint32_t[header.dwsize];
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                debugUnknownPacket(q, dmaBuffer, header);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(V12Misc), cb,
                        dmaBuffer);
            break;
    }
}

void
V12PacketProcessor::decodePM4Header(V12Queue *q, PM4Header header)
{
    q->incRptr(sizeof(PM4Header));

    DmaVirtCallback<uint64_t> *cb = nullptr;
    void *dmaBuffer = nullptr;

    switch (header.opcode) {
        case IT_SET_RESOURCES:
            warn("MES PM4 SET_RESOURCES opcode is not implemented.\n");
            break;

        case IT_NOP: {
            DPRINTF(V12PacketProcessor, "PM4 NOP count %p\n", header.count);
            if (header.count != 0x3fff) {
                q->incRptr((header.count + 1) * sizeof(uint32_t));
            }
            decodeNext(q);
        } break;

        case IT_WRITE_DATA: {
            dmaBuffer = new PM4WriteData();
            DPRINTF(V12PacketProcessor,
                    "PM4 WRITE_DATA header: %x, count: %d\n", header.ordinal,
                    header.count);
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                pm4WriteData(q, (PM4WriteData *)dmaBuffer, header);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(PM4WriteData), cb,
                        dmaBuffer);
        } break;

        case IT_COPY_DATA:
            warn("MES PM4 COPY_DATA opcode is not implemented.\n");
            break;

        case IT_WAIT_REG_MEM: {
            dmaBuffer = new PM4WaitRegMem();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                pm4WaitRegMem(q, (PM4WaitRegMem *)dmaBuffer);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(PM4WaitRegMem), cb,
                        dmaBuffer);
        } break;

        case IT_INVALIDATE_TLBS: {
            DPRINTF(V12PacketProcessor,
                    "Functionally invalidating all TLBs\n");
            gpuDevice->getVM().invalidateTLBs();
            q->incRptr((header.count + 1) * sizeof(uint32_t));
            decodeNext(q);
        } break;

        case IT_SET_UCONFIG_REG: {
            dmaBuffer = new PM4SetUconfigReg();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                pm4SetUconfigReg(q, (PM4SetUconfigReg *)dmaBuffer);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(PM4SetUconfigReg), cb,
                        dmaBuffer);
        } break;

        case IT_RELEASE_MEM: {
            dmaBuffer = new PM4ReleaseMem();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                pm4ReleaseMem(q, (PM4ReleaseMem *)dmaBuffer);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(PM4ReleaseMem), cb,
                        dmaBuffer);
        } break;

        case IT_INDIRECT_BUFFER: {
            dmaBuffer = new PM4IndirectBuf();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                pm4IndirectBuffer(q, (PM4IndirectBuf *)dmaBuffer);
            });
            dmaReadVirt(getGARTAddr(q->rptr()), sizeof(PM4IndirectBuf), cb,
                        dmaBuffer);
        } break;

        default: {
            warn("PM4 packet opcode 0x%x not supported.\n", header.opcode);
            DPRINTF(V12PacketProcessor,
                    "PM4 packet opcode 0x%x not supported.\n", header.opcode);
            q->incRptr((header.count + 1) * sizeof(uint32_t));
            decodeNext(q);
        } break;
    }
}

void
V12PacketProcessor::process(MESQueue *q, Addr wptrOffset)
{
    V12Queue *v12q = dynamic_cast<V12Queue *>(q);
    assert(v12q);

    v12q->wptr(wptrOffset * sizeof(uint32_t));

    DPRINTF(V12PacketProcessor, "V12 process queue %d (%x)\n", v12q->id(),
            v12q->offset());

    if (!v12q->processing()) {
        v12q->processing(true);
        decodeNext(v12q);
    } else {
        warn("MES v12 process() called while queue is processing. May hang.");
    }
}

void
V12PacketProcessor::decodeNext(V12Queue *q)
{
    DPRINTF(V12PacketProcessor, "MES v12 decode queue %d rptr %p, wptr %p\n",
            q->id(), q->rptr(), q->wptr());

    if (q->rptr() != q->wptr()) {
        V12Header h = {};
        auto cb = new DmaVirtCallback<V12Header>(
            [=, this](V12Header header) { decodeHeader(q, header); }, h);
        dmaReadVirt(getGARTAddr(q->rptr()), sizeof(uint32_t), cb,
                    &cb->dmaBuffer);
    } else {
        DPRINTF(V12PacketProcessor, "Reached end of queue\n");

        // Reached the end of processable data in the queue. Switch out of IB
        // if this is an indirect buffer.
        assert(q->rptr() == q->wptr());
        q->processing(false);
        if (q->ib()) {
            q->ib(false);
            decodeNext(q);
        }

        // Write back rptr when the queue is empty. For static queues which
        // are not unmapped, this is how the driver knows there is enough
        // space in the queue to continue writing packets to the ring buffer.
        if (q->getMQD() && q->getMQD()->aqlRptr) {
            Addr addr = getGARTAddr(q->getMQD()->aqlRptr);
            uint32_t *data = new uint32_t;
            // gem5 stores rptr as a bytes offset while the driver expects
            // a dword offset. Convert the offset to dword count.
            *data = q->getRptr() >> 2;
            auto cb = new DmaVirtCallback<uint32_t>(
                [data](const uint32_t &) { delete data; });
            dmaWriteVirt(addr, sizeof(uint32_t), cb, data);
        }
    }
}

MESQueue *
V12PacketProcessor::getQueue(Addr offset, bool gfx)
{
    auto result = queuesMap.find(offset);
    if (result == queuesMap.end()) {
        if (gfx) {
            DPRINTF(V12PacketProcessor, "MES getQueue %x return PQ\n", offset);

            mapPq(offset);
        } else {
            DPRINTF(V12PacketProcessor, "MES getQueue %x return KIQ\n",
                    offset);

            mapKiq(offset);
        }

        return queuesMap[offset];
    }

    DPRINTF(V12PacketProcessor, "MES getQueue %x return %p\n", offset,
            result->second);

    return result->second;
}

void
V12PacketProcessor::mapKiq(Addr offset)
{
    DPRINTF(V12PacketProcessor, "Mapping KIQ\n");
    newQueue(&kiq, offset, &kiq_pkt, false);
}

void
V12PacketProcessor::mapPq(Addr offset)
{
    DPRINTF(V12PacketProcessor, "Mapping PQ\n");
    newQueue(&pq, offset, &pq_pkt, true);
}

void
V12PacketProcessor::newQueue(v12_compute_mqd *mqd, Addr offset,
                             V12AddQueue *pkt, bool gfx)
{
    int id = queuesMap.size();

    // 256 bytes aligned address.
    mqd->base <<= 8;
    V12Queue *q = new V12Queue(id, mqd, offset);

    queuesMap[offset] = q;

    QueueType qt;
    if (gfx) {
        gpuDevice->setDoorbellType(offset, QueueType::Gfx, getIpId());
    } else {
        qt = mqd->cp_hqd_aql_control ? QueueType::ComputeAQL
                                     : QueueType::Compute;
        gpuDevice->setDoorbellType(offset, qt, getIpId());
    }

    DPRINTF(V12PacketProcessor,
            "New V12 queue %d, base: %p doorbell: %p, "
            "size: %d, rptr: %x, wptr: %x\n",
            id, q->base(), q->offset(), q->size(), q->rptr(), q->wptr());

    q->me(gfx ? 0 : 1); // Force compute ME to always be 1
    q->pipe(pkt->pipe_id);
    q->queue(pkt->queue_id);

    // GFX MQDs (and compute MQDs with process_id == 0) are read from device
    // (VRAM) memory via the memory manager. The rest come from GART-translated
    // system memory. Record which so the MQD can be written back the same way.
    q->deviceBacked(gfx || (pkt && pkt->process_id == 0));
}

void
V12PacketProcessor::deleteQueue(uint32_t doorbell_offset)
{
    bool found = false;

    if (queuesMap.count(doorbell_offset)) {
        auto q = queuesMap[doorbell_offset];

        auto mqd = q->getMQD();
        mqd->base >>= 8;

        if (q->deviceBacked()) {
            // MQD lives in device (VRAM) memory.
            Addr mqd_base = q->mqdBase();
            auto cb = new EventFunctionWrapper(
                [=, this] {
                    DPRINTF(V12PacketProcessor,
                            "Wroteback device MQD for %x to %#lx\n",
                            doorbell_offset, mqd_base);
                },
                name());
            gpuDevice->getMemMgr()->writeRequest(
                mqd_base, (uint8_t *)mqd, sizeof(v12_compute_mqd), 0, cb);
        } else {
            // MQD lives in system memory at a GART address.
            Addr mqd_base = getGARTAddr(q->mqdBase());
            auto cb = new DmaVirtCallback<uint32_t>([=,
                                                     this](const uint32_t &) {
                DPRINTF(V12PacketProcessor, "Wroteback MQD for %x to %#lx\n",
                        doorbell_offset, mqd_base);
            });
            dmaWriteVirt(mqd_base, sizeof(v12_compute_mqd), cb, mqd);
        }

        queuesMap.erase(doorbell_offset);
        // Only AQL compute queues are registered with the HSA packet
        // processor (via setDeviceQueueDesc). GFX and non-AQL compute queues
        // are not, so unregistering them would assert on a missing queue id.
        if (mqd->cp_hqd_aql_control) {
            auto &hsa_pp = gpuDevice->CP()->hsaPacketProc();
            hsa_pp.unsetDeviceQueueDesc(q->id(), 8);
        }
        delete q;
        found = true;
    } else if (sdmaQueues.count(doorbell_offset)) {
        sdmaQueues[doorbell_offset]->unregisterQueue(doorbell_offset, false);
        sdmaQueues.erase(doorbell_offset);
        found = true;
    }

    gpuDevice->unsetDoorbell(doorbell_offset);

    warn_if(!found, "Removing queue at doorbell %x was not found\n",
            doorbell_offset);
}

void
V12PacketProcessor::setHWResources(V12Queue *q, void *dmaBuffer,
                                   V12Header header)
{
    V12SetHwResources *pkt = static_cast<V12SetHwResources *>(dmaBuffer);
    q->incRptr(sizeof(uint32_t) * header.dwsize);

    DPRINTF(V12PacketProcessor,
            "setHWResources sending completion signal "
            "to %#lx value %#lx\n",
            pkt->api_status.api_completion_fence_addr,
            pkt->api_status.api_completion_fence_value);

    sendCompletion(pkt->api_status);

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::setHWResources1(V12Queue *q, void *dmaBuffer,
                                    V12Header header)
{
    V12SetHwResources1 *pkt = static_cast<V12SetHwResources1 *>(dmaBuffer);
    q->incRptr(sizeof(uint32_t) * header.dwsize);

    DPRINTF(V12PacketProcessor,
            "setHWResources1 sending completion signal "
            "to %#lx value %#lx\n",
            pkt->api_status.api_completion_fence_addr,
            pkt->api_status.api_completion_fence_value);

    sendCompletion(pkt->api_status);

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::queryStatus(V12Queue *q, void *dmaBuffer, V12Header header)
{
    V12QueryStatus *pkt = static_cast<V12QueryStatus *>(dmaBuffer);
    q->incRptr(sizeof(uint32_t) * header.dwsize);

    DPRINTF(V12PacketProcessor,
            "queryStatus sending completion signal "
            "to %#lx value %#lx\n",
            pkt->api_status.api_completion_fence_addr,
            pkt->api_status.api_completion_fence_value);

    sendCompletion(pkt->api_status);

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::processComputeMQD(V12AddQueue *pkt, V12Queue *q, Addr addr,
                                      v12_compute_mqd *mqd, uint16_t vmid)
{
    Addr offset = pkt->doorbell_offset << 2;
    newQueue(mqd, offset, pkt);
    V12Queue *new_q = queuesMap[offset];
    gpuDevice->insertQId(vmid, new_q->id());

    if (mqd->cp_hqd_aql_control) {
        int mqd_size = (1 << ((mqd->cp_hqd_pq_control & 0x3f) + 1)) * 4;
        auto &hsa_pp = gpuDevice->CP()->hsaPacketProc();
        hsa_pp.setDeviceQueueDesc(mqd->aqlRptr, mqd->base, new_q->id(),
                                  mqd_size, 8, gpuDevice->getGfxVersion(),
                                  offset, mqd->mqdReadIndex);

        uint16_t new_vmid = gpuDevice->allocateVMID(pkt->process_id);

        gpuDevice->getVM().setPageTableBase(new_vmid,
                                            pkt->page_table_base_addr);
    }

    DPRINTF(V12PacketProcessor,
            "addQueue sending completion signal "
            "to %#lx value %#lx\n",
            pkt->api_status.api_completion_fence_addr,
            pkt->api_status.api_completion_fence_value);

    sendCompletion(pkt->api_status);

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::processGfxMQD(V12AddQueue *pkt, V12Queue *q, Addr addr,
                                  v12_compute_mqd *mqd, uint16_t vmid)
{
    Addr offset = pkt->doorbell_offset << 2;
    newQueue(mqd, offset, pkt, true);
    V12Queue *new_q = queuesMap[offset];
    gpuDevice->insertQId(vmid, new_q->id());

    DPRINTF(V12PacketProcessor,
            "addQueue sending completion signal "
            "to %#lx value %#lx\n",
            pkt->api_status.api_completion_fence_addr,
            pkt->api_status.api_completion_fence_value);

    sendCompletion(pkt->api_status);

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::processSDMAMQD(V12AddQueue *pkt, V12Queue *q, Addr addr,
                                   v12_sdma_mqd *mqd, uint16_t vmid)
{
    Addr offset = pkt->doorbell_offset << 2;
    assert(offset == mqd->sdmax_rlcx_doorbell_offset);

    SDMAEngine *sdma_eng = gpuDevice->getSDMAById(mqd->sdma_engine_id);
    sdmaQueues.insert({offset, sdma_eng});

    // Register user queue with SDMA
    sdma_eng->registerV12Queue(offset, addr, mqd);

    // Register doorbell with GPU device
    gpuDevice->setSDMAEngine(offset, sdma_eng);
    gpuDevice->setDoorbellType(offset, Sdma, getIpId());

    gpuDevice->processPendingDoorbells(offset);

    DPRINTF(V12PacketProcessor,
            "addQueue sending completion signal "
            "to %#lx value %#lx\n",
            pkt->api_status.api_completion_fence_addr,
            pkt->api_status.api_completion_fence_value);

    sendCompletion(pkt->api_status);

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::addQueue(V12Queue *q, void *dmaBuffer, V12Header header)
{
    V12AddQueue *pkt = static_cast<V12AddQueue *>(dmaBuffer);
    q->incRptr(sizeof(uint32_t) * header.dwsize);

    if (pkt->queue_type == V12_QUEUE_TYPE_GFX) {
        // GFX queues live in device (VRAM) memory.
        Addr addr = pkt->mqd_addr;

        DPRINTF(V12PacketProcessor,
                "addQueue setting up GFX queue "
                "from VRAM MQD addr %lx\n",
                addr);

        v12_compute_mqd *mqd = new v12_compute_mqd();
        memset(mqd, 0, sizeof(v12_compute_mqd));

        auto cb = new EventFunctionWrapper(
            [=, this] {
                processGfxMQD(pkt, q, addr, mqd, gpuDevice->lastVMID());
            },
            name());

        gpuDevice->getMemMgr()->readRequest(addr, (uint8_t *)mqd,
                                            sizeof(v12_compute_mqd), 0, cb);
    } else if (pkt->queue_type == V12_QUEUE_TYPE_COMPUTE) {
        // Compute queues live in device (VRAM) memory.
        Addr addr = pkt->mqd_addr;

        DPRINTF(V12PacketProcessor,
                "addQueue setting up compute queue "
                "from VRAM MQD addr %lx\n",
                addr);

        v12_compute_mqd *mqd = new v12_compute_mqd();
        memset(mqd, 0, sizeof(v12_compute_mqd));

        uint16_t last_vmid = gpuDevice->lastVMID();

        // Process ID 0 lives in device (VRAM) memory while non-zero Process
        // IDs live in system memory.
        if (pkt->process_id != 0) {
            auto cb =
                new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                    processComputeMQD(pkt, q, addr, mqd, last_vmid);
                });

            dmaReadVirt(getGARTAddr(addr), sizeof(v12_compute_mqd), cb,
                        (void *)mqd);
        } else {
            auto cb = new EventFunctionWrapper(
                [=, this] { processComputeMQD(pkt, q, addr, mqd, last_vmid); },
                name());

            gpuDevice->getMemMgr()->readRequest(
                addr, (uint8_t *)mqd, sizeof(v12_compute_mqd), 0, cb);
        }
    } else if (pkt->queue_type == V12_QUEUE_TYPE_SDMA) {
        // SDMA queues live in system memory.
        Addr addr = getGARTAddr(pkt->mqd_addr);

        DPRINTF(V12PacketProcessor,
                "addQueue setting up SDMA queue "
                "from GART MQD addr %lx\n",
                addr);

        v12_sdma_mqd *mqd = new v12_sdma_mqd();
        memset(mqd, 0, sizeof(v12_sdma_mqd));

        auto cb = new DmaVirtCallback<uint32_t>([=, this](const uint32_t &) {
            processSDMAMQD(pkt, q, addr, mqd, gpuDevice->lastVMID());
        });
        dmaReadVirt(addr, sizeof(v12_sdma_mqd), cb, mqd);
    } else if (pkt->queue_type == V12_QUEUE_TYPE_SCHQ) {
        // Schedule queues live in system memory.
        Addr addr = getGARTAddr(pkt->mqd_addr);

        DPRINTF(V12PacketProcessor,
                "addQueue setting up schedule queue "
                "from GART MQD addr %lx (%lx)\n",
                pkt->mqd_addr, addr);

        v12_compute_mqd *mqd = new v12_compute_mqd();
        memset(mqd, 0, sizeof(v12_compute_mqd));

        auto cb = new DmaVirtCallback<uint32_t>([=, this](const uint32_t &) {
            processComputeMQD(pkt, q, addr, mqd, gpuDevice->lastVMID());
        });
        dmaReadVirt(addr, sizeof(v12_compute_mqd), cb, mqd);
    } else {
        panic("Unknown queue type: %d\n", pkt->queue_type);
    }
}

void
V12PacketProcessor::removeQueue(V12Queue *q, void *dmaBuffer, V12Header header)
{
    V12RemoveQueue *pkt = static_cast<V12RemoveQueue *>(dmaBuffer);
    q->incRptr(sizeof(uint32_t) * header.dwsize);

    DPRINTF(V12PacketProcessor,
            "removeQueue sending completion signal "
            "to %#lx value %#lx\n",
            pkt->api_status.api_completion_fence_addr,
            pkt->api_status.api_completion_fence_value);

    deleteQueue(pkt->doorbell_offset << 2);

    sendCompletion(pkt->api_status);

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::waitRegMem(V12Misc *pkt)
{
    // Register updates in gem5 happen instantly, so these are just claiming
    // things were done.
    struct WAIT_REG_MEM wrm = pkt->wait_reg_mem;

    if (wrm.op == WRM_OPERATION__WAIT_REG_MEM) {
        panic("WAIT_REG_MEM op WAIT_REG_MEM unimplemented\n");
    } else if (wrm.op == WRM_OPERATION__WR_WAIT_WR_REG) {
        warn("WAIT_REG_MEM op WR_WAIT_WR_REG is nop in gem5\n");
    } else {
        panic("Unknown WAIT_REG_MEM op: %d\n", wrm.op);
    }
}

void
V12PacketProcessor::misc(V12Queue *q, void *dmaBuffer, V12Header header)
{
    V12Misc *pkt = static_cast<V12Misc *>(dmaBuffer);
    q->incRptr(sizeof(uint32_t) * header.dwsize);

    if (pkt->opcode == V12API_MISC__WRITE_REG) {
        panic("WRITE_REG unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__INV_GART) {
        panic("INV_GART unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__QUERY_STATUS) {
        panic("QUERY_STATUS unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__READ_REG) {
        panic("READ_REG unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__WAIT_REG_MEM) {
        waitRegMem(pkt);
    } else if (pkt->opcode == V12API_MISC__SET_SHADER_DEBUGGER) {
        warn("SET_SHADER_DEBUGGER unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__NOTIFY_WORK_ON_UNMAPPED_QUEUE) {
        panic("NOTIFY_WORK_ON_UNMAPPED_QUEUE unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__NOTIFY_TO_UNMAP_PROCESSES) {
        panic("NOTIFY_TO_UNMAP_PROCESSES unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__QUERY_HUNG_ENGINE_ID) {
        panic("QUERY_HUNG_ENGINE_ID unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__CHANGE_CONFIG) {
        warn("CHANGE_CONFIG unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__LAUNCH_CLEANER_SHADER) {
        panic("LAUNCH_CLEANER_SHADER unimplemented\n");
    } else if (pkt->opcode == V12API_MISC__SETUP_MES_DBGEXT) {
        panic("SETUP_MES_DBGEXT unimplemented\n");
    } else {
        panic("Unknown MES v12 MISC opcode: %d\n", pkt->opcode);
    }

    DPRINTF(V12PacketProcessor,
            "misc sending completion signal "
            "to %#lx value %#lx\n",
            pkt->api_status.api_completion_fence_addr,
            pkt->api_status.api_completion_fence_value);

    sendCompletion(pkt->api_status);

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::debugUnknownPacket(V12Queue *q, void *dmaBuffer,
                                       V12Header header)
{
    // Not really a V12Misc packet. Type is used to extract max_dwords_in_api.
    V12Misc *pkt = static_cast<V12Misc *>(dmaBuffer);
    q->incRptr(sizeof(uint32_t) * header.dwsize);

    delete pkt;
    decodeNext(q);

    panic("Unknown packet\n");
}

void
V12PacketProcessor::sendCompletion(V12Status api_status)
{
    uint64_t *fence_value = new uint64_t;
    *fence_value = api_status.api_completion_fence_value;

    auto cb = new DmaVirtCallback<uint32_t>(
        [=, this](const uint32_t &) { v12Completion(fence_value); });

    dmaWriteVirt(getGARTAddr(api_status.api_completion_fence_addr),
                 sizeof(uint64_t), cb, fence_value);
}

void
V12PacketProcessor::v12Completion(uint64_t *fence_value)
{
    DPRINTF(V12PacketProcessor, "v12Completion wrote %#lx\n", *fence_value);

    delete fence_value;
}

/* Type-3 packet methods */
void
V12PacketProcessor::pm4WriteData(V12Queue *q, PM4WriteData *pkt, PM4Header h)
{
    DPRINTF(V12PacketProcessor,
            "PM4 WRITE_DATA destSel: %d addrIncr: %d "
            "resume: %d writeConfirm: %d cachePolicy: %d destAddr: %#lx "
            "data: %#x\n",
            pkt->destSel, pkt->addrIncr, pkt->resume, pkt->writeConfirm,
            pkt->cachePolicy, pkt->destAddr, pkt->data);

    q->incRptr(sizeof(PM4WriteData));

    if (pkt->destSel == 5) {
        // Memory address destination
        Addr addr = getGARTAddr(pkt->destAddr);

        // This is a variable length packet. The size of the packet is in
        // the header.count field and is set as Number Of Dwords - 1. This
        // packet is 4 bytes minuimum meaning the count is minimum 3. To
        // get the number of dwords of data subtract two from the count.
        unsigned size = (h.count - 2) * sizeof(uint32_t);

        DPRINTF(V12PacketProcessor, "Writing %d bytes to %#lx\n", size, addr);
        auto cb = new DmaVirtCallback<uint32_t>(
            [=, this](const uint32_t &) { pm4WriteDataDone(q, pkt); });
        dmaWriteVirt(addr, size, cb, &pkt->data);

        if (!pkt->writeConfirm) {
            delete pkt;
            decodeNext(q);
        }
    } else if (pkt->destSel == 0) {
        // Convert dword address destination to byte address.
        Addr byte_addr = pkt->destAddr << 2;

        gpuDevice->setRegVal(byte_addr, pkt->data);

        // setRegVal is instant on the simulated device so we ignore write
        // confirm.
        delete pkt;
        decodeNext(q);
    } else {
        fatal("Unknown PM4 writeData destination %d\n", pkt->destSel);
    }
}

void
V12PacketProcessor::pm4WriteDataDone(V12Queue *q, PM4WriteData *pkt)
{
    Addr addr = getGARTAddr(pkt->destAddr);

    DPRINTF(V12PacketProcessor, "PM4 WRITE_DATA %#x to %#lx completed\n",
            pkt->data, addr);

    bool write_confirm = pkt->writeConfirm;
    delete pkt;

    if (write_confirm) {
        decodeNext(q);
    }
}

void
V12PacketProcessor::pm4WaitRegMem(V12Queue *q, PM4WaitRegMem *pkt)
{
    warn("pm4WaitRegMem treated as nop, assumes success\n");
    DPRINTF(V12PacketProcessor,
            "PM4 WAIT_REG_MEM function: %d memSpace: %d "
            "operation: %d memAddrLo: %#x memAddrHi: %#x reference: %#x "
            "mask: %#x pollInterval: %d\n",
            pkt->function, pkt->memSpace, pkt->operation, pkt->memAddrLo,
            pkt->memAddrHi, pkt->reference, pkt->mask, pkt->pollInterval);

    q->incRptr(sizeof(PM4WaitRegMem));

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::pm4SetUconfigReg(V12Queue *q, PM4SetUconfigReg *pkt)
{
    DPRINTF(V12PacketProcessor, "PM4 SET_UCONFIG_REG offset: %x data: %x\n",
            pkt->offset, pkt->data);

    q->incRptr(sizeof(PM4SetUconfigReg));

    // SET_UCONFIG_REG_START and pkt->offset are dword addresses
    uint32_t reg_addr = (PACKET3_SET_UCONFIG_REG_START + pkt->offset) * 4;

    // Additional CPs respond to addresses 0x40000 apart. This was determined
    // empirically by observing the behavior of bringup simulations.
    reg_addr += 0x40000 * getIpId();
    DPRINTF(V12PacketProcessor, "SetUconfig offset hacked to %x\n", reg_addr);

    gpuDevice->setRegVal(reg_addr, pkt->data);

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::pm4ReleaseMem(V12Queue *q, PM4ReleaseMem *pkt)
{
    DPRINTF(V12PacketProcessor,
            "PM4 RELEASE_MEM event: %d eventIdx: %d "
            "l1Volatile: %d l2Volatile: %d l2WB: %d, l1Inv: %d l2Inv: %d "
            "l2NC: %d, l2WC: %d l2Meta: %d cachePolicy: %d execute: %d "
            "destSelect: %d intSelect: %d dataSelect: %d addr: %#lx data: "
            "%#lx intCtxId: %x\n",
            pkt->event, pkt->eventIdx, pkt->l1Volatile, pkt->l2Volatile,
            pkt->l2WB, pkt->l1Inv, pkt->l2Inv, pkt->l2NC, pkt->l2WC,
            pkt->l2Meta, pkt->cachePolicy, pkt->execute, pkt->destSelect,
            pkt->intSelect, pkt->dataSelect, pkt->addr, pkt->data,
            pkt->intCtxId);

    q->incRptr(sizeof(PM4ReleaseMem));

    Addr addr = getGARTAddr(pkt->addr);

    if (pkt->dataSelect == 1) {
        auto cb = new DmaVirtCallback<uint32_t>(
            [=, this](const uint32_t &) { pm4ReleaseMemDone(q, pkt); },
            pkt->dataLo);
        dmaWriteVirt(addr, sizeof(uint32_t), cb, &cb->dmaBuffer);
    } else {
        panic("Unimplemented PM4ReleaseMem.dataSelect");
    }
}

void
V12PacketProcessor::pm4ReleaseMemDone(V12Queue *q, PM4ReleaseMem *pkt)
{
    Addr addr = getGARTAddr(pkt->addr);

    DPRINTF(V12PacketProcessor, "PM4 RELEASE_MEM wrote %d to %#lx\n",
            pkt->dataLo, addr);

    if (pkt->intSelect == 2) {
        DPRINTF(V12PacketProcessor,
                "PM4 interrupt id: %d ctx: %d me: %d "
                "pipe: %d queueSlot: %d\n",
                q->id(), pkt->intCtxId, q->me(), q->pipe(), q->queue());

        uint8_t ringId = 0;
        if (q->id() != 0) {
            ringId = (q->queue() << 4) | (q->me() << 2) | q->pipe();
        }
        // The driver function gfx_v12_1_ih_to_xcc_inst() decodes the node as:
        //   xcc = (ih_node & 0x7) - 2 + (ih_node >> 3) * 4
        // so physical XCC 0 requires ih_node == 2. Currently only single-XCC
        // configurations are supported in gem5.
        constexpr int gfx12_xcc0_ih_node = 2;
        gpuDevice->getIH()->prepareInterruptCookie(pkt->intCtxId, ringId,
                                                   getIHClientId(), CP_EOP,
                                                   gfx12_xcc0_ih_node);
        gpuDevice->getIH()->submitInterruptCookie();
    }

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::pm4IndirectBuffer(V12Queue *q, PM4IndirectBuf *pkt)
{
    DPRINTF(V12PacketProcessor,
            "PM4 INDIRECT_BUFFER ibBase: %#lx ibSize: %dB "
            "chain: %d poll: %d valid: %d vmid: %d cachePolicy: %d priv: %d\n",
            pkt->ibBase, pkt->ibSize, pkt->chain, pkt->poll, pkt->valid,
            pkt->vmid, pkt->cachePolicy, pkt->priv);

    q->incRptr(sizeof(PM4IndirectBuf));

    q->ib(true);
    q->ibBase(pkt->ibBase);
    q->wptr(pkt->ibSize * sizeof(uint32_t));

    delete pkt;
    decodeNext(q);
}

void
V12PacketProcessor::writeMMIO(PacketPtr pkt, Addr mmio_offset)
{
    switch (mmio_offset) {
        case MI455X_CP_MQD_BASE_ADDR:
            kiq.cp_mqd_base_addr_lo = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_MQD_BASE_ADDR_HI:
            kiq.cp_mqd_base_addr_hi = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_ACTIVE:
            kiq.cp_hqd_active = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_VMID:
            kiq.cp_hqd_vmid = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PERSISTENT_STATE:
            kiq.cp_hqd_persistent_state = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_BASE:
            kiq.cp_hqd_pq_base_lo = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_BASE_HI:
            kiq.cp_hqd_pq_base_hi = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_RPTR_REPORT_ADDR:
            kiq.cp_hqd_pq_rptr_report_addr_lo = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_RPTR_REPORT_ADDR_HI:
            kiq.cp_hqd_pq_rptr_report_addr_hi = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_WPTR_POLL_ADDR:
            kiq.cp_hqd_pq_wptr_poll_addr_lo = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_WPTR_POLL_ADDR_HI:
            kiq.cp_hqd_pq_wptr_poll_addr_hi = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_DOORBELL_CONTROL:
            kiq.cp_hqd_pq_doorbell_control = pkt->getLE<uint32_t>();
            gpuDevice->setDoorbellType(getKiqDoorbellOffset(), Compute,
                                       getIpId());
            break;
        case MI455X_CP_HQD_PQ_CONTROL:
            kiq.cp_hqd_pq_control = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_IB_BASE_ADDR:
            kiq.cp_hqd_ib_base_addr_lo = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_RPTR:
            kiq.cp_hqd_pq_rptr = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_WPTR_LO:
            kiq.cp_hqd_pq_wptr_lo = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_PQ_WPTR_HI:
            kiq.cp_hqd_pq_wptr_hi = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_MQD_CONTROL:
            kiq.cp_mqd_control = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_DEQUEUE_REQUEST:
            kiq.cp_hqd_dequeue_request = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_EOP_BASE_ADDR:
            kiq.cp_hqd_eop_base_addr_lo = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_EOP_BASE_ADDR_HI:
            kiq.cp_hqd_eop_base_addr_hi = pkt->getLE<uint32_t>();
            break;
        case MI455X_CP_HQD_EOP_CONTROL:
            kiq.cp_hqd_eop_control = pkt->getLE<uint32_t>();
            break;
        // Ignored explicitly to reduce unknown MMIO debug noise. No features
        // configured by these MMIOs are supported in gem5.
        case MI455X_CP_RB_DOORBELL_RANGE_LOWER:
        case MI455X_CP_RB_DOORBELL_RANGE_UPPER:
        case MI455X_CP_MEC_DOORBELL_RANGE_LOWER:
        case MI455X_CP_MEC_DOORBELL_RANGE_UPPER:
        case MI455X_CP_INT_CNTL_RING0:
        case MI455X_CP_DEBUG:
        case MI455X_CP_ME1_PIPE0_INT_CNTL:
        case MI455X_CP_ME1_PIPE1_INT_CNTL:
        case MI455X_CP_PFP_PRGRM_CNTR_START:
        case MI455X_CP_ME_PRGRM_CNTR_START:
        case MI455X_CP_PFP_PRGRM_CNTR_START_HI:
        case MI455X_CP_ME_PRGRM_CNTR_START_HI:
        case MI455X_SPI_GDBG_PER_VMID_CNTL:
        case MI455X_CP_DEVICE_ID:
        case MI455X_CP_MAX_CONTEXT:
        case MI455X_CP_HQD_GFX_CONTROL:
            DPRINTF(V12PacketProcessor, "MES ignoring MMIO %#x %#x\n",
                    mmio_offset, pkt->getAddr());
            break;
        default:
            DPRINTF(V12PacketProcessor, "MES write of unknown MMIO %#x %#x\n",
                    mmio_offset, pkt->getAddr());
            break;
    }
}

int
V12PacketProcessor::getIHClientId()
{
    return SOC15_IH_CLIENTID_GRBM_CP;
}

} // namespace gem5
