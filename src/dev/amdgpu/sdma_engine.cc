/*
 * Copyright (c) 2021 Advanced Micro Devices, Inc.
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

#include "dev/amdgpu/sdma_engine.hh"

#include "arch/amdgpu/common/pagetable_walker.hh"
#include "arch/generic/mmu.hh"
#include "debug/SDMAData.hh"
#include "debug/SDMAEngine.hh"
#include "dev/amdgpu/interrupt_handler.hh"
#include "dev/amdgpu/sdma_commands.hh"
#include "dev/amdgpu/sdma_mmio.hh"
#include "gpu-compute/gpu_command_processor.hh"
#include "mem/packet.hh"
#include "mem/packet_access.hh"
#include "params/SDMAEngine.hh"

namespace gem5
{

SDMAEngine::SDMAEngine(const SDMAEngineParams &p)
    : DmaVirtDevice(p),
      id(0),
      gfxBase(0),
      gfxRptr(0),
      gfxDoorbell(0),
      gfxDoorbellOffset(0),
      gfxWptr(0),
      pageBase(0),
      pageRptr(0),
      pageDoorbell(0),
      pageDoorbellOffset(0),
      pageWptr(0),
      gpuDevice(nullptr),
      walker(p.walker),
      mmioBase(p.mmio_base),
      mmioSize(p.mmio_size)
{
    gfx.ib(&gfxIb);
    gfxIb.parent(&gfx);
    gfx.valid(true);
    gfxIb.valid(true);
    gfx.queueType(SDMAGfx);
    gfxIb.queueType(SDMAGfx);

    page.ib(&pageIb);
    pageIb.parent(&page);
    page.valid(true);
    pageIb.valid(true);
    page.queueType(SDMAPage);
    pageIb.queueType(SDMAPage);

    rlc0.ib(&rlc0Ib);
    rlc0Ib.parent(&rlc0);

    rlc1.ib(&rlc1Ib);
    rlc1Ib.parent(&rlc1);
}

void
SDMAEngine::setGPUDevice(AMDGPUDevice *gpu_device)
{
    gpuDevice = gpu_device;
    walker->setDevRequestor(gpuDevice->vramRequestorId());
    walker->setGPUDevice(gpu_device);
}

int
SDMAEngine::getIHClientId(int _id)
{
    switch (_id) {
        case 0:
            return SOC15_IH_CLIENTID_SDMA0;
        case 1:
            return SOC15_IH_CLIENTID_SDMA1;
        case 2:
            return SOC15_IH_CLIENTID_SDMA2;
        case 3:
            return SOC15_IH_CLIENTID_SDMA3;
        case 4:
            return SOC15_IH_CLIENTID_SDMA4;
        case 5:
            return SOC15_IH_CLIENTID_SDMA5;
        case 6:
            return SOC15_IH_CLIENTID_SDMA6;
        case 7:
            return SOC15_IH_CLIENTID_SDMA7;
        default:
            panic("Unknown SDMA id");
    }
}

Addr
SDMAEngine::getGARTAddr(Addr addr) const
{
    if (!gpuDevice->getVM().inAGP(addr)) {
        Addr low_bits = bits(addr, 11, 0);
        addr = (((addr >> 12) << 3) << 12) | low_bits;
    }
    return addr;
}

Addr
SDMAEngine::getDeviceAddress(Addr raw_addr)
{
    // SDMA packets can access both host and device memory as either a source
    // or destination address. We don't know which until it is translated, so
    // we do a dummy functional translation to determine if the address
    // resides in system memory or not.
    auto tgen = translate(raw_addr, 64);
    auto addr_range = *(tgen->begin());
    Addr tmp_addr = addr_range.paddr;
    DPRINTF(SDMAEngine, "getDeviceAddress raw_addr %#lx -> %#lx\n", raw_addr,
            tmp_addr);

    // SDMA packets will access device memory through the MMHUB aperture in
    // supervisor mode (vmid == 0) and in user mode (vmid > 0). In the case
    // of vmid == 0 the address is already an MMHUB address in the packet,
    // so simply subtract the MMHUB base. For vmid > 0 the address is a
    // virtual address that must first be translated. The translation will
    // return an MMHUB address, then we can similarly subtract the base to
    // get the device address. Otherwise, for host, device address is 0.
    Addr device_addr = 0;
    if ((gpuDevice->getVM().inMMHUB(raw_addr) && cur_vmid == 0) ||
        (gpuDevice->getVM().inMMHUB(tmp_addr) && cur_vmid != 0)) {
        if (cur_vmid == 0) {
            device_addr = raw_addr - gpuDevice->getVM().getMMHUBBase();
        } else {
            device_addr = tmp_addr - gpuDevice->getVM().getMMHUBBase();
        }
    } else if (cur_vmid == 0 && raw_addr < gpuDevice->getVRAMSize() &&
               !gpuDevice->getVM().gartMapped(getGARTAddr(raw_addr))) {
        // GFX12 (SDMA v7) addresses device memory as a raw framebuffer
        // physical address rather than through the MMHUB aperture. Such an
        // address is local VRAM and is not mapped by the GART, so it is
        // distinguished from a GART virtual address (which resolves to system
        // memory) by checking the GART table. The raw address is already the
        // device memory offset.
        device_addr = raw_addr;
    }

    return device_addr;
}

/**
 * GPUController will perform DMA operations on VAs, and because
 * page faults are not currently supported for GPUController, we
 * must be able to find the pages mapped for the process.
 */
TranslationGenPtr
SDMAEngine::translate(Addr vaddr, Addr size)
{
    if (cur_vmid > 0) {
        // Only user translation is available to user queues (vmid > 0)
        return TranslationGenPtr(new AMDGPUVM::UserTranslationGen(
            &gpuDevice->getVM(), walker, cur_vmid, vaddr, size));
    } else if (gpuDevice->getVM().inAGP(vaddr)) {
        // Use AGP translation gen
        return TranslationGenPtr(
            new AMDGPUVM::AGPTranslationGen(&gpuDevice->getVM(), vaddr, size));
    } else if (gpuDevice->getVM().inMMHUB(vaddr)) {
        // Use MMHUB translation gen
        return TranslationGenPtr(new AMDGPUVM::MMHUBTranslationGen(
            &gpuDevice->getVM(), vaddr, size));
    }

    // Assume GART otherwise as this is the only other translation aperture
    // available to the SDMA engine processor.
    return TranslationGenPtr(
        new AMDGPUVM::GARTTranslationGen(&gpuDevice->getVM(), vaddr, size));
}

void
SDMAEngine::registerRLCQueue(Addr doorbell, Addr mqdAddr, SDMAQueueDesc *mqd,
                             bool isStatic, bool isDeviceBacked)
{
    uint32_t rlc_size = 4UL << bits(mqd->sdmax_rlcx_rb_cntl, 6, 1);
    Addr rptr_wb_addr = mqd->sdmax_rlcx_rb_rptr_addr_hi;
    rptr_wb_addr <<= 32;
    rptr_wb_addr |= mqd->sdmax_rlcx_rb_rptr_addr_lo;
    bool priv = bits(mqd->sdmax_rlcx_rb_cntl, 23, 23);

    // Get first free RLC
    if (!rlc0.valid()) {
        DPRINTF(SDMAEngine, "Doorbell %lx mapped to RLC0\n", doorbell);
        rlcInfo[0] = doorbell;
        rlc0.valid(true);
        rlc0.base(mqd->rb_base << 8);
        rlc0.size(rlc_size);
        rlc0.rptr(0);
        rlc0.incRptr(mqd->rptr);
        rlc0.setWptr(mqd->wptr);
        rlc0.rptrWbAddr(rptr_wb_addr);
        rlc0.processing(false);
        rlc0.setMQD(mqd);
        rlc0.setMQDAddr(mqdAddr);
        rlc0.setPriv(priv);
        rlc0.setStatic(isStatic);
        rlc0.setDeviceBacked(isDeviceBacked);
    } else if (!rlc1.valid()) {
        DPRINTF(SDMAEngine, "Doorbell %lx mapped to RLC1\n", doorbell);
        rlcInfo[1] = doorbell;
        rlc1.valid(true);
        rlc1.base(mqd->rb_base << 8);
        rlc1.size(rlc_size);
        rlc1.rptr(0);
        rlc1.incRptr(mqd->rptr);
        rlc1.setWptr(mqd->wptr);
        rlc1.rptrWbAddr(rptr_wb_addr);
        rlc1.processing(false);
        rlc1.setMQD(mqd);
        rlc1.setMQDAddr(mqdAddr);
        rlc1.setPriv(priv);
        rlc1.setStatic(isStatic);
        rlc1.setDeviceBacked(isDeviceBacked);
    } else {
        panic("No free RLCs. Check they are properly unmapped.");
    }
}

void
SDMAEngine::registerV12Queue(Addr doorbell, Addr mqdAddr, v12_sdma_mqd *mqd)
{
    uint32_t rlc_size = 4UL << bits(mqd->sdmax_rlcx_rb_cntl, 5, 1);
    bool priv = bits(mqd->sdmax_rlcx_rb_cntl, 23, 23);
    int vmid = 1;
    bool isStatic = false;

    int queue_id = mqd->sdma_queue_id;
    DPRINTF(SDMAEngine,
            "Registering V12 SDMA queue %d doorbell %#lx "
            "base %#lx size %d\n",
            queue_id, doorbell, mqd->rb_base << 8, rlc_size);

    SDMAQueue *q = nullptr;
    if (queue_id == 0) {
        panic_if(rlc0.valid(), "V12 queue id 0 already in use\n");
        rlcInfo[0] = doorbell;
        q = &rlc0;
    } else {
        panic_if(rlc1.valid(), "V12 queue id 1 already in use\n");
        rlcInfo[1] = doorbell;
        q = &rlc1;
    }

    q->valid(true);
    q->base(mqd->rb_base << 8);
    q->size(rlc_size);
    q->rptr(0);
    q->incRptr(mqd->rptr);
    q->setWptr(mqd->wptr);
    q->rptrWbAddr(mqd->rptr_wb_addr);
    q->processing(false);
    q->setV12MQD(mqd);
    q->setMQDAddr(mqdAddr);
    q->setPriv(priv);
    q->setStatic(isStatic);
    q->vmid(vmid);

    doorbellToQueue[doorbell] = queue_id;
}

void
SDMAEngine::gcrRequest(SDMAQueue *q, sdmaGcrRequest *pkt, bool user)
{
    q->incRptr(sizeof(sdmaGcrRequest));

    uint64_t baseVA = 0, limitVA = 0;
    replaceBits(baseVA, 31, 7, pkt->baseVaLo);
    replaceBits(baseVA, 56, 32, pkt->baseVaHi);
    replaceBits(limitVA, 15, 7, pkt->limitVaLo);
    replaceBits(limitVA, 56, 48, pkt->limitVaHi);

    uint32_t gcrControl = 0;
    replaceBits(gcrControl, 15, 0, pkt->gcrControlLo);
    replaceBits(gcrControl, 18, 16, pkt->gcrControlHi);

    DPRINTF(SDMAEngine,
            "GCR request baseVA: %#lx limitVA: %#lx "
            "control: %d vmid: %d\n",
            baseVA, limitVA, gcrControl, pkt->vmid);

    delete pkt;
    decodeNext(q);
}

void
SDMAEngine::unregisterQueue(Addr doorbell, bool unmap_static)
{
    bool isGfx12 = gpuDevice->getGfxVersion() == GfxVersion::gfx1250;

    if (!isGfx12) {
        unregisterRLCQueue(doorbell, unmap_static);
        return;
    }

    DPRINTF(SDMAEngine, "Unregistering V12 SDMA queue at %#lx\n", doorbell);

    SDMAQueue *q = nullptr;
    if (rlcInfo[0] == doorbell) {
        if (!unmap_static && rlc0.isStatic()) {
            DPRINTF(SDMAEngine, "V12 queue 0 is static, skipping\n");
            return;
        }
        q = &rlc0;
        rlcInfo[0] = 0;
    } else if (rlcInfo[1] == doorbell) {
        if (!unmap_static && rlc1.isStatic()) {
            DPRINTF(SDMAEngine, "V12 queue 1 is static, skipping\n");
            return;
        }
        q = &rlc1;
        rlcInfo[1] = 0;
    } else {
        panic("Cannot unregister: no V12 SDMA queue at %#lx\n", doorbell);
    }

    v12_sdma_mqd *mqd = q->getV12MQD();
    if (mqd) {
        mqd->rptr = q->globalRptr();
        mqd->wptr = q->getWptr();
        auto cb = new DmaVirtCallback<uint32_t>([](const uint32_t &) {});
        dmaWriteVirt(q->getMQDAddr(), sizeof(v12_sdma_mqd), cb, mqd);
    } else {
        warn("V12 SDMA queue MQD address invalid at %#lx\n", doorbell);
    }

    q->valid(false);
    gpuDevice->unsetDoorbell(doorbell);
    doorbellToQueue.erase(doorbell);
}

void
SDMAEngine::unregisterRLCQueue(Addr doorbell, bool unmap_static)
{
    DPRINTF(SDMAEngine, "Unregistering RLC queue at %#lx\n", doorbell);
    if (rlcInfo[0] == doorbell) {
        if (!unmap_static && rlc0.isStatic()) {
            DPRINTF(SDMAEngine, "RLC0 is static. Will not unregister.\n");
            return;
        }

        SDMAQueueDesc *mqd = rlc0.getMQD();
        if (mqd) {
            DPRINTF(SDMAEngine, "Writing RLC0 SDMAMQD back to %#lx\n",
                    rlc0.getMQDAddr());

            mqd->rptr = rlc0.globalRptr();
            mqd->wptr = rlc0.getWptr();

            if (rlc0.isDeviceBacked()) {
                Addr addr = rlc0.getMQDAddr();
                ChunkGenerator gen(addr, sizeof(SDMAQueueDesc),
                                   AMDGPU_MMHUB_PAGE_SIZE);
                uint8_t *buf = (uint8_t *)mqd;
                Addr chunk_addr = addr;
                for (; !gen.done(); gen.next()) {
                    gpuDevice->getMemMgr()->writeRequest(
                        chunk_addr, buf, gen.size(), 0, nullptr);
                    buf += gen.size();
                    chunk_addr += gen.size();
                }
            } else {
                auto cb =
                    new DmaVirtCallback<uint32_t>([](const uint32_t &) {});
                dmaWriteVirt(rlc0.getMQDAddr(), sizeof(SDMAQueueDesc), cb,
                             mqd);
            }
        } else {
            warn("RLC0 SDMAMQD address invalid\n");
        }
        rlc0.valid(false);
        rlcInfo[0] = 0;
    } else if (rlcInfo[1] == doorbell) {
        if (!unmap_static && rlc1.isStatic()) {
            DPRINTF(SDMAEngine, "RLC1 is static. Will not unregister.\n");
            return;
        }

        SDMAQueueDesc *mqd = rlc1.getMQD();
        if (mqd) {
            DPRINTF(SDMAEngine, "Writing RLC1 SDMAMQD back to %#lx\n",
                    rlc1.getMQDAddr());

            mqd->rptr = rlc1.globalRptr();
            mqd->wptr = rlc1.getWptr();

            if (rlc1.isDeviceBacked()) {
                Addr addr = rlc1.getMQDAddr();
                ChunkGenerator gen(addr, sizeof(SDMAQueueDesc),
                                   AMDGPU_MMHUB_PAGE_SIZE);
                uint8_t *buf = (uint8_t *)mqd;
                Addr chunk_addr = addr;
                for (; !gen.done(); gen.next()) {
                    gpuDevice->getMemMgr()->writeRequest(
                        chunk_addr, buf, gen.size(), 0, nullptr);
                    buf += gen.size();
                    chunk_addr += gen.size();
                }
            } else {
                auto cb =
                    new DmaVirtCallback<uint32_t>([](const uint32_t &) {});
                dmaWriteVirt(rlc1.getMQDAddr(), sizeof(SDMAQueueDesc), cb,
                             mqd);
            }
        } else {
            warn("RLC1 SDMAMQD address invalid\n");
        }
        rlc1.valid(false);
        rlcInfo[1] = 0;
    } else {
        panic("Cannot unregister: no RLC queue at %#lx\n", doorbell);
    }

    gpuDevice->unsetDoorbell(doorbell);
}

void
SDMAEngine::deallocateRLCQueues(bool unmap_static)
{
    for (auto doorbell : rlcInfo) {
        if (doorbell) {
            unregisterRLCQueue(doorbell, unmap_static);
        }
    }
}

/* Start decoding packets from the Gfx queue. */
void
SDMAEngine::processGfx(Addr wptrOffset)
{
    gfx.setWptr(wptrOffset);
    if (!gfx.processing()) {
        gfx.processing(true);
        decodeNext(&gfx);
    }
}

/* Start decoding packets from the Page queue. */
void
SDMAEngine::processPage(Addr wptrOffset)
{
    page.setWptr(wptrOffset);
    if (!page.processing()) {
        page.processing(true);
        decodeNext(&page);
    }
}

/* Process RLC queue at given doorbell. */
void
SDMAEngine::processRLC(Addr doorbellOffset, Addr wptrOffset)
{
    if (rlcInfo[0] == doorbellOffset) {
        processRLC0(wptrOffset);
    } else if (rlcInfo[1] == doorbellOffset) {
        processRLC1(wptrOffset);
    } else {
        panic("Cannot process: no RLC queue at %#lx\n", doorbellOffset);
    }
}

/* Start decoding packets from the RLC0 queue. */
void
SDMAEngine::processRLC0(Addr wptrOffset)
{
    assert(rlc0.valid());

    rlc0.setWptr(wptrOffset);
    if (!rlc0.processing()) {
        cur_vmid = 1;
        rlc0.processing(true);
        decodeNext(&rlc0);
    }
}

/* Start decoding packets from the RLC1 queue. */
void
SDMAEngine::processRLC1(Addr wptrOffset)
{
    assert(rlc1.valid());

    rlc1.setWptr(wptrOffset);
    if (!rlc1.processing()) {
        cur_vmid = 1;
        rlc1.processing(true);
        decodeNext(&rlc1);
    }
}

/* Decoding next packet in the queue. */
void
SDMAEngine::decodeNext(SDMAQueue *q)
{
    DPRINTF(SDMAEngine, "SDMA decode rptr %p wptr %p\n", q->rptr(), q->wptr());

    if (q->rptr() != q->wptr()) {
        // We are using lambda functions passed to the DmaVirtCallback objects
        // which will call the actuall callback method (e.g., decodeHeader).
        // The dmaBuffer member of the DmaVirtCallback is passed to the lambda
        // function as header in this case.
        auto cb = new DmaVirtCallback<uint32_t>(
            [=, this](const uint32_t &header) { decodeHeader(q, header); });
        dmaReadVirt(q->rptr(), sizeof(uint32_t), cb, &cb->dmaBuffer,
                    sdma_delay);
    } else {
        // The driver expects the rptr to be written back to host memory
        // periodically. In simulation, we writeback rptr after each burst of
        // packets from a doorbell, rather than using the cycle count which
        // is not accurate in all simulation settings (e.g., KVM).
        DPRINTF(SDMAEngine, "Writing rptr %#lx back to host addr %#lx\n",
                q->globalRptr(), q->rptrWbAddr());
        if (q->rptrWbAddr()) {
            auto cb = new DmaVirtCallback<uint64_t>([](const uint64_t &) {},
                                                    q->globalRptr());
            dmaWriteVirt(q->rptrWbAddr(), sizeof(Addr), cb, &cb->dmaBuffer);
        }
        q->processing(false);
        if (q->parent()) {
            DPRINTF(SDMAEngine, "SDMA switching queues\n");
            // If current vmid is non-zero, set it back to 0 before
            // switching back to parent
            cur_vmid = 0;
            decodeNext(q->parent());
        }
        cur_vmid = 0;
    }
}

/* Decoding the header of a packet. */
void
SDMAEngine::decodeHeader(SDMAQueue *q, uint32_t header)
{
    q->incRptr(sizeof(header));
    int opcode = bits(header, 7, 0);
    int sub_opcode = bits(header, 15, 8);

    DmaVirtCallback<uint64_t> *cb = nullptr;
    void *dmaBuffer = nullptr;

    DPRINTF(SDMAEngine, "SDMA header %x opcode %x sub-opcode %x\n", header,
            opcode, sub_opcode);

    switch (opcode) {
        case SDMA_OP_NOP: {
            uint32_t NOP_count = (header >> 16) & 0x3FFF;
            DPRINTF(SDMAEngine, "SDMA NOP packet with count %d\n", NOP_count);
            if (NOP_count > 0) {
                for (int i = 0; i < NOP_count; ++i) {
                    if (q->rptr() == q->wptr()) {
                        warn("NOP count is beyond wptr, ignoring remaining "
                             "NOPs");
                        break;
                    }
                    q->incRptr(4);
                }
            }
            decodeNext(q);
        } break;
        case SDMA_OP_COPY: {
            DPRINTF(SDMAEngine, "SDMA Copy packet\n");
            switch (sub_opcode) {
                case SDMA_SUBOP_COPY_LINEAR: {
                    dmaBuffer = new sdmaCopy();
                    cb = new DmaVirtCallback<uint64_t>(
                        [=, this](const uint64_t &) {
                            copy(q, (sdmaCopy *)dmaBuffer);
                        });
                    dmaReadVirt(q->rptr(), sizeof(sdmaCopy), cb, dmaBuffer,
                                sdma_delay);
                } break;
                case SDMA_SUBOP_COPY_LINEAR_SUB_WIND: {
                    panic("SDMA_SUBOP_COPY_LINEAR_SUB_WIND not implemented");
                } break;
                case SDMA_SUBOP_COPY_TILED: {
                    panic("SDMA_SUBOP_COPY_TILED not implemented");
                } break;
                case SDMA_SUBOP_COPY_TILED_SUB_WIND: {
                    panic("SDMA_SUBOP_COPY_TILED_SUB_WIND not implemented");
                } break;
                case SDMA_SUBOP_COPY_T2T_SUB_WIND: {
                    panic("SDMA_SUBOP_COPY_T2T_SUB_WIND not implemented");
                } break;
                case SDMA_SUBOP_COPY_SOA: {
                    panic("SDMA_SUBOP_COPY_SOA not implemented");
                } break;
                case SDMA_SUBOP_COPY_DIRTY_PAGE: {
                    panic("SDMA_SUBOP_COPY_DIRTY_PAGE not implemented");
                } break;
                case SDMA_SUBOP_COPY_LINEAR_PHY: {
                    panic("SDMA_SUBOP_COPY_LINEAR_PHY  not implemented");
                } break;
                default: {
                    panic("SDMA unknown copy sub-opcode.");
                } break;
            }
        } break;
        case SDMA_OP_WRITE: {
            DPRINTF(SDMAEngine, "SDMA Write packet\n");
            switch (sub_opcode) {
                case SDMA_SUBOP_WRITE_LINEAR: {
                    dmaBuffer = new sdmaWrite();
                    cb = new DmaVirtCallback<uint64_t>(
                        [=, this](const uint64_t &) {
                            write(q, (sdmaWrite *)dmaBuffer);
                        });
                    dmaReadVirt(q->rptr(), sizeof(sdmaWrite), cb, dmaBuffer,
                                sdma_delay);
                } break;
                case SDMA_SUBOP_WRITE_TILED: {
                    panic("SDMA_SUBOP_WRITE_TILED not implemented.\n");
                } break;
                default:
                    break;
            }
        } break;
        case SDMA_OP_INDIRECT: {
            DPRINTF(SDMAEngine, "SDMA IndirectBuffer packet\n");
            dmaBuffer = new sdmaIndirectBuffer();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                indirectBuffer(q, (sdmaIndirectBuffer *)dmaBuffer, header);
            });
            dmaReadVirt(q->rptr(), sizeof(sdmaIndirectBuffer), cb, dmaBuffer,
                        sdma_delay);
        } break;
        case SDMA_OP_FENCE: {
            DPRINTF(SDMAEngine, "SDMA Fence packet\n");
            dmaBuffer = new sdmaFence();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                fence(q, (sdmaFence *)dmaBuffer);
            });
            dmaReadVirt(q->rptr(), sizeof(sdmaFence), cb, dmaBuffer,
                        sdma_delay);
        } break;
        case SDMA_OP_TRAP: {
            DPRINTF(SDMAEngine, "SDMA Trap packet\n");
            dmaBuffer = new sdmaTrap();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                trap(q, (sdmaTrap *)dmaBuffer);
            });
            dmaReadVirt(q->rptr(), sizeof(sdmaTrap), cb, dmaBuffer,
                        sdma_delay);
        } break;
        case SDMA_OP_SEM: {
            q->incRptr(sizeof(sdmaSemaphore));
            warn("SDMA_OP_SEM not implemented");
            decodeNext(q);
        } break;
        case SDMA_OP_POLL_REGMEM: {
            DPRINTF(SDMAEngine, "SDMA PollRegMem packet\n");
            dmaBuffer = new sdmaPollRegMem();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                pollRegMem(q, header, (sdmaPollRegMem *)dmaBuffer);
            });
            dmaReadVirt(q->rptr(), sizeof(sdmaPollRegMem), cb, dmaBuffer,
                        sdma_delay);
            switch (sub_opcode) {
                case SDMA_SUBOP_POLL_REG_WRITE_MEM: {
                    panic("SDMA_SUBOP_POLL_REG_WRITE_MEM not implemented");
                } break;
                case SDMA_SUBOP_POLL_DBIT_WRITE_MEM: {
                    panic("SDMA_SUBOP_POLL_DBIT_WRITE_MEM not implemented");
                } break;
                case SDMA_SUBOP_POLL_MEM_VERIFY: {
                    panic("SDMA_SUBOP_POLL_MEM_VERIFY not implemented");
                } break;
                default:
                    break;
            }
        } break;
        case SDMA_OP_COND_EXE: {
            q->incRptr(sizeof(sdmaCondExec));
            warn("SDMA_OP_COND_EXE not implemented");
            decodeNext(q);
        } break;
        case SDMA_OP_ATOMIC: {
            DPRINTF(SDMAEngine, "SDMA Atomic packet\n");
            dmaBuffer = new sdmaAtomic();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                atomic(q, header, (sdmaAtomic *)dmaBuffer);
            });
            dmaReadVirt(q->rptr(), sizeof(sdmaAtomic), cb, dmaBuffer,
                        sdma_delay);
        } break;
        case SDMA_OP_CONST_FILL: {
            DPRINTF(SDMAEngine, "SDMA Constant fill packet\n");
            dmaBuffer = new sdmaConstFill();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                constFill(q, (sdmaConstFill *)dmaBuffer, header);
            });
            dmaReadVirt(q->rptr(), sizeof(sdmaConstFill), cb, dmaBuffer,
                        sdma_delay);
        } break;
        case SDMA_OP_PTEPDE: {
            DPRINTF(SDMAEngine, "SDMA PTEPDE packet\n");
            switch (sub_opcode) {
                case SDMA_SUBOP_PTEPDE_GEN:
                    DPRINTF(SDMAEngine, "SDMA PTEPDE_GEN sub-opcode\n");
                    dmaBuffer = new sdmaPtePde();
                    cb = new DmaVirtCallback<uint64_t>(
                        [=, this](const uint64_t &) {
                            ptePde(q, (sdmaPtePde *)dmaBuffer);
                        });
                    dmaReadVirt(q->rptr(), sizeof(sdmaPtePde), cb, dmaBuffer,
                                sdma_delay);
                    break;
                case SDMA_SUBOP_PTEPDE_COPY:
                    panic("SDMA_SUBOP_PTEPDE_COPY not implemented");
                    break;
                case SDMA_SUBOP_PTEPDE_COPY_BACKWARDS:
                    panic("SDMA_SUBOP_PTEPDE_COPY_BACKWARDS not implemented");
                    break;
                case SDMA_SUBOP_PTEPDE_RMW: {
                    panic("SDMA_SUBOP_PTEPDE_RMW not implemented");
                } break;
                default:
                    DPRINTF(SDMAEngine, "Unsupported PTEPDE sub-opcode %d\n",
                            sub_opcode);
                    decodeNext(q);
                    break;
            }
        } break;
        case SDMA_OP_TIMESTAMP: {
            q->incRptr(sizeof(sdmaTimestamp));
            switch (sub_opcode) {
                case SDMA_SUBOP_TIMESTAMP_SET: {
                } break;
                case SDMA_SUBOP_TIMESTAMP_GET: {
                } break;
                case SDMA_SUBOP_TIMESTAMP_GET_GLOBAL: {
                } break;
                default:
                    break;
            }
            warn("SDMA_OP_TIMESTAMP not implemented");
            decodeNext(q);
        } break;
        case SDMA_OP_SRBM_WRITE: {
            DPRINTF(SDMAEngine, "SDMA SRBMWrite packet\n");
            dmaBuffer = new sdmaSRBMWrite();
            cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
                srbmWrite(q, header, (sdmaSRBMWrite *)dmaBuffer);
            });
            dmaReadVirt(q->rptr(), sizeof(sdmaSRBMWrite), cb, dmaBuffer,
                        sdma_delay);
        } break;
        case SDMA_OP_PRE_EXE: {
            q->incRptr(sizeof(sdmaPredExec));
            warn("SDMA_OP_PRE_EXE not implemented");
            decodeNext(q);
        } break;
        case SDMA_OP_DUMMY_TRAP: {
            q->incRptr(sizeof(sdmaDummyTrap));
            warn("SDMA_OP_DUMMY_TRAP not implemented");
            decodeNext(q);
        } break;
        case SDMA_OP_GCR: {
            dmaBuffer = new uint8_t[sizeof(sdmaGcrRequest)];
            auto cb = new DmaVirtCallback<uint64_t>(
                [this, q, dmaBuffer](const uint64_t &) {
                    sdmaGcrRequest *pkt = new sdmaGcrRequest();
                    memcpy(pkt, dmaBuffer, sizeof(sdmaGcrRequest));
                    gcrRequest(q, pkt, pkt->vmid != 0);
                });
            dmaReadVirt(q->rptr(), sizeof(sdmaGcrRequest), cb, dmaBuffer);
        } break;
        default: {
            panic("Invalid SDMA packet.\n");
        } break;
    }
}

/* Implements a write packet. */
void
SDMAEngine::write(SDMAQueue *q, sdmaWrite *pkt)
{
    q->incRptr(sizeof(sdmaWrite));
    // count represents the number of dwords - 1 to write
    pkt->count++;
    DPRINTF(SDMAEngine, "Write %d dwords to %lx\n", pkt->count, pkt->dest);

    // first we have to read needed data from the SDMA queue
    uint32_t *dmaBuffer = new uint32_t[pkt->count];
    auto cb = new DmaVirtCallback<uint64_t>(
        [=, this](const uint64_t &) { writeReadData(q, pkt, dmaBuffer); });
    dmaReadVirt(q->rptr(), sizeof(uint32_t) * pkt->count, cb,
                (void *)dmaBuffer, sdma_delay);
}

/* Completion of data reading for a write packet. */
void
SDMAEngine::writeReadData(SDMAQueue *q, sdmaWrite *pkt, uint32_t *dmaBuffer)
{
    int bufferSize = sizeof(uint32_t) * pkt->count;
    q->incRptr(bufferSize);

    DPRINTF(SDMAEngine, "Write packet data:\n");
    for (int i = 0; i < pkt->count; ++i) {
        DPRINTF(SDMAEngine, "%08x\n", dmaBuffer[i]);
    }

    // lastly we write read data to the destination address. The destination
    // may be device (VRAM) memory - via the MMHUB aperture (gfx9) or a raw
    // framebuffer physical address (gfx12) - or system memory via a GART
    // virtual address. getDeviceAddress() resolves which and returns the
    // device memory offset for device memory, or 0 for system memory.
    Addr device_addr = getDeviceAddress(pkt->dest);
    if (device_addr) {
        fatal_if(gpuDevice->getVM().inGARTRange(device_addr),
                 "SDMA write to GART not implemented");

        auto cb = new EventFunctionWrapper(
            [=, this] { writeDone(q, pkt, dmaBuffer); }, name());
        gpuDevice->getMemMgr()->writeRequest(device_addr, (uint8_t *)dmaBuffer,
                                             bufferSize, 0, cb);
    } else {
        if (q->priv() && cur_vmid == 0) {
            pkt->dest = getGARTAddr(pkt->dest);
        }
        auto cb = new DmaVirtCallback<uint32_t>(
            [=, this](const uint64_t &) { writeDone(q, pkt, dmaBuffer); });
        dmaWriteVirt(pkt->dest, bufferSize, cb, (void *)dmaBuffer);
    }
}

/* Completion of a write packet. */
void
SDMAEngine::writeDone(SDMAQueue *q, sdmaWrite *pkt, uint32_t *dmaBuffer)
{
    DPRINTF(SDMAEngine, "Write packet completed to %p, %d dwords\n", pkt->dest,
            pkt->count);

    auto cleanup_cb = new EventFunctionWrapper(
        [=, this] { writeCleanup(dmaBuffer); }, name());

    auto system_ptr = gpuDevice->CP()->system();
    if (!system_ptr->isAtomicMode()) {
        warn_once("SDMA cleanup assumes 2000 tick timing for completion."
                  " This has not been tested in timing mode\n");
    }

    // Only 2000 ticks should be necessary, but add additional padding.
    schedule(cleanup_cb, curTick() + 10000);

    delete pkt;
    decodeNext(q);
}

void
SDMAEngine::writeCleanup(uint32_t *dmaBuffer)
{
    delete[] dmaBuffer;
}

/* Implements a copy packet. */
void
SDMAEngine::copy(SDMAQueue *q, sdmaCopy *pkt)
{
    DPRINTF(SDMAEngine, "Copy src: %lx -> dest: %lx count %d\n", pkt->source,
            pkt->dest, pkt->count);
    q->incRptr(sizeof(sdmaCopy));
    // count represents the number of bytes - 1 to be copied
    pkt->count++;

    if (q->priv() && cur_vmid == 0) {
        if (!gpuDevice->getVM().inMMHUB(pkt->source)) {
            DPRINTF(SDMAEngine, "Getting GART addr for %lx\n", pkt->source);
            pkt->source = getGARTAddr(pkt->source);
            DPRINTF(SDMAEngine, "GART addr %lx\n", pkt->source);
        }
    }

    // Read data from the source first, then call the copyReadData method
    uint8_t *dmaBuffer = new uint8_t[pkt->count];
    Addr device_addr = getDeviceAddress(pkt->source);
    if (device_addr) {
        DPRINTF(SDMAEngine, "Copying from device address %#lx\n", device_addr);
        auto cb = new EventFunctionWrapper(
            [=, this] { copyReadData(q, pkt, dmaBuffer); }, name());

        // Copy the minimum page size at a time in case the physical addresses
        // are not contiguous.
        ChunkGenerator gen(pkt->source, pkt->count, AMDGPU_MMHUB_PAGE_SIZE);
        uint8_t *buffer_ptr = dmaBuffer;
        for (; !gen.done(); gen.next()) {
            Addr chunk_addr = getDeviceAddress(gen.addr());
            assert(chunk_addr);

            DPRINTF(SDMAEngine, "Copying chunk of %d bytes from %#lx (%#lx)\n",
                    gen.size(), gen.addr(), chunk_addr);

            gpuDevice->getMemMgr()->readRequest(chunk_addr, buffer_ptr,
                                                gen.size(), 0,
                                                gen.last() ? cb : nullptr);
            buffer_ptr += gen.size();
        }
    } else {
        auto cb = new DmaVirtCallback<uint64_t>(
            [=, this](const uint64_t &) { copyReadData(q, pkt, dmaBuffer); });
        dmaReadVirt(pkt->source, pkt->count, cb, (void *)dmaBuffer,
                    sdma_delay);
    }
}

/* Completion of data reading for a copy packet. */
void
SDMAEngine::copyReadData(SDMAQueue *q, sdmaCopy *pkt, uint8_t *dmaBuffer)
{
    // lastly we write read data to the destination address
    uint64_t *dmaBuffer64 = reinterpret_cast<uint64_t *>(dmaBuffer);

    DPRINTF(SDMAEngine, "Copy packet last/first qwords:\n");
    DPRINTF(SDMAEngine, "First: %016lx\n", dmaBuffer64[0]);
    DPRINTF(SDMAEngine, "Last:  %016lx\n", dmaBuffer64[(pkt->count / 8) - 1]);

    DPRINTF(SDMAData, "Copy packet data:\n");
    for (int i = 0; i < pkt->count / 8; ++i) {
        DPRINTF(SDMAData, "%016lx\n", dmaBuffer64[i]);
    }

    Addr device_addr = getDeviceAddress(pkt->dest);
    // Write read data to the destination address then call the copyDone method
    if (device_addr) {
        DPRINTF(SDMAEngine, "Copying to device address %#lx\n", device_addr);
        auto cb = new EventFunctionWrapper(
            [=, this] { copyDone(q, pkt, dmaBuffer); }, name());

        // Copy the minimum page size at a time in case the physical addresses
        // are not contiguous.
        ChunkGenerator gen(pkt->dest, pkt->count, AMDGPU_MMHUB_PAGE_SIZE);
        uint8_t *buffer_ptr = dmaBuffer;
        for (; !gen.done(); gen.next()) {
            Addr chunk_addr = getDeviceAddress(gen.addr());
            assert(chunk_addr);

            DPRINTF(SDMAEngine, "Copying chunk of %d bytes to %#lx (%#lx)\n",
                    gen.size(), gen.addr(), chunk_addr);

            gpuDevice->getMemMgr()->writeRequest(chunk_addr, buffer_ptr,
                                                 gen.size(), 0,
                                                 gen.last() ? cb : nullptr);

            buffer_ptr += gen.size();
        }
    } else {
        DPRINTF(SDMAEngine, "Copying to host address %#lx\n", pkt->dest);
        auto cb = new DmaVirtCallback<uint64_t>(
            [=, this](const uint64_t &) { copyDone(q, pkt, dmaBuffer); });
        dmaWriteVirt(pkt->dest, pkt->count, cb, (void *)dmaBuffer);
    }

    // For destinations in the GART table, gem5 uses a mapping tables instead
    // of functionally going to device memory, so we need to update that copy.
    if (gpuDevice->getVM().inGARTRange(device_addr)) {
        // GART entries are always 8 bytes.
        assert((pkt->count % 8) == 0);
        for (int i = 0; i < pkt->count / 8; ++i) {
            Addr gart_addr =
                device_addr + i * 8 - gpuDevice->getVM().gartBase();
            DPRINTF(SDMAEngine, "Shadow copying to GART table %lx -> %lx\n",
                    gart_addr, dmaBuffer64[i]);
            gpuDevice->getVM().gartTable[gart_addr] = dmaBuffer64[i];
        }
    }
}

/* Completion of a copy packet. */
void
SDMAEngine::copyDone(SDMAQueue *q, sdmaCopy *pkt, uint8_t *dmaBuffer)
{
    DPRINTF(SDMAEngine, "Copy completed to %p, %d dwords\n", pkt->dest,
            pkt->count);

    auto cleanup_cb = new EventFunctionWrapper(
        [=, this] { copyCleanup(dmaBuffer); }, name());

    auto system_ptr = gpuDevice->CP()->system();
    if (!system_ptr->isAtomicMode()) {
        warn_once("SDMA cleanup assumes 2000 tick timing for completion."
                  " This has not been tested in timing mode\n");
    }

    // Only 2000 ticks should be necessary, but add additional padding.
    schedule(cleanup_cb, curTick() + 10000);

    delete pkt;
    decodeNext(q);
}

void
SDMAEngine::copyCleanup(uint8_t *dmaBuffer)
{
    delete[] dmaBuffer;
}

/* Implements an indirect buffer packet. */
void
SDMAEngine::indirectBuffer(SDMAQueue *q, sdmaIndirectBuffer *pkt,
                           uint32_t header)
{
    cur_vmid = (header >> 16) & 0xF;
    if (q->priv() && cur_vmid == 0) {
        q->ib()->base(getGARTAddr(pkt->base));
    } else {
        q->ib()->base(pkt->base);
    }
    q->ib()->rptr(0);
    q->ib()->size(pkt->size * sizeof(uint32_t) + 1);
    q->ib()->setWptr(pkt->size * sizeof(uint32_t));

    q->incRptr(sizeof(sdmaIndirectBuffer));

    delete pkt;
    decodeNext(q->ib());
}

/* Implements a fence packet. */
void
SDMAEngine::fence(SDMAQueue *q, sdmaFence *pkt)
{
    q->incRptr(sizeof(sdmaFence));
    if (q->priv() && cur_vmid == 0) {
        pkt->dest = getGARTAddr(pkt->dest);
    }

    // Writing the data from the fence packet to the destination address.
    auto cb = new DmaVirtCallback<uint32_t>(
        [=, this](const uint32_t &) { fenceDone(q, pkt); }, pkt->data);
    dmaWriteVirt(pkt->dest, sizeof(pkt->data), cb, &cb->dmaBuffer);
}

/* Completion of a fence packet. */
void
SDMAEngine::fenceDone(SDMAQueue *q, sdmaFence *pkt)
{
    DPRINTF(SDMAEngine, "Fence completed to %p, data 0x%x\n", pkt->dest,
            pkt->data);
    delete pkt;
    decodeNext(q);
}

/* Implements a trap packet. */
void
SDMAEngine::trap(SDMAQueue *q, sdmaTrap *pkt)
{
    q->incRptr(sizeof(sdmaTrap));

    DPRINTF(SDMAEngine, "Trap contextId: %p\n", pkt->intrContext);

    uint32_t ring_id = (q->queueType() == SDMAPage) ? 3 : 0;

    int node_id = 0;
    int local_id = getId();
    uint32_t client_id = getIHClientId(local_id);
    uint32_t source_id = TRAP_ID;

    if (gpuDevice->getGfxVersion() == GfxVersion::gfx942 ||
        gpuDevice->getGfxVersion() == GfxVersion::gfx950) {
        node_id = getId() >> 2;

        // For most SDMAs the "node_id" for the interrupt handler is the SDMA
        // id / 4. node_id of 2 is used by some other IP, so this gets changed
        // to node_id 4:
        // SDMA 0-3: node_id 0
        // SDMA 4-7: node_id 1
        // SDMA 8-11: node_id 4
        // SDMA 12-15: node_id 3
        if (node_id == 2) {
            node_id += 2;
        }

        local_id = getId() % 4;
        client_id = getIHClientId(local_id);
    } else if (gpuDevice->getGfxVersion() == GfxVersion::gfx1250) {
        // GFX12 (SDMA v7) delivers SDMA traps through the GFX interrupt
        // client (not a per-SDMA client) with source id SDMA_TRAP. The driver
        // decodes the SDMA instance from ring_id bits [7:4] and the queue from
        // bits [3:0]; the kernel ring uses queue 0. See
        // sdma_v7_0_process_trap_irq() in the amdgpu driver.
        client_id = SOC21_IH_CLIENTID_GFX;
        source_id = GFX_11_0_0__SRCID__SDMA_TRAP;
        ring_id = getId() << 4;
        node_id = 0;
    }
    gpuDevice->getIH()->prepareInterruptCookie(
        pkt->intrContext, ring_id, client_id, source_id, 2 * node_id);
    gpuDevice->getIH()->submitInterruptCookie();

    delete pkt;
    decodeNext(q);
}

/* Implements a write SRBM packet. */
void
SDMAEngine::srbmWrite(SDMAQueue *q, uint32_t header, sdmaSRBMWrite *pkt)
{
    q->incRptr(sizeof(sdmaSRBMWrite));

    sdmaSRBMWriteHeader srbm_header;
    srbm_header.ordinal = header;

    [[maybe_unused]] uint32_t reg_addr = pkt->regAddr << 2;
    uint32_t reg_mask = 0x00000000;

    if (srbm_header.byteEnable & 0x8) {
        reg_mask |= 0xFF000000;
    }
    if (srbm_header.byteEnable & 0x4) {
        reg_mask |= 0x00FF0000;
    }
    if (srbm_header.byteEnable & 0x2) {
        reg_mask |= 0x0000FF00;
    }
    if (srbm_header.byteEnable & 0x1) {
        reg_mask |= 0x000000FF;
    }
    pkt->data &= reg_mask;

    DPRINTF(SDMAEngine, "SRBM write to %#x with data %#x\n", reg_addr,
            pkt->data);

    gpuDevice->setRegVal(reg_addr, pkt->data);

    delete pkt;
    decodeNext(q);
}

/**
 * Implements a poll reg/mem packet that polls an SRBM register or a memory
 * location, compares the retrieved value with a reference value and if
 * unsuccessfull it retries indefinitely or for a limited number of times.
 */
void
SDMAEngine::pollRegMem(SDMAQueue *q, uint32_t header, sdmaPollRegMem *pkt)
{
    q->incRptr(sizeof(sdmaPollRegMem));

    sdmaPollRegMemHeader prm_header;
    prm_header.ordinal = header;

    if (q->priv() && cur_vmid == 0) {
        pkt->address = getGARTAddr(pkt->address);
    }

    DPRINTF(SDMAEngine,
            "POLL_REGMEM: M=%d, func=%d, op=%d, addr=%p, ref=%d, "
            "mask=%p, retry=%d, pinterval=%d\n",
            prm_header.mode, prm_header.func, prm_header.op, pkt->address,
            pkt->ref, pkt->mask, pkt->retryCount, pkt->pollInt);

    bool skip = false;

    if (prm_header.mode == 1) {
        // polling on a memory location
        if (prm_header.op == 0) {
            auto cb = new DmaVirtCallback<uint32_t>(
                [=, this](const uint32_t &dma_buffer) {
                    pollRegMemRead(q, header, pkt, dma_buffer, 0);
                });
            dmaReadVirt(pkt->address, sizeof(uint32_t), cb,
                        (void *)&cb->dmaBuffer, sdma_delay);
        } else {
            panic("SDMA poll mem operation not implemented.");
            skip = true;
        }
    } else {
        warn_once("SDMA poll reg is not implemented. If this is required for "
                  "correctness, an SRBM model needs to be implemented.");
        skip = true;
    }

    if (skip) {
        delete pkt;
        decodeNext(q);
    }
}

void
SDMAEngine::pollRegMemRead(SDMAQueue *q, uint32_t header, sdmaPollRegMem *pkt,
                           uint32_t dma_buffer, int count)
{
    sdmaPollRegMemHeader prm_header;
    prm_header.ordinal = header;

    assert(prm_header.mode == 1 && prm_header.op == 0);

    if (!pollRegMemFunc(dma_buffer, pkt->ref, prm_header.func) &&
        ((count < (pkt->retryCount + 1) && pkt->retryCount != 0xfff) ||
         pkt->retryCount == 0xfff)) {

        // continue polling on a memory location until reference value is met,
        // retryCount is met or indefinitelly if retryCount is 0xfff
        DPRINTF(SDMAEngine, "SDMA polling mem addr %p, val %d ref %d.\n",
                pkt->address, dma_buffer, pkt->ref);

        auto cb = new DmaVirtCallback<uint32_t>(
            [=, this](const uint32_t &dma_buffer) {
                pollRegMemRead(q, header, pkt, dma_buffer, count + 1);
            });
        dmaReadVirt(pkt->address, sizeof(uint32_t), cb, (void *)&cb->dmaBuffer,
                    sdma_delay);
    } else {
        DPRINTF(SDMAEngine, "SDMA polling mem addr %p, val %d ref %d done.\n",
                pkt->address, dma_buffer, pkt->ref);

        delete pkt;
        decodeNext(q);
    }
}

bool
SDMAEngine::pollRegMemFunc(uint32_t value, uint32_t reference, uint32_t func)
{
    switch (func) {
        case 0:
            return true;
            break;
        case 1:
            return value < reference;
            break;
        case 2:
            return value <= reference;
            break;
        case 3:
            return value == reference;
            break;
        case 4:
            return value != reference;
            break;
        case 5:
            return value >= reference;
            break;
        case 6:
            return value > reference;
            break;
        default:
            panic("SDMA POLL_REGMEM unknown comparison function.");
            break;
    }
}

/* Implements a PTE PDE generation packet. */
void
SDMAEngine::ptePde(SDMAQueue *q, sdmaPtePde *pkt)
{
    q->incRptr(sizeof(sdmaPtePde));
    pkt->count++;

    DPRINTF(SDMAEngine, "PTEPDE init: %d inc: %d count: %d\n", pkt->initValue,
            pkt->increment, pkt->count);

    // Generating pkt->count double dwords using the initial value, increment
    // and a mask.
    uint64_t *dmaBuffer = new uint64_t[pkt->count];
    for (int i = 0; i < pkt->count; i++) {
        dmaBuffer[i] = (pkt->mask | (pkt->initValue + (i * pkt->increment)));
    }

    // Writing generated data to the destination address. Page tables may
    // reside in device (VRAM) memory - via the MMHUB aperture (gfx9) or a raw
    // framebuffer physical address (gfx12) - or in system memory via a GART
    // virtual address. getDeviceAddress() returns the device memory offset for
    // device memory, or 0 for system memory.
    Addr device_addr = getDeviceAddress(pkt->dest);
    if (device_addr) {
        fatal_if(gpuDevice->getVM().inGARTRange(device_addr),
                 "SDMA write to GART not implemented");

        auto cb = new EventFunctionWrapper(
            [=, this] { ptePdeDone(q, pkt, dmaBuffer); }, name());
        gpuDevice->getMemMgr()->writeRequest(device_addr, (uint8_t *)dmaBuffer,
                                             sizeof(uint64_t) * pkt->count, 0,
                                             cb);
    } else {
        if (q->priv() && cur_vmid == 0) {
            pkt->dest = getGARTAddr(pkt->dest);
        }
        auto cb = new DmaVirtCallback<uint64_t>(
            [=, this](const uint64_t &) { ptePdeDone(q, pkt, dmaBuffer); });
        dmaWriteVirt(pkt->dest, sizeof(uint64_t) * pkt->count, cb,
                     (void *)dmaBuffer);
    }
}

/* Completion of a PTE PDE generation packet. */
void
SDMAEngine::ptePdeDone(SDMAQueue *q, sdmaPtePde *pkt, uint64_t *dmaBuffer)
{
    DPRINTF(SDMAEngine, "PtePde packet completed to %p, %d 2dwords\n",
            pkt->dest, pkt->count);

    auto cleanup_cb = new EventFunctionWrapper(
        [=, this] { ptePdeCleanup(dmaBuffer); }, name());

    auto system_ptr = gpuDevice->CP()->system();
    if (!system_ptr->isAtomicMode()) {
        warn_once("SDMA cleanup assumes 2000 tick timing for completion."
                  " This has not been tested in timing mode\n");
    }

    // Only 2000 ticks should be necessary, but add additional padding.
    schedule(cleanup_cb, curTick() + 10000);

    delete pkt;
    decodeNext(q);
}

void
SDMAEngine::ptePdeCleanup(uint64_t *dmaBuffer)
{
    delete[] dmaBuffer;
}

void
SDMAEngine::atomic(SDMAQueue *q, uint32_t header, sdmaAtomic *pkt)
{
    q->incRptr(sizeof(sdmaAtomic));

    sdmaAtomicHeader at_header;
    at_header.ordinal = header;

    DPRINTF(SDMAEngine,
            "Atomic op %d on addr %#lx, src: %ld, cmp: %ld, loop?"
            " %d loopInt: %d\n",
            at_header.opcode, pkt->addr, pkt->srcData, pkt->cmpData,
            at_header.loop, pkt->loopInt);

    // Read the data at pkt->addr
    uint64_t *dmaBuffer = new uint64_t;
    auto cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
        atomicData(q, header, pkt, dmaBuffer);
    });
    dmaReadVirt(pkt->addr, sizeof(uint64_t), cb, (void *)dmaBuffer,
                sdma_delay);
}

void
SDMAEngine::atomicData(SDMAQueue *q, uint32_t header, sdmaAtomic *pkt,
                       uint64_t *dmaBuffer)
{
    sdmaAtomicHeader at_header;
    at_header.ordinal = header;

    DPRINTF(SDMAEngine, "Atomic op %d on addr %#lx got data %#lx\n",
            at_header.opcode, pkt->addr, *dmaBuffer);

    if (at_header.opcode == SDMA_ATOMIC_ADD64) {
        // Atomic add with return -- dst = dst + src
        int64_t dst_data = *dmaBuffer;
        int64_t src_data = pkt->srcData;

        DPRINTF(SDMAEngine, "Atomic ADD_RTN: %ld + %ld = %ld\n", dst_data,
                src_data, dst_data + src_data);

        // Reuse the dmaBuffer allocated
        *dmaBuffer = dst_data + src_data;

        auto cb = new DmaVirtCallback<uint64_t>([=, this](const uint64_t &) {
            atomicDone(q, header, pkt, dmaBuffer);
        });
        dmaWriteVirt(pkt->addr, sizeof(uint64_t), cb, (void *)dmaBuffer);
    } else {
        panic("Unsupported SDMA atomic opcode: %d\n", at_header.opcode);
    }
}

void
SDMAEngine::atomicDone(SDMAQueue *q, uint32_t header, sdmaAtomic *pkt,
                       uint64_t *dmaBuffer)
{
    sdmaAtomicHeader at_header;
    at_header.ordinal = header;

    DPRINTF(SDMAEngine, "Atomic op %d op addr %#lx complete (sent %lx)\n",
            at_header.opcode, pkt->addr, *dmaBuffer);

    delete dmaBuffer;
    delete pkt;
    decodeNext(q);
}

void
SDMAEngine::constFill(SDMAQueue *q, sdmaConstFill *pkt, uint32_t header)
{
    q->incRptr(sizeof(sdmaConstFill));

    sdmaConstFillHeader fill_header;
    fill_header.ordinal = header;

    DPRINTF(SDMAEngine, "ConstFill %lx srcData %x count %d size %d sw %d\n",
            pkt->addr, pkt->srcData, pkt->count, fill_header.fillsize,
            fill_header.sw);

    // Count is number of <size> elements - 1. Size is log2 of byte size.
    int fill_bytes = (pkt->count + 1) * (1 << fill_header.fillsize);
    uint8_t *fill_data = new uint8_t[fill_bytes];

    memset(fill_data, pkt->srcData, fill_bytes);

    Addr device_addr = getDeviceAddress(pkt->addr);
    if (device_addr) {
        DPRINTF(SDMAEngine, "ConstFill %d bytes of %x to device at %lx\n",
                fill_bytes, pkt->srcData, pkt->addr);

        auto cb = new EventFunctionWrapper(
            [=, this] { constFillDone(q, pkt, fill_data); }, name());

        // Copy the minimum page size at a time in case the physical addresses
        // are not contiguous.
        ChunkGenerator gen(pkt->addr, fill_bytes, AMDGPU_MMHUB_PAGE_SIZE);
        uint8_t *fill_data_ptr = fill_data;
        for (; !gen.done(); gen.next()) {
            Addr chunk_addr = getDeviceAddress(gen.addr());
            assert(chunk_addr);

            DPRINTF(SDMAEngine, "Copying chunk of %d bytes from %#lx (%#lx)\n",
                    gen.size(), gen.addr(), chunk_addr);

            gpuDevice->getMemMgr()->writeRequest(chunk_addr, fill_data_ptr,
                                                 gen.size(), 0,
                                                 gen.last() ? cb : nullptr);
            fill_data_ptr += gen.size();
        }
    } else {
        DPRINTF(SDMAEngine, "ConstFill %d bytes of %x to host at %lx\n",
                fill_bytes, pkt->srcData, pkt->addr);

        auto cb = new DmaVirtCallback<uint64_t>(
            [=, this](const uint64_t &) { constFillDone(q, pkt, fill_data); });
        dmaWriteVirt(pkt->addr, fill_bytes, cb, (void *)fill_data);
    }
}

void
SDMAEngine::constFillDone(SDMAQueue *q, sdmaConstFill *pkt, uint8_t *fill_data)
{
    DPRINTF(SDMAEngine, "ConstFill to %lx done\n", pkt->addr);

    delete[] fill_data;
    delete pkt;
    decodeNext(q);
}

AddrRangeList
SDMAEngine::getAddrRanges() const
{
    AddrRangeList ranges;
    return ranges;
}

void
SDMAEngine::serialize(CheckpointOut &cp) const
{
    // Serialize the DmaVirtDevice base class
    DmaVirtDevice::serialize(cp);

    SERIALIZE_SCALAR(gfxBase);
    SERIALIZE_SCALAR(gfxRptr);
    SERIALIZE_SCALAR(gfxDoorbell);
    SERIALIZE_SCALAR(gfxDoorbellOffset);
    SERIALIZE_SCALAR(gfxWptr);
    SERIALIZE_SCALAR(pageBase);
    SERIALIZE_SCALAR(pageRptr);
    SERIALIZE_SCALAR(pageDoorbell);
    SERIALIZE_SCALAR(pageDoorbellOffset);
    SERIALIZE_SCALAR(pageWptr);

    int num_queues = 4;

    std::vector<SDMAQueue *> queues;
    queues.push_back((SDMAQueue *)&gfx);
    queues.push_back((SDMAQueue *)&page);
    queues.push_back((SDMAQueue *)&gfxIb);
    queues.push_back((SDMAQueue *)&pageIb);

    auto base = std::make_unique<Addr[]>(num_queues);
    auto rptr = std::make_unique<Addr[]>(num_queues);
    auto wptr = std::make_unique<Addr[]>(num_queues);
    auto size = std::make_unique<Addr[]>(num_queues);
    auto processing = std::make_unique<bool[]>(num_queues);

    for (int i = 0; i < num_queues; i++) {
        base[i] = queues[i]->base();
        rptr[i] = queues[i]->getRptr();
        wptr[i] = queues[i]->getWptr();
        size[i] = queues[i]->size();
        processing[i] = queues[i]->processing();
    }

    SERIALIZE_UNIQUE_PTR_ARRAY(base, num_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rptr, num_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(wptr, num_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(size, num_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(processing, num_queues);

    // Capture RLC queue information in checkpoint
    // Only two RLC queues are supported right now
    const int num_rlc_queues = 2;
    std::vector<SDMAQueue *> rlc_queues;
    rlc_queues.push_back((SDMAQueue *)&rlc0);
    rlc_queues.push_back((SDMAQueue *)&rlc1);

    auto rlc_info = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_valid = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_base = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_rptr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_global_rptr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_wptr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_size = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_rptr_wb_addr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_processing = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_mqd_addr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_priv = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_static = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_device_backed = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_mqd = std::make_unique<uint32_t[]>(num_rlc_queues * 128);

    // Save RLC queue information in arrays that
    // are easier to serialize
    for (int i = 0; i < num_rlc_queues; i++) {
        rlc_valid[i] = rlc_queues[i]->valid();
        if (rlc_valid[i]) {
            rlc_info[i] = rlcInfo[i];
            rlc_base[i] = rlc_queues[i]->base();
            rlc_rptr[i] = rlc_queues[i]->getRptr();
            rlc_global_rptr[i] = rlc_queues[i]->globalRptr();
            rlc_wptr[i] = rlc_queues[i]->getWptr();
            rlc_size[i] = rlc_queues[i]->size();
            rlc_rptr_wb_addr[i] = rlc_queues[i]->rptrWbAddr();
            rlc_processing[i] = rlc_queues[i]->processing();
            rlc_mqd_addr[i] = rlc_queues[i]->getMQDAddr();
            rlc_priv[i] = rlc_queues[i]->priv();
            rlc_static[i] = rlc_queues[i]->isStatic();
            rlc_device_backed[i] = rlc_queues[i]->isDeviceBacked();
            memcpy(rlc_mqd.get() + 128 * i, rlc_queues[i]->getMQD(),
                   sizeof(SDMAQueueDesc));
        }
    }

    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_info, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_valid, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_base, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_rptr, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_global_rptr, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_wptr, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_size, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_rptr_wb_addr, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_processing, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_mqd_addr, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_priv, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_static, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_device_backed, num_rlc_queues);
    SERIALIZE_UNIQUE_PTR_ARRAY(rlc_mqd, num_rlc_queues * 128);
}

void
SDMAEngine::unserialize(CheckpointIn &cp)
{
    // Serialize the DmaVirtDevice base class
    DmaVirtDevice::unserialize(cp);

    UNSERIALIZE_SCALAR(gfxBase);
    UNSERIALIZE_SCALAR(gfxRptr);
    UNSERIALIZE_SCALAR(gfxDoorbell);
    UNSERIALIZE_SCALAR(gfxDoorbellOffset);
    UNSERIALIZE_SCALAR(gfxWptr);
    UNSERIALIZE_SCALAR(pageBase);
    UNSERIALIZE_SCALAR(pageRptr);
    UNSERIALIZE_SCALAR(pageDoorbell);
    UNSERIALIZE_SCALAR(pageDoorbellOffset);
    UNSERIALIZE_SCALAR(pageWptr);

    int num_queues = 4;
    auto base = std::make_unique<Addr[]>(num_queues);
    auto rptr = std::make_unique<Addr[]>(num_queues);
    auto wptr = std::make_unique<Addr[]>(num_queues);
    auto size = std::make_unique<Addr[]>(num_queues);
    auto processing = std::make_unique<bool[]>(num_queues);

    UNSERIALIZE_UNIQUE_PTR_ARRAY(base, num_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rptr, num_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(wptr, num_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(size, num_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(processing, num_queues);

    std::vector<SDMAQueue *> queues;
    queues.push_back((SDMAQueue *)&gfx);
    queues.push_back((SDMAQueue *)&page);
    queues.push_back((SDMAQueue *)&gfxIb);
    queues.push_back((SDMAQueue *)&pageIb);

    for (int i = 0; i < num_queues; i++) {
        queues[i]->base(base[i]);
        queues[i]->rptr(rptr[i]);
        queues[i]->wptr(wptr[i]);
        queues[i]->size(size[i]);
        queues[i]->processing(processing[i]);
    }

    // Restore RLC queue state information from checkpoint
    // Only two RLC queues are supported right now
    const int num_rlc_queues = 2;
    auto rlc_info = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_valid = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_base = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_rptr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_global_rptr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_wptr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_size = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_rptr_wb_addr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_processing = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_mqd_addr = std::make_unique<Addr[]>(num_rlc_queues);
    auto rlc_priv = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_static = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_device_backed = std::make_unique<bool[]>(num_rlc_queues);
    auto rlc_mqd = std::make_unique<uint32_t[]>(num_rlc_queues * 128);

    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_info, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_valid, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_base, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_rptr, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_global_rptr, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_wptr, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_size, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_rptr_wb_addr, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_processing, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_mqd_addr, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_priv, num_rlc_queues);
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_static, num_rlc_queues);
    {
        std::string dummy;
        if (cp.find(Serializable::currentSection(), "rlc_device_backed",
                    dummy)) {
            UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_device_backed, num_rlc_queues);
        }
    }
    UNSERIALIZE_UNIQUE_PTR_ARRAY(rlc_mqd, num_rlc_queues * 128);

    // Save RLC queue information into RLC0, RLC1
    std::vector<SDMAQueue *> rlc_queues;
    rlc_queues.push_back((SDMAQueue *)&rlc0);
    rlc_queues.push_back((SDMAQueue *)&rlc1);

    for (int i = 0; i < num_rlc_queues; i++) {
        rlc_queues[i]->valid(rlc_valid[i]);
        if (rlc_valid[i]) {
            rlcInfo[i] = rlc_info[i];
            rlc_queues[i]->base(rlc_base[i]);
            rlc_queues[i]->rptr(rlc_rptr[i]);
            rlc_queues[i]->setGlobalRptr(rlc_global_rptr[i]);
            rlc_queues[i]->wptr(rlc_wptr[i]);
            rlc_queues[i]->size(rlc_size[i]);
            rlc_queues[i]->rptrWbAddr(rlc_rptr_wb_addr[i]);
            rlc_queues[i]->processing(rlc_processing[i]);
            rlc_queues[i]->setMQDAddr(rlc_mqd_addr[i]);
            rlc_queues[i]->setPriv(rlc_priv[i]);
            rlc_queues[i]->setStatic(rlc_static[i]);
            rlc_queues[i]->setDeviceBacked(rlc_device_backed[i]);
            SDMAQueueDesc *mqd = new SDMAQueueDesc();
            memcpy(mqd, rlc_mqd.get() + 128 * i, sizeof(SDMAQueueDesc));
            rlc_queues[i]->setMQD(mqd);
        }
    }
}

void
SDMAEngine::writeMMIO(PacketPtr pkt, Addr mmio_offset)
{
    DPRINTF(SDMAEngine, "Writing offset %#x with data %x\n", mmio_offset,
            pkt->getLE<uint32_t>());

    // In Vega10 headers, the offsets are the same for both SDMAs
    switch (mmio_offset) {
        case mmSDMA_GFX_RB_BASE:
            setGfxBaseLo(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_GFX_RB_BASE_HI:
            setGfxBaseHi(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_GFX_RB_RPTR_ADDR_LO:
            setGfxRptrLo(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_GFX_RB_RPTR_ADDR_HI:
            setGfxRptrHi(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_GFX_DOORBELL:
            setGfxDoorbellLo(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_GFX_DOORBELL_OFFSET:
            setGfxDoorbellOffsetLo(pkt->getLE<uint32_t>());
            // Bit 28 of doorbell indicates that doorbell is enabled.
            if (bits(getGfxDoorbell(), 28, 28)) {
                gpuDevice->setDoorbellType(getGfxDoorbellOffset(),
                                           QueueType::SDMAGfx);
                gpuDevice->setSDMAEngine(getGfxDoorbellOffset(), this);
            }
            break;
        case mmSDMA_GFX_RB_CNTL: {
            uint32_t rb_size = bits(pkt->getLE<uint32_t>(), 6, 1);
            assert(rb_size >= 6 && rb_size <= 62);
            setGfxSize(1 << (rb_size + 2));
        } break;
        case mmSDMA_GFX_RB_WPTR_POLL_ADDR_LO:
            setGfxWptrLo(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_GFX_RB_WPTR_POLL_ADDR_HI:
            setGfxWptrHi(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_PAGE_RB_BASE:
            setPageBaseLo(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_PAGE_RB_RPTR_ADDR_LO:
            setPageRptrLo(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_PAGE_RB_RPTR_ADDR_HI:
            setPageRptrHi(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_PAGE_DOORBELL:
            setPageDoorbellLo(pkt->getLE<uint32_t>());
            break;
        case mmSDMA_PAGE_DOORBELL_OFFSET:
            setPageDoorbellOffsetLo(pkt->getLE<uint32_t>());
            // Bit 28 of doorbell indicates that doorbell is enabled.
            if (bits(getPageDoorbell(), 28, 28)) {
                gpuDevice->setDoorbellType(getPageDoorbellOffset(),
                                           QueueType::SDMAPage);
                gpuDevice->setSDMAEngine(getPageDoorbellOffset(), this);
            }
            break;
        case mmSDMA_PAGE_RB_CNTL: {
            uint32_t rb_size = bits(pkt->getLE<uint32_t>(), 6, 1);
            assert(rb_size >= 6 && rb_size <= 62);
            setPageSize(1 << (rb_size + 2));
        } break;
        case mmSDMA_PAGE_RB_WPTR_POLL_ADDR_LO:
            setPageWptrLo(pkt->getLE<uint32_t>());
            break;
        default:
            DPRINTF(SDMAEngine, "Unknown SDMA MMIO %#x\n", mmio_offset);
            break;
    }
}

void
SDMAEngine::setGfxBaseLo(uint32_t data)
{
    gfxBase = insertBits(gfxBase, 31, 0, 0);
    gfxBase |= data;
    gfx.base((gfxBase >> 1) << 12);
}

void
SDMAEngine::setGfxBaseHi(uint32_t data)
{
    gfxBase = insertBits(gfxBase, 63, 32, 0);
    gfxBase |= ((uint64_t)data) << 32;
    gfx.base((gfxBase >> 1) << 12);
}

void
SDMAEngine::setGfxRptrLo(uint32_t data)
{
    gfxRptr = insertBits(gfxRptr, 31, 0, 0);
    gfxRptr |= data;
    gfx.rptrWbAddr(getGARTAddr(gfxRptr));
}

void
SDMAEngine::setGfxRptrHi(uint32_t data)
{
    gfxRptr = insertBits(gfxRptr, 63, 32, 0);
    gfxRptr |= ((uint64_t)data) << 32;
    gfx.rptrWbAddr(getGARTAddr(gfxRptr));
}

void
SDMAEngine::setGfxDoorbellLo(uint32_t data)
{
    gfxDoorbell = insertBits(gfxDoorbell, 31, 0, 0);
    gfxDoorbell |= data;
}

void
SDMAEngine::setGfxDoorbellHi(uint32_t data)
{
    gfxDoorbell = insertBits(gfxDoorbell, 63, 32, 0);
    gfxDoorbell |= ((uint64_t)data) << 32;
}

void
SDMAEngine::setGfxDoorbellOffsetLo(uint32_t data)
{
    gfxDoorbellOffset = insertBits(gfxDoorbellOffset, 31, 0, 0);
    gfxDoorbellOffset |= data;
    if (bits(gfxDoorbell, 28, 28)) {
        gpuDevice->setDoorbellType(gfxDoorbellOffset, QueueType::SDMAGfx);
        gpuDevice->setSDMAEngine(gfxDoorbellOffset, this);
    }
}

void
SDMAEngine::setGfxDoorbellOffsetHi(uint32_t data)
{
    gfxDoorbellOffset = insertBits(gfxDoorbellOffset, 63, 32, 0);
    gfxDoorbellOffset |= ((uint64_t)data) << 32;
}

void
SDMAEngine::setGfxSize(uint32_t data)
{
    uint32_t rb_size = bits(data, 6, 1);
    assert(rb_size >= 6 && rb_size <= 62);
    gfx.size(1 << (rb_size + 2));
}

void
SDMAEngine::setGfxWptrLo(uint32_t data)
{
    gfxWptr = insertBits(gfxWptr, 31, 0, 0);
    gfxWptr |= data;
}

void
SDMAEngine::setGfxWptrHi(uint32_t data)
{
    gfxWptr = insertBits(gfxWptr, 31, 0, 0);
    gfxWptr |= ((uint64_t)data) << 32;
}

void
SDMAEngine::setPageBaseLo(uint32_t data)
{
    pageBase = insertBits(pageBase, 31, 0, 0);
    pageBase |= data;
    page.base((pageBase >> 1) << 12);
}

void
SDMAEngine::setPageBaseHi(uint32_t data)
{
    pageBase = insertBits(pageBase, 63, 32, 0);
    pageBase |= ((uint64_t)data) << 32;
    page.base((pageBase >> 1) << 12);
}

void
SDMAEngine::setPageRptrLo(uint32_t data)
{
    pageRptr = insertBits(pageRptr, 31, 0, 0);
    pageRptr |= data;
    page.rptrWbAddr(getGARTAddr(pageRptr));
}

void
SDMAEngine::setPageRptrHi(uint32_t data)
{
    pageRptr = insertBits(pageRptr, 63, 32, 0);
    pageRptr |= ((uint64_t)data) << 32;
    page.rptrWbAddr(getGARTAddr(pageRptr));
}

void
SDMAEngine::setPageDoorbellLo(uint32_t data)
{
    pageDoorbell = insertBits(pageDoorbell, 31, 0, 0);
    pageDoorbell |= data;
}

void
SDMAEngine::setPageDoorbellHi(uint32_t data)
{
    pageDoorbell = insertBits(pageDoorbell, 63, 32, 0);
    pageDoorbell |= ((uint64_t)data) << 32;
}

void
SDMAEngine::setPageDoorbellOffsetLo(uint32_t data)
{
    pageDoorbellOffset = insertBits(pageDoorbellOffset, 31, 0, 0);
    pageDoorbellOffset |= data;
    if (bits(pageDoorbell, 28, 28)) {
        gpuDevice->setDoorbellType(pageDoorbellOffset, QueueType::SDMAPage);
        gpuDevice->setSDMAEngine(pageDoorbellOffset, this);
    }
}

void
SDMAEngine::setPageDoorbellOffsetHi(uint32_t data)
{
    pageDoorbellOffset = insertBits(pageDoorbellOffset, 63, 32, 0);
    pageDoorbellOffset |= ((uint64_t)data) << 32;
}

void
SDMAEngine::setPageSize(uint32_t data)
{
    uint32_t rb_size = bits(data, 6, 1);
    assert(rb_size >= 6 && rb_size <= 62);
    page.size(1 << (rb_size + 2));
}

void
SDMAEngine::setPageWptrLo(uint32_t data)
{
    pageWptr = insertBits(pageWptr, 31, 0, 0);
    pageWptr |= data;
}

void
SDMAEngine::setPageWptrHi(uint32_t data)
{
    pageWptr = insertBits(pageWptr, 63, 32, 0);
    pageWptr |= ((uint64_t)data) << 32;
}

} // namespace gem5
