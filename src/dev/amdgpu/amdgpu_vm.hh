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

#ifndef __DEV_AMDGPU_AMDGPU_VM_HH__
#define __DEV_AMDGPU_AMDGPU_VM_HH__

#include <vector>

#include "arch/amdgpu/common/pagetable_walker.hh"
#include "base/intmath.hh"
#include "dev/amdgpu/amdgpu_defines.hh"
#include "mem/packet.hh"
#include "mem/translation_gen.hh"
#include "sim/serialize.hh"

/**
 * MMIO offsets for graphics register bus manager (GRBM). These values were
 * taken from linux header files. The header files can be found here:
 *
 * https://github.com/RadeonOpenCompute/ROCK-Kernel-Driver/blob/roc-4.3.x/
 *      drivers/gpu/drm/amd/include/ asic_reg/gc/gc_9_0_offset.h
 * https://github.com/RadeonOpenCompute/ROCK-Kernel-Driver/blob/roc-4.3.x/
 *      drivers/gpu/drm/amd/include/ asic_reg/mmhub/mmhub_1_0_offset.h
 */

#define mmVM_INVALIDATE_ENG17_ACK 0x08c6
#define mmVM_CONTEXT0_PAGE_TABLE_BASE_ADDR_LO32 0x08eb
#define mmVM_CONTEXT0_PAGE_TABLE_BASE_ADDR_HI32 0x08ec
#define mmVM_CONTEXT0_PAGE_TABLE_START_ADDR_LO32 0x090b
#define mmVM_CONTEXT0_PAGE_TABLE_START_ADDR_HI32 0x090c
#define mmVM_CONTEXT0_PAGE_TABLE_END_ADDR_LO32 0x092b
#define mmVM_CONTEXT0_PAGE_TABLE_END_ADDR_HI32 0x092c

#define MI300X_CONTEXT0_PAGE_TABLE_BASE_ADDR_LO32 0x08cb
#define MI300X_CONTEXT0_PAGE_TABLE_BASE_ADDR_HI32 0x08cc
#define MI300X_CONTEXT0_PAGE_TABLE_START_ADDR_LO32 0x08eb
#define MI300X_CONTEXT0_PAGE_TABLE_START_ADDR_HI32 0x08ec
#define MI300X_CONTEXT0_PAGE_TABLE_END_ADDR_LO32 0x090b
#define MI300X_CONTEXT0_PAGE_TABLE_END_ADDR_HI32 0x090c

#define mmMC_VM_FB_OFFSET 0x096b
#define mmMC_VM_FB_LOCATION_BASE 0x0980
#define mmMC_VM_FB_LOCATION_TOP 0x0981
#define mmMC_VM_AGP_TOP 0x0982
#define mmMC_VM_AGP_BOT 0x0983
#define mmMC_VM_AGP_BASE 0x0984
#define mmMC_VM_SYSTEM_APERTURE_LOW_ADDR 0x0985
#define mmMC_VM_SYSTEM_APERTURE_HIGH_ADDR 0x0986

#define MI300X_VM_FB_OFFSET 0x0947
#define MI300X_VM_FB_LOCATION_BASE 0x095c
#define MI300X_VM_FB_LOCATION_TOP 0x095d
#define MI300X_VM_AGP_TOP 0x095e
#define MI300X_VM_AGP_BOT 0x095f
#define MI300X_VM_AGP_BASE 0x0960
#define MI300X_VM_SYSTEM_APERTURE_LOW_ADDR 0x0961
#define MI300X_VM_SYSTEM_APERTURE_HIGH_ADDR 0x0962

#define mmMMHUB_VM_INVALIDATE_ENG17_SEM 0x06e2
#define mmMMHUB_VM_INVALIDATE_ENG17_REQ 0x06f4
#define mmMMHUB_VM_INVALIDATE_ENG17_ACK 0x0706
#define mmMMHUB_VM_FB_LOCATION_BASE 0x082c
#define mmMMHUB_VM_FB_LOCATION_TOP 0x082d

#define VEGA10_FB_LOCATION_BASE 0x6a0b0
#define VEGA10_FB_LOCATION_TOP 0x6a0b4

#define MI100_MEM_SIZE_REG 0x0378c
#define MI100_FB_LOCATION_BASE 0x6ac00
#define MI100_FB_LOCATION_TOP 0x6ac04

#define MI200_MEM_SIZE_REG 0x0378c
#define MI200_FB_LOCATION_BASE 0x6b300
#define MI200_FB_LOCATION_TOP 0x6b304

#define MI300X_MEM_SIZE_REG 0x0378c
#define MI300X_FB_LOCATION_BASE 0x63270
#define MI300X_FB_LOCATION_TOP 0x63274
#define MI300X_VM_INVALIDATE_ENG17_ACK 0x08a6

// GFX12 (gfx1250) memory size registers. Raw bytes offsets from MMIO BAR.
#define MI455X_RCC_CONFIG_MEMSIZE 0x0378c
#define MI455X_VM_FB_LOCATION_BASE 0xa1d0
#define MI455X_VM_FB_LOCATION_TOP 0xa1d4

// GFX12 (gfx1250) VM registers. Dword offsets from MMHUB base. Ignored.
#define MI455X_MMMC_VM_FB_LOCATION_BASE 0x554
#define MI455X_MMMC_VM_FB_LOCATION_TOP 0x555
#define MI455X_MMMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_LSB 0x4c8
#define MI455X_MMMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_MSB 0x4c9
#define MI455X_MMMC_VM_AGP_TOP 0x556
#define MI455X_MMMC_VM_AGP_BOT 0x557
#define MI455X_MMMC_VM_AGP_BASE 0x558
#define MI455X_MMMC_VM_SYSTEM_APERTURE_LOW_ADDR 0x559
#define MI455X_MMMC_VM_SYSTEM_APERTURE_HIGH_ADDR 0x55a
#define MI455X_MMMC_VM_FB_OFFSET 0x4c7
#define MI455X_MMMC_VM_MX_L1_TLB_CNTL 0x55b

// GFX12 (gfx1250) VM registers. Dword offsets from MMHUB base.
#define MI455X_MMVM_INVALIDATE_ENG17_SEM 0x586
#define MI455X_MMVM_INVALIDATE_ENG17_REQ 0x598
#define MI455X_MMVM_INVALIDATE_ENG17_ACK 0x5aa
#define MI455X_MMVM_CONTEXT0_PAGE_TABLE_BASE_ADDR_LO32 0x5cf
#define MI455X_MMVM_CONTEXT0_PAGE_TABLE_BASE_ADDR_HI32 0x5d0
#define MI455X_MMVM_CONTEXT0_PAGE_TABLE_START_ADDR_LO32 0x5ef
#define MI455X_MMVM_CONTEXT0_PAGE_TABLE_START_ADDR_HI32 0x5f0
#define MI455X_MMVM_CONTEXT0_PAGE_TABLE_END_ADDR_LO32 0x60f
#define MI455X_MMVM_CONTEXT0_PAGE_TABLE_END_ADDR_HI32 0x610
#define MI455X_MMVM_L2_CNTL 0x4e4
#define MI455X_MMVM_L2_CNTL2 0x4e5
#define MI455X_MMVM_L2_CNTL3 0x4e6
#define MI455X_MMVM_L2_CNTL4 0x4fd
#define MI455X_MMVM_L2_CNTL5 0x503
#define MI455X_MMVM_L2_BANK_SELECT_RESERVED_CID2 0x500
#define MI455X_MMVM_CONTEXT0_CNTL 0x564
#define MI455X_MMVM_L2_PROTECTION_FAULT_CNTL2 0x4ed
#define MI455X_MMVM_L2_PROTECTION_FAULT_DEFAULT_ADDR_LO32 0x4f4
#define MI455X_MMVM_L2_PROTECTION_FAULT_DEFAULT_ADDR_HI32 0x4f5

// GFX12 (gfx1250) memory aperture registers. Dword offsets from MMHUB base.
#define MI455X_GCMC_VM_FB_LOCATION_BASE_LO32 0x884
#define MI455X_GCMC_VM_FB_LOCATION_BASE_HI32 0x885
#define MI455X_GCMC_VM_FB_LOCATION_TOP_LO32 0x886
#define MI455X_GCMC_VM_FB_LOCATION_TOP_HI32 0x887
#define MI455X_GCMC_VM_AGP_TOP_LO32 0x888
#define MI455X_GCMC_VM_AGP_TOP_HI32 0x889
#define MI455X_GCMC_VM_AGP_BOT_LO32 0x88a
#define MI455X_GCMC_VM_AGP_BOT_HI32 0x88b
#define MI455X_GCMC_VM_AGP_BASE_LO32 0x88c
#define MI455X_GCMC_VM_AGP_BASE_HI32 0x88d
#define MI455X_GCMC_VM_SYSTEM_APERTURE_LOW_ADDR_LO32 0x88e
#define MI455X_GCMC_VM_SYSTEM_APERTURE_LOW_ADDR_HI32 0x88f
#define MI455X_GCMC_VM_SYSTEM_APERTURE_HIGH_ADDR_LO32 0x890
#define MI455X_GCMC_VM_SYSTEM_APERTURE_HIGH_ADDR_HI32 0x891
#define MI455X_GCMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_LSB 0x800
#define MI455X_GCMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_MSB 0x801
#define MI455X_GCMC_VM_MX_L1_TLB_CNTL 0x892

// GFX12 (gfx1250) translation system registers. Dword offsets from MMHUB base.
#define MI455X_GCVM_INVALIDATE_ENG17_ACK 0x8da
#define MI455X_GCVM_INVALIDATE_ENG17_SEM 0x8b6
#define MI455X_GCVM_INVALIDATE_ENG17_REQ 0x8c8
#define MI455X_GCVM_VM_L2_PROTECTION_FAULT_CNTL2 0x82e
#define MI455X_GCVM_VM_L2_PROTECTION_FAULT_DEFAULT_ADDR_LO32 0x835
#define MI455X_GCVM_VM_L2_PROTECTION_FAULT_DEFAULT_ADDR_HI32 0x836
#define MI455X_GCVM_CONTEXT0_CNTL 0x894
#define MI455X_GCVM_CONTEXT1_CNTL 0x895
#define MI455X_GCVM_CONTEXT0_PAGE_TABLE_BASE_ADDR_LO32 0x8ff
#define MI455X_GCVM_CONTEXT0_PAGE_TABLE_BASE_ADDR_HI32 0x900
#define MI455X_GCVM_CONTEXT0_PAGE_TABLE_START_ADDR_LO32 0x91f
#define MI455X_GCVM_CONTEXT0_PAGE_TABLE_START_ADDR_HI32 0x920
#define MI455X_GCVM_CONTEXT0_PAGE_TABLE_END_ADDR_LO32 0x93f
#define MI455X_GCVM_CONTEXT0_PAGE_TABLE_END_ADDR_HI32 0x940
#define MI455X_GCVM_L2_CNTL 0x824
#define MI455X_GCVM_L2_CNTL2 0x825
#define MI455X_GCVM_L2_CNTL3 0x826
#define MI455X_GCVM_L2_CNTL5 0x844

// GFX12 GC (graphics core) registers in MMHUB aperture, dword offsets.
#define MI455X_CP_STAT 0x1a0
#define MI455X_GB_ADDR_CONFIG 0x63e
#define MI455X_GB_ADDR_CONFIG_READ 0x642

// AMD GPUs support 16 different virtual address spaces
static constexpr int AMDGPU_VM_COUNT = 16;

// These apertures have a fixed page size
static constexpr int AMDGPU_AGP_PAGE_SIZE = 4096;
static constexpr int AMDGPU_GART_PAGE_SIZE = 4096;
static constexpr int AMDGPU_MMHUB_PAGE_SIZE = 4096;

// Vega page size can be any power of 2 between 4kB and 1GB.
static constexpr int AMDGPU_USER_PAGE_SIZE = 4096;

namespace gem5
{

typedef enum : int
{
    NBIO_MMIO_RANGE,
    MMHUB_MMIO_RANGE,
    GFX_MMIO_RANGE,
    GRBM_MMIO_RANGE,
    IH_MMIO_RANGE,
    SMU_MMIO_RANGE,
    NUM_MMIO_RANGES
} mmio_range_t;

class AMDGPUDevice;

class AMDGPUVM : public Serializable
{
  private:
    AMDGPUDevice *gpuDevice;

    typedef struct GEM5_PACKED
    {
        // Page table addresses: from (Base + Start) to (End)
        union
        {
            struct
            {
                uint32_t ptBaseL;
                uint32_t ptBaseH;
            };
            Addr ptBase;
        };
        union
        {
            struct
            {
                uint32_t ptStartL;
                uint32_t ptStartH;
            };
            Addr ptStart;
        };
        union
        {
            struct
            {
                uint32_t ptEndL;
                uint32_t ptEndH;
            };
            Addr ptEnd;
        };

        // Raw register value.
        uint32_t cntl;
    } AMDGPUVMContext;

    typedef struct AMDGPUSysVMContext : AMDGPUVMContext
    {
        Addr agpBase;
        Addr agpTop;
        Addr agpBot;
        Addr fbBase;
        Addr fbTop;
        Addr fbOffset;
        Addr sysAddrL;
        Addr sysAddrH;
    } AMDGPUSysVMContext;

    AMDGPUSysVMContext vmContext0;
    std::vector<AMDGPUVMContext> vmContexts;

    // MMHUB aperture. These addresses mirror the framebuffer, so addresses
    // can be calculated by subtracting the base address.
    uint64_t mmhubBase = 0x0;
    uint64_t mmhubTop = 0x0;

    /**
     * List of TLBs associated with the GPU device. This is used for flushing
     * the TLBs upon a driver request.
     */
    std::vector<AMDGPU::GpuTLB *> gpu_tlbs;

    /**
     * Different MMIO implements for different GFX versions with overlapping
     * MMIO addresses.
     */
    void writeMMIOGfx900(PacketPtr pkt, Addr offset);
    void writeMMIOGfx940(PacketPtr pkt, Addr offset);
    void writeMMIOGfx1250(PacketPtr pkt, Addr offset);

    std::array<AddrRange, NUM_MMIO_RANGES> mmioRanges;

  public:
    AMDGPUVM();

    void
    setGPUDevice(AMDGPUDevice *gpu_device)
    {
        gpuDevice = gpu_device;
    }

    /**
     * Return base address of GART table in framebuffer.
     */
    Addr gartBase();
    /**
     * Return size of GART in number of PTEs.
     */
    Addr gartSize();

    bool
    inGARTRange(Addr paddr)
    {
        return ((paddr >= gartBase()) && (paddr <= (gartBase() + gartSize())));
    }

    /**
     * Returns true if gart_vaddr (an address already converted to GART-table
     * key form, e.g. by SDMAEngine::getGARTAddr) maps to a populated GART
     * entry. Mirrors the lookup in GARTTranslationGen::translate. This is used
     * to distinguish real GART virtual addresses from device/framebuffer
     * physical addresses that must not be routed through the system DMA path.
     */
    bool
    gartMapped(Addr gart_vaddr)
    {
        Addr gart_addr = bits(gart_vaddr, 63, 12);
        Addr lsb = bits(gart_addr, 2, 0);
        gart_addr += lsb * 7;
        return gartTable.find(gart_addr) != gartTable.end();
    }

    /**
     * Copy of GART table. Typically resides in device memory, however we use
     * a copy in gem5 to simplify the interface.
     */
    std::unordered_map<uint64_t, uint64_t> gartTable;

    void readMMIOGfx9(PacketPtr pkt, Addr offset);
    void readMMIOGfx12(PacketPtr pkt, Addr offset);
    void readMMIO(PacketPtr pkt, Addr offset);
    void writeMMIO(PacketPtr pkt, Addr offset);

    /**
     * Methods for resolving apertures
     */
    bool
    inAGP(Addr vaddr)
    {
        return ((vaddr >= vmContext0.agpBot) && (vaddr <= vmContext0.agpTop));
    }

    Addr
    getAGPBot()
    {
        return vmContext0.agpBot;
    }
    Addr
    getAGPTop()
    {
        return vmContext0.agpTop;
    }
    Addr
    getAGPBase()
    {
        return vmContext0.agpBase;
    }

    bool
    inMMHUB(Addr vaddr)
    {
        return ((vaddr >= getMMHUBBase()) && (vaddr <= getMMHUBTop()));
    }

    Addr
    getMMHUBBase()
    {
        return mmhubBase;
    }
    Addr
    getMMHUBTop()
    {
        return mmhubTop;
    }

    void
    setMMHUBBase(Addr base)
    {
        mmhubBase = base;
    }
    void
    setMMHUBTop(Addr top)
    {
        mmhubTop = top;
    }

    bool
    inFB(Addr vaddr)
    {
        return ((vaddr >= vmContext0.fbBase) && (vaddr <= vmContext0.fbTop));
    }

    Addr
    getFBBase()
    {
        return vmContext0.fbBase;
    }
    Addr
    getFBTop()
    {
        return vmContext0.fbTop;
    }
    Addr
    getFBOffset()
    {
        return vmContext0.fbOffset;
    }

    bool
    inSys(Addr vaddr)
    {
        return ((vaddr >= vmContext0.sysAddrL) &&
                (vaddr <= vmContext0.sysAddrH));
    }

    Addr
    getSysAddrRangeLow()
    {
        return vmContext0.sysAddrL;
    }
    Addr
    getSysAddrRangeHigh()
    {
        return vmContext0.sysAddrH;
    }

    void setMMIOAperture(mmio_range_t mmio_aperture, AddrRange range);
    const AddrRange &getMMIOAperture(Addr addr);
    AddrRange getMMIORange(mmio_range_t mmio_aperture);

    // Getting mapped aperture base addresses
    Addr
    getFrameAperture(Addr addr)
    {
        if (addr < gartBase()) {
            warn_once("Accessing unsupported frame apperture!\n");
            return ~0;
        } else if (gartBase() <= addr && addr < (gartBase() + gartSize())) {
            return gartBase();
        } else {
            warn_once("Accessing unsupported frame apperture!\n");
            return ~0;
        }
    }

    /**
     * Page table base/start accessors for user VMIDs.
     */
    void
    setPageTableBase(uint16_t vmid, Addr ptBase)
    {
        vmContexts[vmid].ptBase = ptBase;
    }

    void
    setPageTableBaseL(uint16_t vmid, uint32_t ptBaseL)
    {
        vmContexts[vmid].ptBaseL = ptBaseL;
    }

    void
    setPageTableBaseH(uint16_t vmid, uint32_t ptBaseH)
    {
        vmContexts[vmid].ptBaseH = ptBaseH;
    }

    Addr
    getPageTableBase(uint16_t vmid)
    {
        assert(vmid > 0 && vmid < vmContexts.size());
        return vmContexts[vmid].ptBase;
    }

    void
    setPageTableStart(uint16_t vmid, Addr ptStart)
    {
        vmContexts[vmid].ptStart = ptStart;
    }

    void
    setPageTableStartL(uint16_t vmid, uint32_t ptStartL)
    {
        vmContexts[vmid].ptStartL = ptStartL;
    }

    void
    setPageTableStartH(uint16_t vmid, uint32_t ptStartH)
    {
        vmContexts[vmid].ptStartH = ptStartH;
    }

    Addr
    getPageTableStart(uint16_t vmid)
    {
        assert(vmid > 0 && vmid < vmContexts.size());
        return vmContexts[vmid].ptStart;
    }

    void
    setPageTableEnd(uint16_t vmid, Addr ptEnd)
    {
        vmContexts[vmid].ptEnd = ptEnd;
    }

    void
    setPageTableEndL(uint16_t vmid, uint32_t ptEndL)
    {
        vmContexts[vmid].ptEndL = ptEndL;
    }

    void
    setPageTableEndH(uint16_t vmid, uint32_t ptEndH)
    {
        vmContexts[vmid].ptEndH = ptEndH;
    }

    /**
     * GCVM_CONTEXTx_CNTL accessors. The raw register value is stored per
     * context so the driver's read-modify-write sequences return the prior
     * value on read.
     */
    void
    setContextCntl(uint16_t vmid, uint32_t val)
    {
        if (vmid == 0) {
            vmContext0.cntl = val;
        } else {
            assert(vmid < vmContexts.size());
            vmContexts[vmid].cntl = val;
        }
    }

    uint32_t
    getContextCntl(uint16_t vmid)
    {
        if (vmid == 0) {
            return vmContext0.cntl;
        }
        assert(vmid < vmContexts.size());
        return vmContexts[vmid].cntl;
    }

    uint32_t
    getPageTableDepth(uint16_t vmid)
    {
        return bits(getContextCntl(vmid), 3, 1);
    }

    uint32_t
    getPageTableBlockSize(uint16_t vmid)
    {
        return bits(getContextCntl(vmid), 7, 4);
    }

    /**
     * Control methods for TLBs associated with the GPU device.
     */
    void registerTLB(AMDGPU::GpuTLB *tlb);
    void invalidateTLBs();

    void serialize(CheckpointOut &cp) const override;
    void unserialize(CheckpointIn &cp) override;

    /**
     * Translation range generators
     *
     * AGP - Legacy interface to device memory. Addr range is set via MMIO
     * GART - Legacy privledged translation table. Table in device memory
     * MMHUB - Shadow range of VRAM
     */
    class AGPTranslationGen : public TranslationGen
    {
      private:
        AMDGPUVM *vm;

        void translate(Range &range) const override;

      public:
        AGPTranslationGen(AMDGPUVM *_vm, Addr vaddr, Addr size)
            : TranslationGen(vaddr, size), vm(_vm)
        {}
    };

    class GARTTranslationGen : public TranslationGen
    {
      private:
        AMDGPUVM *vm;

        void translate(Range &range) const override;

      public:
        GARTTranslationGen(AMDGPUVM *_vm, Addr vaddr, Addr size)
            : TranslationGen(vaddr, size), vm(_vm)
        {}
    };

    class MMHUBTranslationGen : public TranslationGen
    {
      private:
        AMDGPUVM *vm;

        void translate(Range &range) const override;

      public:
        MMHUBTranslationGen(AMDGPUVM *_vm, Addr vaddr, Addr size)
            : TranslationGen(vaddr, size), vm(_vm)
        {}
    };

    class UserTranslationGen : public TranslationGen
    {
      private:
        AMDGPUVM *vm;
        AMDGPU::Walker *walker;
        int vmid;

        void translate(Range &range) const override;

      public:
        UserTranslationGen(AMDGPUVM *_vm, AMDGPU::Walker *_walker, int _vmid,
                           Addr vaddr, Addr size)
            : TranslationGen(vaddr, size),
              vm(_vm),
              walker(_walker),
              vmid(_vmid)
        {}
    };
};

} // namespace gem5

#endif // __DEV_AMDGPU_AMDGPU_VM_HH__
