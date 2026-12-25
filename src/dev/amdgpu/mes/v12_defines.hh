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

#ifndef __DEV_AMDGPU_MES_V12_DEFINES_H__
#define __DEV_AMDGPU_MES_V12_DEFINES_H__

#include "dev/amdgpu/mes/mes_queue.hh"
#include "dev/amdgpu/mes/v12_structs.hh"

namespace gem5
{

/**
 * MES v12 defines. Taken from linux tree from the following locations:
 * https://github.com/torvalds/linux/blob/v6.8/drivers/
 *      gpu/drm/amd/include/mes_v12_api_def.h
 *
 * Converted to gem5 style and renamed to V12 as the Linux header has better
 * handling of weak symbols than gem5.
 */

/*
 * Common packet header.
 */
typedef union GEM5_PACKED
{
    struct
    {
        uint32_t type : 4; /* 0 - Invalid; 1 - Scheduling; 2 - TBD */
        uint32_t opcode : 8;
        uint32_t dwsize : 8; /* including header */
        uint32_t reserved : 10;
        uint32_t pkt_type : 2;
    };
    uint32_t u32All;
} V12Header;
static_assert(sizeof(V12Header) == 4);

/*
 * List of opcode, one gem5 method per packet.
 */
enum V12_SCH_API_OPCODE
{
    V12_SCH_API_SET_HW_RSRC = 0,
    V12_SCH_API_ADD_QUEUE = 2,
    V12_SCH_API_REMOVE_QUEUE = 3,
    V12_SCH_API_QUERY_SCHEDULER_STATUS = 11,
    V12_SCH_API_MISC = 14,
    V12_SCH_API_SET_HW_RSRC_1 = 19,

    V12_SCH_API_MAX = 0xFF
};

/*
 * Common definitions for all packets.
 */
enum
{
    API_FRAME_SIZE_IN_DWORDS = 64
};
enum
{
    MAX_COMPUTE_PIPES = 8
};
enum
{
    MAX_GFX_PIPES = 2
};
enum
{
    MAX_SDMA_PIPES = 2
};

enum V12_AMD_PRIORITY_LEVEL
{
    AMD_PRIORITY_LEVEL_LOW = 0,
    AMD_PRIORITY_LEVEL_NORMAL = 1,
    AMD_PRIORITY_LEVEL_MEDIUM = 2,
    AMD_PRIORITY_LEVEL_HIGH = 3,
    AMD_PRIORITY_LEVEL_REALTIME = 4,

    AMD_PRIORITY_NUM_LEVELS
};

enum V12_SWIP_TO_HWIP_DEF
{
    V12_MAX_HWIP_SEGMENT = 8,
};

typedef struct
{
    uint64_t api_completion_fence_addr;
    uint64_t api_completion_fence_value;
} V12Status;
static_assert(sizeof(V12Status) == 16);

/*
 * Set hardware resources packet.
 */
typedef union GEM5_PACKED
{
    struct
    {
        V12Header header;
        uint32_t vmid_mask_mmhub;
        uint32_t vmid_mask_gfxhub;
        uint32_t gds_size;
        uint32_t paging_vmid;
        uint32_t compute_hqd_mask[MAX_COMPUTE_PIPES];
        uint32_t gfx_hqd_mask[MAX_GFX_PIPES];
        uint32_t sdma_hqd_mask[MAX_SDMA_PIPES];
        uint32_t aggregated_doorbells[AMD_PRIORITY_NUM_LEVELS];
        uint64_t g_sch_ctx_gpu_mc_ptr;
        uint64_t query_status_fence_gpu_mc_ptr;
        uint32_t gc_base[V12_MAX_HWIP_SEGMENT];
        uint32_t mmhub_base[V12_MAX_HWIP_SEGMENT];
        uint32_t osssys_base[V12_MAX_HWIP_SEGMENT];
        V12Status api_status;
        union
        {
            struct
            {
                uint32_t disable_reset : 1;
                uint32_t use_different_vmid_compute : 1;
                uint32_t disable_mes_log : 1;
                uint32_t apply_mmhub_pgvm_invalidate_ack_loss_wa : 1;
                uint32_t apply_grbm_remote_register_dummy_read_wa : 1;
                uint32_t second_gfx_pipe_enabled : 1;
                uint32_t enable_level_process_quantum_check : 1;
                uint32_t legacy_sch_mode : 1;
                uint32_t disable_add_queue_wptr_mc_addr : 1;
                uint32_t enable_mes_event_int_logging : 1;
                uint32_t enable_reg_active_poll : 1;
                uint32_t use_disable_queue_in_legacy_uq_preemption : 1;
                uint32_t send_write_data : 1;
                uint32_t os_tdr_timeout_override : 1;
                uint32_t use_rs64mem_for_proc_gang_ctx : 1;
                uint32_t halt_on_misaligned_access : 1;
                uint32_t use_add_queue_unmap_flag_addr : 1;
                uint32_t enable_mes_sch_stb_log : 1;
                uint32_t limit_single_process : 1;
                uint32_t unmapped_doorbell_handling : 2;
                uint32_t reserved : 11;
            };
            uint32_t uint32_all;
        };
        uint32_t oversubscription_timer;
        uint64_t doorbell_info;
        uint64_t event_intr_history_gpu_mc_ptr;
        uint64_t timestamp;
        uint32_t os_tdr_timeout_in_sec;
    };

    uint32_t max_dwords_in_api[API_FRAME_SIZE_IN_DWORDS];
} V12SetHwResources;
static_assert(sizeof(V12SetHwResources) == API_FRAME_SIZE_IN_DWORDS * 4);

typedef union GEM5_PACKED
{
    struct
    {
        V12Header header;
        V12Status api_status;
        uint64_t timestamp;
        union
        {
            struct
            {
                uint32_t enable_mes_debug_ctx : 1;
                uint32_t reserved : 31;
            };
            uint32_t uint32_all;
        };
        uint64_t mes_debug_ctx_mc_addr;
        uint32_t mes_debug_ctx_size;
        /* unit is 100ms */
        uint32_t mes_kiq_unmap_timeout;
    };

    uint32_t max_dwords_in_api[API_FRAME_SIZE_IN_DWORDS];
} V12SetHwResources1;
static_assert(sizeof(V12SetHwResources1) == API_FRAME_SIZE_IN_DWORDS * 4);

/*
 * Query status and related defintions.
 */
enum V12_API_QUERY_V12_OPCODE
{
    V12_API_QUERY_V12__GET_CTX_ARRAY_SIZE,
    V12_API_QUERY_V12__CHECK_HEALTHY,
    V12_API_QUERY_V12__MAX,
};

enum
{
    QUERY_V12_MAX_SIZE_IN_DWORDS = 20
};

typedef struct GEM5_PACKED
{
    uint64_t proc_ctx_array_size_addr;
    uint64_t gang_ctx_array_size_addr;
} V12CtxArraySize;
static_assert(sizeof(V12CtxArraySize) == 16);

typedef struct GEM5_PACKED
{
    uint64_t healthy_addr;
} V12HealthyCheck;
static_assert(sizeof(V12HealthyCheck) == 8);

typedef union GEM5_PACKED
{
    struct
    {
        V12Header header;
        enum V12_API_QUERY_V12_OPCODE subopcode;
        V12Status api_status;
        uint64_t timestamp;
        union
        {
            V12CtxArraySize ctx_array_size;
            V12HealthyCheck healthy_check;
            uint32_t data[QUERY_V12_MAX_SIZE_IN_DWORDS];
        };
    };

    uint32_t max_dwords_in_api[API_FRAME_SIZE_IN_DWORDS];
} V12QueryStatus;
static_assert(sizeof(V12QueryStatus) == API_FRAME_SIZE_IN_DWORDS * 4);

/*
 * Add/remove queue and related defines.
 */
enum V12_QUEUE_TYPE
{
    V12_QUEUE_TYPE_GFX,
    V12_QUEUE_TYPE_COMPUTE,
    V12_QUEUE_TYPE_SDMA,

    V12_QUEUE_TYPE_MAX,
    V12_QUEUE_TYPE_SCHQ = V12_QUEUE_TYPE_MAX,
};

typedef union GEM5_PACKED
{
    struct
    {
        V12Header header;
        uint32_t process_id;
        uint64_t page_table_base_addr;
        uint64_t process_va_start;
        uint64_t process_va_end;
        uint64_t process_quantum;
        uint64_t process_context_addr;
        uint64_t gang_quantum;
        uint64_t gang_context_addr;
        uint32_t inprocess_gang_priority;
        enum V12_AMD_PRIORITY_LEVEL gang_global_priority_level;
        uint32_t doorbell_offset;
        uint64_t mqd_addr;
        /* From MES_API_VERSION 2, mc addr is expected for wptr_addr */
        uint64_t wptr_addr;
        uint64_t h_context;
        uint64_t h_queue;
        enum V12_QUEUE_TYPE queue_type;
        uint32_t gds_base;
        union
        {
            /* backwards compatibility with Linux, remove union once they use
               kfd_queue_size */
            uint32_t gds_size;
            uint32_t kfd_queue_size;
        };
        uint32_t gws_base;
        uint32_t gws_size;
        uint32_t oa_mask;
        uint64_t trap_handler_addr;
        uint32_t vm_context_cntl;

        struct
        {
            uint32_t paging : 1;
            uint32_t debug_vmid : 4;
            uint32_t program_gds : 1;
            uint32_t is_gang_suspended : 1;
            uint32_t is_tmz_queue : 1;
            uint32_t map_kiq_utility_queue : 1;
            uint32_t is_kfd_process : 1;
            uint32_t trap_en : 1;
            uint32_t is_aql_queue : 1;
            uint32_t skip_process_ctx_clear : 1;
            uint32_t map_legacy_kq : 1;
            uint32_t exclusively_scheduled : 1;
            uint32_t is_long_running : 1;
            uint32_t is_dwm_queue : 1;
            uint32_t reserved : 15;
        };
        V12Status api_status;
        uint64_t tma_addr;
        uint32_t sch_id;
        uint64_t timestamp;
        uint32_t process_context_array_index;
        uint32_t gang_context_array_index;
        uint32_t pipe_id; // used for mapping legacy kernel queue
        uint32_t queue_id;
        uint32_t alignment_mode_setting;
    };

    uint32_t max_dwords_in_api[API_FRAME_SIZE_IN_DWORDS];
} V12AddQueue;
static_assert(sizeof(V12AddQueue) == API_FRAME_SIZE_IN_DWORDS * 4);

typedef union GEM5_PACKED
{
    struct
    {
        V12Header header;
        uint32_t doorbell_offset;
        uint64_t gang_context_addr;

        struct
        {
            uint32_t reserved01 : 1;
            uint32_t unmap_kiq_utility_queue : 1;
            uint32_t preempt_legacy_gfx_queue : 1;
            uint32_t unmap_legacy_queue : 1;
            uint32_t reserved : 28;
        };
        V12Status api_status;

        uint32_t pipe_id;
        uint32_t queue_id;

        uint64_t tf_addr;
        uint32_t tf_data;

        enum V12_QUEUE_TYPE queue_type;
        uint64_t timestamp;
        uint32_t gang_context_array_index;
    };

    uint32_t max_dwords_in_api[API_FRAME_SIZE_IN_DWORDS];
} V12RemoveQueue;
static_assert(sizeof(V12RemoveQueue) == API_FRAME_SIZE_IN_DWORDS * 4);

/*
 * Misc packet and associates.
 */
enum V12API_MISC_OPCODE
{
    V12API_MISC__WRITE_REG,
    V12API_MISC__INV_GART,
    V12API_MISC__QUERY_STATUS,
    V12API_MISC__READ_REG,
    V12API_MISC__WAIT_REG_MEM,
    V12API_MISC__SET_SHADER_DEBUGGER,
    V12API_MISC__NOTIFY_WORK_ON_UNMAPPED_QUEUE,
    V12API_MISC__NOTIFY_TO_UNMAP_PROCESSES,
    V12API_MISC__QUERY_HUNG_ENGINE_ID,
    V12API_MISC__CHANGE_CONFIG,
    V12API_MISC__LAUNCH_CLEANER_SHADER,
    V12API_MISC__SETUP_MES_DBGEXT,

    V12API_MISC__MAX,
};

enum
{
    MISC_DATA_MAX_SIZE_IN_DWORDS = 20
};

struct WRITE_REG
{
    uint32_t reg_offset;
    uint32_t reg_value;
};

struct READ_REG
{
    uint32_t reg_offset;
    uint64_t buffer_addr;
    union
    {
        struct
        {
            uint32_t read64Bits : 1;
            uint32_t reserved : 31;
        } bits;
        uint32_t all;
    } option;
};

struct INV_GART
{
    uint64_t inv_range_va_start;
    uint64_t inv_range_size;
};

struct QUERY_STATUS
{
    uint32_t context_id;
};

enum WRM_OPERATION
{
    WRM_OPERATION__WAIT_REG_MEM,
    WRM_OPERATION__WR_WAIT_WR_REG,

    WRM_OPERATION__MAX,
};

struct WAIT_REG_MEM
{
    enum WRM_OPERATION op;
    uint32_t reference;
    uint32_t mask;
    uint32_t reg_offset1;
    uint32_t reg_offset2;
};

struct SET_SHADER_DEBUGGER
{
    uint64_t process_context_addr;
    union
    {
        struct
        {
            uint32_t single_memop : 1;  // SQ_DEBUG.single_memop
            uint32_t single_alu_op : 1; // SQ_DEBUG.single_alu_op
            uint32_t reserved : 30;
        };
        uint32_t u32all;
    } flags;
    uint32_t spi_gdbg_per_vmid_cntl;
    uint32_t tcp_watch_cntl[4]; // TCP_WATCHx_CNTL
    uint32_t trap_en;
};

enum V12API_MISC__CHANGE_CONFIG_OPTION
{
    V12API_MISC__CHANGE_CONFIG_OPTION_LIMIT_SINGLE_PROCESS = 0,
    V12API_MISC__CHANGE_CONFIG_OPTION_ENABLE_HWS_LOGGING_BUFFER = 1,
    V12API_MISC__CHANGE_CONFIG_OPTION_CHANGE_TDR_CONFIG = 2,

    V12API_MISC__CHANGE_CONFIG_OPTION_MAX = 0x1F
};

struct CHANGE_CONFIG
{
    enum V12API_MISC__CHANGE_CONFIG_OPTION opcode;
    union
    {
        struct
        {
            uint32_t limit_single_process : 1;
            uint32_t enable_hws_logging_buffer : 1;
            uint32_t reserved : 30;
        } bits;
        uint32_t all;
    } option;

    struct
    {
        uint32_t tdr_level;
        uint32_t tdr_delay;
    } tdr_config;
};

typedef union GEM5_PACKED
{
    struct
    {
        V12Header header;
        enum V12API_MISC_OPCODE opcode;
        V12Status api_status;
        union
        {
            struct WRITE_REG write_reg;
            struct INV_GART inv_gart;
            struct QUERY_STATUS query_status;
            struct READ_REG read_reg;
            struct WAIT_REG_MEM wait_reg_mem;
            struct SET_SHADER_DEBUGGER set_shader_debugger;
            enum V12_AMD_PRIORITY_LEVEL queue_sch_level;
            struct CHANGE_CONFIG change_config;
            uint32_t data[MISC_DATA_MAX_SIZE_IN_DWORDS];
        };
        uint64_t timestamp;
        uint32_t doorbell_offset;
        uint32_t os_fence;
    };

    uint32_t max_dwords_in_api[API_FRAME_SIZE_IN_DWORDS];
} V12Misc;
static_assert(sizeof(V12Misc) == API_FRAME_SIZE_IN_DWORDS * 4);

/*
 * V12Queue. Handles the underlying MQD type being compute/gfx/sdma for the
 * V12PacketProcessor.
 */
class V12Queue : public MESQueue
{
    int _id;
    uint32_t _me, _pipe, _queue;

    /* Queue descriptor read from the system memory of the simulated system. */
    v12_compute_mqd *cq = nullptr;

    /**
     * Most important fields of a MES queue are stored in the queue descriptor
     * (i.e., compute_mqd). However, since the write pointers are communicated
     * through the doorbell value, we will add separate atributes for them.
     */
    Addr _wptr = 0;
    Addr _ibWptr = 0;
    Addr _offset = 0;
    bool _processing = false;
    bool _ib = false;
    // True when the MQD lives in device (VRAM) memory and was read via the
    // memory manager rather than through a GART-translated DMA. Determines how
    // the MQD is written back on queue removal.
    bool _device_backed = false;

    Addr
    q_rptr()
    {
        return cq->rptr;
    }

    Addr
    q_ibRptr()
    {
        return cq->ibRptr;
    }

    void
    inc_q_rptr(Addr value)
    {
        cq->rptr += value;
    }

    void
    inc_q_ibRptr(Addr value)
    {
        cq->ibRptr += value;
    }

  public:
    V12Queue(int id, v12_compute_mqd *queue, Addr offset)
        : _id(id), cq(queue), _wptr(queue->rptr), _offset(offset)
    {}

    v12_compute_mqd *
    getMQD()
    {
        return cq;
    }
    int
    id()
    {
        return _id;
    }

    Addr
    base()
    {
        return cq->base;
    }
    Addr
    ibBase()
    {
        return cq->ibBase;
    }
    Addr
    mqdBase()
    {
        return cq->mqdBase;
    }
    bool
    deviceBacked()
    {
        return _device_backed;
    }
    void
    deviceBacked(bool backed)
    {
        _device_backed = backed;
    }

    Addr
    rptr()
    {
        if (ib()) {
            return ibBase() + q_ibRptr();
        } else {
            return base() + (q_rptr() % size());
        }
    }

    Addr
    wptr()
    {
        if (ib()) {
            return ibBase() + _ibWptr;
        } else {
            return base() + (_wptr % size());
        }
    }

    Addr
    getRptr()
    {
        if (ib()) {
            return q_ibRptr();
        } else {
            return q_rptr();
        }
    }

    Addr
    offset()
    {
        return _offset;
    }
    bool
    processing()
    {
        return _processing;
    }
    bool
    ib()
    {
        return _ib;
    }

    void
    incRptr(Addr value)
    {
        if (ib()) {
            inc_q_ibRptr(value);
        } else {
            inc_q_rptr(value);
        }
    }

    void
    wptr(Addr value)
    {
        if (ib()) {
            _ibWptr = value;
        } else {
            _wptr = value;
        }
    }

    void
    processing(bool value)
    {
        _processing = value;
    }
    void
    ib(bool value)
    {
        _ib = value;
    }
    void
    ibBase(Addr value)
    {
        cq->ibBase = value;
    }

    // Same computation as processMQD. See comment there for details.
    uint64_t
    size()
    {
        return 4UL << ((cq->cp_hqd_pq_control & 0x3f) + 1);
    }

    uint32_t
    me() const
    {
        return _me;
    }
    uint32_t
    pipe() const
    {
        return _pipe;
    }
    uint32_t
    queue() const
    {
        return _queue;
    }

    void
    me(uint32_t val)
    {
        _me = val;
    }
    void
    pipe(uint32_t val)
    {
        _pipe = val;
    }
    void
    queue(uint32_t val)
    {
        _queue = val;
    }
};

} // namespace gem5

#endif // __DEV_AMDGPU_MES_V12_DEFINES_H__
