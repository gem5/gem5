/*
 * Copyright (c) 2021 Huawei International
 * Copyright (c) 2026 The Regents of the University of California
 * All rights reserved
 *
 * The license below extends only to copyright in the software and shall
 * not be construed as granting a license to any other intellectual
 * property including but not limited to intellectual property relating
 * to a hardware implementation of the functionality of the software
 * licensed hereunder.  You may use the software subject to the license
 * terms below provided that you ensure that this notice is replicated
 * unmodified and in its entirety in all distributions of the software,
 * modified or unmodified, in source code or in binary form.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met: redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer;
 * redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution;
 * neither the name of the copyright holders nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config/use_kvm.hh"
#include "cpu/base.hh"
#include "dev/riscv/plic.hh"
#include "sim/system.hh"

#if USE_KVM
#include "cpu/kvm/base.hh"

#endif

namespace gem5
{

void
Plic::setInterrupt(int context_id, bool asserted)
{
    auto [thread_id, int_id] = contextConfigs[context_id];
    auto tc = system->threads[thread_id];
    if (asserted) {
        tc->getCpuPtr()->postInterrupt(tc->threadId(), int_id, 0);
    } else {
        tc->getCpuPtr()->clearInterrupt(tc->threadId(), int_id, 0);
    }
}

void
Plic::clearKvmInterrupt(int context_id)
{
#if USE_KVM
    // KVM can re-enter the guest before the delayed PLIC output update.
    auto [thread_id, int_id] = contextConfigs[context_id];
    auto tc = system->threads[thread_id];
    auto *cpu = tc->getCpuPtr();
    if (dynamic_cast<BaseKvmCPU *>(cpu)) {
        cpu->clearInterrupt(tc->threadId(), int_id, 0);
    }
#else
    (void)context_id;
#endif
}

} // namespace gem5
