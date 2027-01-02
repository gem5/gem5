# Copyright (c) 2026 The gem5 Contributors
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are
# met: redistributions of source code must retain the above copyright
# notice, this list of conditions and the following disclaimer;
# redistributions in binary form must reproduce the above copyright
# notice, this list of conditions and the following disclaimer in the
# documentation and/or other materials provided with the distribution;
# neither the name of the copyright holders nor the names of its
# contributors may be used to endorse or promote products derived from
# this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
# OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
# LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
# DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
# (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

import sys

import m5
from m5.objects import (
    AddrRange,
    Cache,
    Process,
    Root,
    SEWorkload,
    SimpleMemory,
    SrcClockDomain,
    StridePrefetcher,
    System,
    SystemXBar,
    VoltageDomain,
    X86TimingSimpleCPU,
)

binary = sys.argv[1]

system = System(
    clk_domain=SrcClockDomain(clock="1GHz", voltage_domain=VoltageDomain()),
    mem_mode="timing",
    mem_ranges=[AddrRange("128MiB")],
    cache_line_size=64,
)
system.cpu = X86TimingSimpleCPU()
system.cpu.createInterruptController()

# distance=64 forces every stride prefetch >= 64 * 64B (4KiB) ahead so every
# generated prefetch crosses a 4KiB page boundary while pfq is empty.
pf = StridePrefetcher(
    degree=1,
    distance=64,
    latency=1,
    use_virtual_addresses=True,
    prefetch_on_access=True,
)
pf.registerMMU(system.cpu.mmu)

system.icache = Cache(
    size="16KiB",
    assoc=4,
    tag_latency=1,
    data_latency=1,
    response_latency=1,
    mshrs=8,
    tgts_per_mshr=8,
)
system.dcache = Cache(
    size="16KiB",
    assoc=4,
    tag_latency=1,
    data_latency=1,
    response_latency=1,
    mshrs=8,
    tgts_per_mshr=8,
    prefetcher=pf,
)
system.membus = SystemXBar()
system.icache.cpu_side = system.cpu.icache_port
system.dcache.cpu_side = system.cpu.dcache_port
system.icache.mem_side = system.membus.cpu_side_ports
system.dcache.mem_side = system.membus.cpu_side_ports

for intr in system.cpu.interrupts:
    intr.pio = system.membus.mem_side_ports
    intr.int_requestor = system.membus.cpu_side_ports
    intr.int_responder = system.membus.mem_side_ports

system.cpu.mmu.connectWalkerPorts(
    system.membus.cpu_side_ports, system.membus.cpu_side_ports
)
system.system_port = system.membus.cpu_side_ports
system.physmem = SimpleMemory(latency="20ns", range=system.mem_ranges[0])
system.physmem.port = system.membus.mem_side_ports

system.workload = SEWorkload.init_compatible(binary)
proc = Process(executable=binary, cmd=[binary])
system.cpu.workload = proc
system.cpu.createThreads()

root = Root(full_system=False, system=system)
m5.instantiate()
m5.simulate()
m5.stats.prepare()

pf_span = int(pf.resolveStat("pfSpanPage").value)
pf_issued = int(pf.resolveStat("pfIssued").value)
assert pf_span > 0, f"Expected page-crossing prefetches, got {pf_span}"
assert pf_issued > 0, (
    f"Page-crossing prefetches stalled in pfqMissingTranslation: "
    f"pfSpanPage={pf_span}, pfIssued={pf_issued}"
)
