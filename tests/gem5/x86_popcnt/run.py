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

"""Run a small, statically linked x86 SE workload without libc."""

import subprocess
import sys
from pathlib import Path

import m5
from m5.objects import (
    X86O3CPU,
    AddrRange,
    Cache,
    Process,
    Root,
    SEWorkload,
    SimpleMemory,
    SrcClockDomain,
    System,
    SystemXBar,
    VoltageDomain,
)

case = sys.argv[1]
out = Path(m5.options.outdir)
binary = str(out / "probe")
source = Path(__file__).with_name("probe.S")
subprocess.run(
    ["as", "--64", "--defsym", f"{case}=1", "-o", binary + ".o", str(source)],
    check=True,
)
subprocess.run(
    ["ld", "-m", "elf_x86_64", "-o", binary, binary + ".o"], check=True
)
system = System(
    mem_mode="timing",
    mem_ranges=[AddrRange("128MiB")],
    clk_domain=SrcClockDomain(clock="2GHz", voltage_domain=VoltageDomain()),
    cache_line_size=64,
)
system.membus = SystemXBar(width=64)
system.physmem = SimpleMemory(latency="30ns", range=system.mem_ranges[0])
system.physmem.port = system.membus.mem_side_ports
system.system_port = system.membus.cpu_side_ports
system.cpu = cpu = X86O3CPU(numThreads=1)

cpu.createInterruptController()
for intr in cpu.interrupts:
    intr.pio = system.membus.mem_side_ports
    intr.int_requestor = system.membus.cpu_side_ports
    intr.int_responder = system.membus.mem_side_ports
cpu.mmu.connectWalkerPorts(
    system.membus.cpu_side_ports, system.membus.cpu_side_ports
)
for port, name in [(cpu.icache_port, "icache"), (cpu.dcache_port, "dcache")]:
    cache = Cache(
        size="32KiB",
        assoc=4,
        tag_latency=1,
        data_latency=1,
        response_latency=1,
        mshrs=16,
        tgts_per_mshr=8,
    )
    setattr(system, name, cache)
    cache.cpu_side = port
    cache.mem_side = system.membus.cpu_side_ports

system.workload = SEWorkload.init_compatible(binary)
cpu.workload = Process(executable=binary, cmd=[binary])
cpu.createThreads()
root = Root(full_system=False, system=system)
m5.instantiate()
event = m5.simulate(100_000_000)
assert (
    event.getCause() == "exiting with last active thread context"
), event.getCause()
assert event.getCode() == 0, event.getCode()

m5.stats.prepare()
lookups = int(cpu.resolveStat("rename.intLookups").value)
# One integer input per POPCNT. Even speculative paths through the
# checks and exit get half the size of the unrolled workload as slack.
print(f"{case}: {lookups} integer source lookups")
assert 512 <= lookups < 512 + 256, (case, lookups)
