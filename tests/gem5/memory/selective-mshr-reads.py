# Copyright (c) 2026 Kunwu Chan <kunwu.chan@gmail.com>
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
    Cache,
    PyTrafficGen,
    Root,
    SimpleMemory,
    SrcClockDomain,
    System,
    SystemXBar,
    VoltageDomain,
)

system = System(
    cpu=PyTrafficGen(elastic_req=False),
    physmem=SimpleMemory(latency="50ns"),
    membus=SystemXBar(),
    mem_mode="timing",
    cache_line_size=64,
)
system.voltage_domain = VoltageDomain()
system.clk_domain = SrcClockDomain(
    clock="1GHz", voltage_domain=system.voltage_domain
)

full_targets = sys.argv[1] == "selective-full-targets"
selective = sys.argv[1] == "selective" or full_targets
system.l1 = Cache(
    size="4KiB",
    assoc=2,
    mshrs=2,
    demand_mshr_reserve=0,
    tgts_per_mshr=2 if full_targets else 4,
    tag_latency=2,
    data_latency=2,
    response_latency=2,
)
if selective:
    system.l1.selective_mshr_reads = True
system.l1.cpu_side = system.cpu.port
system.l1.mem_side = system.membus.cpu_side_ports
system.system_port = system.membus.cpu_side_ports
system.physmem.port = system.membus.mem_side_ports

root = Root(full_system=False, system=system)
m5.instantiate()
ns = m5.ticks.fromSeconds(1e-9)


def read(addr):
    return system.cpu.createLinear(2 * ns, addr, addr + 8, 8, ns, ns, 100, 8)


hot, first, second, cold = 0x1000, 0x1040, 0x1080, 0x10C0
system.cpu.start(
    [
        read(hot),
        system.cpu.createIdle(150 * ns),
        read(first),
        system.cpu.createIdle(10 * ns),
        read(second),
        read(hot + 8),
        read(second + 8),
        read(cold),
        system.cpu.createIdle(500 * ns),
        system.cpu.createExit(0),
    ]
)

# Sample while both misses are outstanding. Only the warmed line and a
# second read of an outstanding line can proceed with selective admission.
m5.simulate(185 * ns)
m5.stats.prepare()
# The default port stalls the generator on the fourth request. The
# selective port must have seen the cold request by now.
assert system.cpu.resolveStat("numPackets").value == (6 if selective else 4)
# Both modes complete the warm-up read. Only selective admission lets
# the hot read return before either outstanding miss completes.
reads = system.cpu.resolveStat("totalReads").value
expected = 2 if selective else 1
assert reads == expected, f"185 ns: expected {expected} reads, got {reads}"
for stat, expected in (
    ("ReadReq.hits", int(selective)),
    ("ReadReq.mshrHits", int(selective)),
    ("ReadReq.mshrMisses", 3),
):
    actual = sum(system.l1.resolveStat(stat).value)
    assert actual == expected, f"{stat}: expected {expected}, got {actual}"

if full_targets:
    # The first fill frees an MSHR, but the second line still has a full
    # target list. The cold read must not be retried between these fills.
    m5.simulate(35 * ns)
    m5.stats.prepare()
    assert system.cpu.resolveStat("numRetries").value == 0

# The cold read must eventually acquire a free MSHR in either mode.
m5.simulate()
m5.stats.prepare()
assert system.cpu.resolveStat("totalReads").value == 6
assert sum(system.l1.resolveStat("ReadReq.mshrMisses").value) == 4

if full_targets:
    # NoMSHRs starts the interval and NoTargets is the last flag cleared.
    # Charge the count and the duration to the same cause.
    counts = system.l1.resolveStat("blockedCauses")
    cycles = system.l1.resolveStat("blockedCycles")
    idx = counts.subnames.index("no_mshrs")
    assert counts.value[idx] == sum(counts.value) == 1
    assert cycles.value[idx] == sum(cycles.value) > 0
