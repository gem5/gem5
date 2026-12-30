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
    L2XBar,
    PyTrafficGen,
    Root,
    SimpleMemory,
    SrcClockDomain,
    System,
    SystemXBar,
    TaggedPrefetcher,
    VoltageDomain,
)

m5.util.addToPath("../../../configs/")
from common.Caches import (
    L1Cache,
    L2Cache,
)

system = System(
    cpu=PyTrafficGen(),
    physmem=SimpleMemory(latency="30ns"),
    membus=SystemXBar(),
    mem_mode="timing",
    cache_line_size=64,
)
system.voltage_domain = VoltageDomain()
system.clk_domain = SrcClockDomain(
    clock="1GHz", voltage_domain=system.voltage_domain
)

system.toL2Bus = L2XBar()
system.l2c = L2Cache(
    size="64KiB",
    clusivity=sys.argv[1],
    prefetcher=TaggedPrefetcher(degree=1, prefetch_on_pf_hit=False),
)
system.l2c.cpu_side = system.toL2Bus.mem_side_ports
system.l2c.mem_side = system.membus.cpu_side_ports
system.l1c = L1Cache(size="32KiB")
system.l1c.cpu_side = system.cpu.port
system.l1c.mem_side = system.toL2Bus.cpu_side_ports
system.system_port = system.membus.cpu_side_ports
system.physmem.port = system.membus.mem_side_ports

root = Root(full_system=False, system=system)
m5.instantiate()

# The first read trains the L2 prefetcher. Leave enough time for the
# next line to fill before the second read misses in L1.
system.cpu.start(
    [
        system.cpu.createLinear(
            500000, 0x1000, 0x1080, 64, 200000, 200000, 100, 128
        ),
        system.cpu.createExit(0),
    ]
)
m5.simulate()
m5.stats.prepare()
prefetcher = system.l2c.prefetcher
for name, expected in (("pfIssued", 1), ("pfUseful", 1), ("pfUnused", 0)):
    actual = prefetcher.resolveStat(name).value
    assert actual == expected, f"{name}: expected {expected}, got {actual}"

# The mostly inclusive L2 keeps both lines. The mostly exclusive L2
# skips allocation for the first read and drops the prefetched line on hit.
expected = 2 if sys.argv[1] == "mostly_incl" else 0
actual = system.l2c.tags.resolveStat("tagsInUse").value
assert actual == expected, f"tagsInUse: expected {expected}, got {actual}"
