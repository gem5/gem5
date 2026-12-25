# Copyright (c) 2026 Arin Paliwal
# All rights reserved.
#
# This work was supported by funding from Arm through the CASCADE Research
# Centre, Department of Computer Science and Technology, University of
# Cambridge.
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


"""Drain the O3 CPU while the instruction cache port refuses requests.

The CPU has no caches, so that the bus often refuses a fetch because of a
data access, and the program jumps at random, so that many of these fetches
are squashed. The bus still owes the CPU a retry then. The CPU must not count
as drained before it.
"""

import os
import struct

from tiny_program import write_elf

import m5
from m5.objects import *

BLOCKS = 16


def program():
    """A loop of blocks that are run or skipped as a random number says."""
    code = b"\xb9" + struct.pack("<I", 1_000_000)  # mov ecx, 1000000
    code += b"\xb8" + struct.pack("<I", 1)  # mov eax, 1
    loop = len(code)
    # imul eax, eax, 1103515245; add eax, 12345
    code += b"\x69\xc0" + struct.pack("<I", 1103515245)
    code += b"\x05" + struct.pack("<I", 12345)
    for i in range(BLOCKS):
        nops = b"\x90" * (40 + 8 * i)
        slot = struct.pack("<b", -8 * (i + 1))
        code += b"\x48\x89\x44\x24" + slot  # mov [rsp - slot], rax
        code += b"\x48\x8b\x54\x24" + slot  # mov rdx, [rsp - slot]
        code += b"\xa9" + struct.pack("<I", 1 << (12 + i))  # test eax, imm
        code += b"\x0f\x85" + struct.pack("<i", len(nops)) + nops  # jnz
    code += b"\xff\xc9"  # dec ecx
    code += b"\x0f\x85" + struct.pack("<i", loop - len(code) - 6)  # jnz loop
    # mov eax, 60 (exit); xor edi, edi; syscall
    return code + b"\xb8" + struct.pack("<I", 60) + b"\x31\xff\x0f\x05"


binary = os.path.abspath(os.path.join(m5.options.outdir, "program"))
write_elf(binary, program())

system = System(
    clk_domain=SrcClockDomain(clock="3GHz", voltage_domain=VoltageDomain()),
    mem_mode="timing",
    mem_ranges=[AddrRange("64MiB")],
    membus=SystemXBar(),
)
system.cpu = X86O3CPU()
system.cpu.createInterruptController()
system.cpu.connectBus(system.membus)
system.mem_ctrl = SimpleMemory(range=system.mem_ranges[0], latency="50ns")
system.mem_ctrl.port = system.membus.mem_side_ports
system.system_port = system.membus.cpu_side_ports
system.workload = SEWorkload.init_compatible(binary)
system.cpu.workload = Process(cmd=[binary])
system.cpu.createThreads()

root = Root(full_system=False, system=system)
m5.instantiate()

for i in range(12000):
    # 60 to 160 cycles
    event = m5.simulate(20_000 + 333 * (i % 97))
    if event.getCause() != "simulate() limit reached":
        m5.fatal(f"The program ended early: {event.getCause()}")
    m5.drain()
print("Drained", i + 1, "times")
