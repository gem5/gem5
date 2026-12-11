# Copyright (c) 2026 Xudong Zhang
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

"""Regression test for scalar AArch32 VABS.F16 upper-half zeroing (#3679)."""

import os
import struct
import sys

import m5
from m5.objects import (
    AddrRange,
    ArmAtomicSimpleCPU,
    Process,
    Root,
    SEWorkload,
    SimpleMemory,
    SrcClockDomain,
    System,
    SystemXBar,
    VoltageDomain,
)

# Verifies scalar A32 VABS.F16 s8, s0 clears bits [31:16] of Sd:
#   s0 = 0x470ae641 -> VABS.F16 s8, s0 -> s8 == 0x00006641
#   s0 = 0xc70a6641 -> VABS.F16 s8, s0 -> s8 == 0x00006641
_PROGRAM_WORDS = (
    0xE59F0040,
    0xEE000A10,
    0xEEB049C0,
    0xEE141A10,
    0xE3062641,
    0xE1510002,
    0x1A000007,
    0xE59F0028,
    0xEE000A10,
    0xEEF049C0,
    0xEE141A90,
    0xE1510002,
    0x1A000001,
    0xE3A00000,
    0xEA000000,
    0xE3A00001,
    0xE3A07001,
    0xEF000000,
    0x470AE641,
    0xC70A6641,
)


def _write_arm32_elf(path: str, vaddr: int, words: tuple[int, ...]) -> None:
    code = struct.pack(f"<{len(words)}I", *words)
    p_offset = 0x1000
    memsz = max(len(code) + 0x100, 0x1000)
    ehdr = struct.pack(
        "<16sHHIIIIIHHHHHH",
        b"\x7fELF\x01\x01\x01\x00" + b"\x00" * 8,
        2,
        40,
        1,
        vaddr,
        52,
        0,
        0x05000400,
        52,
        32,
        1,
        40,
        0,
        0,
    )
    phdr = struct.pack(
        "<IIIIIIII",
        1,
        p_offset,
        vaddr,
        vaddr,
        len(code),
        memsz,
        7,
        0x1000,
    )
    image = (ehdr + phdr).ljust(p_offset, b"\x00") + code
    with open(path, "wb") as fp:
        fp.write(image)


elf_path = os.path.join(m5.options.outdir, "test-arm-vabs-f16.elf")
_write_arm32_elf(elf_path, 0x10000, _PROGRAM_WORDS)

system = System(
    clk_domain=SrcClockDomain(clock="1GHz", voltage_domain=VoltageDomain()),
    mem_mode="atomic",
    mem_ranges=[AddrRange("64MiB")],
    cpu=ArmAtomicSimpleCPU(),
    membus=SystemXBar(),
)
system.cpu.icache_port = system.membus.cpu_side_ports
system.cpu.dcache_port = system.membus.cpu_side_ports
system.cpu.createInterruptController()
system.system_port = system.membus.cpu_side_ports
system.memory = SimpleMemory(range=system.mem_ranges[0])
system.memory.port = system.membus.mem_side_ports
system.workload = SEWorkload.init_compatible(elf_path)
system.cpu.workload = Process(cmd=[elf_path])
system.cpu.createThreads()

root = Root(full_system=False, system=system)
m5.instantiate()
exit_event = m5.simulate(50_000_000)
if exit_event.getCode() != 0:
    print(
        f"Unexpected exit: cause={exit_event.getCause()!r} "
        f"code={exit_event.getCode()}",
        file=sys.stderr,
    )
    sys.exit(1)
