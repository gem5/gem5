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

"""Regression test for AArch32 VCVT.F16.F32 tiny/subnormal rounding (#3680)."""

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

# Verifies VCVT.F16.F32 across:
#   1. Vector VCVT.F16.F32 d0, q3 (#3680): tiny negative/positive
#      lanes round to 0x8000 / 0x0000 without stale guard-bit carry.
#   2. Nearest-even subnormal boundary: 2^-25 (0x33000000) -> 0x0000,
#      next FP32 value up (0x33000001) -> 0x0001.
#   3. FP32 subnormal 0x00002000 with FZ=0: 0x0000 in RNE, 0x0001 in
#      RP, setting both FPSCR.UFC and FPSCR.IXC.
_PROGRAM_WORDS = (
    0xE3A00000,
    0xEEE10A10,
    0xE28F0F46,
    0xEC906B04,
    0xF3B60606,
    0xEC521B10,
    0xEEF13A10,
    0xE59F4114,
    0xE1510004,
    0x1A00003B,
    0xE3A04B3F,
    0xE1520004,
    0x1A000038,
    0xE20330FF,
    0xE353001C,
    0x1A000035,
    0xE3A00000,
    0xEEE10A10,
    0xE3A00433,
    0xEE000A90,
    0xEEB31A60,
    0xEE111A10,
    0xE6FF1071,
    0xE3510000,
    0x1A00002C,
    0xEEF13A10,
    0xE203301F,
    0xE3530018,
    0x1A000028,
    0xE3A00000,
    0xEEE10A10,
    0xE59F00B8,
    0xEE000A90,
    0xEEB31A60,
    0xEE111A10,
    0xE6FF1071,
    0xE3510001,
    0x1A00001F,
    0xEEF13A10,
    0xE203301F,
    0xE3530018,
    0x1A00001B,
    0xE3A00000,
    0xEEE10A10,
    0xE3A00A02,
    0xEE000A90,
    0xEEB31A60,
    0xEE111A10,
    0xE6FF1071,
    0xE3510000,
    0x1A000012,
    0xEEF13A10,
    0xE203301F,
    0xE3530018,
    0x1A00000E,
    0xE3A00501,
    0xEEE10A10,
    0xE3A00A02,
    0xEE000A90,
    0xEEB31A60,
    0xEE111A10,
    0xE6FF1071,
    0xE3510001,
    0x1A000005,
    0xEEF13A10,
    0xE203301F,
    0xE3530018,
    0x1A000001,
    0xE3A00000,
    0xEA000000,
    0xE3A00001,
    0xE3A07001,
    0xEF000000,
    0xE320F000,
    0xE1BF14CC,
    0x8C8BB5AD,
    0xF6A029B4,
    0x2A6F0633,
    0x8000FC00,
    0x33000001,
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


elf_path = os.path.join(m5.options.outdir, "test-arm-vcvt-f16.elf")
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
