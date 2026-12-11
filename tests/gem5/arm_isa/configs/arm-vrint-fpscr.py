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

"""Regression test for scalar single-precision VRINT FPSCR writeback (#3721)."""

import os
import struct
import sys

import m5
from m5.objects import (
    AddrRange,
    ArmAtomicSimpleCPU,
    ArmFsWorkload,
    ArmSemihosting,
    ArmSystem,
    Root,
    SimpleMemory,
    SrcClockDomain,
    SystemXBar,
    VoltageDomain,
)

# Bare-metal AArch32 test verifying A32/T32 scalar VRINT{A,N,P,M}.F32
# writes back FPSCR.IOC on sNaN and FPSCR.IDC on FZ=1 subnormals,
# ignores FPSCR.LEN, rejects 0xfeb80ac0, and traps VMINNM when
# FPEXC.EN=0.
_PROGRAM_WORDS = (
    0xEA00000B,
    0xEA000005,
    0xEA000053,
    0xEA000052,
    0xEA000051,
    0xEA000050,
    0xEA00004F,
    0xEA00004E,
    0xE2888001,
    0xE14FA000,
    0xE31A0020,
    0x128EE002,
    0xE1B0F00E,
    0xEE110F50,
    0xE380060F,
    0xEE010F50,
    0xF57FF06F,
    0xE3A00101,
    0xEEE80A10,
    0xE3A08000,
    0xE28F0001,
    0xE12FFF10,
    0xEEE12000,
    0x48140A10,
    0x0A10EE00,
    0x1A40FEBA,
    0x1A10EEF1,
    0x0F01F011,
    0xEE11D01B,
    0x4B0F2A10,
    0xD116429A,
    0x7080F04F,
    0x0A10EEE1,
    0x0080F44F,
    0x0A90EE00,
    0x1A60FEFB,
    0x1A10EEF1,
    0x0F80F011,
    0xEE11D007,
    0x2A002A90,
    0xFEB8D103,
    0xA0040AC0,
    0xA02C4700,
    0x00004700,
    0x7F800001,
    0x7FC00001,
    0xE3580001,
    0x1A000026,
    0xE3A00000,
    0xEEE10A10,
    0xFEB82A40,
    0xEEF11A10,
    0xE3110001,
    0x0A000020,
    0xE3A00401,
    0xEEE10A10,
    0xFEF92A60,
    0xEEF11A10,
    0xE3110080,
    0x0A00001A,
    0xE3A00801,
    0xEEE10A10,
    0xE3A005FF,
    0xEE000A10,
    0xE59F4070,
    0xEE044A90,
    0xFEB84A40,
    0xE3A00000,
    0xEEE10A10,
    0xEE141A10,
    0xE3A02101,
    0xE1510002,
    0x1A00000D,
    0xEE141A90,
    0xE1510004,
    0x1A00000A,
    0xFEB80AC0,
    0xE3580002,
    0x1A000007,
    0xE3A00000,
    0xEEE80A10,
    0xFE801A40,
    0xE3580003,
    0x1A000002,
    0xE3A00018,
    0xE59F1020,
    0xEF123456,
    0xE3A00020,
    0xE28F1008,
    0xEF123456,
    0xEAFFFFFE,
    0xE320F000,
    0x00020026,
    0x00000001,
    0xDEADBEEF,
    0x00020026,
)


def _write_arm32_elf(path: str, vaddr: int, words: tuple[int, ...]) -> None:
    code = struct.pack(f"<{len(words)}I", *words)
    p_offset = 0x1000
    memsz = max(len(code) + 0x200, 0x1000)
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


mem_mode = "atomic"
cpu = ArmAtomicSimpleCPU()

elf_path = os.path.join(m5.options.outdir, "test-arm-vrint-fpscr.elf")
_write_arm32_elf(elf_path, 0x0, _PROGRAM_WORDS)

system = ArmSystem(
    clk_domain=SrcClockDomain(clock="1GHz", voltage_domain=VoltageDomain()),
    mem_mode=mem_mode,
    mem_ranges=[AddrRange(0, size="64MiB")],
    cpu=cpu,
    membus=SystemXBar(),
    highest_el_is_64=False,
    auto_reset_addr=True,
)
system.cpu.icache_port = system.membus.cpu_side_ports
system.cpu.dcache_port = system.membus.cpu_side_ports
system.cpu.createInterruptController()
system.system_port = system.membus.cpu_side_ports
system.memory = SimpleMemory(range=system.mem_ranges[0])
system.memory.port = system.membus.mem_side_ports
system.semihosting = ArmSemihosting()
system.workload = ArmFsWorkload(object_file=elf_path)
system.cpu.createThreads()

root = Root(full_system=True, system=system)
m5.instantiate()
exit_event = m5.simulate(50_000_000)
if "semi:" not in exit_event.getCause() or exit_event.getCode() != 0:
    print(
        f"Unexpected exit: cause={exit_event.getCause()!r} "
        f"code={exit_event.getCode()}",
        file=sys.stderr,
    )
    sys.exit(1)
