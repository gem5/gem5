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

"""Regression test for predicated VFP/NEON load/store with FPEXC.EN=0 (#3676)."""

import argparse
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
    ArmTimingSimpleCPU,
    Root,
    SimpleMemory,
    SrcClockDomain,
    SystemXBar,
    VoltageDomain,
)

# Bare-metal AArch32 test with FPEXC.EN=0 verifying:
#   1. Condition-failed A32 VSTRHI, FLDMDBXCS, and T32 IT-predicated
#      VLD1HI.8 do not raise Undefined Instruction faults.
#   2. Condition-passed control VSTRCC raises Undefined at exact PC.
_PROGRAM_WORDS = (
    0xEA00000D,
    0xEA000005,
    0xEA000036,
    0xEA000035,
    0xEA000034,
    0xEA000033,
    0xEA000032,
    0xEA000031,
    0xE2888001,
    0xE14FA000,
    0xE31A0020,
    0x124E9002,
    0x024E9004,
    0x128EE002,
    0xE1B0F00E,
    0xE28FDF5F,
    0xEE110F50,
    0xE380060F,
    0xEE010F50,
    0xF57FF06F,
    0xE3A00000,
    0xEEE80A10,
    0xE3A08000,
    0xE3A09000,
    0xE28F4098,
    0xE284602C,
    0xE1A07006,
    0xE3A00000,
    0xE3500001,
    0x8DCC5A00,
    0xE3580000,
    0x1A000019,
    0xE3A00000,
    0xE3500001,
    0x2D364B0B,
    0xE3580000,
    0x1A000014,
    0xE1560007,
    0x1A000012,
    0xE28F0001,
    0xE12FFF10,
    0x28012000,
    0xF924BF88,
    0xA001070F,
    0x00004700,
    0xE3580000,
    0x1A00000A,
    0xE3A00000,
    0xE3500001,
    0x3DCC5A00,
    0xE3580001,
    0x1A000005,
    0xE24F0014,
    0xE1590000,
    0x1A000002,
    0xE3A00018,
    0xE59F10D8,
    0xEF123456,
    0xE3A00020,
    0xE28F1004,
    0xEF123456,
    0xEAFFFFFE,
    0x00020026,
    0x00000001,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
    0x00000000,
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


parser = argparse.ArgumentParser()
parser.add_argument(
    "--cpu",
    choices=("atomic", "timing"),
    default="atomic",
)
args = parser.parse_args()
is_timing = args.cpu == "timing"
mem_mode = "timing" if is_timing else "atomic"
cpu = ArmTimingSimpleCPU() if is_timing else ArmAtomicSimpleCPU()

elf_path = os.path.join(m5.options.outdir, "test-arm-predicated-vfp-mem.elf")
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
