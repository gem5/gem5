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

"""Regression test for predicated VFP/NEON memory ops with FPEXC.EN=0."""

import argparse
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

from gem5.resources.resource import obtain_resource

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

elf_path = obtain_resource(
    "arm-predicated-vfp-mem", resource_version="1.0.0"
).get_local_path()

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
