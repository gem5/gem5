# Copyright (c) 2026 The Regents of the University of California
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

import argparse
import sys

import m5
from m5.objects import (
    AddrRange,
    BadAddr,
    Bridge,
    DDR3_1600_8x8,
    HiFive,
    IOXBar,
    MemCtrl,
    PMAChecker,
    RiscvBareMetal,
    RiscvRTC,
    RiscvSemihosting,
    RiscvSystem,
    Root,
    SrcClockDomain,
    SystemXBar,
    VoltageDomain,
)
from m5.objects.RiscvCPU import (
    RiscvAtomicSimpleCPU,
    RiscvMinorCPU,
    RiscvO3CPU,
    RiscvTimingSimpleCPU,
)
from m5.util.convert import toMemorySize

from gem5.resources.resource import (
    BinaryResource,
    WorkloadResource,
    obtain_resource,
)

cpu_types = {
    "atomic": RiscvAtomicSimpleCPU,
    "timing": RiscvTimingSimpleCPU,
    "minor": RiscvMinorCPU,
    "o3": RiscvO3CPU,
}

parser = argparse.ArgumentParser(
    description="Run a RISC-V bare-metal unit-test binary."
)
program = parser.add_mutually_exclusive_group(required=True)
program.add_argument("binary", nargs="?", help="Local bare-metal binary path.")
program.add_argument(
    "--workload",
    nargs=2,
    metavar=("ID", "VERSION"),
    help="Bare-metal workload resource ID and version.",
)
parser.add_argument("--resource-directory", help="gem5 resource cache.")
parser.add_argument(
    "--mem-size",
    default="128MiB",
    help="Amount of memory to attach to the test system.",
)
parser.add_argument(
    "--cpu",
    choices=list(cpu_types),
    default="atomic",
    help="The CPU model to run the binary on.",
)
parser.add_argument(
    "--max-insts", type=int, default=0, help="Instruction limit (0 disables)."
)

args = parser.parse_args()


def set_bare_metal_workload(
    system,
    binary,
    riscv_profile=None,
    extra_extensions=None,
    allow_misaligned=False,
):
    """Configure the CPU and boot a bare-metal ELF without an OS."""
    isa = system.cpu.isa[0]
    if riscv_profile is not None:
        isa.riscv_profile = riscv_profile
    if extra_extensions is not None:
        isa.extra_extensions = extra_extensions
        if "H" in extra_extensions:
            if args.cpu != "atomic":
                parser.error(
                    "Hypervisor page table walks require the atomic CPU."
                )
            isa.privilege_mode_set = "MHSU"
    if allow_misaligned:
        system.cpu.mmu.pma_checker.misaligned = system.mem_ranges
    path = binary.get_local_path()
    system.workload = RiscvBareMetal(
        bootloader=path, semihosting=RiscvSemihosting(cmd_line=path)
    )


memory_start = 0x7FFFF000
reset_vector_size = 0x1000

system = RiscvSystem()
system.mem_mode = "atomic" if args.cpu == "atomic" else "timing"
system.mem_ranges = [
    AddrRange(
        start=memory_start,
        size=toMemorySize(args.mem_size) + reset_vector_size,
    )
]

system.iobus = IOXBar()
system.membus = SystemXBar()
system.membus.badaddr_responder = BadAddr()
system.membus.default = system.membus.badaddr_responder.pio
system.system_port = system.membus.cpu_side_ports

system.platform = HiFive()
system.platform.rtc = RiscvRTC(frequency="100MHz")
system.platform.clint.int_pin = system.platform.rtc.int_pin
system.platform.pci_host.internal_connect()
system.platform.pci_host.connect_upper_bus(system.iobus, True)
system.platform.attachOnChipIO(system.membus)
system.platform.attachOffChipIO(system.iobus)
system.platform.attachPlic()
system.platform.setNumCores(1)

system.bridge = Bridge(delay="50ns")
system.bridge.mem_side_port = system.iobus.cpu_side_ports
system.bridge.cpu_side_port = system.membus.mem_side_ports
system.bridge.ranges = system.platform._off_chip_ranges()

system.iobridge = Bridge(delay="50ns", ranges=system.mem_ranges)
system.iobridge.cpu_side_port = system.iobus.mem_side_ports
system.iobridge.mem_side_port = system.membus.cpu_side_ports

system.cache_line_size = 64
system.voltage_domain = VoltageDomain(voltage="1V")
system.clk_domain = SrcClockDomain(
    clock="1GHz", voltage_domain=system.voltage_domain
)
system.cpu_voltage_domain = VoltageDomain()
system.cpu_clk_domain = SrcClockDomain(
    clock="1GHz", voltage_domain=system.cpu_voltage_domain
)

system.cpu = cpu_types[args.cpu](clk_domain=system.cpu_clk_domain, cpu_id=0)
system.cpu.max_insts_any_thread = args.max_insts
system.cpu.icache_port = system.membus.cpu_side_ports
system.cpu.dcache_port = system.membus.cpu_side_ports
system.cpu.createInterruptController()
system.cpu.createThreads()

uncacheable_range = [
    *system.platform._on_chip_ranges(),
    *system.platform._off_chip_ranges(),
]
system.cpu.mmu.pma_checker = PMAChecker(uncacheable=uncacheable_range)

if args.workload:
    workload_id, version = args.workload
    workload = obtain_resource(
        workload_id,
        resource_version=version,
        resource_directory=args.resource_directory,
    )
    if not isinstance(workload, WorkloadResource) or (
        workload.get_function_str() != "set_bare_metal_workload"
    ):
        parser.error(f"Expected a bare-metal workload, got {workload_id}")
    set_bare_metal_workload(system, **workload.get_parameters())
else:
    set_bare_metal_workload(system, BinaryResource(local_path=args.binary))

system.cpu.mmu.connectWalkerPorts(
    system.membus.cpu_side_ports, system.membus.cpu_side_ports
)

system.mem_ctrl = MemCtrl()
system.mem_ctrl.dram = DDR3_1600_8x8(range=system.mem_ranges[0])
system.mem_ctrl.port = system.membus.mem_side_ports

root = Root(full_system=True, system=system)

m5.instantiate()

exit_event = m5.simulate()
print(f"Exiting @ tick {m5.curTick()} because {exit_event.getCause()}.")
if exit_event.getCause() != "semi:ADP_Stopped_ApplicationExit":
    sys.exit(1)
sys.exit(exit_event.getCode())
