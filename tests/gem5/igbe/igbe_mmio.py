# Copyright (c) 2026 Google LLC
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

"""Exercise IGbE non-32-bit MMIO guards and REG_MDIC invalid-PHY handling."""

import struct
import sys

import m5
from m5.objects import (
    AddrRange,
    GenericPciHost,
    IGbE_e1000,
    RealView,
    Root,
    SimpleMemory,
    SrcClockDomain,
    System,
    SystemXBar,
    VoltageDomain,
)

CONF_BASE = 0x30000000
BAR0_BASE = 0x40000000

PCI_VENDOR_ID = 0x00
PCI_DEVICE_ID = 0x02
PCI_COMMAND = 0x04
PCI_BASE_ADDR0 = 0x10
PCI_CMD_MEMORY_SPACE = 0x0002

REG_CTRL = 0x00000
REG_STATUS = 0x00008
REG_MDIC = 0x00020

PHY_PSTATUS = 0x1
PHY_PID = 0x2
PHY_EPID = 0x3

MDIC_DATA_MASK = 0xFFFF
MDIC_REG_SHIFT = 16
MDIC_PHY_SHIFT = 21
MDIC_OP_READ = 2 << 26
MDIC_READY = 1 << 28
MDIC_INT_EN = 1 << 29
MDIC_ERROR = 1 << 30


def read_u32(port, addr):
    return struct.unpack("<I", port.read(addr, 4))[0]


def write_u32(port, addr, val):
    port.write(addr, struct.pack("<I", val))


def build_mdic_read(phy_addr, reg_addr, interrupt=False):
    val = (
        (reg_addr << MDIC_REG_SHIFT)
        | (phy_addr << MDIC_PHY_SHIFT)
        | MDIC_OP_READ
    )
    if interrupt:
        val |= MDIC_INT_EN
    return val


system = System(
    physmem=SimpleMemory(range=AddrRange("64MiB")),
    membus=SystemXBar(),
    clk_domain=SrcClockDomain(clock="1GHz", voltage_domain=VoltageDomain()),
)
system.realview = RealView()
system.pci_host = GenericPciHost(
    platform=system.realview,
    conf_base=CONF_BASE,
    conf_size="16MiB",
    conf_device_bits=12,
    pci_pio_base=0x2F000000,
    pci_mem_base=BAR0_BASE,
)
system.igbe = IGbE_e1000(pci_dev=0, pci_func=0)
system.pci_host.internal_connect()
system.pci_host.connect_upper_bus(system.membus, True)
system.pci_host.connect_device(system.igbe)

system.system_port = system.membus.cpu_side_ports
system.physmem.port = system.membus.mem_side_ports

root = Root(full_system=False, system=system)
m5.instantiate()

port = root.system.physProxy

# Verify PCI configuration header and map BAR0 at BAR0_BASE.
vendor_id = struct.unpack("<H", port.read(CONF_BASE + PCI_VENDOR_ID, 2))[0]
device_id = struct.unpack("<H", port.read(CONF_BASE + PCI_DEVICE_ID, 2))[0]
assert vendor_id == 0x8086, f"Unexpected vendor ID: {vendor_id:#x}"
assert device_id == 0x1075, f"Unexpected device ID: {device_id:#x}"

write_u32(port, CONF_BASE + PCI_BASE_ADDR0, 0x00000000)
write_u32(port, CONF_BASE + PCI_COMMAND, PCI_CMD_MEMORY_SPACE)

# Verify valid 32-bit MMIO reads work as expected.
status = read_u32(port, BAR0_BASE + REG_STATUS)
assert status == 0x000000C3, f"Unexpected initial STATUS: {status:#x}"

initial_ctrl = read_u32(port, BAR0_BASE + REG_CTRL)
assert initial_ctrl != 0, "Expected non-zero initial CTRL register"

# Non-32-bit MMIO reads must zero-fill the packet buffer without crashing.
for size in (1, 2, 8):
    data = port.read(BAR0_BASE + REG_STATUS, size)
    assert data == bytes(
        size
    ), f"Expected {size} zero bytes for non-32-bit read, got {data!r}"

# Non-32-bit MMIO writes must be ignored without modifying register state.
for size in (1, 2, 8):
    port.write(BAR0_BASE + REG_CTRL, b"\xff" * size)
    ctrl_after = read_u32(port, BAR0_BASE + REG_CTRL)
    assert ctrl_after == initial_ctrl, (
        f"Non-32-bit ({size}B) write mutated CTRL: "
        f"{initial_ctrl:#x} -> {ctrl_after:#x}"
    )

# Valid PHY 1 MDIC reads must set R=1, E=0, and return expected PHY data.
for reg_addr, expected_data in (
    (PHY_PSTATUS, 0x796D),
    (PHY_PID, 0x02A8),
    (PHY_EPID, 0x0380),
):
    write_u32(port, BAR0_BASE + REG_MDIC, build_mdic_read(1, reg_addr))
    mdic = read_u32(port, BAR0_BASE + REG_MDIC)
    assert mdic & MDIC_READY, f"Expected MDIC.R set for PHY 1 reg {reg_addr}"
    assert not (
        mdic & MDIC_ERROR
    ), f"Unexpected MDIC.E set for PHY 1 reg {reg_addr}"
    assert (mdic & MDIC_DATA_MASK) == expected_data, (
        f"Unexpected PHY 1 reg {reg_addr} data: "
        f"{mdic & MDIC_DATA_MASK:#x} != {expected_data:#x}"
    )

# Unpopulated PHY MDIC accesses must signal R|E instead of panicking,
# regardless of whether the interrupt-enable bit (MDIC.I) is set.
for phy_addr in (0, 2, 31):
    for interrupt in (False, True):
        cmd = build_mdic_read(phy_addr, PHY_PID, interrupt=interrupt)
        write_u32(port, BAR0_BASE + REG_MDIC, cmd)
        mdic = read_u32(port, BAR0_BASE + REG_MDIC)
        assert mdic & MDIC_READY, (
            f"Expected MDIC.R set for invalid PHY {phy_addr} "
            f"(I={int(interrupt)})"
        )
        assert mdic & MDIC_ERROR, (
            f"Expected MDIC.E set for invalid PHY {phy_addr} "
            f"(I={int(interrupt)})"
        )

# Valid PHY 1 access after an invalid-PHY error must succeed with E=0.
write_u32(port, BAR0_BASE + REG_MDIC, build_mdic_read(1, PHY_PID))
mdic = read_u32(port, BAR0_BASE + REG_MDIC)
assert mdic & MDIC_READY, "Expected MDIC.R set after recovery to PHY 1"
assert not (mdic & MDIC_ERROR), "Expected MDIC.E clear after recovery to PHY 1"
assert (
    mdic & MDIC_DATA_MASK
) == 0x02A8, f"Unexpected PHY_PID after recovery: {mdic & MDIC_DATA_MASK:#x}"

print("IGbE MMIO and MDIC tests passed.")
sys.exit(0)
