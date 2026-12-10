# Copyright (c) 2026 Arm Limited
# All rights reserved.
#
# The license below extends only to copyright in the software and shall
# not be construed as granting a license to any other intellectual
# property including but not limited to intellectual property relating
# to a hardware implementation of the functionality of the software
# licensed hereunder.  You may use the software subject to the license
# terms below provided that you ensure that this notice is replicated
# unmodified and in its entirety in all distributions of the software,
# modified or unmodified, in source code or in binary form.
#
# Copyright (c) 2021 The Regents of the University of California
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

"""Channeled "generic" DDR memory controllers"""

from collections.abc import Sequence
from math import log
from typing import (
    List,
    Optional,
    Tuple,
    Type,
    Union,
)

from m5.objects import (
    AbstractMemory,
    DRAMInterface,
    MemCtrl,
)
from m5.params import (
    AddrRange,
    Latency,
    Port,
)
from m5.proxy import isproxy
from m5.util import warn
from m5.util.convert import toMemorySize

from gem5.components.cachehierarchies.address_hash import (
    AddressHash,
    ConsecutiveAddressHash,
)

from ...utils.override import overrides
from ..boards.abstract_board import AbstractBoard
from .abstract_memory_system import AbstractMemorySystem


def _try_convert(val, cls):
    try:
        return cls(val)
    except:
        raise Exception(f"Could not convert {val} to {cls}")


def _isPow2(num):
    log_num = int(log(num, 2))
    if 2**log_num != num:
        return False
    else:
        return True


def _latency_seconds(sim_object, name: str) -> float:
    value = getattr(sim_object, name)
    if isproxy(value):
        value = value.unproxy(sim_object)
    if not isinstance(value, Latency):
        raise TypeError(
            f"{name} must be a Latency, got {type(value).__name__}"
        )
    if value.ticks:
        from _m5 import core

        return float(value.value) / core.getClockFrequency()
    return float(value.value)


def _dram_interface_peak_bandwidth(dram: DRAMInterface) -> float:
    """Returns the peak bandwidth of one DRAM interface in bytes per second,
    using the formula bytes per burst divided by the burst delay.
    """
    bytes_per_burst = (
        dram.devices_per_rank.value
        * dram.burst_length.value
        * dram.device_bus_width.value
        / 8
    )

    t_burst = _latency_seconds(dram, "tBURST")
    t_burst_min = _latency_seconds(dram, "tBURST_MIN")
    t_burst_max = _latency_seconds(dram, "tBURST_MAX")

    from _m5 import core

    freq = core.getClockFrequency()
    if round(t_burst * freq) != round(t_burst_min * freq):
        burst_delay = t_burst_max / 2
    else:
        burst_delay = t_burst

    return bytes_per_burst / burst_delay


class ChanneledMemory(AbstractMemorySystem):
    """A class to implement multi-channel memory system

    This class can take a DRAM Interface as a parameter to model a multi
    channel DDR DRAM memory system. It is assumed that the memory is
    interleaved using the least significant bits above the interleaving size.
    Supports both dense and sparse (e.g., with holes) address ranges.

    If you want to use another interleaving scheme, pass a custom
    ``hashing_class``.
    """

    def __init__(
        self,
        dram_interface_class: type[DRAMInterface],
        num_channels: int | str,
        interleaving_size: int | str,
        size: str | None = None,
        addr_mapping: str | None = None,
        hashing_class: type[AddressHash] = ConsecutiveAddressHash,
    ) -> None:
        """
        :param dram_interface_class: The DRAM interface type to create with
                                     this memory controller.
        :param num_channels: The number of channels that needs to be
                             simulated.
        :param interleaving_size: Defines the interleaving size of the multi-
                                  channel memory system. By default, it is
                                  equivalent to the atom size, i.e., 64.
        :param size: Optionally specify the size of the DRAM controller's
                     address space. By default, it starts at 0 and ends at
                     the size of the DRAM device specified.
        :param addr_mapping: Defines the address mapping scheme to be used.
                             If ``None``, it is defaulted to ``addr_mapping`` from
                             ``dram_interface_class``.
        :param hashing_class: Address hashing class used to interleave
                              ranges across memory channels.
        """
        num_channels = _try_convert(num_channels, int)
        interleaving_size = _try_convert(interleaving_size, int)

        if size:
            size = _try_convert(size, str)

        if addr_mapping:
            addr_mapping = _try_convert(addr_mapping, str)

        super().__init__()
        self._dram_class = dram_interface_class
        self._num_channels = num_channels
        self._hashing_class = hashing_class

        if not _isPow2(interleaving_size):
            raise ValueError("Memory interleaving size should be a power of 2")
        self._intlv_size = interleaving_size

        if addr_mapping:
            self._addr_mapping = addr_mapping
        else:
            self._addr_mapping = self._dram_class.addr_mapping.value

        if size:
            self._size = toMemorySize(size)
        else:
            self._size = self._get_dram_size(num_channels, self._dram_class)

        self._mem_ranges = []

        self._create_mem_interfaces_controller()

    def _create_mem_interfaces_controller(self):
        self._dram = [
            self._dram_class(addr_mapping=self._addr_mapping)
            for _ in range(self._num_channels)
        ]

        self.mem_ctrl = [
            MemCtrl(dram=self._dram[i]) for i in range(self._num_channels)
        ]

    def _get_dram_size(self, num_channels: int, dram: DRAMInterface) -> int:
        return num_channels * (
            dram.device_size.value
            * dram.devices_per_rank.value
            * dram.ranks_per_channel.value
        )

    def _interleave_addresses(self):
        if self._addr_mapping == "RoRaBaChCo":
            interleave_size = (
                self._dram_class.device_rowbuffer_size.value
                * self._dram_class.devices_per_rank.value
            )
        elif self._addr_mapping in ["RoRaBaCoCh", "RoCoRaBaCh"]:
            interleave_size = self._intlv_size
        else:
            raise ValueError(
                "Only these address mappings are supported: "
                "RoRaBaChCo, RoRaBaCoCh, RoCoRaBaCh"
            )

        addr_ranges = self._hashing_class().map(
            ranges=self._mem_ranges,
            num_destinations=self._num_channels,
            interleave_size=interleave_size,
        )
        for ranges, ctrl in zip(addr_ranges, self.mem_ctrl):
            if len(ranges) != 1:
                raise ValueError(
                    "ChanneledMemory hashing_class must return exactly "
                    f"one range per channel, got {len(ranges)}."
                )
            ctrl.dram.range = ranges[0]

    @overrides(AbstractMemorySystem)
    def incorporate_memory(self, board: AbstractBoard) -> None:
        if self._intlv_size < int(board.get_cache_line_size()):
            raise ValueError(
                "Memory interleaving size can not be smaller than"
                " board's cache line size.\nBoard's cache line size: "
                f"{board.get_cache_line_size()}\n, This memory's interleaving "
                f"size: {self._intlv_size}"
            )

    @overrides(AbstractMemorySystem)
    def get_mem_ports(self) -> Sequence[tuple[AddrRange, Port]]:
        return [(ctrl.dram.range, ctrl.port) for ctrl in self.mem_ctrl]

    @overrides(AbstractMemorySystem)
    def get_memory_controllers(self) -> list[MemCtrl]:
        return [*self.mem_ctrl]

    @overrides(AbstractMemorySystem)
    def get_mem_interfaces(self) -> list[AbstractMemory]:
        return self._dram

    @overrides(AbstractMemorySystem)
    def get_size(self) -> int:
        return self._size

    @overrides(AbstractMemorySystem)
    def get_peak_bandwidth(self) -> float | None:
        """Returns the theoretical peak bandwidth in bytes per second (B/s),
        summed over all memory interfaces.
        """
        interfaces = self.get_mem_interfaces()
        for interface in interfaces:
            if not isinstance(interface, DRAMInterface):
                warn(
                    "Cannot compute the peak bandwidth of memory interface "
                    f"'{type(interface).__name__}': only DRAMInterface is "
                    "supported. Returning None."
                )
                return None
        return sum(
            _dram_interface_peak_bandwidth(interface)
            for interface in interfaces
        )

    @overrides(AbstractMemorySystem)
    def set_memory_range(self, ranges: list[AddrRange]) -> None:
        """Set the range for the memory to respond to. This range must be
        the same size as the memory's parameter. If multiple ranges are
        specified, they must be non-overlapping and non-contiguous and a
        sparse interleaving will be used. The sum of the size of all ranges
        must equal the memory size.
        """
        if sum([r.size() for r in ranges]) != self._size:
            raise ValueError(
                "Memory ranges do not match the memory size.\nMemory size: "
                f"{self._size}\nMemory ranges: {ranges}"
            )

        sorted_ranges = sorted(ranges, key=lambda r: r.start)
        for i in range(len(sorted_ranges) - 1):
            if sorted_ranges[i].start + sorted_ranges[i].size() >= int(
                sorted_ranges[i + 1].start
            ):
                raise ValueError(
                    "Memory ranges must be non-overlapping and non-contiguous."
                )

        self._mem_ranges = ranges
        self._interleave_addresses()

    @overrides(AbstractMemorySystem)
    def get_uninterleaved_range(self) -> list[AddrRange]:
        return self._mem_ranges
