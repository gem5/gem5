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

from abc import (
    ABC,
    abstractmethod,
)
from collections.abc import Sequence

from m5.params import (
    AddrRange,
    ModuloAddrRange,
    SparseMaskedAddrRange,
    SparseModuloAddrRange,
)

AddressMapping = list[list[AddrRange]]


def get_power_of_two_bits(value: int, description: str) -> int:
    value = int(value)
    if value < 1 or value & (value - 1):
        raise ValueError(f"{description} must be a power of two, got {value}")
    return value.bit_length() - 1


class AddressHash(ABC):
    """Interface for mapping address ranges across destinations."""

    def map(
        self,
        ranges: Sequence[AddrRange],
        num_destinations: int,
        interleave_size: int,
    ) -> AddressMapping:
        """Return the address ranges owned by each destination.

        Args:
            ranges: The address ranges to hash across.
            num_destinations: Number of destinations across which to
                              distribute the address ranges.
            interleave_size: Interleaving granularity in bytes

        Returns:
            A list for each destination containing the address ranges that map to
            that specific destination, for all destinations.
        """

        if num_destinations < 1:
            raise ValueError(
                "Number of destinations must be positive, "
                f"got {num_destinations}"
            )

        mapping = self._map(ranges, num_destinations, interleave_size)
        if len(mapping) != num_destinations:
            raise ValueError(
                f"Address hash returned ranges for {len(mapping)} "
                f"destinations; expected {num_destinations}"
            )
        return mapping

    @abstractmethod
    def _map(
        self,
        ranges: Sequence[AddrRange],
        num_destinations: int,
        interleave_size: int,
    ) -> AddressMapping:
        """Implement the algorithm-specific address mapping."""


class ConsecutiveAddressHash(AddressHash):
    """Select destinations with consecutive address bits.

    Blocks of size 'interleave_size' bytes are assigned to destinations
    in round robin order. For example, with 64-byte interleave size and
    four destinations, address bits 6-7 select the destination.
    """

    def _map(
        self,
        ranges: Sequence[AddrRange],
        num_destinations: int,
        interleave_size: int,
    ) -> AddressMapping:
        block_bits = get_power_of_two_bits(interleave_size, "Interleave size")
        selector_bits = get_power_of_two_bits(
            num_destinations, "Number of destinations"
        )
        masks = [1 << (block_bits + bit) for bit in range(selector_bits)]

        ranges_per_destination = []
        for destination in range(num_destinations):
            if len(ranges) == 1:
                destination_ranges = [
                    AddrRange(
                        start=ranges[0].start,
                        size=ranges[0].size(),
                        masks=masks,
                        intlvMatch=destination,
                    )
                ]
            else:
                destination_ranges = [
                    SparseMaskedAddrRange(
                        ranges,
                        masks=masks,
                        intlvMatch=destination,
                    )
                ]
            ranges_per_destination.append(destination_ranges)

        return ranges_per_destination


class ModuloAddressHash(AddressHash):
    """Select destinations with modulo address interleaving."""

    def _map(
        self,
        ranges: Sequence[AddrRange],
        num_destinations: int,
        interleave_size: int,
    ) -> AddressMapping:
        intlv_low_bit = get_power_of_two_bits(
            interleave_size, "Interleave size"
        )

        ranges_per_destination = []
        for destination in range(num_destinations):
            if len(ranges) == 1:
                destination_ranges = [
                    ModuloAddrRange(
                        start=ranges[0].start,
                        size=ranges[0].size(),
                        stripes=num_destinations,
                        stripeMatch=destination,
                        intlvLowBit=intlv_low_bit,
                    )
                ]
            else:
                destination_ranges = [
                    SparseModuloAddrRange(
                        ranges,
                        stripes=num_destinations,
                        stripeMatch=destination,
                        intlvLowBit=intlv_low_bit,
                    )
                ]
            ranges_per_destination.append(destination_ranges)

        return ranges_per_destination
