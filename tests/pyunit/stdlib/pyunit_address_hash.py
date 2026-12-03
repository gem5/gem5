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

import unittest

from m5.params import (
    AddrRange,
    ModuloAddrRange,
    SparseMaskedAddrRange,
    SparseModuloAddrRange,
)

from gem5.components.cachehierarchies.address_hash import (
    ConsecutiveAddressHash,
    ModuloAddressHash,
)


class AddressHashTestSuite(unittest.TestCase):
    def setUp(self) -> None:
        self.mem_ranges = [AddrRange(0, size="1MiB")]

    def test_default_hash(self) -> None:
        # Here we map to four sets alternating every 64 bytes
        mapping = ConsecutiveAddressHash().map(
            self.mem_ranges, num_destinations=4, interleave_size=64
        )

        self.assertEqual(4, len(mapping))  # Assert maps to four sets
        for index, ranges in enumerate(mapping):
            self.assertEqual(1, len(ranges))
            # Mask bits are log2(64) and log2(64) + 1
            self.assertEqual([1 << 6, 1 << 7], ranges[0].masks)
            self.assertEqual(index, ranges[0].intlvMatch)

    def test_larger_granularities(self) -> None:
        mapping = ConsecutiveAddressHash().map(
            self.mem_ranges,
            num_destinations=8,
            interleave_size=256,
        )

        self.assertEqual(8, len(mapping))
        for index, ranges in enumerate(mapping):
            self.assertEqual(1, len(ranges))
            # Hash size is 256 bytes therefore the first bit required is the
            # log2(256) = 8th. We require 3 bits to distinguish between the
            # 8 sets
            self.assertEqual([1 << 8, 1 << 9, 1 << 10], ranges[0].masks)
            self.assertEqual(index, ranges[0].intlvMatch)

    def test_non_power_of_two_destinations(self) -> None:
        with self.assertRaisesRegex(
            ValueError,
            "Number of destinations must be a power of two",
        ):
            ConsecutiveAddressHash().map(
                self.mem_ranges,
                num_destinations=3,
                interleave_size=64,
            )

    def test_consecutive_hash_sparse_ranges(self) -> None:
        mem_ranges = [
            AddrRange(0, size="1MiB"),
            AddrRange(0x200000, size="1MiB"),
        ]
        mapping = ConsecutiveAddressHash().map(
            mem_ranges,
            num_destinations=4,
            interleave_size=64,
        )

        self.assertEqual(4, len(mapping))
        for index, ranges in enumerate(mapping):
            self.assertEqual(1, len(ranges))
            self.assertIsInstance(ranges[0], SparseMaskedAddrRange)
            self.assertEqual([1 << 6, 1 << 7], ranges[0].masks)
            self.assertEqual(index, ranges[0].intlvMatch)

    def test_consecutive_hash_one_destination_sparse_ranges(self) -> None:
        mem_ranges = [
            AddrRange(0, size="1MiB"),
            AddrRange(0x200000, size="1MiB"),
        ]
        mapping = ConsecutiveAddressHash().map(
            mem_ranges,
            num_destinations=1,
            interleave_size=64,
        )

        self.assertEqual(1, len(mapping))
        self.assertEqual(1, len(mapping[0]))
        self.assertIsInstance(mapping[0][0], SparseMaskedAddrRange)
        self.assertEqual([], mapping[0][0].masks)
        self.assertEqual(0, mapping[0][0].intlvMatch)

    def test_modulo_hash_non_power_of_two_destinations(self) -> None:
        mapping = ModuloAddressHash().map(
            self.mem_ranges,
            num_destinations=3,
            interleave_size=64,
        )

        self.assertEqual(3, len(mapping))
        for index, ranges in enumerate(mapping):
            self.assertEqual(1, len(ranges))
            self.assertIsInstance(ranges[0], ModuloAddrRange)
            self.assertEqual(3, ranges[0].stripes)
            self.assertEqual(index, ranges[0].stripeMatch)
            self.assertEqual(6, ranges[0].intlvLowBit)

    def test_modulo_hash_sparse_ranges(self) -> None:
        mem_ranges = [
            AddrRange(0, size="1MiB"),
            AddrRange(0x200000, size="1MiB"),
        ]
        mapping = ModuloAddressHash().map(
            mem_ranges,
            num_destinations=3,
            interleave_size=64,
        )

        self.assertEqual(3, len(mapping))
        for index, ranges in enumerate(mapping):
            self.assertEqual(1, len(ranges))
            self.assertIsInstance(ranges[0], SparseModuloAddrRange)
            self.assertEqual(3, ranges[0].stripes)
            self.assertEqual(index, ranges[0].stripeMatch)
            self.assertEqual(6, ranges[0].intlvLowBit)


if __name__ == "__main__":
    unittest.main()
