# Copyright (c) 2026 Hyundai Motor Company. All rights reserved.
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

from m5.objects import AddrRange

from gem5.components.memory.dram_interfaces.ddr4 import DDR4_2400_16x4
from gem5.components.memory.memory import ChanneledMemory
from gem5.components.memory.numa_memory import NumaMemory
from gem5.components.memory.single_channel import SingleChannelDDR4_2400

MiB = 2**20
GiB = 2**30


def _node_memory(size: str) -> ChanneledMemory:
    return ChanneledMemory(
        dram_interface_class=DDR4_2400_16x4,
        num_channels=1,
        interleaving_size=64,
        size=size,
    )


def _as_tuples(ranges: list[AddrRange]) -> list[tuple[int, int]]:
    """(start, size) of every range, to compare them."""
    return [(int(r.start), r.size()) for r in ranges]


class NumaMemoryTestSuite(unittest.TestCase):

    def test_memory_without_numa_nodes(self):
        # A memory is UMA unless it overrides get_numa_node_ranges()
        self.assertIsNone(SingleChannelDDR4_2400().get_numa_node_ranges())

    def test_size(self):
        memory = NumaMemory([_node_memory("1GiB"), _node_memory("512MiB")])
        self.assertEqual(memory.get_size(), GiB + 512 * MiB)

    def test_ranges_before_they_are_set(self):
        memory = NumaMemory([_node_memory("1GiB"), _node_memory("1GiB")])
        self.assertEqual(memory.get_numa_node_ranges(), [[], []])

    def test_one_range_is_shared_out_in_order(self):
        memory = NumaMemory([_node_memory("1GiB"), _node_memory("1GiB")])
        memory.set_memory_range([AddrRange(start=0x80000000, size="2GiB")])

        node_ranges = memory.get_numa_node_ranges()
        self.assertEqual(
            [_as_tuples(ranges) for ranges in node_ranges],
            [[(0x80000000, GiB)], [(0xC0000000, GiB)]],
        )
        # All the ranges of the memory, in order of the NUMA nodes
        self.assertEqual(
            _as_tuples(memory.get_uninterleaved_range()),
            [(0x80000000, GiB), (0xC0000000, GiB)],
        )

    def test_sizes_of_the_nodes_can_differ(self):
        memory = NumaMemory([_node_memory("512MiB"), _node_memory("1GiB")])
        memory.set_memory_range(
            [AddrRange(start=0x80000000, size=GiB + 512 * MiB)]
        )

        self.assertEqual(
            [_as_tuples(r) for r in memory.get_numa_node_ranges()],
            [[(0x80000000, 512 * MiB)], [(0xA0000000, GiB)]],
        )

    def test_a_node_can_span_several_ranges(self):
        # Node 0 gets all of the first range and the start of the second one
        memory = NumaMemory([_node_memory("1GiB"), _node_memory("1GiB")])
        memory.set_memory_range(
            [
                AddrRange(start=0x80000000, size=768 * MiB),
                AddrRange(start=0x100000000, size=1280 * MiB),
            ]
        )

        self.assertEqual(
            [_as_tuples(r) for r in memory.get_numa_node_ranges()],
            [
                [(0x80000000, 768 * MiB), (0x100000000, 256 * MiB)],
                [(0x100000000 + 256 * MiB, GiB)],
            ],
        )

    def test_unsorted_ranges_are_shared_out_by_address(self):
        memory = NumaMemory([_node_memory("1GiB"), _node_memory("1GiB")])
        memory.set_memory_range(
            [
                AddrRange(start=0x100000000, size=GiB),
                AddrRange(start=0x80000000, size=GiB),
            ]
        )

        self.assertEqual(
            [_as_tuples(r) for r in memory.get_numa_node_ranges()],
            [[(0x80000000, GiB)], [(0x100000000, GiB)]],
        )

    def test_ranges_must_match_the_size(self):
        memory = NumaMemory([_node_memory("1GiB"), _node_memory("1GiB")])
        with self.assertRaises(ValueError):
            memory.set_memory_range([AddrRange(start=0x80000000, size="1GiB")])

    def test_at_least_one_node_is_needed(self):
        with self.assertRaises(ValueError):
            NumaMemory([])

    def test_peak_bandwidth_is_the_sum_of_the_nodes(self):
        memories = [_node_memory("1GiB"), _node_memory("1GiB")]
        expected = sum(m.get_peak_bandwidth() for m in memories)
        self.assertGreater(expected, 0)
        self.assertAlmostEqual(
            NumaMemory(memories).get_peak_bandwidth(), expected
        )


if __name__ == "__main__":
    unittest.main()
