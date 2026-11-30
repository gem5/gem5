# Copyright (c) 2026 Barcelona Supercomputing Center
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

import unittest

from m5.objects import DDR3_1600_8x8
from m5.proxy import Self

from gem5.components.memory.hbm import (
    HBM2Stack,
    HBM3EStack,
    HBM3Stack,
)
from gem5.components.memory.memory import _dram_interface_peak_bandwidth
from gem5.components.memory.multi_channel import (
    DualChannelDDR3_1600,
    DualChannelDDR3_2133,
    DualChannelDDR4_2400,
    DualChannelLPDDR3_1600,
    DualChannelLPDDR5_5500,
)
from gem5.components.memory.simple import (
    MultiChannelSimpleMemory,
    SingleChannelSimpleMemory,
)
from gem5.components.memory.single_channel import (
    DIMM_DDR5_4400,
    DIMM_DDR5_6400,
    DIMM_DDR5_8400,
    SingleChannelDDR3_1600,
    SingleChannelDDR3_2133,
    SingleChannelDDR4_2400,
    SingleChannelHBM,
    SingleChannelLPDDR3_1600,
)


class MemoryPeakBandwidthTestSuite(unittest.TestCase):

    def test_dram_presets(self):
        presets = [
            (SingleChannelDDR3_1600, 64, 1600),
            (SingleChannelDDR3_2133, 64, 2133),
            (SingleChannelDDR4_2400, 64, 2400),
            (SingleChannelLPDDR3_1600, 32, 1600),
            (SingleChannelHBM, 128, 1000),
            (DualChannelDDR3_1600, 128, 1600),
            (DualChannelDDR3_2133, 128, 2133),
            (DualChannelDDR4_2400, 128, 2400),
            (DualChannelLPDDR3_1600, 64, 1600),
            (DualChannelLPDDR5_5500, 32, 5500),
            (DIMM_DDR5_4400, 64, 4400),
            (DIMM_DDR5_6400, 64, 6400),
            (DIMM_DDR5_8400, 64, 8400),
            (HBM2Stack, 1024, 2000),
            (HBM3Stack, 1024, 6400),
            (HBM3EStack, 1024, 9600),
        ]

        for preset, bus_width, data_rate in presets:
            with self.subTest(preset=preset.__name__):
                expected = bus_width / 8 * data_rate * 1e6
                actual = preset().get_peak_bandwidth()

                self.assertAlmostEqual(
                    actual, expected, delta=expected * 0.005
                )

    def test_single_channel_simple_memory(self):
        memory = SingleChannelSimpleMemory(
            latency="30ns",
            latency_var="0ns",
            bandwidth="12.8GiB/s",
            size="1GiB",
        )

        self.assertAlmostEqual(
            memory.get_peak_bandwidth(), 12.8 * 2**30, delta=1
        )

    def test_multi_channel_simple_memory(self):
        memory = MultiChannelSimpleMemory(
            num_channels=4,
            latency="30ns",
            latency_var="0ns",
            bandwidth="12.8GiB/s",
            size="1GiB",
        )

        self.assertAlmostEqual(
            memory.get_peak_bandwidth(), 4 * 12.8 * 2**30, delta=4
        )

    def test_simple_memory_zero_bandwidth(self):
        memory = SingleChannelSimpleMemory(
            latency="30ns",
            latency_var="0ns",
            bandwidth="0B/s",
            size="1GiB",
        )
        self.assertIsNone(memory.get_peak_bandwidth())

    def test_burst_latency_units_agree(self):
        ns_dram = DDR3_1600_8x8()
        ns_dram.tBURST = "5ns"
        ns_dram.tBURST_MIN = "5ns"
        ns_dram.tBURST_MAX = "5ns"

        tick_dram = DDR3_1600_8x8()
        tick_dram.tBURST = "5000t"
        tick_dram.tBURST_MIN = "5000t"
        tick_dram.tBURST_MAX = "5000t"

        self.assertAlmostEqual(
            _dram_interface_peak_bandwidth(ns_dram),
            _dram_interface_peak_bandwidth(tick_dram),
            delta=1,
        )

    def test_mixed_burst_units_are_not_interleaved(self):
        mixed = DDR3_1600_8x8()
        mixed.tBURST = "3ns"
        mixed.tBURST_MIN = "3000t"
        mixed.tBURST_MAX = "3000t"

        uniform = DDR3_1600_8x8()
        uniform.tBURST = "3ns"
        uniform.tBURST_MIN = "3ns"
        uniform.tBURST_MAX = "3ns"

        self.assertAlmostEqual(
            _dram_interface_peak_bandwidth(mixed),
            _dram_interface_peak_bandwidth(uniform),
            delta=1,
        )

        half = DDR3_1600_8x8()
        half.tBURST = "3000.5ps"
        half.tBURST_MIN = "3001t"
        half.tBURST_MAX = "3001t"

        half_uniform = DDR3_1600_8x8()
        half_uniform.tBURST = "3000.5ps"
        half_uniform.tBURST_MIN = "3000.5ps"
        half_uniform.tBURST_MAX = "3000.5ps"

        self.assertAlmostEqual(
            _dram_interface_peak_bandwidth(half),
            _dram_interface_peak_bandwidth(half_uniform),
            delta=1,
        )

    def test_proxied_tburst(self):
        proxied = DDR3_1600_8x8()
        proxied.tBURST = Self.tCK
        proxied.tBURST_MIN = Self.tBURST
        proxied.tBURST_MAX = Self.tBURST

        literal = DDR3_1600_8x8()
        literal.tBURST = literal.tCK
        literal.tBURST_MIN = literal.tCK
        literal.tBURST_MAX = literal.tCK

        self.assertAlmostEqual(
            _dram_interface_peak_bandwidth(proxied),
            _dram_interface_peak_bandwidth(literal),
            delta=1,
        )
