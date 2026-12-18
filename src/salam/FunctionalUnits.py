# Copyright (c) 2025-2026 Akanksha Chaudhari, Matt Sinclair
# (University of Wisconsin-Madison)
# All rights reserved.
#
# This file contains code derived from gem5-SALAM:
# https://github.com/TeCSAR-UNCC/gem5-SALAM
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


import copy

from m5 import _salam_profile
from m5._salam_config import install_profile as _install_profile
from m5.params import (
    Param,
    VectorParam,
)
from m5.SimObject import SimObject


class FunctionalUnit(SimObject):
    type = "FunctionalUnit"
    cxx_class = "gem5::FunctionalUnit"
    cxx_header = "salam/HWModeling/functional_units.hh"

    alias = Param.String("Functional unit name")
    enum_value = Param.UInt32("Functional unit identifier")
    limit = Param.UInt32("Instance limit; zero uses the static graph count")
    initiation_interval = Param.UInt32(
        "Cycles between admissions; zero selects an unpipelined unit"
    )

    # Profile metadata; execution latency is selected through CycleCounts.
    stages = Param.UInt32("Descriptive stage count")
    cycles = Param.UInt32("Descriptive cycle count")
    int_size = Param.String("Descriptive integer size")
    int_sign = Param.String("Descriptive integer signedness")
    int_apmode = Param.Bool("Descriptive integer arbitrary precision mode")
    fp_size = Param.String("Descriptive floating-point size")
    fp_sign = Param.String("Descriptive floating-point signedness")
    fp_apmode = Param.Bool(
        "Descriptive floating-point arbitrary precision mode"
    )
    ptr_size = Param.String("Descriptive pointer size")
    ptr_sign = Param.String("Descriptive pointer signedness")
    ptr_apmode = Param.Bool("Descriptive pointer arbitrary precision mode")


class FunctionalUnits(SimObject):
    type = "FunctionalUnits"
    cxx_class = "gem5::FunctionalUnits"
    cxx_header = "salam/HWModeling/functional_units.hh"

    functional_unit_list = VectorParam.FunctionalUnit(
        [], "Functional units in profile order"
    )

    @classmethod
    def from_profile(cls):
        """Return a new collection of units from the embedded profile.

        Each collection owns independent SimObject children, so units can
        be configured separately for each accelerator.
        """
        return cls()

    @classmethod
    def characterization(cls):
        """Return an independent copy of the profile's power-model data."""
        return copy.deepcopy(_salam_profile.CHARACTERIZATION)


_install_profile(
    FunctionalUnits,
    FunctionalUnit,
    "functional_unit_list",
    _salam_profile.FUNCTIONAL_UNITS,
    _salam_profile.PROFILE_PATH,
)
