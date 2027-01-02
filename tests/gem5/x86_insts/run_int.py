# Copyright (c) 2027 Arin Paliwal
# All rights reserved.
#
# This work was supported by funding from Arm through the CASCADE Research
# Centre, Department of Computer Science and Technology, University of
# Cambridge.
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

"""Run the cases of int_cases.py in SE mode and compare the results.

    gem5.opt run_int.py [--cpu atomic|o3] [--only NAME]

All cases that don't fault run in one program, in the order of the table. If
gem5 stops there, --only finds the case. A case that raises a divide error
only runs with --only, and gem5 then stops with an error.
"""

import argparse
import resource
import sys
from pathlib import Path

import int_cases

import m5

from gem5.components.boards.simple_board import SimpleBoard
from gem5.components.cachehierarchies.classic.private_l1_private_l2_cache_hierarchy import (
    PrivateL1PrivateL2CacheHierarchy,
)
from gem5.components.memory import SingleChannelDDR3_1600
from gem5.components.processors.cpu_types import CPUTypes
from gem5.components.processors.simple_processor import SimpleProcessor
from gem5.isas import ISA
from gem5.resources.resource import BinaryResource
from gem5.simulate.simulator import Simulator

CPU_TYPES = {"atomic": CPUTypes.ATOMIC, "o3": CPUTypes.O3}

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--cpu", choices=CPU_TYPES, default="atomic")
parser.add_argument("--only", metavar="NAME", help="run only this case")
args = parser.parse_args()
cases = [
    case
    for case in int_cases.CASES
    if (case.name == args.only if args.only else case.after != int_cases.FAULT)
]
if not cases:
    parser.error(f"there is no case {args.only!r}")
# A divide error stops gem5 with an abort, which would dump a large core.
resource.setrlimit(resource.RLIMIT_CORE, (0, 0))

outdir = Path(m5.options.outdir).resolve()
program, output = outdir / "int_cases", outdir / "output.bin"
int_cases.make_program(cases, program)

board = SimpleBoard(
    clk_freq="3GHz",
    processor=SimpleProcessor(
        cpu_type=CPU_TYPES[args.cpu],
        isa=ISA.X86,
        num_cores=1,
        clk_freq="3GHz",
    ),
    memory=SingleChannelDDR3_1600(size="512MiB"),
    cache_hierarchy=PrivateL1PrivateL2CacheHierarchy(
        l1d_size="32KiB", l1i_size="32KiB", l2_size="1MiB"
    ),
)
board.set_se_binary_workload(
    BinaryResource(local_path=str(program)), stdout_file=output
)
simulator = Simulator(board=board)
simulator.run()
errors = int_cases.compare(cases, output.read_bytes())
# TestLib shows the end of stderr if gem5 fails.
print(*errors, sep="\n", file=sys.stderr)
print(f"{len(cases)} cases, {len(errors)} errors", file=sys.stderr)
sys.exit(bool(errors) or simulator.get_last_exit_event_code())
