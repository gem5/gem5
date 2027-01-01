# Copyright (c) 2026 The Regents of The University of California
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

"""Run a single Linux SE syscall guest on an atomic core."""

import argparse
import os
import sys
from tempfile import TemporaryDirectory

from gem5.components.boards.simple_board import SimpleBoard
from gem5.components.cachehierarchies.classic.no_cache import NoCache
from gem5.components.memory import SingleChannelDDR3_1600
from gem5.components.processors.cpu_types import CPUTypes
from gem5.components.processors.simple_processor import SimpleProcessor
from gem5.isas import get_isa_from_str
from gem5.resources.resource import obtain_resource
from gem5.simulate.simulator import Simulator

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("isa", choices=("x86", "arm", "riscv"))
parser.add_argument("--resource-directory")
args = parser.parse_args()

binary = obtain_resource(
    f"{args.isa}-se-syscalls",
    resource_version="3.0.0",
    resource_directory=args.resource_directory,
)
processor = SimpleProcessor(
    cpu_type=CPUTypes.ATOMIC,
    isa=get_isa_from_str(args.isa),
    num_cores=1,
    clk_freq="1GHz",
)
board = SimpleBoard(
    clk_freq="1GHz",
    processor=processor,
    memory=SingleChannelDDR3_1600(size="256MiB"),
    cache_hierarchy=NoCache(),
)

# SE forwards file operations to the host. Never share a path across runs.
with TemporaryDirectory() as directory:
    board.set_se_binary_workload(
        binary, arguments=[os.path.join(directory, "data"), "--se"]
    )
    # Use distinct credentials to catch swapped identity syscalls.
    process = processor.get_cores()[0].get_simobject().workload[0]
    process.uid = 1011
    process.euid = 1012
    process.gid = 1021
    process.egid = 1022
    process.ppid = 42
    simulator = Simulator(board=board, max_ticks=1_000_000_000)
    simulator.run()
    cause = simulator.get_last_exit_event_cause()
    if cause != "exiting with last active thread context":
        sys.exit(f"Unexpected simulation exit: {cause}")
    sys.exit(simulator.get_last_exit_event_code())
