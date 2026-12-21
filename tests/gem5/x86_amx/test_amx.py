#
# Copyright (c) 2026 Jiaqi Wang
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

"""Quick TestLib coverage for AMX decoding and guest-visible effects."""

import sys
from functools import partial
from pathlib import Path

from testlib import (
    Gem5Fixture,
    TempdirFixture,
    TestFunction,
    TestSuite,
    constants,
    log_call,
)

RUNNER = Path(__file__).with_name("run.py").resolve()


def run_regressions(params, cpu):
    binary = params.fixtures[constants.gem5_binary_fixture_name].path
    output = params.fixtures[constants.tempdir_fixture_name].path
    log_call(
        params.log,
        [
            sys.executable,
            str(RUNNER),
            "--gem5",
            binary,
            "--outdir",
            output,
            "--cpus",
            cpu,
        ],
        time=params.time,
    )


for cpu in ("atomic", "timing", "o3"):
    name = f"amx-instructions-{cpu}"
    TestSuite(
        name=name,
        fixtures=[
            Gem5Fixture(constants.all_compiled_tag, constants.opt_tag),
            TempdirFixture(),
        ],
        tests=[TestFunction(partial(run_regressions, cpu=cpu), name=name)],
        tags=(
            constants.all_compiled_tag,
            constants.opt_tag,
            constants.quick_tag,
            constants.host_x86_64_tag,
        ),
    )
