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

"""x86 integer instructions give the results listed in int_cases.py."""

import runpy
import subprocess
from pathlib import Path

from testlib import (
    Gem5Fixture,
    TempdirFixture,
    TestFunction,
    TestSuite,
    constants,
    gem5_verify_config,
)

HERE = Path(__file__).resolve().parent
RUN = str(HERE / "run_int.py")
# TestLib loads all test files into one process, so don't import the table as
# a module: its name could collide with that of another one.
TABLE = runpy.run_path(str(HERE / "int_cases.py"))
FAULTS = [c.name for c in TABLE["CASES"] if c.after == TABLE["FAULT"]]

for cpu in ("atomic", "o3"):
    gem5_verify_config(
        name=f"x86-int-insts-{cpu}",
        config=RUN,
        config_args=["--cpu", cpu],
        verifiers=(),
        valid_isas=(constants.all_compiled_tag,),
        length=constants.quick_tag,
    )


def divide_errors(params):
    """Each case that must fault stops gem5 with a divide error."""
    gem5 = params.fixtures[constants.gem5_binary_fixture_name].path
    tempdir = params.fixtures[constants.tempdir_fixture_name].path
    failed = []
    for number, name in enumerate(FAULTS):
        outdir = str(Path(tempdir) / str(number))
        command = [gem5, "-d", outdir, RUN, "--cpu", "o3", "--only", name]
        result = subprocess.run(command, capture_output=True, text=True)
        output = result.stdout + result.stderr
        if result.returncode == 0 or "Divide-Error" not in output:
            params.log.error(output)
            failed.append(name)
    if failed:
        message = f"No divide error for: {'; '.join(failed)}"
        params.log.error(message)
        raise AssertionError(message)


# One suite for each host, as gem5_verify_config does it: TestLib leaves out a
# suite that also has the tag of another host.
for host in constants.supported_hosts:
    name = f"x86-int-insts-divide-errors-{host}"
    TestSuite(
        name=name,
        fixtures=[
            Gem5Fixture(constants.all_compiled_tag, constants.opt_tag),
            TempdirFixture(),
        ],
        tests=[TestFunction(divide_errors, name=name)],
        tags=(
            constants.all_compiled_tag,
            constants.opt_tag,
            constants.quick_tag,
            host,
        ),
    )
