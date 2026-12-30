# Copyright (c) 2025 The Regents of the University of California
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

from testlib import *
from testlib.log import *


def run_matmul_test(isa: str):
    gem5_verify_config(
        name=f"test-regression-tests-{isa}-matrix-multiply",
        fixtures=(),
        verifiers=(),
        gem5_args=[],
        config=joinpath(
            config.base_dir,
            "tests",
            "gem5",
            "regression_tests",
            "configs",
            "matrix-multiply.py",
        ),
        config_args=[f"--isa={isa}"],
        valid_isas=(constants.all_compiled_tag,),
        valid_hosts=constants.supported_hosts,
        length=constants.quick_tag,
        # uses_kvm=False,
    )


def run_hello_world_binary_test(isa: str):
    gem5_verify_config(
        name=f"test-regression-tests-{isa}-hello-world",
        fixtures=(),
        verifiers=(),
        gem5_args=[],
        config=joinpath(
            config.base_dir,
            "tests",
            "gem5",
            "regression_tests",
            "configs",
            "hello-world-binary.py",
        ),
        config_args=[f"--isa={isa}"],
        valid_isas=(constants.all_compiled_tag,),
        valid_hosts=constants.supported_hosts,
        length=constants.quick_tag,
        # uses_kvm=False,
    )


for isa in ["arm", "x86", "riscv"]:
    run_matmul_test(isa)

for isa in ["arm", "x86", "riscv"]:
    run_hello_world_binary_test(isa)


gem5_verify_config(
    name="ruby-mesi-32B-line-128B-interleave",
    config=joinpath(
        config.base_dir,
        "tests/gem5/regression_tests/configs/ruby-mesi-interleave.py",
    ),
    config_args=[
        "--ruby",
        "--protocol=MESI_Two_Level",
        "--cpu-type=RiscvTimingSimpleCPU",
        "--cacheline_size=32",
        "--num-dirs=2",
        "--numa-high-bit=7",
        "--mem-size=128MiB",
        "-c",
        joinpath(
            config.base_dir, "tests/test-progs/hello/bin/riscv/linux/hello"
        ),
    ],
    verifiers=(verifier.MatchRegex(r"^Hello world!$"),),
    valid_isas=(constants.all_compiled_tag,),
)
