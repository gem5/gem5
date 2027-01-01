# Copyright (c) 2026 The Regents of the University of California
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

import re
from pathlib import Path

from testlib import (
    config,
    constants,
    gem5_verify_config,
    verifier,
)

here = Path(__file__).parent
resource_dir = config.bin_path or here.parent / "resources"

# Pin the workload IDs and versions here so discovery works offline.
atomic_only = (
    ("riscv-mmu-act-sv-hsm-sv39x4-guest-faults-vs-run", "1.0.0"),
    ("riscv-mmu-act-sv-h-sv39x4-g-pte-run", "1.0.0"),
    ("riscv-mmu-act-sv-h-sv39x4-gpa-width-run", "1.0.0"),
    ("riscv-mmu-act-sv-h-sv39x4-implicit-run", "1.0.0"),
    ("riscv-mmu-act-sv-h-sv39x4-two-stage-vs-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-invalid-pte-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-misaligned-page-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-mstatus-mxr-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-mstatus-mxr-umode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-nleaf-pte-dau-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-pte-reserved-rwx-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-spage-access-umode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-spage-mstatus-sum-set-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-svnapot-not-supported-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-upage-mstatus-sum-set-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv39-upage-mstatus-sum-unset-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv48-invalid-pte-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv48-misaligned-page-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv48-mstatus-mxr-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv57-invalid-pte-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv57-misaligned-page-smode-run", "1.0.0"),
    ("riscv-mmu-act-sv-sv57-mstatus-mxr-smode-run", "1.0.0"),
    ("riscv-mmu-act-svadu-h-sv39x4-g-adue-run", "1.0.0"),
    ("riscv-mmu-act-svadu-h-sv39x4-implicit-adue-run", "1.0.0"),
    ("riscv-mmu-act-svnapot-sv39-svnapot-smode-run", "1.0.0"),
    ("riscv-mmu-act-svnapot-sv39-svnapot-umode-run", "1.0.0"),
    ("riscv-mmu-act-svnapot-sv39-svnapot-reserved-enc-smode-run", "1.0.0"),
    ("riscv-mmu-act-svnapot-sv39-svnapot-reserved-enc-umode-run", "1.0.0"),
)

svadu = ("riscv-mmu-act-svadu-sv39-svadu-smode-run", "1.0.0")

# Exercise both synchronous and asynchronous A/D and PMP handling.
atomic_and_timing = (
    ("riscv-mmu-act-pmp-sv-sv39-pmp-on-pte-smode-run", "1.0.0"),
    ("riscv-mmu-act-pmp-sv-sv39-pmp-on-pte-umode-run", "1.0.0"),
    ("riscv-mmu-act-svade-sv39-svade-smode-run", "1.0.0"),
    svadu,
    ("riscv-mmu-act-svadu-sv39-svadu-fault-smode-run", "1.0.0"),
)


def register_test(cpu, workload_id, version, passed):
    gem5_verify_config(
        name=f"{workload_id}-{cpu}-bare-metal",
        verifiers=(passed,),
        fixtures=(),
        config=str(here / "configs" / "riscv_baremetal.py"),
        config_args=[
            "--workload",
            workload_id,
            version,
            "--resource-directory",
            str(resource_dir),
            f"--cpu={cpu}",
            "--max-insts=100000",
        ],
        valid_isas=(constants.all_compiled_tag,),
        valid_hosts=constants.supported_hosts,
        length=constants.quick_tag,
    )


for cpu, workloads in (
    ("atomic", atomic_only + atomic_and_timing),
    ("timing", atomic_and_timing),
    # Svadu stores and loads the same physical word through two mappings.
    ("o3", (svadu,)),
):
    for workload_id, version in workloads:
        # ACT prints the mixed-case source name with underscores.
        name = workload_id.removeprefix("riscv-mmu-act-").removesuffix("-run")
        source = re.escape(name.replace("-", "_"))
        passed = verifier.MatchFileRegex(
            rf'^RVCP-SUMMARY: TEST PASSED - Test File "(?i:{source})-00\.S"$',
            ("system.platform.terminal",),
        )
        register_test(cpu, workload_id, version, passed)


# The ELFs check the loaded data. Check the LSQ counters too so a load
# that simply waits for memory cannot silently bypass the intended path.
for workload_id, version, stat in (
    ("riscv-o3-split-replay-run", "1.0.0", r"memOrderViolation\s+[1-9]\d*"),
    ("riscv-o3-split-forward-run", "1.0.0", r"forwLoads\s+2"),
):
    passed = verifier.MatchFileRegex(
        rf"^system\.cpu\.lsq0\.{stat}\s", ("stats.txt",)
    )
    register_test("o3", workload_id, version, passed)
