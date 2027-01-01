# Copyright (c) 2026 Bobby R. Bruce
# SPDX-License-Identifier: BSD-3-Clause

"""Run one self-checking RVV ELF per TestLib suite."""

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


def register_workload(workload, passed):
    gem5_verify_config(
        name=f"{workload}-atomic-bare-metal",
        config=str(here / "configs" / "riscv_baremetal.py"),
        config_args=[
            "--workload",
            workload,
            "1.0.0",
            "--resource-directory",
            str(resource_dir),
            "--cpu=atomic",
            "--max-insts=100000",
        ],
        verifiers=(passed,),
        valid_isas=(constants.all_compiled_tag,),
        valid_variants=(constants.opt_tag,),
        valid_hosts=constants.supported_hosts,
        length=constants.quick_tag,
    )


# List the ACT sources locally so discovery works without a resource client.
tests = (
    "Zve32x-vadd.vi-00",
    "Zve32x-vloxei16.v-00",
    "Zve32x-vlse32.v-00",
    "Zve32x-vlseg2e32.v-00",
    "Zve32x-vlseg2e8.v-00",
    "Zve32x-vlseg2e8ff.v-00",
    "Zve32x-vlsseg2e32.v-00",
    "Zve32x-vluxei16.v-00",
    "Zve32x-vredsum.vs-00",
    "Zve32x-vredsum.vs-01",
    "Zve32x-vsoxei16.v-00",
    "Zve32x-vsse32.v-00",
    "Zve32x-vsseg2e8.v-00",
    "Zve32x-vssseg2e32.v-00",
    "Zve32x-vsuxei16.v-00",
    "Zve64x-vlse64.v-00",
    "Zve64x-vlseg2e64.v-00",
    "Zve64x-vsse64.v-00",
    "Zve64x-vsseg2e64.v-00",
)

for test in tests:
    workload = "riscv-rvv-act-" + test.lower().replace(".", "-") + "-run"
    source = re.escape(f"{test}.S")
    passed = verifier.MatchFileRegex(
        rf'^RVCP-SUMMARY: TEST PASSED - Test File "{source}"$',
        ("system.platform.terminal",),
    )
    register_workload(workload, passed)

# These tests compare scalar data and fault CSRs in their own assembly.
for test in ("masked-index-stride", "segmented-ff"):
    workload = f"riscv-rvv-{test}-run"
    passed = verifier.MatchRegex(
        r"^Exiting @ tick [0-9]+ because semi:ADP_Stopped_ApplicationExit\.$"
    )
    register_workload(workload, passed)
