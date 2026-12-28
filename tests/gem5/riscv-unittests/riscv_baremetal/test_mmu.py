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

# Enumerate the scalar ACT groups independently of the resource cache.
# Missing binaries must fail their tests even on a clean CI machine.
cases = (
    "PMP_Sv_sv39_pmp_on_pte_Smode",
    "PMP_Sv_sv39_pmp_on_pte_Umode",
    "Sv_HSm_sv39x4_guest_faults_vs",
    "Sv_H_sv39x4_g_pte",
    "Sv_H_sv39x4_gpa_width",
    "Sv_H_sv39x4_implicit",
    "Sv_H_sv39x4_two_stage_vs",
    "Sv_sv39_invalid_pte_Smode",
    "Sv_sv39_misaligned_page_Smode",
    "Sv_sv39_mstatus_mxr_Smode",
    "Sv_sv39_mstatus_mxr_Umode",
    "Sv_sv39_nleaf_pte_DAU_Smode",
    "Sv_sv39_pte_reserved_rwx_Smode",
    "Sv_sv39_spage_access_Umode",
    "Sv_sv39_spage_mstatus_sum_set_Smode",
    "Sv_sv39_svnapot_not_supported_Smode",
    "Sv_sv39_upage_mstatus_sum_set_Smode",
    "Sv_sv39_upage_mstatus_sum_unset_Smode",
    "Sv_sv48_invalid_pte_Smode",
    "Sv_sv48_misaligned_page_Smode",
    "Sv_sv48_mstatus_mxr_Smode",
    "Sv_sv57_invalid_pte_Smode",
    "Sv_sv57_misaligned_page_Smode",
    "Sv_sv57_mstatus_mxr_Smode",
    "Svade_sv39_Svade_Smode",
    "Svadu_H_sv39x4_g_adue",
    "Svadu_H_sv39x4_implicit_adue",
    "Svadu_sv39_Svadu_Smode",
    "Svadu_sv39_Svadu_fault_Smode",
    "Svnapot_sv39_Svnapot_Smode",
    "Svnapot_sv39_Svnapot_Umode",
    "Svnapot_sv39_Svnapot_reserved_enc_Smode",
    "Svnapot_sv39_Svnapot_reserved_enc_Umode",
)

for group in cases:
    slug = group.lower().replace("_", "-")
    stem = f"{group}-00"
    # Exercise synchronous and asynchronous A/D and PMP handling.
    # The H extension currently only supports atomic walks.
    cpus = ("atomic",)
    if group.startswith(("Svade_sv39_", "Svadu_sv39_", "PMP_Sv_")):
        cpus = ("atomic", "timing")
    for cpu in cpus:
        passed = verifier.MatchFileRegex(
            rf'^RVCP-SUMMARY: TEST PASSED - Test File "{re.escape(stem)}\.S"$',
            ("system.platform.terminal",),
        )
        gem5_verify_config(
            name=f"riscv-mmu-{group}-{cpu}-bare-metal",
            verifiers=(passed,),
            fixtures=(),
            config=str(here / "configs" / "riscv_baremetal.py"),
            config_args=[
                "--workload",
                f"riscv-mmu-act-{slug}-run",
                "--resource-directory",
                str(resource_dir),
                f"--cpu={cpu}",
                "--max-insts=100000",
            ],
            valid_isas=(constants.all_compiled_tag,),
            valid_hosts=constants.supported_hosts,
            length=constants.quick_tag,
        )
