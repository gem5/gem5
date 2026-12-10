# Copyright (c) 2021-2025 The Regents of the University of California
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

from testlib import *

hello_verifier = verifier.MatchRegex(re.compile(r"Hello world!"))


gem5_verify_config(
    name=f"test-config-neoverse-arm-hello",
    verifiers=(hello_verifier,),
    config=joinpath(
        config.base_dir, "configs", "example", "arm", "fdp_neoverse_v2.py"
    ),
    config_args=[f"--workload=hello"],
    valid_isas=(constants.all_compiled_tag,),
    valid_hosts=constants.supported_hosts,
    fixtures=(),
    length=constants.quick_tag,
)

# Boots Ubuntu 24.04 on one Neoverse V2 core. The config prints "Third exit"
# at the last exit, after `after_boot.sh` has run.
ubuntu_boot_verifier = verifier.MatchRegex(
    re.compile(r"Third exit: Exit Handler AfterBootScriptExitHandler called")
)

gem5_verify_config(
    name="test-config-neoverse-v2-arm-ubuntu-24.04-boot",
    verifiers=(ubuntu_boot_verifier,),
    config=joinpath(
        config.base_dir, "configs", "example", "arm", "neoverse-fs.py"
    ),
    config_args=[],
    valid_isas=(constants.all_compiled_tag,),
    valid_hosts=constants.supported_hosts,
    fixtures=(),
    length=constants.long_tag,
)
