# Copyright (c) 2026 The gem5 Contributors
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


def upgrader(cpt):
    # Move RISC-V vl and vtype from PCState to the renameable_misc regfile
    # and drop _new_vconf, _vl, and _vtype from PCState.

    import re
    import struct

    for sec in cpt.sections():
        res = re.search(r"(.*processor.*\.core.*)\.xc.*", sec)
        is_riscv = (
            res
            and cpt.has_section(res.groups()[0] + ".isa")
            and cpt.get(res.groups()[0] + ".isa", "isaName", fallback="")
            == "riscv"
        )
        if not is_riscv and not (
            cpt.has_option(sec, "_vl") and cpt.has_option(sec, "_vtype")
        ):
            continue

        vl = int(cpt.get(sec, "_vl", fallback="0"))
        vtype = int(cpt.get(sec, "_vtype", fallback=str(1 << 63)))

        for opt in ("_new_vconf", "_vl", "_vtype"):
            if cpt.has_option(sec, opt):
                cpt.remove_option(sec, opt)

        if not cpt.has_option(sec, "regs.renameable_misc"):
            raw = struct.pack("<10Q", vl, vtype, 0, 0, 0, 0, 0, 0, 0, 0)
            cpt.set(sec, "regs.renameable_misc", " ".join(str(b) for b in raw))
