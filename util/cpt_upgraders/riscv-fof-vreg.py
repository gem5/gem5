# Copyright (c) 2026 Google LLC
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

depends = "riscv-dyn-vlen"


def upgrader(cpt):
    """
    Extend RISC-V vector register state for the internal fault-only-first
    status register (vtmp_fof), growing regs.vector from 40 to 41 8192-byte
    registers (327680 -> 335872 bytes).
    """
    import re

    for sec in cpt.sections():
        res = re.fullmatch(r"(.+)\.xc\.(\d+)", sec)
        if not res:
            continue
        cpu, thread = res.groups()
        isa_section = cpu + ".isa"
        if not cpt.has_section(isa_section):
            isa_section += thread
        if cpt.get(isa_section, "isaName", fallback="") != "riscv":
            continue

        target_size = 41 * 8192
        values = cpt.get(sec, "regs.vector").split()
        if len(values) < target_size:
            values.extend(["0"] * (target_size - len(values)))
            cpt.set(sec, "regs.vector", " ".join(values))
