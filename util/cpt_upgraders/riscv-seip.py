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


def upgrader(cpt):
    """
    Split mip.SEIP of RISC-V interrupt controllers into the
    software-writable bit and the external interrupt controller signal.

    Older checkpoints store a single SEIP bit in ip_ulong. Move it to
    external_seip, which the external interrupt controller (e.g. the
    PLIC) drives again on startup, and clear it in ip_ulong.
    """
    import re

    seip_mask = 1 << 9

    for sec in cpt.sections():
        res = re.search(r"(.*processor.*\.core.*)\.interrupts$", sec)
        if not res or cpt.get(res.groups()[0] + ".isa", "isaName") != "riscv":
            continue
        if cpt.has_option(sec, "external_seip"):
            continue

        ip = int(cpt.get(sec, "ip_ulong"))
        cpt.set(sec, "ip_ulong", str(ip & ~seip_mask))
        cpt.set(sec, "external_seip", "true" if ip & seip_mask else "false")
