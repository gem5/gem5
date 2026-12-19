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

# Read the PLIC outputs before riscv-plic-claim drops the queued ones.
fwd_depends = "riscv-plic-claim"


def upgrader(cpt):
    """
    Split mip.SEIP of RISC-V interrupt controllers into the
    software-writable bit and the external interrupt controller signal.

    Older checkpoints store a single SEIP bit in ip_ulong, which cannot
    tell a software-set SEIP from one driven by an interrupt controller.
    Keep the bit in ip_ulong if there is no PLIC or the PLIC was idle
    (see is_plic_idle). Otherwise, move it to external_seip, so mip
    reads the same after the upgrade, and the PLIC drives it again on
    startup. In that ambiguous case, a software-set SEIP is lost once
    the PLIC clears its signal. Without a PLIC, a SEIP driven by another
    controller (e.g. the LupIO PIC) is kept as the software bit.

    The interrupt controller state is saved both in the interrupts
    section and, by BaseCPU, in the xc.<thread id> section of each CPU.
    RISC-V CPUs are identified by their sibling isa section, so this
    works for any CPU path, not only the standard library layout.
    """
    import re

    seip_mask = 1 << 9

    # Nested, since upgrader scripts are run without module globals.
    def is_plic_idle():
        """
        Return whether every PLIC was idle, which is true if there is no
        PLIC.

        The old PLIC posted or cleared SEIP on every output update, so a
        set SEIP can only come from software if every PLIC output had
        priority 0 and no output update was queued (n_outputs, or
        n_inputs once riscv-plic-claim has run).
        """
        for sec in cpt.sections():
            if not cpt.has_option(sec, "output.maxPriority"):
                continue
            priorities = cpt.get(sec, "output.maxPriority").split()
            queued = cpt.get(sec, "n_outputs", fallback=None) or cpt.get(
                sec, "n_inputs", fallback="0"
            )
            if any(map(int, priorities)) or int(queued):
                return False
        return True

    plic_idle = is_plic_idle()

    for sec in cpt.sections():
        res = re.fullmatch(r"(.+)\.(?:interrupts|xc\.\d+)", sec)
        if not res or not cpt.has_option(sec, "ip_ulong"):
            continue
        isa = cpt.get(f"{res[1]}.isa", "isaName", fallback=None)
        if isa != "riscv":
            continue
        if cpt.has_option(sec, "external_seip"):
            continue

        ip = int(cpt.get(sec, "ip_ulong"))
        external = bool(ip & seip_mask) and not plic_idle
        if external:
            ip &= ~seip_mask
        cpt.set(sec, "ip_ulong", str(ip))
        cpt.set(sec, "external_seip", "true" if external else "false")
