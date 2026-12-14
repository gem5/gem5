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
    Update RISC-V PLIC checkpoints to the input-queue, per-source claim
    and level-sensitive gateway model.

    The PLIC used to delay its output by output_latency and track one
    claimed interrupt per context (lastID). It now delays interrupt
    source inputs, tracks claimed interrupts per source in a bitmask
    (claimedInt), and tracks the level of each source (srcLevel).

    - Convert each non-zero lastID entry to a bit in claimedInt.
    - Set srcLevel from the pending bits: the old model cleared a
      pending bit when its source was cleared, so a set pending bit
      means the source is still asserted.
    - Clear the pending bit, pendingPriority and effPriority of claimed
      sources. The gateway now holds such a request, and forwards it
      on completion if the source is still asserted.
    - Drop the queued outputs (n_outputs and output_*) and start with
      an empty input queue (n_inputs = 0). The PLIC recomputes its
      output from the restored state on startup.
    """
    import re

    for sec in cpt.sections():
        if not (
            cpt.has_option(sec, "lastID") and cpt.has_option(sec, "n_outputs")
        ):
            continue

        n_src32 = sum(
            1 for key in cpt.options(sec) if re.fullmatch(r"pending\d+", key)
        )
        claimed = [0] * n_src32
        for src_id in map(int, cpt.get(sec, "lastID").split()):
            if src_id:
                claimed[src_id >> 5] |= 1 << (src_id & 0x1F)
        cpt.set(sec, "claimedInt", " ".join(str(x) for x in claimed))
        for key in cpt.options(sec):
            if re.fullmatch(r"effPriority\d+|pendingPriority", key):
                priorities = list(map(int, cpt.get(sec, key).split()))
                for src_id in range(len(priorities)):
                    if claimed[src_id >> 5] & (1 << (src_id & 0x1F)):
                        priorities[src_id] = 0
                cpt.set(sec, key, " ".join(map(str, priorities)))
        cpt.remove_option(sec, "lastID")

        level = []
        for i in range(n_src32):
            pending = int(cpt.get(sec, f"pending{i}"))
            level.append(pending)
            cpt.set(sec, f"pending{i}", str(pending & ~claimed[i]))
        cpt.set(sec, "srcLevel", " ".join(str(x) for x in level))

        for i in range(int(cpt.get(sec, "n_outputs"))):
            for key in ("output_tick", "output_id", "output_pri"):
                cpt.remove_option(sec, f"{key}{i}")
        cpt.remove_option(sec, "n_outputs")
        cpt.set(sec, "n_inputs", "0")
