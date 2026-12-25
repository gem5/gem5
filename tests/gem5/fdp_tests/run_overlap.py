# Copyright (c) 2026 Arin Paliwal
# All rights reserved.
#
# This work was supported by funding from Arm through the CASCADE Research
# Centre, Department of Computer Science and Technology, University of
# Cambridge.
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


"""Run into an instruction that has a known branch inside it.

The program first jumps to the second byte of a 5-byte mov. The immediate
of the mov is a jump there, so the BTB learns a branch at that address. Then
the program reaches the mov itself, from code that is as long as a fetch
target. That fetch target ends with the first byte of the mov, and the next
one consists of the jump alone. The PC after the mov is outside of it.
"""

import struct

from tiny_program import run

FETCH_TARGET_WIDTH = 32  # as in run.py


def program():
    """The code of the program. Jumps are given as (opcode, label)."""
    items = [
        b"\xb9" + struct.pack("<I", 100),  # mov ecx, 100
        "loop",
        (b"\xe9", "inside"),  # jmp inside
        "align",
        "victim",
        b"\x90" * FETCH_TARGET_WIDTH,  # nop
        b"\xb8",  # mov eax, imm32 ...
        "inside",
        (b"\xeb", "trained"),  # ... whose immediate is a short jmp
        b"\x90\x90",
        (b"\xe9", "next"),  # jmp next
        "trained",
        (b"\xe9", "victim"),  # jmp victim
        "next",
        b"\xff\xc9",  # dec ecx
        (b"\x0f\x85", "loop"),  # jnz loop
        b"\xb8" + struct.pack("<I", 60),  # mov eax, 60 (exit)
        b"\x31\xff\x0f\x05",  # xor edi, edi; syscall
    ]
    labels = {}
    for _ in range(2):  # the second time, all labels are known
        code = b""
        for item in items:
            if item == "align":
                code += b"\xcc" * (-len(code) % 64)
            elif isinstance(item, str):
                labels[item] = len(code)
            elif isinstance(item, tuple):
                opcode, label = item
                size = 1 if opcode == b"\xeb" else 4
                end = len(code) + len(opcode) + size
                offset = labels.get(label, end) - end
                code += opcode + offset.to_bytes(size, "little", signed=True)
            else:
                code += item
    return code


run(program())
