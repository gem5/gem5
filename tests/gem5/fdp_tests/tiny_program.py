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


"""Run small x86-64 programs that need no compiler with run.py."""

import os
import runpy
import struct
import sys

import m5

BASE = 0x400000


def write_elf(path, code):
    """A static x86-64 program with one segment that starts with the code."""
    header = struct.pack(
        "<16sHHIQQQIHHHHHH",
        b"\x7fELF\x02\x01\x01",
        2,  # ET_EXEC
        62,  # EM_X86_64
        1,
        BASE + 0x1000,  # entry
        64,  # program headers
        0,
        0,
        64,
        56,
        1,
        0,
        0,
        0,
    )
    segment = struct.pack(
        "<IIQQQQQQ",
        1,  # PT_LOAD
        5,  # readable and executable
        0x1000,
        BASE + 0x1000,
        BASE + 0x1000,
        len(code),
        len(code),
        0x1000,
    )
    with open(path, "wb") as f:
        f.write((header + segment).ljust(0x1000, b"\0") + code)
    os.chmod(path, 0o755)


def run(code, *args):
    """Run the code as a program, with these arguments for run.py."""
    binary = os.path.abspath(os.path.join(m5.options.outdir, "program"))
    write_elf(binary, code)
    sys.argv = ["run.py", "--cpu=X86DerivO3CPU", *args, binary]
    here = os.path.dirname(os.path.abspath(__file__))
    runpy.run_path(os.path.join(here, "run.py"), run_name="__m5_main__")
