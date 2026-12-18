# Copyright (c) 2026 The Regents of The University of California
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

"""Generate the parameter and enum files for one SimObject module."""

import argparse
import importlib
from pathlib import Path

import enum_cc
import enum_hh
import sim_object_param_struct_cc
import sim_object_param_struct_hh


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("modpath")
    parser.add_argument("use_python", choices=("True", "False"))
    parser.add_argument("targets", nargs="+", type=Path)
    args = parser.parse_args()

    # gem5py_m5 has already installed the embedded Python importer.
    module = importlib.import_module(args.modpath)
    use_python = args.use_python == "True"

    # SCons supplies each header followed by its corresponding source.
    for header, source in zip(
        args.targets[::2], args.targets[1::2], strict=True
    ):
        obj = getattr(module, header.stem)
        if header.parent.name == "enums":
            enum_hh.write_header_file(obj, str(header))
            enum_cc.write_cc_file(obj, use_python, str(source))
        else:
            sim_object_param_struct_hh.write_header_file(obj, str(header))
            sim_object_param_struct_cc.write_cc_file(
                obj, use_python, str(source)
            )


if __name__ == "__main__":
    main()
