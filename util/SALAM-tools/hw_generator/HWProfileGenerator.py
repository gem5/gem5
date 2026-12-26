# Copyright (c) 2025-2026 Akanksha Chaudhari, Matt Sinclair
# (University of Wisconsin-Madison)
# All rights reserved.
#
# This file contains code derived from gem5-SALAM:
# https://github.com/TeCSAR-UNCC/gem5-SALAM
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

import argparse
import os

from SALAMGeneratedSources import (
    generate_sources,
    load_generated_sources,
    load_source_config,
    write_content_files,
)


def repo_root():
    """Return the repository root containing this generator script."""
    return os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "..", "..")
    )


def export_hw_sources(config_path, output_dir):
    """Write validated hardware-profile data into ``output_dir``.

    Load the complete profile at ``config_path`` and update changed output
    files. Reject destinations under the repository's ``src`` directory.
    """
    destination = os.path.abspath(output_dir)
    source_root = os.path.join(repo_root(), "src")
    if os.path.commonpath([source_root, destination]) == source_root:
        raise RuntimeError(
            "refusing to write generated SALAM sources under src: "
            + destination
        )
    spec = load_source_config(os.path.abspath(config_path))
    model = load_generated_sources(spec)
    write_content_files(destination, generate_sources(model))


def main():
    """Export the hardware profile selected by the command-line arguments."""
    parser = argparse.ArgumentParser(
        description=(
            "Export generated SALAM profile data to an output directory"
        )
    )
    parser.add_argument(
        "--hw-config",
        type=str,
        required=True,
        help="Complete hardware-profile YAML",
    )
    parser.add_argument(
        "--output-dir",
        type=str,
        required=True,
        help="Directory for generated profile data; not under src/",
    )
    args = parser.parse_args()
    export_hw_sources(args.hw_config, args.output_dir)


if __name__ == "__main__":
    main()
