#!/usr/bin/env python3
# Copyright (c) 2023 The Regents of the University of California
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

"""Export an updated resource catalog to JSON without changing MongoDB."""

import argparse

from helper import (
    add_version,
    get_resources,
    save_to_json,
)
from pymongo import MongoClient
from pymongo.errors import PyMongoError


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uri", required=True, help="MongoDB URI")
    parser.add_argument("--db", default="gem5-vision", help="Database")
    parser.add_argument(
        "--collection", default="resources", help="Source collection"
    )
    parser.add_argument("--version", required=True, help="gem5 version to add")
    parser.add_argument(
        "--category",
        action="append",
        default=[],
        help="Leave this category unchanged (repeatable)",
    )
    parser.add_argument(
        "--outfile",
        default="resources_update_gem5_versions.json",
        help="Output JSON file",
    )
    args = parser.parse_args()
    if not args.version.strip():
        parser.error("--version must not be empty")

    try:
        with MongoClient(args.uri) as client:
            resources = get_resources(client[args.db], args.collection)
            updated = add_version(resources, args.version, args.category)
            save_to_json(updated, args.outfile)
    except (OSError, PyMongoError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
