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

"""Copy and export MongoDB resource documents without their internal IDs."""

from itertools import islice
from pathlib import Path
from tempfile import NamedTemporaryFile
from textwrap import indent
from uuid import uuid4

from bson import json_util


def get_resources(database, name):
    # MongoDB returns an empty cursor for a misspelled collection name.
    if not database.list_collection_names(filter={"name": name}):
        raise ValueError(f"Source collection {name!r} does not exist")
    return database[name].find({}, {"_id": 0})


def copy_collection(database, source, destination):
    """Publish the copy only after all documents have been written."""
    if not database.write_concern.acknowledged:
        raise ValueError("Copying a collection requires acknowledged writes")
    if database.list_collection_names(filter={"name": destination}):
        raise ValueError(f"Destination collection {destination!r} exists")

    resources = get_resources(database, source)
    staging = database.create_collection(f"gem5_copy_{uuid4().hex}")
    try:
        # Keep native BSON values and bound the number of documents in memory.
        while batch := list(islice(resources, 500)):
            staging.insert_many(batch)
        # A concurrent creator must not lose their collection.
        staging.rename(destination, dropTarget=False)
    except Exception:
        staging.drop()
        raise


def add_version(resources, version, excluded_categories):
    """Yield the full catalog, adding version only to eligible documents."""
    for resource in resources:
        name = resource.get("id", "<unknown>")
        category = resource.get("category")
        if not isinstance(category, str) or not category:
            raise ValueError(f"Resource {name!r} has no valid category")

        if category not in excluded_categories:
            versions = resource.get("gem5_versions")
            if not isinstance(versions, list) or not all(
                isinstance(v, str) for v in versions
            ):
                raise ValueError(
                    f"Resource {name!r} needs a list of strings in "
                    "gem5_versions"
                )
            if version not in versions:
                resource["gem5_versions"] = [*versions, version]
        yield resource


def save_to_json(resources, json_file_name):
    """Replace the output only after the entire cursor has been exported."""
    path = Path(json_file_name)
    temp = NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=path.parent, delete=False
    )
    try:
        with temp:
            temp.write("[")
            for index, resource in enumerate(resources):
                temp.write(",\n" if index else "\n")
                temp.write(indent(json_util.dumps(resource, indent=4), "    "))
            temp.write("\n]\n")
        Path(temp.name).replace(path)
    finally:
        Path(temp.name).unlink(missing_ok=True)
