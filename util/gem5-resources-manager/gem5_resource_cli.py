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

import argparse
import json
import os
from pathlib import Path
from uuid import uuid4

from api.client import version_key
from api.create_resources_json import ResourceJsonCreator
from api.json_client import (
    validate_catalog,
    write_catalog,
)
from bson import json_util
from bson.errors import BSONError
from dotenv import load_dotenv
from pymongo import MongoClient
from pymongo.errors import PyMongoError


def get_resource(args, collection):
    """Write one version or all matching versions as JSON."""
    query = {"id": args.id}
    if args.version:
        query["resource_version"] = args.version
        result = collection.find_one(query, {"_id": 0})
    else:
        result = sorted(
            collection.find(query, {"_id": 0}), key=version_key, reverse=True
        )
    if not result:
        raise ValueError(f"Resource not found: {args.id}")
    print(json_util.dumps(result, indent=4))


def backup_mongodb(args, collection):
    """Keep the previous backup if reading or writing this one fails."""
    documents = list(collection.find({}, {"_id": 0}))
    if not documents:
        raise ValueError(f"No resources found in {collection.full_name}")
    resources = json.loads(json_util.dumps(documents))
    write_catalog(args.file, resources)
    print(f"Backed up {len(resources)} resources to {args.file}")


def restore_backup(args, collection):
    """Validate and stage the entire catalog before replacing the target."""
    resources = json_util.loads(args.file.read_text(encoding="utf-8"))
    validate_catalog(resources)
    if not resources:
        raise ValueError("Refusing to replace a collection with an empty file")
    if not collection.write_concern.acknowledged:
        raise ValueError("Restoring a backup requires acknowledged writes")

    database = collection.database
    options = collection.options()
    if any(key in options for key in ("capped", "timeseries", "viewOn")):
        raise ValueError("Only regular resource collections can be restored")
    staging = database.create_collection(
        f"gem5_restore_{uuid4().hex}", **options
    )
    try:
        # A rename also replaces the target's indexes. Rebuild them first
        # so unique constraints apply before making the new data visible.
        for name, index in collection.index_information().items():
            if name == "_id_":
                continue
            keys = index.pop("key")
            index.pop("v", None)
            index.pop("ns", None)
            staging.create_index(keys, name=name, **index)
        staging.insert_many(resources)
        staging.rename(collection.name, dropTarget=True)
    except Exception:
        staging.drop()
        raise
    print(f"Restored {len(resources)} resources to {collection.full_name}")


def cli(argv=None):
    parser = argparse.ArgumentParser(
        description="Manage gem5 resource catalogs.",
    )
    parser.add_argument(
        "-u", "--uri", help="MongoDB URI. Defaults to MONGO_URI."
    )
    parser.add_argument(
        "-d",
        "--database",
        default="gem5-vision",
        help="MongoDB database (default: %(default)s).",
    )
    parser.add_argument(
        "-c",
        "--collection",
        default="versions_test",
        help="MongoDB collection (default: %(default)s).",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    get = commands.add_parser("get_resource", help="Look up a resource.")
    get.add_argument("-i", "--id", required=True, help="Resource ID.")
    get.add_argument("-v", "--version", help="Fetch only this version.")
    get.set_defaults(func=get_resource)

    backup = commands.add_parser(
        "backup_mongodb", help="Export resource metadata to a JSON file."
    )
    backup.add_argument("-f", "--file", type=Path, required=True)
    backup.set_defaults(func=backup_mongodb)

    restore = commands.add_parser(
        "restore_backup", help="Replace the collection with a JSON backup."
    )
    restore.add_argument("-f", "--file", type=Path, required=True)
    restore.set_defaults(func=restore_backup)

    convert = commands.add_parser(
        "create_resources_json",
        help="Convert a legacy gem5-resources catalog to a flat JSON file.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    convert.add_argument(
        "-v",
        "--version",
        choices=ResourceJsonCreator.refs,
        default="dev",
        help="Legacy catalog version.",
    )
    convert.add_argument(
        "-o",
        "--output",
        type=Path,
        default=Path("resources.json"),
        help="Destination file.",
    )
    convert.add_argument(
        "-s",
        "--source",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="Path to the gem5 source tree.",
    )
    args = parser.parse_args(argv)
    try:
        if args.command == "create_resources_json":
            ResourceJsonCreator().create_json(
                args.version, args.source, args.output
            )
            print(f"Created {args.output}")
            return

        load_dotenv()
        uri = args.uri or os.getenv("MONGO_URI")
        if not uri:
            parser.error("Set MONGO_URI or pass --uri for MongoDB commands")
        with MongoClient(uri) as client:
            args.func(args, client[args.database][args.collection])
    except (BSONError, OSError, PyMongoError, ValueError) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")


if __name__ == "__main__":
    cli()
