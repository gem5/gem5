#!/usr/bin/env python3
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


"""Exercise MongoDB maintenance operations against an in-memory database."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import mongomock
from bson import (
    ObjectId,
    json_util,
)
from mongodb_helpers.helper import (
    add_version,
    copy_collection,
    get_resources,
    save_to_json,
)
from pymongo.errors import OperationFailure


class HelperTest(unittest.TestCase):
    def setUp(self):
        self.db = mongomock.MongoClient().gem5
        self.resources = self.db.create_collection("resources")

    def test_empty_copy(self):
        copy_collection(self.db, "resources", "copy")
        self.assertIn("copy", self.db.list_collection_names())
        self.assertEqual(self.db.copy.count_documents({}), 0)

    def test_copy_preserves_bson_and_replaces_only_top_level_id(self):
        metadata = {"_id": ObjectId()}
        original_id = self.resources.insert_one(
            {"metadata": metadata}
        ).inserted_id
        copy_collection(self.db, "resources", "copy")
        copied = self.db.copy.find_one()
        self.assertNotEqual(copied["_id"], original_id)
        self.assertEqual(copied["metadata"], metadata)

    def test_missing_source_and_existing_destinations(self):
        self.db.create_collection("copy")
        with self.assertRaisesRegex(ValueError, "does not exist"):
            copy_collection(self.db, "missing", "new")
        for name in ("copy", "resources"):
            with self.assertRaisesRegex(ValueError, "exists"):
                copy_collection(self.db, "resources", name)
        self.assertCountEqual(
            self.db.list_collection_names(), ["resources", "copy"]
        )

    def test_failed_copy_removes_staging_collection(self):
        self.resources.insert_one({"id": "example"})
        with patch.object(
            type(self.resources),
            "insert_many",
            side_effect=OperationFailure("insert failed"),
        ):
            with self.assertRaises(OperationFailure):
                copy_collection(self.db, "resources", "copy")
        self.assertEqual(self.db.list_collection_names(), ["resources"])
        self.assertEqual(self.resources.count_documents({}), 1)

    def test_version_export(self):
        docs = [
            {"category": "kernel", "gem5_versions": ["25.1"]},
            {"category": "kernel", "gem5_versions": ["26.0"]},
            {"category": "disk-image", "gem5_versions": []},
            {"category": "binary", "gem5_versions": []},
        ]
        self.resources.insert_many(docs)
        updated = add_version(
            get_resources(self.db, "resources"),
            "26.0",
            ["disk-image", "binary"],
        )
        with TemporaryDirectory() as directory:
            path = Path(directory) / "catalog.json"
            save_to_json(updated, path)
            exported = json_util.loads(path.read_text())
        self.assertEqual(list(self.resources.find()), docs)
        self.assertEqual(
            [doc["gem5_versions"] for doc in exported],
            [["25.1", "26.0"], ["26.0"], [], []],
        )
        self.assertTrue(all("_id" not in doc for doc in exported))

    def test_failed_export_preserves_existing_file(self):
        docs = [
            {"category": "kernel", "gem5_versions": []},
            {"id": "bad", "category": "kernel", "gem5_versions": "26.0"},
        ]
        with TemporaryDirectory() as directory:
            path = Path(directory) / "catalog.json"
            path.write_text("original")
            with self.assertRaisesRegex(ValueError, "bad.*gem5_versions"):
                save_to_json(add_version(docs, "26.0", []), path)
            self.assertEqual(path.read_text(), "original")
            self.assertEqual(list(path.parent.iterdir()), [path])
