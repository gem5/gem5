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

import io
import json
import os
import tempfile
import unittest
from contextlib import (
    redirect_stderr,
    redirect_stdout,
)
from pathlib import Path
from unittest.mock import patch

import mongomock
from bson import ObjectId
from gem5_resource_cli import cli


class ResourceCLITest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.path = self.root / "catalog.json"
        self.stdout = io.StringIO()
        self.stderr = io.StringIO()
        self.enterContext(redirect_stdout(self.stdout))
        self.enterContext(redirect_stderr(self.stderr))
        self.enterContext(patch.dict(os.environ, {"MONGO_URI": "mock-uri"}))
        self.enterContext(patch("gem5_resource_cli.load_dotenv"))
        self.mongo = self.enterContext(
            patch(
                "gem5_resource_cli.MongoClient",
                return_value=mongomock.MongoClient(),
            )
        )
        self.collection = self.mongo.return_value.db.resources
        self.args = ["-d", "db", "-c", "resources"]
        self.old = {"id": "kernel", "resource_version": "1.2.0"}
        self.new = {"id": "kernel", "resource_version": "1.10.0"}

    def test_lookup_is_json_and_uses_requested_database(self):
        self.collection.insert_many([self.old.copy(), self.new.copy()])
        cli(self.args + ["get_resource", "-i", "kernel"])
        self.mongo.assert_called_once_with("mock-uri")
        self.assertEqual(
            json.loads(self.stdout.getvalue()), [self.new, self.old]
        )

    def test_lookup_one_version_and_uri_override(self):
        self.collection.insert_one(self.old.copy())
        cli(
            self.args
            + [
                "--uri",
                "override",
                "get_resource",
                "-i",
                "kernel",
                "-v",
                "1.2.0",
            ]
        )
        self.mongo.assert_called_once_with("override")
        self.assertEqual(json.loads(self.stdout.getvalue()), self.old)

    def test_not_found(self):
        with self.assertRaises(SystemExit) as cm:
            cli(self.args + ["get_resource", "-i", "missing"])
        self.assertEqual(cm.exception.code, 1)
        self.assertIn("Resource not found", self.stderr.getvalue())
        self.assertEqual(self.stdout.getvalue(), "")

    def test_missing_file_argument(self):
        with self.assertRaises(SystemExit) as cm:
            cli(self.args + ["restore_backup"])
        self.assertEqual(cm.exception.code, 2)
        self.mongo.assert_not_called()

    def test_invalid_backup_preserves_collection(self):
        self.collection.insert_one(self.old.copy())
        for contents in (
            "{",
            "{}",
            "[]",
            "[{}]",
            json.dumps([self.new, self.new]),
        ):
            with self.subTest(contents=contents):
                self.path.write_text(contents)
                with self.assertRaises(SystemExit):
                    cli(self.args + ["restore_backup", "-f", str(self.path)])
                self.assertEqual(
                    self.collection.find_one({}, {"_id": 0}), self.old
                )
                self.assertEqual(self.stdout.getvalue(), "")

    def test_empty_collection_does_not_overwrite_backup(self):
        self.path.write_text("previous backup")
        with self.assertRaises(SystemExit):
            cli(self.args + ["backup_mongodb", "-f", str(self.path)])
        self.assertEqual(self.path.read_text(), "previous backup")

    def test_bad_catalog_does_not_overwrite_backup(self):
        self.path.write_text("previous backup")
        self.collection.insert_one({"invalid": True})
        with self.assertRaises(SystemExit):
            cli(self.args + ["backup_mongodb", "-f", str(self.path)])
        self.assertEqual(self.path.read_text(), "previous backup")
        self.assertEqual(self.stdout.getvalue(), "")

    # mongomock implements indexes and rename but not collection.options().
    @patch.object(
        mongomock.Collection, "options", create=True, return_value={}
    )
    def test_backup_restore(self, options):
        original = dict(self.old, nested={"value": ObjectId()})
        self.collection.create_index("id", unique=True)
        self.collection.insert_one(original.copy())
        cli(self.args + ["backup_mongodb", "-f", str(self.path)])
        self.collection.replace_one({}, self.new.copy())
        cli(self.args + ["restore_backup", "-f", str(self.path)])
        self.assertEqual(self.collection.find_one({}, {"_id": 0}), original)
        self.assertTrue(self.collection.index_information()["id_1"]["unique"])
        self.assertEqual(
            self.collection.database.list_collection_names(), ["resources"]
        )

    @patch.object(
        mongomock.Collection, "options", create=True, return_value={}
    )
    def test_insert_error_preserves_target_and_cleans_up(self, options):
        self.collection.create_index("id", unique=True)
        self.collection.insert_one(self.old.copy())
        self.path.write_text(json.dumps([self.old, self.new]))
        with self.assertRaises(SystemExit):
            cli(self.args + ["restore_backup", "-f", str(self.path)])
        self.assertEqual(
            self.collection.database.list_collection_names(), ["resources"]
        )
        self.assertEqual(self.collection.find_one({}, {"_id": 0}), self.old)
        self.assertEqual(self.stdout.getvalue(), "")

    @patch("api.create_resources_json.requests.head")
    @patch("api.create_resources_json.requests.get")
    def test_convert_legacy_catalog_without_mongodb(self, get, head):
        schema = {"properties": {"category": {"enum": ["binary"]}}}
        schema_path = self.root / "schema.json"
        schema_path.write_text(json.dumps(schema))
        self.enterContext(
            patch.dict(os.environ, {"GEM5_RESOURCE_SCHEMA": str(schema_path)})
        )
        (self.root / "configs").mkdir()
        (self.root / "configs/example.py").write_text(
            "obtain_resource('demo')"
        )
        (self.root / "tests/gem5").mkdir(parents=True)
        (self.root / "tests/gem5/test.py").write_text('config = "example.py"')
        record = {
            "type": "resource",
            "name": "demo",
            "documentation": "binary",
            "url": "{url_base}/demo",
            "source": "src/demo",
        }
        get.return_value.json.return_value = {
            "url_base": "https://example.org/v22-0",
            "resources": [
                {
                    "type": "group",
                    "contents": [record, dict(record, name="other")],
                }
            ],
        }
        get.return_value.text = (
            "---\nauthor: [Alice, Bob]\ntags: [demo]\n---\n"
        )
        head.return_value.headers = {"content-length": "13"}
        cli(
            [
                "create_resources_json",
                "-v",
                "22.0",
                "-s",
                str(self.root),
                "-o",
                str(self.path),
            ]
        )
        self.mongo.assert_not_called()
        self.assertIn("/v22.0.", get.call_args_list[0].args[0])
        self.assertEqual(get.call_count, 2)
        converted, other = json.loads(self.path.read_text())
        self.assertEqual(converted["url"], "https://example.org/v22-0/demo")
        self.assertEqual(converted["size"], 13)
        self.assertEqual(converted["author"], ["Alice", "Bob"])
        self.assertEqual(converted["tags"], ["demo"])
        self.assertTrue(converted["code_examples"][0]["tested"])
        self.assertTrue(
            converted["code_examples"][0]["example"].endswith(
                "/configs/example.py"
            )
        )
        self.assertEqual(other["code_examples"], [])

    @patch("api.create_resources_json.requests.get")
    @patch("api.create_resources_json.load_schema")
    def test_invalid_conversion_keeps_previous_catalog(self, load, get):
        load.return_value = {"required": ["missing_field"]}
        (self.root / "configs").mkdir()
        (self.root / "tests/gem5").mkdir(parents=True)
        get.return_value.json.return_value = {
            "url_base": "https://example.org/v21-2",
            "resources": [
                {"type": "resource", "name": "demo", "documentation": "binary"}
            ],
        }
        self.path.write_text("previous catalog")
        with self.assertRaises(SystemExit):
            cli(
                [
                    "create_resources_json",
                    "-v",
                    "21.2",
                    "-s",
                    str(self.root),
                    "-o",
                    str(self.path),
                ]
            )
        self.assertIn("/v21.2.", get.call_args.args[0])
        self.assertIn("missing_field", self.stderr.getvalue())
        self.assertEqual(self.path.read_text(), "previous catalog")
        self.assertEqual(self.stdout.getvalue(), "")
        self.mongo.assert_not_called()
