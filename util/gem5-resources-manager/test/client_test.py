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

"""Check the editor's resource operations against both storage backends."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import mongomock
from api.json_client import JSONClient
from api.mongo_client import MongoDBClient


class TestClient(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        catalog = Path(folder.name) / "resources.json"
        catalog.write_text("[]")
        collection = mongomock.MongoClient().db.collection
        with patch.object(
            MongoDBClient, "_get_database", return_value=collection
        ):
            self.clients = (
                JSONClient(catalog),
                MongoDBClient("mock", "db", "collection"),
            )
        self.resource = {"id": "kernel", "resource_version": "1.9.0"}

    def test_latest_version(self):
        newer = dict(self.resource, resource_version="1.10.0")
        for client in self.clients:
            with self.subTest(client=client):
                client.insert_resource(newer)
                client.insert_resource(self.resource)
                self.assertEqual(
                    client.get_versions({"id": "kernel"}),
                    [
                        {"resource_version": "1.10.0"},
                        {"resource_version": "1.9.0"},
                    ],
                )
                for query in (
                    {"id": "kernel"},
                    {"id": "kernel", "resource_version": ""},
                    {"id": "kernel", "resource_version": "Latest"},
                ):
                    self.assertEqual(client.find_resource(query), newer)
                self.assertEqual(
                    client.find_resource(self.resource), self.resource
                )

    def test_edit_preserves_identity(self):
        for client in self.clients:
            with self.subTest(client=client):
                client.insert_resource(self.resource)
                for change in ({"id": "changed"}, {"resource_version": "2"}):
                    result = client.update_resource(
                        {
                            "original_resource": self.resource,
                            "resource": dict(self.resource, **change),
                        }
                    )
                    self.assertEqual(
                        result,
                        {"status": "Cannot change resource id or version"},
                    )
                self.assertEqual(
                    client.find_resource(self.resource), self.resource
                )

    def test_missing_resource(self):
        for client in self.clients:
            with self.subTest(client=client):
                missing = {"status": "Resource does not exist"}
                self.assertEqual(
                    client.delete_resource(self.resource), missing
                )
                self.assertEqual(
                    client.update_resource(
                        {
                            "original_resource": self.resource,
                            "resource": dict(self.resource, description="new"),
                        }
                    ),
                    missing,
                )
                self.assertEqual(client.get_versions(self.resource), [])

    def test_undo_preserves_an_external_change(self):
        for client in self.clients:
            with self.subTest(client=client):
                client.insert_resource(self.resource)
                client._add_to_stack(
                    {"operation": "insert", "resource": self.resource}
                )
                changed = dict(self.resource, description="edited elsewhere")
                client.update_resource(
                    {"original_resource": self.resource, "resource": changed}
                )
                self.assertEqual(
                    client.undo_operation(), {"status": "Resource changed"}
                )
                self.assertEqual(client.find_resource(self.resource), changed)

    def test_failed_undo_redo_can_be_retried(self):
        for client in self.clients:
            with self.subTest(client=client):
                client.insert_resource(self.resource)
                client._add_to_stack(
                    {"operation": "insert", "resource": self.resource}
                )
                # Another edit removes the resource before the undo.
                client.delete_resource(self.resource)
                self.assertEqual(
                    client.undo_operation(),
                    {"status": "Resource does not exist"},
                )
                client.insert_resource(self.resource)
                self.assertEqual(client.undo_operation(), {"status": "Undone"})

                # A conflicting insert must not be overwritten by the redo.
                other = dict(self.resource, description="other")
                client.insert_resource(other)
                self.assertEqual(
                    client.redo_operation(),
                    {"status": "Resource already exists"},
                )
                self.assertEqual(client.find_resource(self.resource), other)
                client.delete_resource(other)
                self.assertEqual(client.redo_operation(), {"status": "Redone"})
                self.assertEqual(
                    client.find_resource(self.resource), self.resource
                )
