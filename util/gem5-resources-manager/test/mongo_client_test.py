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

import json
import unittest
from pathlib import Path
from unittest.mock import patch

import mongomock
from api.mongo_client import (
    DatabaseConnectionError,
    MongoDBClient,
)
from bson import json_util
from pymongo.errors import (
    ConnectionFailure,
    DuplicateKeyError,
)


class TestMongoClient(unittest.TestCase):
    def setUp(self):
        self.collection = mongomock.MongoClient().db.collection
        fixture = Path(__file__).parent / "refs/resources.json"
        self.collection.insert_many(json_util.loads(fixture.read_text()))
        with patch.object(
            MongoDBClient, "_get_database", return_value=self.collection
        ):
            self.mongo_client = MongoDBClient(
                "mongodb://localhost:27017", "test", "test"
            )

    def test_connection_failure(self):
        with patch("api.mongo_client.MongoClient") as connect:
            connect.side_effect = ConnectionFailure()
            with self.assertRaises(DatabaseConnectionError):
                MongoDBClient("mock", "db", "collection")

    def test_missing_database_closes_client(self):
        with patch("api.mongo_client.MongoClient") as connect:
            connect.return_value.list_database_names.return_value = []
            with self.assertRaises(DatabaseConnectionError):
                MongoDBClient("mock", "missing", "collection")
            connect.return_value.close.assert_called_once()

    def test_insert_reports_only_duplicate_errors_as_duplicates(self):
        resource = {"id": "test", "resource_version": "1.0.0"}
        with patch.object(
            self.collection, "update_one", side_effect=DuplicateKeyError("id")
        ):
            self.assertEqual(
                self.mongo_client.insert_resource(resource),
                {"status": "Resource already exists"},
            )
        with patch.object(
            self.collection, "update_one", side_effect=ConnectionFailure()
        ):
            with self.assertRaises(ConnectionFailure):
                self.mongo_client.insert_resource(resource)

    def test_insertResource(self):
        test_resource = {
            "category": "diskimage",
            "id": "test-resource",
            "author": ["test-author"],
            "description": "test-description",
            "license": "test-license",
            "source_url": (
                "https://github.com/gem5/gem5-resources/"
                "tree/develop/src/x86-ubuntu"
            ),
            "tags": ["test-tag", "test-tag2"],
            "example_usage": " test-usage",
            "gem5_versions": [
                "22.1",
            ],
            "resource_version": "1.0.0",
        }
        ret_value = self.mongo_client.insert_resource(test_resource)
        self.assertEqual(ret_value, {"status": "Inserted"})
        self.assertNotIn("_id", test_resource)
        self.assertEqual(
            self.collection.find_one({"id": "test-resource"}, {"_id": 0}),
            test_resource,
        )
        self.collection.delete_one({"id": "test-resource"})

    def test_insertResource_duplicate(self):
        test_resource = {
            "category": "diskimage",
            "id": "test-resource",
            "author": ["test-author"],
            "description": "test-description",
            "license": "test-license",
            "source_url": (
                "https://github.com/gem5/gem5-resources/"
                "tree/develop/src/x86-ubuntu"
            ),
            "tags": ["test-tag", "test-tag2"],
            "example_usage": " test-usage",
            "gem5_versions": [
                "22.1",
            ],
            "resource_version": "1.0.0",
        }
        self.collection.insert_one(test_resource.copy())
        ret_value = self.mongo_client.insert_resource(test_resource)
        self.assertEqual(ret_value, {"status": "Resource already exists"})

    def test_findResource_no_version(self):
        test_resource = {
            "category": "diskimage",
            "id": "test-resource",
            "author": ["test-author"],
            "description": "test-description",
            "license": "test-license",
            "source_url": (
                "https://github.com/gem5/gem5-resources"
                "/tree/develop/src/x86-ubuntu"
            ),
            "tags": ["test-tag", "test-tag2"],
            "example_usage": " test-usage",
            "gem5_versions": [
                "22.1",
            ],
            "resource_version": "1.0.0",
        }
        self.collection.insert_one(test_resource.copy())
        ret_value = self.mongo_client.find_resource({"id": "test-resource"})
        self.assertEqual(ret_value, test_resource)
        self.collection.delete_one({"id": "test-resource"})

    def test_findResource_with_version(self):
        test_resource = {
            "category": "diskimage",
            "id": "test-resource",
            "author": ["test-author"],
            "description": "test-description",
            "license": "test-license",
            "source_url": (
                "https://github.com/gem5/gem5-resources"
                "/tree/develop/src/x86-ubuntu"
            ),
            "tags": ["test-tag", "test-tag2"],
            "example_usage": " test-usage",
            "gem5_versions": [
                "22.1",
            ],
            "resource_version": "1.0.0",
        }
        self.collection.insert_one(test_resource.copy())
        test_resource["resource_version"] = "2.0.0"
        test_resource["description"] = "test-description2"
        self.collection.insert_one(test_resource.copy())
        ret_value = self.mongo_client.find_resource(
            {"id": "test-resource", "resource_version": "2.0.0"}
        )
        self.assertEqual(ret_value, test_resource)

    def test_findResource_not_found(self):
        ret_value = self.mongo_client.find_resource({"id": "test-resource"})
        self.assertEqual(ret_value, {"exists": False})

    def test_deleteResource(self):
        test_resource = {
            "category": "diskimage",
            "id": "test-resource",
            "author": ["test-author"],
            "description": "test-description",
            "license": "test-license",
            "source_url": (
                "https://github.com/gem5/gem5-resources"
                "/tree/develop/src/x86-ubuntu"
            ),
            "tags": ["test-tag", "test-tag2"],
            "example_usage": " test-usage",
            "gem5_versions": [
                "22.1",
            ],
            "resource_version": "1.0.0",
        }
        self.collection.insert_one(test_resource.copy())
        ret_value = self.mongo_client.delete_resource(
            {"id": "test-resource", "resource_version": "1.0.0"}
        )
        self.assertEqual(ret_value, {"status": "Deleted"})

        self.assertEqual(
            json.loads(
                json_util.dumps(self.collection.find({"id": "test-resource"}))
            ),
            [],
        )

    def test_updateResource(self):
        test_resource = {
            "category": "diskimage",
            "id": "test-resource",
            "author": ["test-author"],
            "description": "test-description",
            "license": "test-license",
            "source_url": (
                "https://github.com/gem5/gem5-resources"
                "/tree/develop/src/x86-ubuntu"
            ),
            "tags": ["test-tag", "test-tag2"],
            "example_usage": " test-usage",
            "gem5_versions": [
                "22.1",
            ],
            "resource_version": "1.0.0",
        }
        original_resource = test_resource.copy()
        self.collection.insert_one(test_resource.copy())
        test_resource["author"].append("test-author2")
        test_resource["description"] = "test-description2"
        ret_value = self.mongo_client.update_resource(
            {"original_resource": original_resource, "resource": test_resource}
        )
        self.assertEqual(ret_value, {"status": "Updated"})
        self.assertEqual(
            self.collection.find({"id": "test-resource"}, {"_id": 0})[0],
            test_resource,
        )

    def test_checkResourceExists(self):
        test_resource = {
            "category": "diskimage",
            "id": "test-resource",
            "author": ["test-author"],
            "description": "test-description",
            "license": "test-license",
            "source_url": (
                "https://github.com/gem5/gem5-resources"
                "/tree/develop/src/x86-ubuntu"
            ),
            "tags": ["test-tag", "test-tag2"],
            "example_usage": " test-usage",
            "gem5_versions": [
                "22.1",
            ],
            "resource_version": "1.0.0",
        }
        self.collection.insert_one(test_resource.copy())
        ret_value = self.mongo_client.check_resource_exists(
            {"id": "test-resource", "resource_version": "1.0.0"}
        )
        self.assertEqual(ret_value, {"exists": True})

    def test_checkResourceExists_not_found(self):
        ret_value = self.mongo_client.check_resource_exists(
            {"id": "test-resource", "resource_version": "1.0.0"}
        )
        self.assertEqual(ret_value, {"exists": False})

    def test_getVersion(self):
        test_resource = {
            "category": "diskimage",
            "id": "test-resource",
            "author": ["test-author"],
            "description": "test-description",
            "license": "test-license",
            "source_url": (
                "https://github.com/gem5/gem5-resources"
                "/tree/develop/src/x86-ubuntu"
            ),
            "tags": ["test-tag", "test-tag2"],
            "example_usage": " test-usage",
            "gem5_versions": [
                "22.1",
            ],
            "resource_version": "1.0.0",
        }
        self.collection.insert_one(test_resource.copy())
        test_resource["resource_version"] = "2.0.0"
        test_resource["description"] = "test-description2"
        self.collection.insert_one(test_resource.copy())
        ret_value = self.mongo_client.get_versions({"id": "test-resource"})
        self.assertEqual(
            ret_value,
            [{"resource_version": "2.0.0"}, {"resource_version": "1.0.0"}],
        )
