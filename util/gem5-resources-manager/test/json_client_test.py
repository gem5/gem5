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
from shutil import copyfile
from tempfile import TemporaryDirectory
from unittest.mock import patch

from api.json_client import (
    JSONClient,
    validate_catalog,
)


class TestJson(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.catalog = Path(folder.name) / "resources.json"
        copyfile(Path(__file__).parent / "refs/resources.json", self.catalog)
        self.original_json = json.loads(self.catalog.read_text())
        self.json_client = JSONClient(self.catalog)

    def test_invalid_catalog(self):
        key = {"id": "test", "resource_version": "1.0.0"}
        for resources in (
            {},
            [1],
            [{}],
            [{"id": "test"}],
            [dict(key, id=" ")],
            [dict(key, resource_version=1)],
            [dict(key, resource_version="Latest")],
            [key, dict(key, description="duplicate")],
        ):
            with self.subTest(resources=resources):
                with self.assertRaises(ValueError):
                    validate_catalog(resources)

    def test_failed_write_preserves_file_and_memory(self):
        original = self.catalog.read_bytes()
        with patch.object(Path, "replace", side_effect=OSError("failed")):
            with self.assertRaises(OSError):
                self.json_client.delete_resource(self.original_json[0])
        self.assertEqual(self.catalog.read_bytes(), original)
        self.assertEqual(self.json_client.resources, self.original_json)
        self.assertEqual(list(self.catalog.parent.iterdir()), [self.catalog])

    def test_find_returns_independent_copy(self):
        query = {"id": "kernel-example"}
        resource = self.json_client.find_resource(query)
        resource["gem5_versions"].append("99.9")
        self.assertNotEqual(self.json_client.find_resource(query), resource)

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
        response = self.json_client.insert_resource(test_resource)
        self.assertEqual(response, {"status": "Inserted"})
        json_data = json.loads(self.catalog.read_text())
        self.assertNotEqual(json_data, self.original_json)
        self.assertIn(test_resource, json_data)

    def test_insertResource_duplicate(self):
        test_resource = {
            "category": "diskimage",
            "id": "disk-image-example",
            "description": "disk-image documentation.",
            "architecture": "X86",
            "is_zipped": True,
            "md5sum": "90e363abf0ddf22eefa2c7c5c9391c49",
            "url": (
                "http://dist.gem5.org/dist/develop/images"
                "/x86/ubuntu-18-04/x86-ubuntu.img.gz"
            ),
            "source": "src/x86-ubuntu",
            "root_partition": "1",
            "resource_version": "1.0.0",
            "gem5_versions": ["23.0"],
        }
        response = self.json_client.insert_resource(test_resource)
        self.assertEqual(response, {"status": "Resource already exists"})

    def test_find_no_version(self):
        expected_response = {
            "category": "diskimage",
            "id": "disk-image-example",
            "description": "disk-image documentation.",
            "architecture": "X86",
            "is_zipped": True,
            "md5sum": "90e363abf0ddf22eefa2c7c5c9391c49",
            "url": (
                "http://dist.gem5.org/dist/develop/images"
                "/x86/ubuntu-18-04/x86-ubuntu.img.gz"
            ),
            "source": "src/x86-ubuntu",
            "root_partition": "1",
            "resource_version": "1.0.0",
            "gem5_versions": ["23.0"],
        }
        response = self.json_client.find_resource(
            {"id": expected_response["id"]}
        )
        self.assertEqual(response, expected_response)

    def test_find_with_version(self):
        expected_response = {
            "category": "kernel",
            "id": "kernel-example",
            "description": "kernel-example documentation.",
            "architecture": "RISCV",
            "is_zipped": False,
            "md5sum": "60a53c7d47d7057436bf4b9df707a841",
            "url": (
                "http://dist.gem5.org/dist/develop"
                "/kernels/x86/static/vmlinux-5.4.49"
            ),
            "source": "src/linux-kernel",
            "resource_version": "1.0.0",
            "gem5_versions": ["23.0"],
        }
        response = self.json_client.find_resource(
            {
                "id": expected_response["id"],
                "resource_version": expected_response["resource_version"],
            }
        )
        self.assertEqual(response, expected_response)

    def test_find_not_found(self):
        response = self.json_client.find_resource({"id": "not-found"})
        self.assertEqual(response, {"exists": False})

    def test_deleteResource(self):
        deleted_resource = {
            "category": "diskimage",
            "id": "disk-image-example",
            "description": "disk-image documentation.",
            "architecture": "X86",
            "is_zipped": True,
            "md5sum": "90e363abf0ddf22eefa2c7c5c9391c49",
            "url": (
                "http://dist.gem5.org/dist/develop/"
                "images/x86/ubuntu-18-04/x86-ubuntu.img.gz"
            ),
            "source": "src/x86-ubuntu",
            "root_partition": "1",
            "resource_version": "1.0.0",
            "gem5_versions": ["23.0"],
        }
        response = self.json_client.delete_resource(
            {
                "id": deleted_resource["id"],
                "resource_version": deleted_resource["resource_version"],
            }
        )
        self.assertEqual(response, {"status": "Deleted"})
        json_data = json.loads(self.catalog.read_text())
        self.assertNotEqual(json_data, self.original_json)
        self.assertNotIn(deleted_resource, json_data)

    def test_updateResource(self):
        updated_resource = {
            "category": "diskimage",
            "id": "disk-image-example",
            "description": "disk-image documentation.",
            "architecture": "X86",
            "is_zipped": True,
            "md5sum": "90e363abf0ddf22eefa2c7c5c9391c49",
            "url": (
                "http://dist.gem5.org/dist/develop/images"
                "/x86/ubuntu-18-04/x86-ubuntu.img.gz"
            ),
            "source": "src/x86-ubuntu",
            "root_partition": "1",
            "resource_version": "1.0.0",
            "gem5_versions": ["23.0"],
        }
        original_resource = {
            "category": "diskimage",
            "id": "disk-image-example",
            "description": "disk-image documentation.",
            "architecture": "X86",
            "is_zipped": True,
            "md5sum": "90e363abf0ddf22eefa2c7c5c9391c49",
            "url": (
                "http://dist.gem5.org/dist/develop/"
                "images/x86/ubuntu-18-04/x86-ubuntu.img.gz"
            ),
            "source": "src/x86-ubuntu",
            "root_partition": "1",
            "resource_version": "1.0.0",
            "gem5_versions": ["23.0"],
        }
        updated_resource["description"] = "New description"
        response = self.json_client.update_resource(
            {
                "original_resource": original_resource,
                "resource": updated_resource,
            }
        )
        self.assertEqual(response, {"status": "Updated"})
        json_data = json.loads(self.catalog.read_text())
        self.assertNotEqual(json_data, self.original_json)
        self.assertEqual(
            json_data[self.original_json.index(original_resource)],
            updated_resource,
        )

    def test_getVersions(self):
        resource_id = "kernel-example"
        response = self.json_client.get_versions({"id": resource_id})
        self.assertEqual(
            response,
            [{"resource_version": "2.0.0"}, {"resource_version": "1.0.0"}],
        )

    def test_checkResourceExists_True(self):
        resource_id = "kernel-example"
        resource_version = "1.0.0"
        response = self.json_client.check_resource_exists(
            {"id": resource_id, "resource_version": resource_version}
        )
        self.assertEqual(response, {"exists": True})

    def test_checkResourceExists_False(self):
        resource_id = "kernel-example"
        resource_version = "3.0.0"
        response = self.json_client.check_resource_exists(
            {"id": resource_id, "resource_version": resource_version}
        )
        self.assertEqual(response, {"exists": False})
