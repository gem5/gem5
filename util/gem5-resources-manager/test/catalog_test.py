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

"""Regression tests for catalog uploads, revisions and schema loading."""

import io
import json
import os
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import requests
import server

SCHEMA = Path(__file__).parent / "refs/schema.json"


class CatalogTest(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.pending = self.root / ".tmp"
        self.pending.mkdir()
        self.enterContext(patch.object(server, "UPLOAD_FOLDER", self.root))
        self.enterContext(
            patch.object(server, "TEMP_UPLOAD_FOLDER", self.pending)
        )
        self.enterContext(patch.dict(server.databases, clear=True))
        self.enterContext(patch.dict(server.pending_uploads, clear=True))
        self.enterContext(
            patch.dict(os.environ, {"GEM5_RESOURCE_SCHEMA": str(SCHEMA)})
        )
        server.get_schema.cache_clear()
        self.addCleanup(server.get_schema.cache_clear)
        self.client = server.app.test_client()
        self.name = "local.v1.json"
        self.path = self.root / self.name
        self.resource = self.client.post(
            "/keys", json={"category": "disk-image", "id": "example"}
        ).json

    def upload(self, resources):
        data = io.BytesIO(json.dumps(resources).encode())
        return self.client.post(
            "/validateJSON", data={"file": (data, self.name)}
        )

    def resolve(self, conflict, resolution, filename=""):
        return self.client.post(
            "/resolveConflict",
            data={
                "conflict": conflict,
                "resolution": resolution,
                "filename": filename,
            },
        )

    def edit(self, operation, **kwargs):
        return self.client.post(
            "/" + operation, json={"alias": self.name, **kwargs}
        )

    def test_upload_validates_before_writing(self):
        for data in ({}, [{}], [self.resource, self.resource]):
            self.assertEqual(self.upload(data).status_code, 400)
            self.assertFalse(self.path.exists())
        self.assertEqual(self.upload([]).status_code, 302)
        self.assertEqual(self.upload({}).status_code, 400)
        self.assertEqual(json.loads(self.path.read_text()), [])
        self.assertEqual(list(self.pending.iterdir()), [])

    @patch("server.download_catalog", return_value=b"[]")
    def test_remote_and_local_conflicts_are_independent(self, download):
        self.path.write_text("[]")
        first = self.upload([self.resource])
        self.assertEqual(first.status_code, 409)
        second = self.client.get(
            "/validateJSON",
            query_string={"q": "https://example.org", "filename": self.name},
        )
        self.assertEqual(second.status_code, 409)
        self.assertEqual(second.json["filename"], self.name)
        token = second.json["conflict"]
        self.assertNotEqual(token, first.json["conflict"])
        self.assertEqual(
            self.resolve(token, "newFilename", self.name).status_code, 409
        )
        self.assertEqual(
            self.resolve(token, "newFilename", "renamed.json").status_code,
            302,
        )
        self.assertEqual(
            json.loads((self.root / "renamed.json").read_text()), []
        )
        self.assertEqual(
            self.resolve(first.json["conflict"], "overwrite").status_code,
            302,
        )
        self.assertEqual(json.loads(self.path.read_text()), [self.resource])
        self.assertEqual(list(self.pending.iterdir()), [])
        self.assertEqual(self.resolve(token, "clearInput").status_code, 404)

    def test_conflict_belongs_to_uploading_browser(self):
        self.path.write_text("[]")
        token = self.upload([]).json["conflict"]
        other = server.app.test_client()
        response = other.post(
            "/resolveConflict",
            data={"conflict": token, "resolution": "overwrite"},
        )
        self.assertEqual(response.status_code, 404)
        self.assertEqual(self.resolve(token, "clearInput").status_code, 204)

    def test_browsers_share_an_open_json_catalog(self):
        self.assertEqual(self.upload([]).status_code, 302)
        other = server.app.test_client()
        self.assertEqual(
            other.get(
                "/existingJSON", query_string={"filename": self.name}
            ).status_code,
            302,
        )
        self.assertEqual(
            self.edit("insert", resource=self.resource).status_code, 200
        )
        self.assertEqual(
            other.post(
                "/find", json={"alias": self.name, "id": "example"}
            ).json,
            self.resource,
        )
        conflict = self.upload([]).json["conflict"]
        self.assertEqual(self.resolve(conflict, "overwrite").status_code, 409)

    def test_filename_traversal_and_symlinks_are_rejected(self):
        outside = self.root.parent / "outside.json"
        self.assertEqual(
            self.client.get(
                "/existingJSON", query_string={"filename": "../outside.json"}
            ).status_code,
            400,
        )
        (self.root / self.name).symlink_to(outside)
        self.assertEqual(
            self.client.get(
                "/existingJSON", query_string={"filename": self.name}
            ).status_code,
            404,
        )
        self.assertEqual(self.upload([]).status_code, 400)

    @patch("server.requests.get")
    def test_remote_url_requires_trusted_host_and_limits_download(self, get):
        for url in (
            "http://example.org/catalog.json",
            "https://127.0.0.1/catalog.json",
            "https://example.org/catalog.json",
            "https://trusted.example.org:8443/catalog.json",
            "https://trusted.example.org\\@127.0.0.1/catalog.json",
        ):
            self.assertEqual(
                self.client.get(
                    "/validateJSON",
                    query_string={"q": url, "filename": self.name},
                ).status_code,
                400,
            )
        get.assert_not_called()
        with patch.dict(
            server.app.config,
            {
                "TRUSTED_CATALOG_HOSTS": ("trusted.example.org",),
                "MAX_CATALOG_BYTES": 4,
            },
        ):
            response = get.return_value.__enter__.return_value
            response.headers = {}
            response.is_redirect = True
            self.assertEqual(
                self.client.get(
                    "/validateJSON",
                    query_string={
                        "q": "https://trusted.example.org/catalog.json",
                        "filename": self.name,
                    },
                ).status_code,
                400,
            )
            response.is_redirect = False
            response.iter_content.return_value = [b"12345"]
            self.assertEqual(
                self.client.get(
                    "/validateJSON",
                    query_string={
                        "q": "https://trusted.example.org/catalog.json",
                        "filename": self.name,
                    },
                ).status_code,
                400,
            )
            response.iter_content.return_value = [b"[]"]
            self.assertEqual(
                self.client.get(
                    "/validateJSON",
                    query_string={
                        "q": "https://trusted.example.org/catalog.json",
                        "filename": self.name,
                    },
                ).status_code,
                302,
            )

    def test_open_catalog_cannot_be_replaced(self):
        self.upload([self.resource])
        conflict = self.upload([]).json["conflict"]
        self.assertEqual(self.resolve(conflict, "overwrite").status_code, 409)
        self.assertEqual(
            self.resolve(conflict, "openExisting").status_code, 302
        )
        other = self.upload([]).json["conflict"]
        self.assertEqual(self.resolve(other, "clearInput").status_code, 204)
        self.assertEqual(json.loads(self.path.read_text()), [self.resource])
        self.assertEqual(list(self.pending.iterdir()), [])

    def test_rejected_writes_leave_history_unchanged(self):
        self.upload([])
        self.assertEqual(
            self.edit("insert", resource=self.resource).status_code, 200
        )
        changed = dict(self.resource, description="different")
        invalid = dict(self.resource, category="unknown")
        for action, submitted, code in (
            ("insert", self.resource, 409),
            ("insert", invalid, 400),
            ("delete", changed, 409),
        ):
            self.assertEqual(
                self.edit(action, resource=submitted).status_code, code
            )
        response = self.edit(
            "update", original_resource=changed, resource=self.resource
        )
        self.assertEqual(response.status_code, 409)
        self.assertEqual(self.edit("undo").status_code, 200)
        self.assertEqual(json.loads(self.path.read_text()), [])
        self.assertEqual(self.edit("undo").status_code, 409)
        self.assertEqual(self.edit("redo").status_code, 200)
        self.assertEqual(json.loads(self.path.read_text()), [self.resource])

    @patch("api.schema.requests.get")
    def test_schema_failure_can_be_retried(self, get):
        server.get_schema.cache_clear()
        os.environ.pop("GEM5_RESOURCE_SCHEMA")
        get.side_effect = requests.Timeout()
        response = self.client.get("/schema")
        self.assertEqual(response.status_code, 503)
        self.assertIn("GEM5_RESOURCE_SCHEMA", response.json["error"])
        get.side_effect = None
        get.return_value.json.return_value = json.loads(SCHEMA.read_text())
        self.assertEqual(self.client.get("/schema").status_code, 200)
        self.assertEqual(self.client.get("/categories").status_code, 200)
        self.assertEqual(get.call_count, 2)
