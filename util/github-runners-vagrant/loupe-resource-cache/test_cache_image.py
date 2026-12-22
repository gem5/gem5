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

import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cache_image as cache


class ImageCacheTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name) / "docker"
        self.base = self.root / "v2" / cache.REPOSITORY
        self.objects = {}
        self.downloads = []

        def download(path, token, output, limit):
            self.downloads.append(path)
            output.write(self.objects[path])

        mock = patch.object(cache, "download", download)
        mock.start()
        self.addCleanup(mock.stop)
        self.layer = self.add("blobs", b"first layer")
        self.index(self.layer)

    def add(self, kind, data):
        digest = "sha256:" + hashlib.sha256(data).hexdigest()
        self.objects[f"{kind}/{digest}"] = data
        return {"digest": digest, "size": len(data)}

    def index(self, layer):
        config = self.add("blobs", b"config")
        manifest = json.dumps({"config": config, "layers": [layer]})
        entry = self.add("manifests", manifest.encode())
        entry["platform"] = {"architecture": "amd64", "os": "linux"}
        arm = {"platform": {"architecture": "arm64", "os": "linux"}}
        self.objects["manifests/latest"] = json.dumps(
            {"manifests": [entry, arm]}
        ).encode()

    def test_refreshing_unchanged_image_only_fetches_index(self):
        cache.publish(self.root, "")
        self.downloads.clear()
        cache.publish(self.root, "")
        self.assertEqual(self.downloads, ["manifests/latest"])
        self.assertFalse((self.base / "manifests/latest").exists())
        blob = self.base / "blobs" / self.layer["digest"]
        self.assertEqual(blob.read_bytes(), b"first layer")

    def test_prune_only_after_verified_replacement(self):
        cache.publish(self.root, "")
        old = self.base / "blobs" / self.layer["digest"]
        layer = self.add("blobs", b"new")
        self.index(layer)
        path = "blobs/" + layer["digest"]
        self.objects[path] = b"bad"
        with self.assertRaises(ValueError):
            cache.publish(self.root, "")
        self.assertTrue(old.exists())
        self.assertFalse((self.base / path).exists())
        self.objects[path] = b"new"
        cache.publish(self.root, "")
        self.assertFalse(old.exists())
        self.assertEqual((self.base / path).read_bytes(), b"new")

    def test_reject_invalid_layer_before_download(self):
        for digest, size in [
            ("../../invalid", 1),
            (self.layer["digest"], cache.MAX_IMAGE + 1),
        ]:
            self.index({"digest": digest, "size": size})
            with self.assertRaises(ValueError):
                cache.publish(self.root, "")
            self.assertNotIn("blobs/" + digest, self.downloads)
