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

"""Offline publication, recovery and generation-retention checks."""

import hashlib
import io
import json
import tarfile
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import publish_resources as publisher


class PublicationTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.store = self.root / "store"
        self.cache = self.root / "source"
        self.cache.mkdir()
        self.leases = self.root / "leases.json"
        self.leases.write_text(json.dumps({"schema": 1, "leases": {}}))
        self.data = b"pinned image payload\0" * 100
        self.record = {
            "id": "test-image",
            "resource_version": "1.0.0",
            "md5sum": hashlib.md5(self.data).hexdigest(),
            "url": "https://dist.gem5.org/test-image",
        }
        self.cached = self.cache / "test-image-1.0.0"
        self.cached.write_bytes(self.data)
        self.network = mock.patch.object(publisher.urllib.request, "urlopen")
        self.download = self.network.start()
        self.addCleanup(self.network.stop)
        self.download.side_effect = AssertionError("Unexpected network access")

    def publish(self, **kwargs):
        return publisher.publish(
            {"resources": [self.record]},
            self.store,
            self.cache,
            leases=self.leases,
            **kwargs,
        )

    def current(self):
        return (self.store / "current").resolve(strict=True)

    def assert_no_staging(self):
        self.assertEqual(list((self.store / "staging").iterdir()), [])

    def test_restart_reclaims_interrupted_publication_staging(self):
        self.publish()
        current = self.current()
        staging = self.store / "staging"
        (staging / "image-dead-process.partial").write_bytes(
            b"incomplete image"
        )
        generation = staging / "generation-dead-process"
        generation.mkdir()
        (generation / "incomplete-manifest").write_text("interrupted")
        result = self.publish()
        self.assertFalse(result["changed"])
        self.assertEqual(self.current(), current)
        self.assert_no_staging()
        self.assertEqual(
            (self.current() / self.cached.name).read_bytes(), self.data
        )

    def test_unexpected_staging_symlink_fails_without_touching_target(self):
        self.publish()
        current = self.current()
        outside = self.root / "unrelated"
        outside.write_text("preserve unrelated file")
        (self.store / "staging/looks-valid.partial").symlink_to(outside)
        with self.assertRaises((ValueError, RuntimeError)):
            self.publish()
        self.assertEqual(outside.read_text(), "preserve unrelated file")
        self.assertEqual(self.current(), current)
        self.download.assert_not_called()

    def test_verified_cache_fill_copies_out_of_writable_cache(self):
        result = self.publish()
        image = self.current() / self.cached.name
        self.assertTrue(result["changed"])
        self.assertEqual(image.read_bytes(), self.data)
        self.assertNotEqual(image.stat().st_ino, self.cached.stat().st_ino)
        self.cached.write_bytes(b"later writable-cache mutation")
        self.assertEqual(image.read_bytes(), self.data)
        self.assert_no_staging()

    def test_same_spec_preserves_generation_after_reverification(self):
        first = self.publish()
        again = self.publish()
        self.assertFalse(again["changed"])
        self.assertEqual(first["generation"], again["generation"])

    def test_corrupt_published_object_is_never_replaced_in_place(self):
        self.publish()
        current = self.current()
        image = current / self.cached.name
        image.write_bytes(b"corrupt published object")
        with self.assertRaisesRegex(RuntimeError, "immutable object"):
            self.publish()
        self.assertEqual(self.current(), current)
        self.assertEqual(image.read_bytes(), b"corrupt published object")
        self.download.assert_not_called()

    def test_unverified_source_falls_back_to_verified_download(self):
        self.cached.write_bytes(b"incorrect source cache")
        self.download.side_effect = lambda *_args, **_kwargs: io.BytesIO(
            self.data
        )
        self.publish()
        self.assertEqual(
            (self.current() / self.cached.name).read_bytes(), self.data
        )
        self.download.assert_called_once()

    def archive(self, name="nested/file", kind=tarfile.REGTYPE):
        stream = io.BytesIO()
        with tarfile.open(fileobj=stream, mode="w") as archive:
            member = tarfile.TarInfo(name)
            member.type = kind
            member.size = len(self.data) if member.isfile() else 0
            archive.addfile(member, io.BytesIO(self.data))
        self.record.update(
            is_tar_archive=True,
            max_unpacked_bytes=len(self.data),
            md5sum=hashlib.md5(b"nestedfile" + self.data).hexdigest(),
        )
        self.download.side_effect = lambda *_args, **_kw: io.BytesIO(
            stream.getvalue()
        )

    def test_directory_reuse_and_reverification(self):
        self.archive()
        self.publish()
        original = self.current() / self.cached.name / "nested/file"
        self.assertEqual(original.read_bytes(), self.data)
        self.assertFalse(self.publish()["changed"])
        self.publish(force=True)
        self.assertTrue(
            original.samefile(
                self.current() / self.cached.name / "nested/file"
            )
        )
        self.download.assert_called_once()
        original.write_bytes(b"corrupt")
        with self.assertRaisesRegex(RuntimeError, "verification"):
            self.publish()

    def test_invalid_archive_preserves_published_generation(self):
        self.publish()
        original = self.current()
        for name, kind in [
            ("../escape", tarfile.REGTYPE),
            ("/absolute", tarfile.REGTYPE),
            ("link", tarfile.SYMTYPE),
            ("link", tarfile.LNKTYPE),
            ("wrong-digest", tarfile.REGTYPE),
        ]:
            with self.subTest(name=name, kind=kind):
                self.archive(name, kind)
                with self.assertRaises((ValueError, RuntimeError)):
                    self.publish()
                self.assertEqual(self.current(), original)
                self.assert_no_staging()
        self.archive()
        self.record["max_unpacked_bytes"] = 1
        with self.assertRaisesRegex(ValueError, "byte limit"):
            self.publish()
        self.assert_no_staging()

    def test_active_generation_survives_gc_and_release_allows_pruning(self):
        first = self.publish()["generation"]
        self.leases.write_text(
            json.dumps(
                {
                    "schema": 1,
                    "leases": {"fixture/session": {"generation": first}},
                }
            )
        )
        second = self.publish(force=True)["generation"]
        third = self.publish(force=True)["generation"]
        fourth = self.publish(force=True)["generation"]
        names = {p.name for p in (self.store / "generations").iterdir()}
        self.assertEqual(names, {first, third, fourth})
        self.assertNotIn(second, names)
        self.leases.write_text(json.dumps({"schema": 1, "leases": {}}))
        fifth = self.publish(force=True)["generation"]
        names = {p.name for p in (self.store / "generations").iterdir()}
        self.assertEqual(names, {third, fourth, fifth})
        self.assertEqual(
            (self.current() / self.cached.name).read_bytes(), self.data
        )

    def assert_invalid_generation_blocks_gc(self, generation):
        first = self.publish()["generation"]
        self.publish(force=True)
        current = self.current()
        self.leases.write_text(
            json.dumps(
                {
                    "schema": 1,
                    "leases": {"fixture/session": {"generation": generation}},
                }
            )
        )
        with self.assertRaises((ValueError, RuntimeError)):
            self.publish(force=True, max_generations=2)
        self.assertEqual(self.current(), current)
        self.assertTrue((self.store / "generations" / first).is_dir())

    def test_non_string_lease_generation_prevents_deletion(self):
        self.assert_invalid_generation_blocks_gc(3)

    def test_unknown_lease_generation_prevents_deletion(self):
        self.assert_invalid_generation_blocks_gc("gen-missing")

    def test_pinned_cap_blocks_before_any_materialization(self):
        first = self.publish()["generation"]
        self.leases.write_text(
            json.dumps(
                {
                    "schema": 1,
                    "leases": {"fixture/session": {"generation": first}},
                }
            )
        )
        self.publish(force=True, max_generations=2)
        current = self.current()
        with mock.patch.object(publisher, "materialize") as materialize:
            with self.assertRaisesRegex(
                RuntimeError, "all generations pinned"
            ):
                self.publish(force=True, max_generations=2)
            materialize.assert_not_called()
        self.assertEqual(self.current(), current)

    def test_interrupted_download_preserves_current_without_partial_objects(
        self,
    ):
        self.publish()
        current = self.current()
        old_objects = {p.name for p in (self.store / "objects").iterdir()}
        self.record["resource_version"] = "2.0.0"
        self.record["md5sum"] = hashlib.md5(b"different image").hexdigest()

        class InterruptedStream(io.BytesIO):
            def read(self, size=-1):
                if self.tell():
                    raise OSError("fixture interrupted download")
                return super().read(3)

        self.download.side_effect = (
            lambda *_args, **_kwargs: InterruptedStream(b"different image")
        )
        with self.assertRaisesRegex(OSError, "interrupted"):
            self.publish()
        self.assertEqual(self.current(), current)
        self.assert_no_staging()
        self.assertEqual(
            {p.name for p in (self.store / "objects").iterdir()}, old_objects
        )


if __name__ == "__main__":
    unittest.main()
