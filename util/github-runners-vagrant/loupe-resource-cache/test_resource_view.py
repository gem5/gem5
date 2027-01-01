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

"""Offline lifecycle tests; mounts and lease transport are controlled fakes."""

import io
import json
import os
import pwd
import stat
import tempfile
import unittest
import urllib.error
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import gem5_resource_view as view


class ResourceViewTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        root = Path(self.temp.name)
        self.base = root / "base"
        self.state = root / "state"
        self.generation = self.base / "generations/gen-a"
        self.generation.mkdir(parents=True)
        (self.state / "jobs").mkdir(parents=True)
        (self.generation / "manifest.json").write_text(
            json.dumps({"generation": "gen-a"})
        )
        self.image = self.generation / "disk-1.0.0"
        with self.image.open("wb") as image:
            image.truncate(32 * 1024 * 1024)
        self.user = pwd.getpwuid(os.getuid()).pw_name
        self.mounts = set()
        self.commands = []
        self.requests = []
        self.leased = False
        self.worker_code = 1
        self.containers = ""
        self.mount_failure = False
        self.unmount_failure = False
        self.acquire_lost = False
        self.release_failure = False
        self.config = {
            "vm": "loupe-4",
            "lease_url": "https://coordinator.invalid:8444",
            "lease_ca": "/private/ca.pem",
            "token": "fixture-alpha-token-not-a-real-secret",
        }
        self.run_patch = mock.patch.object(
            view, "run", side_effect=self.run_command
        )
        self.run_patch.start()
        self.addCleanup(self.run_patch.stop)
        self.lease_patch = mock.patch.object(
            view, "lease_request", side_effect=self.lease
        )
        self.lease_patch.start()
        self.addCleanup(self.lease_patch.stop)
        self.mount_patch = mock.patch.object(
            view.os.path,
            "ismount",
            side_effect=lambda p: str(p) in self.mounts,
        )
        self.mount_patch.start()
        self.addCleanup(self.mount_patch.stop)
        self.worker_patch = mock.patch.object(
            view.subprocess,
            "run",
            side_effect=lambda *_args, **_kwargs: SimpleNamespace(
                returncode=self.worker_code
            ),
        )
        self.worker_patch.start()
        self.addCleanup(self.worker_patch.stop)

    def run_command(self, command):
        self.commands.append(command)
        if command[0] == "findmnt":
            return "ro,cache=none" if "OPTIONS" in command else "ext4"
        if command[0] == "mount":
            if self.mount_failure:
                raise RuntimeError("fixture mount failure")
            self.mounts.add(command[-1])
        elif command[0] == "umount":
            if self.unmount_failure:
                raise RuntimeError("fixture busy mount")
            self.mounts.remove(command[-1])
        elif command[0] == "docker":
            return self.containers
        return ""

    def lease(self, _config, operation, session):
        self.requests.append(operation)
        if operation == "acquire":
            self.leased = True
            if self.acquire_lost:
                raise RuntimeError("fixture lost acquire reply")
            return {"session": session, "generation": "gen-a"}
        if self.release_failure:
            raise RuntimeError("fixture uncertain release")
        released = self.leased
        self.leased = False
        return {"session": session, "released": released}

    def prepare(self):
        return view.prepare(self.base, self.state, self.user, self.config)

    def test_prepare_reads_shared_image_without_copying_it(self):
        original = self.image.stat()
        info = self.prepare()
        job = self.state / "jobs" / info["session"]
        self.assertEqual(info["generation"], "gen-a")
        self.assertEqual(list((job / "upper").iterdir()), [])
        self.assertEqual(list((job / "work").iterdir()), [])
        self.assertEqual(self.image.stat().st_ino, original.st_ino)
        self.assertEqual(self.image.stat().st_blocks, original.st_blocks)
        mount = next(c for c in self.commands if c[0] == "mount")
        self.assertIn("lowerdir=" + str(self.generation.resolve()), mount[-2])
        self.assertEqual((job / "merged").stat().st_mode & 0o777, 0o775)

    def test_recovery_record_is_durable_before_acquiring_a_lease(self):
        syncs = []
        fsync = os.fsync

        def observed_sync(fd):
            syncs.append(stat.S_ISDIR(os.fstat(fd).st_mode))
            return fsync(fd)

        def observed_acquire(config, operation, session):
            if operation == "acquire":
                journal = self.state / "jobs" / session / "session.json"
                self.assertEqual(
                    json.loads(journal.read_text())["session"], session
                )
                self.assertIn(False, syncs)
                self.assertGreaterEqual(syncs.count(True), 2)
            return self.lease(config, operation, session)

        with (
            mock.patch.object(view.os, "fsync", side_effect=observed_sync),
            mock.patch.object(
                view, "lease_request", side_effect=observed_acquire
            ),
        ):
            self.prepare()

    def test_finish_defers_unmount_and_release(self):
        info = self.prepare()
        self.worker_code = 0
        self.containers = "nested-container"
        result = view.finish(self.state, info["session"])
        self.assertTrue(result["deferred_cleanup"])
        self.assertTrue(self.leased)
        self.assertIn(info["merged"], self.mounts)
        self.assertEqual(self.requests, ["acquire"])

    def test_prepare_failure_never_releases_while_worker_may_be_alive(self):
        self.mount_failure = True
        self.worker_code = 0
        with self.assertRaisesRegex(RuntimeError, "mount failure"):
            self.prepare()
        self.assertEqual(self.requests, ["acquire"])
        session = view.status(self.state)["sessions"][0]
        self.assertTrue(session["prepare_failed"])
        self.assertTrue(self.leased)
        self.worker_code = 1
        view.cleanup(self.state, session["session"], self.config)
        self.assertFalse(self.leased)

    def test_lost_acquire_reply_keeps_recovery_record_and_lease(self):
        self.acquire_lost = True
        with self.assertRaisesRegex(RuntimeError, "lost acquire"):
            self.prepare()
        sessions = view.status(self.state)["sessions"]
        self.assertEqual(len(sessions), 1)
        self.assertIsNone(sessions[0]["generation"])
        self.assertTrue(self.leased)
        view.cleanup(self.state, sessions[0]["session"], self.config)
        self.assertFalse(self.leased)

    def test_cleanup_refuses_worker_unknown_state_or_any_container(self):
        info = self.prepare()
        for code, containers in [(0, ""), (2, ""), (1, "unlabeled")]:
            self.worker_code = code
            self.containers = containers
            with self.assertRaises(RuntimeError):
                view.cleanup(self.state, info["session"], self.config)
            self.assertIn(info["merged"], self.mounts)
            self.assertTrue(self.leased)
            self.assertEqual(self.requests, ["acquire"])

    def test_busy_unmount_preserves_journal_and_host_pin(self):
        info = self.prepare()
        self.unmount_failure = True
        with self.assertRaisesRegex(RuntimeError, "busy mount"):
            view.cleanup(self.state, info["session"], self.config)
        self.assertTrue(self.leased)
        self.assertTrue((self.state / "jobs" / info["session"]).exists())
        self.assertEqual(self.requests, ["acquire"])

    def test_uncertain_release_preserves_unmounted_recovery_state(self):
        info = self.prepare()
        self.release_failure = True
        with self.assertRaisesRegex(RuntimeError, "uncertain release"):
            view.cleanup(self.state, info["session"], self.config)
        self.assertNotIn(info["merged"], self.mounts)
        self.assertTrue(self.leased)
        self.assertTrue((self.state / "jobs" / info["session"]).exists())
        self.release_failure = False
        result = view.cleanup(self.state, info["session"], self.config)
        self.assertTrue(result["removed"])
        self.assertFalse(self.leased)
        self.assertFalse(view.status(self.state)["sessions"])

    def test_status_does_not_follow_or_echo_a_corrupt_journal(self):
        info = self.prepare()
        journal = self.state / "jobs" / info["session"] / "session.json"
        secret = self.state / "private-config.json"
        secret.write_text('{"token":"fixture-sensitive-value"}')
        journal.unlink()
        journal.symlink_to(secret)
        result = view.status(self.state)
        self.assertTrue(result["sessions"][0]["incomplete"])
        self.assertNotIn("fixture-sensitive-value", json.dumps(result))

    def test_malformed_release_ack_retains_unmounted_recovery_record(self):
        info = self.prepare()
        self.lease_patch.stop()
        opener = mock.Mock()
        opener.open.return_value = io.BytesIO(
            json.dumps({"session": "different", "released": True}).encode()
        )
        with (
            mock.patch.object(view.ssl, "create_default_context"),
            mock.patch.object(
                view.urllib.request, "build_opener", return_value=opener
            ),
        ):
            with self.assertRaisesRegex(RuntimeError, "invalid response"):
                view.cleanup(self.state, info["session"], self.config)
        self.assertNotIn(info["merged"], self.mounts)
        self.assertTrue((self.state / "jobs" / info["session"]).exists())

    def test_unexpected_recovery_entry_prevents_new_acquisition(self):
        (self.state / "jobs" / "unexpected").symlink_to(self.generation)
        with self.assertRaisesRegex(ValueError, "Unexpected"):
            self.prepare()
        self.assertEqual(self.requests, [])


class LeaseTransportTests(unittest.TestCase):
    def setUp(self):
        self.session = "10000000-0000-0000-0000-000000000001"
        self.config = {
            "lease_url": "https://coordinator.invalid:8444",
            "lease_ca": "/private/ca.pem",
            "vm": "loupe-4",
            "token": "fixture-alpha-token-not-a-real-secret",
        }
        self.opener = mock.Mock()
        self.ctx_patch = mock.patch.object(view.ssl, "create_default_context")
        self.ctx_patch.start()
        self.addCleanup(self.ctx_patch.stop)
        self.opener_patch = mock.patch.object(
            view.urllib.request, "build_opener", return_value=self.opener
        )
        self.opener_patch.start()
        self.addCleanup(self.opener_patch.stop)

    def response(self, value):
        return io.BytesIO(json.dumps(value).encode())

    def test_release_requires_matching_session_and_boolean_ack(self):
        for result in [
            {"session": "different", "released": True},
            {"session": self.session, "released": "true"},
            {"session": self.session},
            {},
        ]:
            self.opener.open.return_value = self.response(result)
            with self.assertRaisesRegex(RuntimeError, "invalid response"):
                view.lease_request(self.config, "release", self.session)

    def test_acquire_rejects_invalid_generation(self):
        self.opener.open.return_value = self.response(
            {"session": self.session, "generation": "../../outside"}
        )
        with self.assertRaisesRegex(RuntimeError, "invalid response"):
            view.lease_request(self.config, "acquire", self.session)

    def test_transient_timeout_retries_with_same_uuid(self):
        self.opener.open.side_effect = [
            TimeoutError("fixture timeout"),
            self.response({"session": self.session, "generation": "gen-a"}),
        ]
        with mock.patch.object(view.time, "sleep"):
            result = view.lease_request(self.config, "acquire", self.session)
        self.assertEqual(result["generation"], "gen-a")
        requests = [c.args[0] for c in self.opener.open.call_args_list]
        self.assertEqual(requests[0].data, requests[1].data)

    def test_http_error_does_not_echo_arbitrary_response_body(self):
        self.opener.open.side_effect = urllib.error.HTTPError(
            self.config["lease_url"],
            403,
            "forbidden",
            {},
            io.BytesIO(b"fixture-sensitive-value"),
        )
        with self.assertRaisesRegex(RuntimeError, "HTTP 403") as error:
            view.lease_request(self.config, "acquire", self.session)
        self.assertNotIn("fixture-sensitive-value", str(error.exception))

    def test_false_release_ack_is_a_valid_idempotent_acknowledgement(self):
        self.opener.open.return_value = self.response(
            {"session": self.session, "released": False}
        )
        result = view.lease_request(self.config, "release", self.session)
        self.assertFalse(result["released"])

    def test_redirect_is_rejected_without_following_or_retry(self):
        self.assertIsNone(
            view.RejectRedirects().redirect_request(
                None, None, 302, "redirect", {}, "https://other.invalid"
            )
        )
        self.opener.open.side_effect = urllib.error.HTTPError(
            self.config["lease_url"], 302, "redirect", {}, io.BytesIO(b"")
        )
        with self.assertRaisesRegex(RuntimeError, "HTTP 302"):
            view.lease_request(self.config, "acquire", self.session)
        self.assertEqual(self.opener.open.call_count, 1)


if __name__ == "__main__":
    unittest.main()
