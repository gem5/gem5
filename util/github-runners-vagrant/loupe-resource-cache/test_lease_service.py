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

"""Public-seam tests; bearer strings here are non-secret test fixtures."""

import concurrent.futures
import fcntl
import hashlib
import json
import ssl
import subprocess
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest import mock

import lease_service


class LeaseTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        root = Path(self.temp.name)
        self.store = root / "store"
        self.control = root / "control"
        (self.store / "generations").mkdir(parents=True)
        self.clients = {
            "loupe-1": "fixture-alpha-token-not-a-real-secret",
            "loupe-2": "fixture-bravo-token-not-a-real-secret",
        }
        self.generation("gen-a")
        (self.store / "current").symlink_to("generations/gen-a")
        self.coordinator = lease_service.LeaseCoordinator(
            self.store, self.control, self.clients, lock_timeout=2
        )

    def generation(self, name):
        directory = self.store / "generations" / name
        directory.mkdir()
        files = []
        signature = hashlib.sha256(
            json.dumps(files, sort_keys=True).encode()
        ).hexdigest()
        (directory / "manifest.json").write_text(
            json.dumps(
                {"generation": name, "files": files, "signature": signature}
            )
        )
        return directory

    def acquire(self, vm="loupe-1", session=None):
        session = session or "10000000-0000-0000-0000-000000000001"
        return self.coordinator.acquire(vm, session, self.clients[vm])

    def test_idempotent_acquire_persists_original_generation(self):
        first = self.acquire()
        self.generation("gen-b")
        (self.store / "current").unlink()
        (self.store / "current").symlink_to("generations/gen-b")
        self.assertEqual(first, self.acquire())
        state = json.loads((self.control / "leases.json").read_text())
        self.assertEqual(state["schema"], 1)
        self.assertEqual(len(state["leases"]), 1)
        record = next(iter(state["leases"].values()))
        self.assertEqual(record["generation"], "gen-a")
        self.assertEqual(
            (self.control / "leases.json").stat().st_mode & 0o777, 0o600
        )
        restarted = lease_service.LeaseCoordinator(
            self.store, self.control, self.clients
        )
        self.assertEqual(
            first,
            restarted.acquire(
                "loupe-1", first["session"], self.clients["loupe-1"]
            ),
        )

    def test_auth_and_release_are_scoped_to_vm(self):
        first = self.acquire()
        with self.assertRaises(lease_service.AuthorizationError):
            self.coordinator.release(
                "loupe-2", first["session"], self.clients["loupe-1"]
            )
        self.assertFalse(
            self.coordinator.release(
                "loupe-2", first["session"], self.clients["loupe-2"]
            )["released"]
        )
        self.assertTrue(
            self.coordinator.release(
                "loupe-1", first["session"], self.clients["loupe-1"]
            )["released"]
        )
        self.assertFalse(
            self.coordinator.release(
                "loupe-1", first["session"], self.clients["loupe-1"]
            )["released"]
        )

    def test_max_four_active_leases_per_vm_and_idempotency(self):
        for number in range(4):
            self.acquire(session=f"10000000-0000-0000-0000-{number:012d}")
        self.acquire(session="10000000-0000-0000-0000-000000000000")
        with self.assertRaises(lease_service.CapacityError):
            self.acquire(session="10000000-0000-0000-0000-000000000004")

    def test_bad_state_and_external_current_fail_closed(self):
        self.acquire()
        (self.control / "leases.json").write_text("broken")
        with self.assertRaises(lease_service.StateError):
            self.acquire()
        (self.control / "leases.json").unlink()
        (self.store / "current").unlink()
        (self.store / "current").symlink_to(self.control)
        with self.assertRaises(lease_service.StateError):
            self.acquire()
        self.assertFalse((self.control / "leases.json").exists())

    def test_manifest_mismatch_fails_without_lease(self):
        p = self.store / "generations/gen-a/manifest.json"
        data = json.loads(p.read_text())
        data["generation"] = "wrong"
        p.write_text(json.dumps(data))
        with self.assertRaises(lease_service.StateError):
            self.acquire()
        self.assertFalse((self.control / "leases.json").exists())

    def test_acquire_serializes_with_publication_and_selects_new_current(self):
        self.generation("gen-b")
        with (self.store / "publisher.lock").open("a+") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            with concurrent.futures.ThreadPoolExecutor() as pool:
                future = pool.submit(self.acquire)
                time.sleep(0.08)
                self.assertFalse(future.done())
                replacement = self.store / "current.new"
                replacement.symlink_to("generations/gen-b")
                replacement.replace(self.store / "current")
                fcntl.flock(lock, fcntl.LOCK_UN)
                self.assertEqual(
                    future.result(timeout=2)["generation"], "gen-b"
                )

    def test_parallel_acquires_are_not_lost(self):
        sessions = [f"10000000-0000-0000-0000-{n:012d}" for n in range(4)]
        with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
            results = list(
                pool.map(lambda s: self.acquire(session=s), sessions)
            )
        self.assertEqual(len(results), 4)
        with (self.store / "publisher.lock").open("a+") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            state = json.loads((self.control / "leases.json").read_text())
            self.assertEqual(len(state["leases"]), 4)
            self.assertEqual(
                {v["generation"] for v in state["leases"].values()}, {"gen-a"}
            )

    def test_lock_timeout_does_not_create_unpinned_lease(self):
        self.coordinator.lock_timeout = 0.05
        with (self.store / "publisher.lock").open("a+") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            with self.assertRaises(lease_service.BusyError):
                self.acquire()
        self.assertFalse((self.control / "leases.json").exists())

    def test_failed_persistence_does_not_return_or_leave_a_new_lease(self):
        with mock.patch.object(
            lease_service.os, "replace", side_effect=OSError("fixture failure")
        ):
            with self.assertRaises(OSError):
                self.acquire()
        self.assertFalse((self.control / "leases.json").exists())
        self.assertEqual(list(self.control.glob(".leases-*")), [])

    def test_old_leases_are_not_expired_automatically(self):
        first = self.acquire()
        p = self.control / "leases.json"
        state = json.loads(p.read_text())
        next(iter(state["leases"].values()))[
            "created_utc"
        ] = "2000-01-01T00:00:00+00:00"
        p.write_text(json.dumps(state))
        self.assertEqual(first, self.acquire())


class LeaseHTTPTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cert_temp = tempfile.TemporaryDirectory()
        cls.cert = Path(cls.cert_temp.name) / "cert.pem"
        cls.key = Path(cls.cert_temp.name) / "key.pem"
        subprocess.run(
            [
                "openssl",
                "req",
                "-x509",
                "-newkey",
                "rsa:2048",
                "-nodes",
                "-keyout",
                str(cls.key),
                "-out",
                str(cls.cert),
                "-days",
                "1",
                "-subj",
                "/CN=localhost",
                "-addext",
                "subjectAltName=IP:127.0.0.1,DNS:localhost",
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )
        cls.key.chmod(0o600)
        cls.server_context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        cls.server_context.minimum_version = ssl.TLSVersion.TLSv1_2
        cls.server_context.load_cert_chain(str(cls.cert), str(cls.key))
        cls.client_context = ssl.create_default_context(cafile=str(cls.cert))

    @classmethod
    def tearDownClass(cls):
        cls.cert_temp.cleanup()

    def setUp(self):
        self.fixture = LeaseTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.server = lease_service.LeaseServer(
            ("127.0.0.1", 0), self.fixture.coordinator, self.server_context
        )
        self.thread = threading.Thread(
            target=self.server.serve_forever, daemon=True
        )
        self.thread.start()
        self.addCleanup(self.stop)
        self.url = "https://127.0.0.1:" + str(self.server.server_port)

    def stop(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=3)

    def request(self, path, data=None, headers=None, method=None):
        request_headers = {
            "Content-Type": "application/json",
            "Authorization": "Bearer " + self.fixture.clients["loupe-1"],
        }
        request_headers.update(headers or {})
        body = json.dumps(data).encode() if data is not None else None
        request = urllib.request.Request(
            self.url + path, data=body, headers=request_headers, method=method
        )
        try:
            response = urllib.request.urlopen(
                request, context=self.client_context, timeout=3
            )
        except urllib.error.HTTPError as error:
            response = error
        with response:
            return response.status, json.loads(response.read())

    def test_tls_health_and_authenticated_round_trip(self):
        code, health = self.request("/health")
        self.assertEqual(code, 200)
        self.assertEqual(health, {"version": 1, "current": "gen-a"})
        body = {
            "vm": "loupe-1",
            "session": "10000000-0000-0000-0000-000000000001",
        }
        code, lease = self.request("/leases/acquire", body)
        self.assertEqual(code, 200)
        self.assertEqual(
            lease, {"session": body["session"], "generation": "gen-a"}
        )
        self.assertEqual(
            self.request("/leases/release", body),
            (200, {"session": body["session"], "released": True}),
        )

    def test_bad_auth_never_creates_state_or_echoes_token(self):
        body = {
            "vm": "loupe-1",
            "session": "10000000-0000-0000-0000-000000000001",
        }
        code, response = self.request(
            "/leases/acquire",
            body,
            {"Authorization": "Bearer fake-invalid-token"},
        )
        self.assertEqual(code, 403)
        self.assertNotIn("fake-invalid-token", json.dumps(response))
        self.assertFalse(self.fixture.coordinator.lease_file.exists())

    def test_bounded_size_and_invalid_fields(self):
        code, _ = self.request(
            "/leases/acquire", {}, {"Content-Length": "5000"}
        )
        self.assertEqual(code, 413)
        code, _ = self.request(
            "/leases/acquire", {"vm": "loupe-1", "path": "/etc"}
        )
        self.assertEqual(code, 400)
        code, _ = self.request(
            "/leases/acquire", {}, {"Transfer-Encoding": "chunked"}
        )
        self.assertEqual(code, 400)

    def test_unknown_mutation_route_is_not_available(self):
        self.assertEqual(self.request("/upload", {})[0], 404)
        self.assertFalse(self.fixture.coordinator.lease_file.exists())


if __name__ == "__main__":
    unittest.main()
