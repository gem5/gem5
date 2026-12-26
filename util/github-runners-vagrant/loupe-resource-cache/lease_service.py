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

"""Durable, VM-authenticated generation leases for Loupe resource views.

Run as the host maintenance account. Only this service and the publisher may
write control state. Neither tokens nor TLS keys belong in the exported store.
"""

import argparse
import contextlib
import datetime
import fcntl
import hashlib
import hmac
import http.server
import json
import os
import re
import signal
import ssl
import stat
import tempfile
import threading
import time
import uuid
from pathlib import Path

VERSION = 1
MAX_BODY = 4096
VM_PATTERN = re.compile(r"loupe-[1-9][0-9]*")
GENERATION_PATTERN = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}")


class AuthorizationError(Exception):
    pass


class StateError(Exception):
    pass


class CapacityError(Exception):
    pass


class BusyError(Exception):
    pass


def session_id(value):
    if not isinstance(value, str) or len(value) != 36:
        raise ValueError("Invalid session UUID")
    try:
        if str(uuid.UUID(value)) != value:
            raise ValueError
    except (ValueError, AttributeError):
        raise ValueError("Invalid session UUID") from None
    return value


def generation_id(value):
    if not isinstance(value, str) or not GENERATION_PATTERN.fullmatch(value):
        raise StateError("Invalid generation identifier")
    return value


def atomic_json(path, value):
    """Publish durable JSON; a lost reply can be retried idempotently."""
    descriptor, name = tempfile.mkstemp(prefix=".leases-", dir=path.parent)
    temporary = Path(name)
    try:
        with os.fdopen(descriptor, "w") as target:
            json.dump(value, target, sort_keys=True)
            target.write("\n")
            target.flush()
            os.fsync(target.fileno())
        os.replace(temporary, path)
        directory_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        if temporary.exists():
            temporary.unlink()


class LeaseCoordinator:
    def __init__(self, store, control, clients, max_per_vm=4, lock_timeout=15):
        self.store = Path(store).resolve(strict=True)
        self.control = Path(control).resolve()
        if self.control == self.store or self.store in self.control.parents:
            raise ValueError(
                "Lease control must be outside the resource store"
            )
        if not 1 <= max_per_vm <= 4 or not 0 < lock_timeout <= 60:
            raise ValueError("Invalid lease capacity or lock timeout")
        if not isinstance(clients, dict) or not clients:
            raise ValueError("No lease clients configured")
        for vm, token in clients.items():
            if (
                not isinstance(vm, str)
                or not VM_PATTERN.fullmatch(vm)
                or not isinstance(token, str)
                or not 32 <= len(token) <= 256
                or not token.isascii()
                or any(c.isspace() for c in token)
            ):
                raise ValueError("Invalid lease client configuration")
        if len(set(clients.values())) != len(clients):
            raise ValueError("Each lease client requires a distinct token")
        self.clients = dict(clients)
        self.max_per_vm = max_per_vm
        self.lock_timeout = lock_timeout
        self.control.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.control.chmod(0o700)
        self.lease_file = self.control / "leases.json"

    @contextlib.contextmanager
    def locked(self):
        descriptor = os.open(
            self.store / "publisher.lock",
            os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
            0o600,
        )
        try:
            deadline = time.monotonic() + self.lock_timeout
            while True:
                try:
                    fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    if time.monotonic() >= deadline:
                        raise BusyError("Resource publication is busy")
                    time.sleep(0.01)
            try:
                yield
            finally:
                fcntl.flock(descriptor, fcntl.LOCK_UN)
        finally:
            os.close(descriptor)

    def authorize(self, vm, token):
        # The placeholder deliberately performs the same comparison for unknown
        # clients, without returning client/token details in any error.
        known = isinstance(vm, str) and vm in self.clients
        expected = self.clients[vm] if known else "0" * 64
        supplied = token if isinstance(token, str) else ""
        matches = hmac.compare_digest(
            expected.encode(), supplied.encode(errors="replace")
        )
        if not known or not matches:
            raise AuthorizationError("Unauthorized lease client")

    def load(self):
        if not self.lease_file.exists():
            return {"schema": VERSION, "leases": {}}
        try:
            if (
                self.lease_file.is_symlink()
                or self.lease_file.stat().st_size > 1024 * 1024
            ):
                raise ValueError
            value = json.loads(self.lease_file.read_text())
            if (
                not isinstance(value, dict)
                or type(value.get("schema")) is not int
                or value.get("schema") != VERSION
                or not isinstance(value.get("leases"), dict)
            ):
                raise ValueError
            for key, record in value["leases"].items():
                vm = record["vm"]
                session = session_id(record["session"])
                generation_id(record["generation"])
                if (
                    not isinstance(vm, str)
                    or not VM_PATTERN.fullmatch(vm)
                    or key != vm + "/" + session
                    or not isinstance(record["created_utc"], str)
                ):
                    raise ValueError
            return value
        except (OSError, ValueError, TypeError, KeyError):
            raise StateError("Lease state is invalid") from None

    def check_generation(self, name):
        name = generation_id(name)
        root = self.store / "generations"
        path = root / name
        try:
            if (
                root.is_symlink()
                or path.is_symlink()
                or path.resolve(strict=True).parent != root
                or not path.is_dir()
            ):
                raise ValueError
            manifest_path = path / "manifest.json"
            if (
                manifest_path.is_symlink()
                or manifest_path.stat().st_size > MAX_BODY * 256
            ):
                raise ValueError
            manifest = json.loads(manifest_path.read_text())
            if manifest["generation"] != name or not isinstance(
                manifest["files"], list
            ):
                raise ValueError
            signature = hashlib.sha256(
                json.dumps(manifest["files"], sort_keys=True).encode()
            ).hexdigest()
            if not hmac.compare_digest(signature, manifest["signature"]):
                raise ValueError
            return name
        except (OSError, ValueError, TypeError, KeyError):
            raise StateError("Published generation is invalid") from None

    def current(self):
        pointer = self.store / "current"
        try:
            if not pointer.is_symlink():
                raise ValueError
            resolved = pointer.resolve(strict=True)
            if resolved.parent != self.store / "generations":
                raise ValueError
            return self.check_generation(resolved.name)
        except (OSError, ValueError, RuntimeError):
            raise StateError("Current generation is unavailable") from None

    def acquire(self, vm, session, token):
        self.authorize(vm, token)
        session = session_id(session)
        key = vm + "/" + session
        with self.locked():
            state = self.load()
            record = state["leases"].get(key)
            if record is not None:
                generation = self.check_generation(record["generation"])
            else:
                if (
                    sum(r["vm"] == vm for r in state["leases"].values())
                    >= self.max_per_vm
                ):
                    raise CapacityError("VM lease limit reached")
                generation = self.current()
                state["leases"][key] = {
                    "vm": vm,
                    "session": session,
                    "generation": generation,
                    "created_utc": datetime.datetime.now(
                        datetime.timezone.utc
                    ).isoformat(),
                }
                atomic_json(self.lease_file, state)
            return {"generation": generation, "session": session}

    def release(self, vm, session, token):
        self.authorize(vm, token)
        session = session_id(session)
        with self.locked():
            state = self.load()
            released = (
                state["leases"].pop(vm + "/" + session, None) is not None
            )
            if released:
                atomic_json(self.lease_file, state)
            return {"session": session, "released": released}

    def health(self):
        with self.locked():
            return {"version": VERSION, "current": self.current()}


class LeaseHandler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "Gem5Lease/1"

    def log_message(self, *_args):
        # Never log request lines, headers, bodies, client tokens or parser
        # exceptions. Public status is available from the fixed health route.
        pass

    def reply(self, code, value):
        encoded = json.dumps(value, sort_keys=True).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(encoded)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        self.wfile.write(encoded)

    def do_GET(self):
        if self.path != "/health":
            self.reply(404, {"error": "Not found"})
            return
        try:
            self.reply(200, self.server.coordinator.health())
        except (StateError, BusyError, OSError):
            self.reply(503, {"error": "Lease coordinator unavailable"})

    def do_POST(self):
        if self.path not in ("/leases/acquire", "/leases/release"):
            self.reply(404, {"error": "Not found"})
            return
        lengths = self.headers.get_all("Content-Length", [])
        if self.headers.get("Transfer-Encoding") or len(lengths) != 1:
            self.reply(400, {"error": "One content length is required"})
            return
        if (
            len(lengths[0]) > 5
            or not lengths[0].isdigit()
            or not 0 < int(lengths[0]) <= MAX_BODY
        ):
            self.reply(413, {"error": "Invalid request size"})
            return
        if (
            self.headers.get("Content-Type", "").split(";", 1)[0]
            != "application/json"
        ):
            self.reply(415, {"error": "JSON required"})
            return
        authorizations = self.headers.get_all("Authorization", [])
        if (
            len(authorizations) != 1
            or len(authorizations[0]) > 1024
            or not authorizations[0].startswith("Bearer ")
        ):
            self.reply(403, {"error": "Unauthorized lease client"})
            return
        token = authorizations[0][7:]
        try:
            raw = self.rfile.read(int(lengths[0]))
            if len(raw) != int(lengths[0]):
                raise ValueError
            request = json.loads(raw)
            if (
                not isinstance(request, dict)
                or set(request) != {"vm", "session"}
                or not isinstance(request["vm"], str)
            ):
                raise ValueError
            operation = (
                self.server.coordinator.acquire
                if self.path.endswith("acquire")
                else self.server.coordinator.release
            )
            result = operation(request["vm"], request["session"], token)
        except AuthorizationError:
            self.reply(403, {"error": "Unauthorized lease client"})
        except (ValueError, TypeError, UnicodeError):
            self.reply(400, {"error": "Invalid lease request"})
        except CapacityError:
            self.reply(409, {"error": "VM lease limit reached"})
        except (BusyError, StateError, OSError):
            self.reply(503, {"error": "Lease coordinator unavailable"})
        else:
            self.reply(200, result)


class LeaseServer(http.server.ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        address,
        coordinator,
        tls_context=None,
        request_timeout=10,
        max_connections=32,
    ):
        self.coordinator = coordinator
        self.tls_context = tls_context
        self.request_timeout = request_timeout
        self.slots = threading.BoundedSemaphore(max_connections)
        super().__init__(address, LeaseHandler)

    def process_request(self, request, client_address):
        if not self.slots.acquire(blocking=False):
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, client_address)
        except Exception:
            self.slots.release()
            raise

    def process_request_thread(self, request, client_address):
        connection = request
        try:
            connection.settimeout(self.request_timeout)
            if self.tls_context is not None:
                connection = self.tls_context.wrap_socket(
                    connection, server_side=True
                )
            self.finish_request(connection, client_address)
        except (OSError, ValueError):
            pass
        except Exception:
            self.handle_error(connection, client_address)
        finally:
            self.shutdown_request(connection)
            self.slots.release()

    def handle_error(self, *_args):
        # Do not include raw request contents in HTTP server tracebacks.
        pass


def private_file(path, store):
    path = Path(path)
    if path.is_symlink():
        raise ValueError("Private configuration cannot be a symlink")
    resolved = path.resolve(strict=True)
    mode = resolved.stat().st_mode
    if (
        store == resolved
        or store in resolved.parents
        or not stat.S_ISREG(mode)
        or mode & 0o077
    ):
        raise ValueError(
            "Private configuration must be outside the store and mode 0600"
        )
    return resolved


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--store", type=Path, required=True)
    parser.add_argument("--control", type=Path, required=True)
    parser.add_argument("--clients", type=Path, required=True)
    parser.add_argument("--cert", type=Path, required=True)
    parser.add_argument("--key", type=Path, required=True)
    parser.add_argument("--bind", required=True)
    parser.add_argument("--port", type=int, default=8444)
    args = parser.parse_args()
    store = args.store.resolve(strict=True)
    clients = json.loads(private_file(args.clients, store).read_text())
    if not isinstance(clients, dict) or set(clients) != {"clients"}:
        raise ValueError("Invalid lease client configuration")
    coordinator = LeaseCoordinator(store, args.control, clients["clients"])
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    # Certificate is public, but the key and client-token file must be private.
    context.load_cert_chain(str(args.cert), str(private_file(args.key, store)))
    with LeaseServer((args.bind, args.port), coordinator, context) as server:

        def stop(_signum, _frame):
            threading.Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        print("Generation lease coordinator started", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
