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

"""Bounded privileged lifecycle helper for one private resource view per job."""

import argparse
import fcntl
import json
import os
import pwd
import re
import shutil
import ssl
import stat
import subprocess
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from pathlib import Path

CONFIG = Path("/etc/gem5-resource-view.json")


def run(arguments):
    result = subprocess.run(
        arguments, capture_output=True, text=True, timeout=30
    )
    if result.returncode:
        raise RuntimeError(
            " ".join(arguments[:2]) + ": " + result.stderr.strip()
        )
    return result.stdout.strip()


def configuration():
    config = json.loads(CONFIG.read_text())
    base = Path(config["base"])
    state = Path(config.get("state", "/var/lib/gem5-job-resources"))
    for path in (base, state):
        if not path.is_absolute() or any(c in str(path) for c in ",:\n"):
            raise ValueError("Unsafe configured cache path")
    return base, state, config.get("user", "vagrant"), config


def selected_generation(base, generation_name):
    if not isinstance(generation_name, str) or not re.fullmatch(
        r"gen-[A-Za-z0-9_-]+", generation_name
    ):
        raise ValueError("Invalid generation name")
    generation = (base / "generations" / generation_name).resolve(strict=True)
    if generation.parent != (base / "generations").resolve(strict=True):
        raise ValueError("Current generation escapes protected store")
    if not re.fullmatch(r"gen-[A-Za-z0-9_-]+", generation.name):
        raise ValueError("Invalid generation name")
    manifest = json.loads((generation / "manifest.json").read_text())
    if manifest["generation"] != generation.name:
        raise ValueError("Generation manifest mismatch")
    if any(p.name.endswith(".lock") for p in generation.iterdir()):
        raise ValueError("Published generation contains transient locks")
    return generation


class RejectRedirects(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *_args, **_kwargs):
        # A coordinator must never redirect a VM bearer token elsewhere.
        return None


def lease_request(config, operation, session):
    if operation not in ("acquire", "release"):
        raise ValueError("Invalid lease operation")
    url = config["lease_url"].rstrip("/")
    parsed = urllib.parse.urlsplit(url)
    if (
        parsed.scheme != "https"
        or not parsed.hostname
        or parsed.username
        or parsed.password
        or parsed.query
        or parsed.fragment
        or parsed.path not in ("", "/")
    ):
        raise ValueError("Lease coordinator requires HTTPS")
    token = config["token"]
    if (
        not isinstance(token, str)
        or not token.isascii()
        or not 32 <= len(token) <= 256
        or any(c.isspace() for c in token)
    ):
        raise ValueError("Invalid lease client configuration")
    context = ssl.create_default_context(cafile=config["lease_ca"])
    opener = urllib.request.build_opener(
        urllib.request.HTTPSHandler(context=context), RejectRedirects()
    )
    data = json.dumps({"vm": config["vm"], "session": session}).encode()
    request = urllib.request.Request(
        url + "/leases/" + operation,
        data=data,
        headers={
            "Content-Type": "application/json",
            "Authorization": "Bearer " + token,
        },
        method="POST",
    )
    for attempt in range(3):
        try:
            with opener.open(request, timeout=20) as response:
                raw = response.read(4097)
            try:
                if len(raw) > 4096:
                    raise ValueError
                result = json.loads(raw)
                fields = (
                    {"session", "generation"}
                    if operation == "acquire"
                    else {"session", "released"}
                )
                if (
                    not isinstance(result, dict)
                    or set(result) != fields
                    or result["session"] != session
                ):
                    raise ValueError
                if operation == "acquire":
                    if not isinstance(
                        result["generation"], str
                    ) or not re.fullmatch(
                        r"gen-[A-Za-z0-9_-]+", result["generation"]
                    ):
                        raise ValueError
                elif type(result["released"]) is not bool:
                    raise ValueError
                return result
            except (ValueError, KeyError, TypeError):
                raise RuntimeError(
                    "Lease coordinator returned invalid response; "
                    "view retained for recovery"
                ) from None
        except urllib.error.HTTPError as exc:
            # Do not include request headers, token or arbitrary response body.
            exc.close()
            if exc.code in (429, 500, 502, 503, 504) and attempt < 2:
                time.sleep(1)
                continue
            raise RuntimeError(
                "Lease coordinator returned HTTP " + str(exc.code)
            ) from None
        except (urllib.error.URLError, OSError):
            if attempt == 2:
                raise RuntimeError(
                    "Lease coordinator unavailable; view retained for recovery"
                ) from None
            time.sleep(1)


def fsync_directory(path):
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def write_session(job, info):
    descriptor, name = tempfile.mkstemp(prefix=".session-", dir=job)
    temporary = Path(name)
    try:
        with os.fdopen(descriptor, "w") as stream:
            json.dump(info, stream, sort_keys=True)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, job / "session.json")
        fsync_directory(job)
    finally:
        if temporary.exists():
            temporary.unlink()


def read_session(job):
    descriptor = os.open(
        job / "session.json", os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK
    )
    with os.fdopen(descriptor, "r") as stream:
        if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
            raise ValueError("Session journal is not a regular file")
        raw = stream.read(4097)
    if len(raw) > 4096:
        raise ValueError("Invalid session journal")
    info = json.loads(raw)
    allowed = {"session", "generation", "merged", "finished", "prepare_failed"}
    if (
        not isinstance(info, dict)
        or not set(info) <= allowed
        or info.get("session") != job.name
        or info.get("merged") != str(job / "merged")
        or (
            info.get("generation") is not None
            and (
                not isinstance(info["generation"], str)
                or not re.fullmatch(r"gen-[A-Za-z0-9_-]+", info["generation"])
            )
        )
        or any(
            type(info[key]) is not bool
            for key in ("finished", "prepare_failed")
            if key in info
        )
    ):
        raise ValueError("Invalid session journal")
    return info


def job_path(state, session):
    try:
        valid = isinstance(session, str) and str(uuid.UUID(session)) == session
    except (ValueError, TypeError, AttributeError):
        valid = False
    if not valid:
        raise ValueError("Invalid session UUID")
    path = state / "jobs" / session
    if path.is_symlink():
        raise ValueError("Session directory is a symlink")
    if path.exists() and not path.is_dir():
        raise ValueError("Session path is not a directory")
    return path


def prepare(base, state, user, config):
    if status(state)["sessions"]:
        raise RuntimeError("Previous resource view still needs cleanup")
    options = run(
        ["findmnt", "-rn", "-o", "OPTIONS", "--target", str(base)]
    ).split(",")
    if "ro" not in options:
        raise RuntimeError("Protected base must be mounted read-only")
    filesystem = run(
        ["findmnt", "-rn", "-o", "FSTYPE", "--target", str(state)]
    )
    if filesystem not in ("ext4", "xfs"):
        raise RuntimeError(
            "Private upper/work must be on a supported local filesystem"
        )
    identity = pwd.getpwnam(user)
    session = str(uuid.uuid4())
    job = job_path(state, session)
    job.mkdir(mode=0o755)
    for name in ("upper", "work", "merged"):
        path = job / name
        path.mkdir(mode=0o775)
        os.chown(path, identity.pw_uid, identity.pw_gid)
    merged = job / "merged"
    info = {"session": session, "generation": None, "merged": str(merged)}
    write_session(job, info)
    # Persist the session directory itself before the host can acknowledge a
    # lease. A reboot must leave enough local information to release that pin.
    fsync_directory(state / "jobs")
    try:
        lease = lease_request(config, "acquire", session)
        if lease["session"] != session:
            raise ValueError("Lease response session mismatch")
        generation = selected_generation(base, lease["generation"])
        info["generation"] = generation.name
        write_session(job, info)
        run(
            [
                "mount",
                "-t",
                "overlay",
                "overlay",
                "-o",
                "lowerdir="
                + str(generation)
                + ",upperdir="
                + str(job / "upper")
                + ",workdir="
                + str(job / "work")
                + ",index=off,nfs_export=off,xino=off,metacopy=off,redirect_dir=nofollow",
                str(merged),
            ]
        )
        # Lower-root metadata may reflect a foreign host UID. Change only the
        # merged directory metadata; OverlayFS leaves the lower tree intact.
        os.chown(merged, identity.pw_uid, identity.pw_gid)
        os.chmod(merged, 0o775)
        write_session(job, info)
        return info
    except BaseException:
        # Even a lost acquire response may have created a durable host lease.
        # Never tear down during Worker execution: the trusted controller will
        # remove every container and then recover this session after Worker exit.
        info["prepare_failed"] = True
        try:
            write_session(job, info)
        except OSError:
            pass  # The initial journal was already durable before acquisition.
        raise


def cleanup(state, session, config):
    worker = subprocess.run(
        ["pgrep", "-x", "Runner.Worker"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        timeout=10,
    )
    if worker.returncode != 1:
        raise RuntimeError(
            "Refusing view teardown while a worker exists or state is unknown"
        )
    if run(["docker", "ps", "-aq"]):
        raise RuntimeError("Remove all job containers before view teardown")
    job = job_path(state, session)
    if not job.exists():
        return {"session": session, "removed": False}
    merged = job / "merged"
    if merged.is_symlink():
        raise ValueError("Merged path is a symlink")
    if os.path.ismount(merged):
        # Fail rather than lazy-unmount or erase backing directories while busy.
        run(["umount", str(merged)])
    lease_request(config, "release", session)
    shutil.rmtree(job)
    fsync_directory(state / "jobs")
    return {"session": session, "removed": True}


def finish(state, session):
    job = job_path(state, session)
    info = read_session(job)
    info["finished"] = True
    write_session(job, info)
    return {"session": session, "deferred_cleanup": True}


def status(state):
    sessions = []
    for path in sorted((state / "jobs").iterdir()):
        if path.is_symlink() or not path.is_dir():
            raise ValueError("Unexpected resource recovery state")
        job_path(state, path.name)
        try:
            info = read_session(path)
        except (OSError, ValueError):
            info = {"session": path.name, "incomplete": True}
        info["mounted"] = os.path.ismount(path / "merged")
        sessions.append(info)
    return {
        "sessions": sessions,
        "active_generations": sorted(
            {
                x["generation"]
                for x in sessions
                if x.get("mounted") and x.get("generation")
            }
        ),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "command",
        choices=("prepare", "finish", "cleanup", "cleanup-all", "status"),
    )
    parser.add_argument("session", nargs="?")
    args = parser.parse_args()
    base, state, user, config = configuration()
    state.mkdir(mode=0o755, parents=True, exist_ok=True)
    (state / "jobs").mkdir(mode=0o755, exist_ok=True)
    with (state / "lifecycle.lock").open("a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if args.command == "prepare":
            if args.session:
                raise ValueError("prepare does not accept a session")
            result = prepare(base, state, user, config)
        elif args.command == "cleanup":
            if not args.session:
                raise ValueError("cleanup requires a session")
            result = cleanup(state, args.session, config)
        elif args.command == "cleanup-all":
            result = {
                "removed": [
                    cleanup(state, p.name, config)
                    for p in sorted((state / "jobs").iterdir())
                    if p.is_dir()
                ]
            }
        elif args.command == "finish":
            if not args.session:
                raise ValueError("finish requires a session")
            result = finish(state, args.session)
        else:
            result = status(state)
        print(json.dumps(result))


if __name__ == "__main__":
    main()
