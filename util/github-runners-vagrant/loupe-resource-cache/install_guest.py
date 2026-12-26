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

"""Install public runtime files and a private VM config supplied over stdin.

Run only on a deliberately drained VM. This never starts the runner service.
"""

import base64
import datetime
import io
import json
import os
import pwd
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path


def run(args):
    result = subprocess.run(args, capture_output=True, text=True, timeout=90)
    if result.returncode:
        raise RuntimeError(" ".join(args[:2]) + ": " + result.stderr[-2000:])
    return result.stdout.strip()


def main():
    if os.geteuid() != 0:
        raise RuntimeError("Guest installation requires root")
    worker = subprocess.run(
        ["pgrep", "-x", "Runner.Worker"], stdout=subprocess.DEVNULL
    )
    listener = subprocess.run(
        ["pgrep", "-x", "Runner.Listener"], stdout=subprocess.DEVNULL
    )
    if worker.returncode != 1 or listener.returncode != 1:
        raise RuntimeError("Install only after Worker and Listener exit")
    payload = json.load(sys.stdin)
    drain = Path("/home/vagrant/runner-state/drain")
    if not drain.exists() or drain.read_text().strip() != payload.get(
        "expected_drain_marker", "gem5-resource-cache-rollout-20261202"
    ):
        raise RuntimeError("Expected task-owned drain marker is absent")
    if run(["docker", "ps", "-aq"]):
        raise RuntimeError(
            "Remove all containers before installing cache runtime"
        )
    jobs = Path("/var/lib/gem5-job-resources/jobs")
    if jobs.exists() and any(jobs.iterdir()):
        raise RuntimeError(
            "Clean all prior resource sessions before installation"
        )
    tag = payload["master_tag"]
    if not re.fullmatch(r"[0-9a-f]{31}", tag):
        raise ValueError("Invalid protected export tag")
    config = payload["config"]
    if config["vm"] != os.uname().nodename:
        raise ValueError("Private lease config is for another VM")
    identity = pwd.getpwnam("vagrant")
    backup = Path("/var/backups/gem5-resource-cache-20261202")
    backup.mkdir(mode=0o700, parents=True, exist_ok=True)

    metadata_path = backup / "metadata.json"
    metadata = (
        json.loads(metadata_path.read_text()) if metadata_path.exists() else {}
    )

    def durable_replace(path, data, mode, uid=0, gid=0):
        descriptor, temporary = tempfile.mkstemp(
            prefix=".cache-install-", dir=path.parent
        )
        try:
            with os.fdopen(descriptor, "wb") as output:
                output.write(data)
                output.flush()
                os.fchmod(output.fileno(), mode)
                os.fchown(output.fileno(), uid, gid)
                os.fsync(output.fileno())
            os.replace(temporary, path)
            directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)

    def install(path, data, mode=0o644, user=None):
        path = Path(path)
        path.parent.mkdir(mode=0o755, parents=True, exist_ok=True)
        if path.is_symlink():
            raise RuntimeError("Refusing to replace a symlink: " + str(path))
        original = backup / str(path).lstrip("/").replace("/", "__")
        absent = original.with_name(original.name + ".absent")
        if str(path) not in metadata:
            if original.exists():
                # Only the first canary predates metadata capture. The baseline
                # controller ownership and modes were checked before that copy.
                if str(path) not in (
                    "/home/vagrant/action-run.sh",
                    "/home/vagrant/runner-cleanup.py",
                ):
                    raise RuntimeError(
                        "Missing original metadata for " + str(path)
                    )
                record = {
                    "mode": 0o755,
                    "uid": identity.pw_uid,
                    "gid": identity.pw_gid,
                    "canary_recovery": True,
                }
            elif absent.exists() or not path.exists():
                record = {"absent": True}
                durable_replace(absent, b"", 0o600)
            else:
                stat = path.stat()
                record = {
                    "mode": stat.st_mode & 0o7777,
                    "uid": stat.st_uid,
                    "gid": stat.st_gid,
                }
            metadata[str(path)] = record
            durable_replace(
                metadata_path,
                (
                    json.dumps(metadata, sort_keys=True, indent=2) + "\n"
                ).encode(),
                0o600,
            )
        # Metadata precedes the backup; no live overwrite is allowed until both
        # are durable. A retry after either interruption resumes this step.
        if not metadata[str(path)].get("absent") and not original.exists():
            durable_replace(original, path.read_bytes(), 0o600)
        if user:
            uid, gid = identity.pw_uid, identity.pw_gid
        else:
            uid, gid = 0, 0
        durable_replace(path, data, mode, uid, gid)

    files = {n: base64.b64decode(v) for n, v in payload["files"].items()}
    (backup / "rollback.py").write_bytes(files["rollback_guest.py"])
    (backup / "rollback.py").chmod(0o700)
    for filename in ("action-run.sh", "runner-cleanup.py"):
        install("/home/vagrant/" + filename, files[filename], 0o755, "vagrant")
    install(
        "/usr/local/sbin/gem5-resource-view",
        files["gem5_resource_view.py"],
        0o755,
    )
    hook_dir = Path("/opt/gem5-resource-hooks")
    hook_dir.mkdir(mode=0o755, parents=True, exist_ok=True)
    with tarfile.open(
        fileobj=io.BytesIO(files["container-hook-bundle.tar.gz"]), mode="r:gz"
    ) as archive:
        expected = {
            "index.js",
            "LICENSE",
            "licenses.txt",
            "VERSION.json",
            "NOTICE",
        }
        members = archive.getmembers()
        names = {m.name.removeprefix("./") for m in members if m.isfile()}
        if names != expected or any(
            not m.isfile() and not m.isdir() for m in members
        ):
            raise ValueError("Unexpected hook archive contents")
        for member in members:
            name = member.name.removeprefix("./")
            if member.isfile():
                if name not in expected:
                    raise ValueError("Unsafe hook archive path")
                install(hook_dir / name, archive.extractfile(member).read())
    install("/etc/gem5-resource-lease-ca.pem", payload["lease_ca"].encode())
    config["base"] = "/mnt/gem5-resource-master"
    config["state"] = "/var/lib/gem5-job-resources"
    config["lease_ca"] = "/etc/gem5-resource-lease-ca.pem"
    config["user"] = "vagrant"
    install(
        "/etc/gem5-resource-view.json",
        (json.dumps(config) + "\n").encode(),
        0o600,
    )
    install(
        "/etc/modules-load.d/gem5-resource-master.conf", b"9pnet_virtio\n9p\n"
    )
    mount_path = "/mnt/gem5-resource-master"
    Path(mount_path).mkdir(mode=0o755, parents=True, exist_ok=True)
    unit = run(["systemd-escape", "--path", "--suffix=mount", mount_path])
    content = """[Unit]
Description=Protected immutable gem5 resource generations
After=systemd-modules-load.service
Requires=systemd-modules-load.service
Before=gem5-runner.service

[Mount]
What=TAG
Where=/mnt/gem5-resource-master
Type=9p
Options=trans=virtio,version=9p2000.L,ro,cache=loose,msize=1048576
TimeoutSec=60

[Install]
WantedBy=multi-user.target
""".replace("TAG", tag)
    install(Path("/etc/systemd/system") / unit, content.encode())
    dropin = """[Unit]
RequiresMountsFor=/mnt/gem5-resource-master

[Service]
Environment=ACTIONS_RUNNER_CONTAINER_HOOKS=/opt/gem5-resource-hooks/index.js
"""
    install(
        "/etc/systemd/system/gem5-runner.service.d/protected-resources.conf",
        dropin.encode(),
    )
    Path("/var/lib/gem5-job-resources/jobs").mkdir(
        mode=0o755, parents=True, exist_ok=True
    )
    run(["modprobe", "9pnet_virtio"])
    run(["systemctl", "daemon-reload"])
    run(["systemctl", "enable", unit])
    run(["systemctl", "restart", unit])
    options = run(["findmnt", "-rn", "-o", "OPTIONS", "--target", mount_path])
    if "ro" not in options.split(","):
        raise RuntimeError("Protected share was not mounted read-only")
    print(
        json.dumps(
            {
                "installed": True,
                "vm": config["vm"],
                "mount_unit": unit,
                "mount_options": options,
                "backup": str(backup),
            }
        )
    )


if __name__ == "__main__":
    main()
