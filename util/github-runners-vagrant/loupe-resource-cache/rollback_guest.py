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

"""Restore exact pre-installation files on an intentionally drained guest.

The host's separately backed-up inactive libvirt XML remains an operator step,
after the guest is cleanly shut down. This script never restarts a runner.
"""

import json
import os
import subprocess
import tempfile
from pathlib import Path

BACKUP = Path("/var/backups/gem5-resource-cache-20261202")


def checked(args):
    return subprocess.run(
        args, check=True, capture_output=True, text=True
    ).stdout


def main():
    if os.geteuid() != 0:
        raise RuntimeError("Rollback requires root")
    drain = Path("/home/vagrant/runner-state/drain")
    if not drain.exists():
        raise RuntimeError("Drain the runner before rollback")
    for process in ("Runner.Worker", "Runner.Listener"):
        if (
            subprocess.run(
                ["pgrep", "-x", process], stdout=subprocess.DEVNULL
            ).returncode
            != 1
        ):
            raise RuntimeError("Worker and Listener must exit before rollback")
    if checked(["docker", "ps", "-aq"]).strip():
        raise RuntimeError("Containers must be cleaned before rollback")
    helper = Path("/usr/local/sbin/gem5-resource-view")
    if helper.exists():
        checked([str(helper), "cleanup-all"])
    unit = checked(
        [
            "systemd-escape",
            "--path",
            "--suffix=mount",
            "/mnt/gem5-resource-master",
        ]
    ).strip()
    checked(["systemctl", "disable", "--now", unit])
    metadata = json.loads((BACKUP / "metadata.json").read_text())
    for name, record in metadata.items():
        path = Path(name)
        if record.get("absent"):
            path.unlink(missing_ok=True)
        else:
            original = BACKUP / name.lstrip("/").replace("/", "__")
            descriptor, temporary = tempfile.mkstemp(
                prefix=".cache-rollback-", dir=path.parent
            )
            try:
                with os.fdopen(descriptor, "wb") as output:
                    output.write(original.read_bytes())
                    output.flush()
                    os.fchmod(output.fileno(), record["mode"])
                    os.fchown(output.fileno(), record["uid"], record["gid"])
                    os.fsync(output.fileno())
                os.replace(temporary, path)
            finally:
                if os.path.exists(temporary):
                    os.unlink(temporary)
        directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    checked(["systemctl", "daemon-reload"])
    print(json.dumps({"restored": sorted(metadata), "runner_started": False}))


if __name__ == "__main__":
    main()
