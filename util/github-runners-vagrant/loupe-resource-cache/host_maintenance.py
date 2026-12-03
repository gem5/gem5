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

"""Unprivileged host supervision and periodic pinned-resource maintenance."""

import argparse
import ctypes
import fcntl
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from host_guest import (
    inventory,
    ssh_arguments,
)

ROOT = Path(__file__).resolve().parent
SUPERVISOR_PID = os.getpid()


def settings():
    value = json.loads((ROOT / "host-config.json").read_text())
    control = Path(value["control"])
    control.mkdir(mode=0o700, parents=True, exist_ok=True)
    control.chmod(0o700)
    return value, control


def rotate(path):
    if path.exists() and path.stat().st_size > 10 * 1024 * 1024:
        os.replace(path, path.with_suffix(path.suffix + ".previous"))


def parent_death():
    """Do not strand a service or port-forward if its supervisor crashes."""
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    if (
        ctypes.CDLL(None, use_errno=True).prctl(1, signal.SIGTERM, 0, 0, 0)
        != 0
    ):
        raise OSError(ctypes.get_errno(), "prctl(PR_SET_PDEATHSIG)")
    if os.getppid() != SUPERVISOR_PID:
        os._exit(1)


def supervise():
    config, control = settings()
    lock = (control / "supervisor.lock").open("a+")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        return 0
    (control / "supervisor.pid").write_text(str(os.getpid()) + "\n")
    stopping = False
    child = None
    tunnels = {}

    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True
        if child and child.poll() is None:
            child.terminate()
        for process in tunnels.values():
            if process.poll() is None:
                process.terminate()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    next_inventory = 0
    service_log = (control / "lease-service.log").open("ab", buffering=0)
    tunnel_log = (control / "tunnels.log").open("ab", buffering=0)
    try:
        while not stopping:
            if child is None or child.poll() is not None:
                if child is not None:
                    service_log.write(
                        (
                            json.dumps(
                                {
                                    "service_exit": child.returncode,
                                    "time": time.time(),
                                }
                            )
                            + "\n"
                        ).encode()
                    )
                args = [
                    sys.executable,
                    str(ROOT / "lease_service.py"),
                    "--store",
                    config["store"],
                    "--control",
                    str(control),
                    "--clients",
                    str(control / "clients.json"),
                    "--cert",
                    str(control / "server-cert.pem"),
                    "--key",
                    str(control / "server-key.pem"),
                    "--bind",
                    config["bind"],
                    "--port",
                    str(config["port"]),
                ]
                child = subprocess.Popen(
                    args,
                    stdout=service_log,
                    stderr=service_log,
                    preexec_fn=parent_death,
                )
            if time.monotonic() >= next_inventory:
                try:
                    records = inventory()
                    clients = json.loads(
                        (control / "clients.json").read_text()
                    )["clients"]
                    desired = {
                        x["name"]: x
                        for x in records
                        if x["state"] == "running" and x["name"] in clients
                    }
                    for name in list(tunnels):
                        if (
                            name not in desired
                            or tunnels[name].poll() is not None
                        ):
                            process = tunnels.pop(name)
                            if process.poll() is None:
                                process.terminate()
                                process.wait(timeout=10)
                    for name, record in desired.items():
                        if not record["address"]:
                            tunnel_log.write(
                                (
                                    json.dumps(
                                        {
                                            "unresolved_vm": name,
                                            "reason": record["address_error"],
                                            "time": time.time(),
                                        }
                                    )
                                    + "\n"
                                ).encode()
                            )
                            # Keep a healthy existing tunnel when DHCP discovery
                            # is transiently incomplete; isolate new attempts.
                            continue
                        if name in tunnels:
                            continue
                        args = ssh_arguments(
                            record, known_hosts=control / "known_hosts"
                        )
                        args += [
                            "-N",
                            "-o",
                            "ExitOnForwardFailure=yes",
                            "-R",
                            "127.0.0.1:"
                            + str(config["guest_port"])
                            + ":127.0.0.1:"
                            + str(config["port"]),
                            "vagrant@" + record["address"],
                        ]
                        tunnels[name] = subprocess.Popen(
                            args,
                            stdin=subprocess.DEVNULL,
                            stdout=tunnel_log,
                            stderr=tunnel_log,
                            preexec_fn=parent_death,
                        )
                except (
                    OSError,
                    ValueError,
                    RuntimeError,
                    subprocess.SubprocessError,
                ) as error:
                    tunnel_log.write(
                        (
                            json.dumps(
                                {
                                    "inventory_error": type(error).__name__,
                                    "time": time.time(),
                                }
                            )
                            + "\n"
                        ).encode()
                    )
                next_inventory = time.monotonic() + 20
            # Reopen bounded logs so rotation never leaves an unbounded open inode.
            for path, stream in (
                (control / "lease-service.log", service_log),
                (control / "tunnels.log", tunnel_log),
            ):
                if path.exists() and path.stat().st_size > 10 * 1024 * 1024:
                    # Child descriptors retain the old inode until restart; keep
                    # one archived log and restart those children deliberately.
                    rotate(path)
                    if path.name == "lease-service.log":
                        child.terminate()
                        child.wait(timeout=15)
                        stream.close()
                        service_log = path.open("ab", buffering=0)
                    else:
                        for process in tunnels.values():
                            if process.poll() is None:
                                process.terminate()
                                process.wait(timeout=15)
                        tunnels.clear()
                        stream.close()
                        tunnel_log = path.open("ab", buffering=0)
                        next_inventory = 0
            time.sleep(1)
    finally:
        for process in [child, *tunnels.values()]:
            if process and process.poll() is None:
                process.terminate()
                process.wait(timeout=20)
        service_log.close()
        tunnel_log.close()
        (control / "supervisor.pid").unlink(missing_ok=True)
    return 0


def ensure():
    _, control = settings()
    try:
        pid = int((control / "supervisor.pid").read_text())
        command = Path("/proc") / str(pid) / "cmdline"
        parts = command.read_bytes().split(b"\x00")
        if (
            str(ROOT / "host_maintenance.py").encode() in parts
            and b"supervise" in parts
        ):
            os.kill(pid, 0)
            return 0
    except (OSError, ValueError):
        pass
    subprocess.Popen(
        [sys.executable, str(ROOT / "host_maintenance.py"), "supervise"],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
        close_fds=True,
    )
    return 0


def maintain():
    config, control = settings()
    ensure()
    log_path = control / "publisher.log"
    rotate(log_path)
    with log_path.open("ab", buffering=0) as log:
        result = subprocess.run(
            [
                "ionice",
                "-c",
                "3",
                "nice",
                "-n",
                "19",
                sys.executable,
                str(ROOT / "publish_resources.py"),
                "--manifest",
                str(ROOT / "pinned-resources.json"),
                "--store",
                config["store"],
                "--source-cache",
                config["source_cache"],
                "--leases",
                str(control / "leases.json"),
                "--max-generations",
                "3",
            ],
            stdout=log,
            stderr=log,
        )
    return result.returncode


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("ensure", "supervise", "maintain"))
    options = parser.parse_args()
    raise SystemExit(globals()[options.command]())
