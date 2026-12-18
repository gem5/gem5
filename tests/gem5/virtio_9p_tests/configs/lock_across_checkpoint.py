# Copyright (c) 2026 ARM Limited
# All rights reserved.
#
# The license below extends only to copyright in the software and shall
# not be construed as granting a license to any other intellectual
# property including but not limited to intellectual property relating
# to a hardware implementation of the functionality of the software
# licensed hereunder.  You may use the software subject to the license
# terms below provided that you ensure that this notice is replicated
# unmodified and in its entirety in all distributions of the software,
# modified or unmodified, in source code or in binary form.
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

"""
Check that a 9P request blocked at the server survives a checkpoint.

The guest boots from a host directory that the npfs-backed VirtIO 9P
device exports. Its init, built here from ../guest/lock_init.c, asks for
a write lock that a host process holds, so its Tlock blocks at the
server, and a second guest process takes a checkpoint meanwhile. The
drain must take the request back from the server without the guest
seeing an error, and send it again afterwards.

Two simulations run, each in a child process of this one, which keeps
the system configured but never instantiates it: the first boots, takes
the checkpoint the guest asks for and runs on to the end; the second
restores that checkpoint and runs to the end. In each, a fresh host
process holds the lock until the guest has passed the checkpoint, and
the guest must then get the lock. The run exits 0 only if both guests
succeed and the checkpoint holds the guest's request.

Each simulation writes its output, the guest console included, to its
own subdirectory of the output directory.
"""

import argparse
import fcntl
import multiprocessing
import os
import re
import subprocess
import sys
import time

import m5
from m5.util import addToPath

from gem5.resources.resource import obtain_resource

_here = os.path.dirname(os.path.abspath(__file__))
_gem5_root = os.path.realpath(os.path.join(_here, "..", "..", "..", ".."))
addToPath(os.path.join(_gem5_root, "configs"))
addToPath(os.path.join(_gem5_root, "configs", "example", "arm"))

import fs_bigLITTLE

# The guest needs about a simulated second. One still running after a
# simulated minute is waiting for a reply that will never come.
_SIM_LIMIT_S = 60.0

# Host seconds a lock holder waits for the guest to pass the checkpoint.
# A drain that waits for the lock instead of interrupting the request,
# as with an npfs older than src/dev/virtio/README.md names, can never
# finish while the lock is held; giving up the lock without the release
# marker turns that hang into a guest failure.
_HOLD_LIMIT_S = 1800

# The children must inherit the configured system, so they are forked
# whatever the platform's default start method.
_mp = multiprocessing.get_context("fork")


def _fail(message):
    """Report message and exit with status 1.

    gem5 accepts only an integer exit status from a config.
    """
    print(message, file=sys.stderr)
    sys.exit(1)


def _make_root(path, cc):
    """Create the guest's root directory at path and return path."""
    for subdir in ("dev", "locktest", "sbin"):
        os.makedirs(os.path.join(path, subdir))
    subprocess.run(
        [
            cc,
            "-static",
            "-O2",
            "-Wall",
            "-I",
            os.path.join(_gem5_root, "include"),
            "-o",
            os.path.join(path, "sbin", "init"),
            os.path.join(_here, "..", "guest", "lock_init.c"),
            os.path.join(
                _gem5_root, "util", "m5", "src", "abi", "arm64", "m5op.S"
            ),
        ],
        check=True,
    )
    open(os.path.join(path, "locktest", "lock"), "w").close()
    return path


def _hold_lock(root, held):
    """Hold the guest's lock until the guest has passed the checkpoint.

    This runs in a process of its own because a POSIX lock never
    conflicts with another of the same process, and the 9P server runs
    inside gem5. held is set once the lock is taken.
    """
    locktest = os.path.join(root, "locktest")
    fd = os.open(os.path.join(locktest, "lock"), os.O_RDWR)
    fcntl.lockf(fd, fcntl.LOCK_EX)
    held.set()
    deadline = time.monotonic() + _HOLD_LIMIT_S
    while not os.path.exists(os.path.join(locktest, "checkpointed")):
        if time.monotonic() > deadline:
            return  # exiting drops the lock
        time.sleep(0.05)
    # The guest looks for this file once it has the lock, to tell a lock
    # granted after the release from one granted early.
    open(os.path.join(locktest, "released"), "w").close()
    fcntl.lockf(fd, fcntl.LOCK_UN)


def _simulate(outdir, cpt_dir, restore):
    """Run one simulation until the guest ends it, and exit with its status.

    Without restore, boot and take the checkpoint the guest asks for in
    cpt_dir; with restore, start from that checkpoint instead.
    """
    os.makedirs(outdir)
    m5.options.outdir = outdir
    m5.core.setOutputDir(outdir)

    m5.instantiate(cpt_dir if restore else None)
    deadline = m5.curTick() + m5.ticks.fromSeconds(_SIM_LIMIT_S)
    checkpointed = False
    while True:
        event = m5.simulate(deadline - m5.curTick())
        cause = event.getCause()
        if cause == "checkpoint" and not restore and not checkpointed:
            m5.checkpoint(cpt_dir)
            checkpointed = True
        elif cause == "m5_exit instruction encountered":
            if not restore and not checkpointed:
                _fail("the guest finished without taking a checkpoint")
            sys.exit(0)
        else:
            _fail(
                f"simulation stopped: {cause}; the guest console is in "
                f"{os.path.join(outdir, 'system.terminal')}"
            )


def _run(name, root, cpt_dir, restore):
    """Run one simulation with a host process holding the guest's lock."""
    for marker in ("checkpointed", "released"):
        path = os.path.join(root, "locktest", marker)
        if os.path.exists(path):
            os.remove(path)

    held = _mp.Event()
    holder = _mp.Process(target=_hold_lock, args=(root, held))
    holder.start()
    try:
        if not held.wait(timeout=60):
            _fail(f"{name}: the host process did not get the lock")
        sim = _mp.Process(
            target=_simulate,
            args=(os.path.join(m5.options.outdir, name), cpt_dir, restore),
        )
        sim.start()
        sim.join()
        if sim.exitcode != 0:
            _fail(f"{name}: the simulation failed")
    finally:
        holder.terminate()
        holder.join()


def _held_requests(cpt_dir):
    """Return the tags of the 9P requests the checkpoint holds."""
    with open(os.path.join(cpt_dir, "m5.cpt")) as cpt:
        match = re.search(r"^held_tags=(.*)$", cpt.read(), re.MULTILINE)
    return match.group(1).split() if match else []


parser = argparse.ArgumentParser(
    description="Check that a 9P request blocked at the server survives a "
    "checkpoint."
)
parser.add_argument(
    "--resource-directory",
    default=None,
    help="Directory for the kernel and bootloader resources.",
)
parser.add_argument(
    "--cc",
    required=True,
    help="C compiler that builds static aarch64 Linux programs.",
)
args = parser.parse_args()

root = _make_root(os.path.join(m5.options.outdir, "root"), args.cc)
kernel = obtain_resource(
    "arm64-linux-kernel-6.18.19",
    resource_directory=args.resource_directory,
    resource_version="1.0.0",
)
bootloader = obtain_resource(
    "arm64-bootloader",
    resource_directory=args.resource_directory,
    resource_version="2.0.0",
)

system_parser = argparse.ArgumentParser()
fs_bigLITTLE.addOptions(system_parser)
fs_bigLITTLE.build(
    system_parser.parse_args(
        [
            "--kernel",
            kernel.get_local_path(),
            "--bootloader",
            bootloader.get_local_path(),
            "--rootfs-dir",
            root,
            "--cpu-type",
            "atomic",
            "--big-cpus",
            "1",
            "--little-cpus",
            "0",
            "--kernel-init",
            "/sbin/init",
        ]
    )
)

cpt_dir = os.path.join(m5.options.outdir, "cpt")
_run("first", root, cpt_dir, restore=False)
if not _held_requests(cpt_dir):
    _fail(
        "the checkpoint holds no 9P request: the drain did not hold the "
        "guest's lock request, or the request had not reached the device"
    )
_run("restored", root, cpt_dir, restore=True)
print("Both simulations passed.")
