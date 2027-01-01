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

"""Refresh the immutable amd64 Docker objects on Loupe's read-only export."""

import fcntl
import hashlib
import json
import os
import re
import subprocess
import tempfile
from pathlib import Path
from urllib.request import urlopen

REPOSITORY = "gem5/ubuntu-26.04_all-dependencies"
ROOT = Path("/runners/gem5-protected-resources/docker")
DIGEST = re.compile(r"sha256:[0-9a-f]{64}")
MAX_MANIFEST = 1024**2
MAX_IMAGE = 4 * 1024**3


def download(path, token, output, limit):
    # curl strips Authorization on cross-host redirects to blob storage.
    headers = f"Authorization: Bearer {token}\n"
    if path.startswith("manifests/"):
        headers += (
            "Accept: application/vnd.oci.image.index.v1+json, "
            "application/vnd.oci.image.manifest.v1+json\n"
        )
    subprocess.run(
        [
            "curl",
            "-q",
            "--fail",
            "--silent",
            "--show-error",
            "--location",
            "--proto",
            "=https",
            "--max-time",
            "300",
            "--max-filesize",
            str(limit),
            "--header",
            "@-",
            f"https://ghcr.io/v2/{REPOSITORY}/{path}",
        ],
        input=headers.encode(),
        stdout=output,
        check=True,
    )


def publish(root, token):
    with tempfile.TemporaryDirectory(dir=root.parent) as temp:
        refresh(root / "v2" / REPOSITORY, token, Path(temp))


def refresh(base, token, staging):
    keep = set()
    total = 0

    def fetch(kind, descriptor=None):
        nonlocal total
        name = "latest"
        limit = MAX_MANIFEST
        if descriptor is not None:
            name = descriptor["digest"]
            limit = descriptor["size"]
            if not DIGEST.fullmatch(name) or not 0 < limit <= MAX_IMAGE:
                raise ValueError("Invalid OCI descriptor")
            if kind == "manifests" and limit > MAX_MANIFEST:
                raise ValueError("Oversized manifest")
            total += limit
            if total > MAX_IMAGE:
                raise ValueError("Image exceeds cache budget")
            path = base / kind / name
            keep.add(path)
            if path.is_file() and path.stat().st_size == limit:
                return path
        staged = staging / kind / name
        staged.parent.mkdir(exist_ok=True)
        with staged.open("w+b") as output:
            download(f"{kind}/{name}", token, output, limit)
            size = output.tell()
            output.seek(0)
            checksum = hashlib.sha256()
            for block in iter(lambda: output.read(1024**2), b""):
                checksum.update(block)
        digest = "sha256:" + checksum.hexdigest()
        if size > limit or (descriptor and (digest != name or size != limit)):
            raise ValueError(f"Invalid registry response for {name}")
        path = base / kind / digest
        keep.add(path)
        if name == "latest":
            staged = staged.rename(staged.with_name(digest))
        return staged

    index = json.loads(fetch("manifests").read_bytes())
    entries = index["manifests"]
    (platform,) = (
        entry
        for entry in entries
        if entry["platform"]["os"] == "linux"
        and entry["platform"]["architecture"] == "amd64"
    )
    for entry in entries:
        reference = entry.get("annotations", {}).get(
            "vnd.docker.reference.digest"
        )
        if entry != platform and reference != platform["digest"]:
            continue
        manifest = json.loads(fetch("manifests", entry).read_bytes())
        for blob in [manifest["config"], *manifest["layers"]]:
            fetch("blobs", blob)

    # Finish and verify every download before updating the served files.
    for path in sorted(keep):
        staged = staging / path.parent.name / path.name
        if not staged.exists():
            continue
        size = staged.stat().st_size
        if not path.exists() or path.stat().st_size != size:
            path.parent.mkdir(parents=True, exist_ok=True)
            staged.chmod(0o644)
            staged.replace(path)
            print(f"Published {path.name} ({size} bytes)")

    # A miss during rotation falls back to GHCR. Never publish a tag.
    for kind in ("blobs", "manifests"):
        for path in (base / kind).iterdir():
            if DIGEST.fullmatch(path.name) and path not in keep:
                path.unlink()


if __name__ == "__main__":
    os.umask(0o022)
    with Path(__file__).with_suffix(".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        url = (
            "https://ghcr.io/token?service=ghcr.io"
            f"&scope=repository:{REPOSITORY}:pull"
        )
        with urlopen(url, timeout=20) as response:
            publish(ROOT, json.load(response)["token"])
