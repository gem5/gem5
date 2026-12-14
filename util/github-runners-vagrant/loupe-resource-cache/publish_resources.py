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

"""Publish verified immutable resource generations on the Loupe host.

Runs as the host maintenance account, never from a PR. Published objects have
no writable guest export. Existing writable-cache entries are copied, never
hardlinked. Generations share only immutable objects inside this store.
"""

import argparse
import contextlib
import datetime
import fcntl
import gzip
import hashlib
import json
import os
import re
import shutil
import tarfile
import tempfile
import urllib.parse
import urllib.request
from pathlib import Path


def sync_directory(path):
    fd = os.open(path, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def digest(path):
    md5 = hashlib.md5()
    sha256 = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            md5.update(chunk)
            sha256.update(chunk)
    return md5.hexdigest(), sha256.hexdigest()


def atomic_json(path, value):
    tmp = path.with_name(path.name + ".new")
    with tmp.open("w") as stream:
        json.dump(value, stream, indent=2, sort_keys=True)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(tmp, path)
    sync_directory(path.parent)


def valid_record(record):
    if not re.fullmatch(r"[A-Za-z0-9_.-]+", record["id"]):
        raise ValueError("Invalid resource id")
    if not re.fullmatch(r"\d+\.\d+\.\d+", record["resource_version"]):
        raise ValueError("Invalid resource version")
    if not re.fullmatch(r"[a-f0-9]{32}", record["md5sum"]):
        raise ValueError("Missing or invalid pinned digest")
    if record.get("is_tar_archive") not in (
        None,
        False,
        "false",
        True,
        "true",
    ):
        raise ValueError("Invalid archive flag")
    url = urllib.parse.urlsplit(record["url"])
    if (
        url.scheme != "https"
        or url.hostname
        not in ("dist.gem5.org", "gem5dist.blob.core.windows.net")
        or url.username is not None
        or url.password is not None
        or url.port not in (None, 443)
    ):
        raise ValueError(
            "Only explicit gem5 distribution payloads are permitted"
        )


def sparse_copy(source, destination):
    md5 = hashlib.md5()
    sha256 = hashlib.sha256()
    size = 0
    with destination.open("wb") as target:
        for data in iter(lambda: source.read(1024 * 1024), b""):
            md5.update(data)
            sha256.update(data)
            size += len(data)
            if data.count(0) == len(data):
                target.seek(len(data), os.SEEK_CUR)
            else:
                target.write(data)
        target.truncate(size)
        target.flush()
        os.fsync(target.fileno())
    return md5.hexdigest(), sha256.hexdigest(), size


def materialize(record, store, source_cache):
    valid_record(record)
    name = record["id"] + "-" + record["resource_version"]
    obj = store / "objects" / record["md5sum"]
    if obj.exists():
        observed, sha256 = digest(obj)
        if observed != record["md5sum"]:
            # Never rewrite an object potentially used by an active generation.
            raise RuntimeError(
                "Published immutable object failed verification: " + name
            )
        return obj, {
            "name": name,
            "md5": observed,
            "sha256": sha256,
            "size": obj.stat().st_size,
        }
    descriptor, temporary = tempfile.mkstemp(
        prefix=name + "-", suffix=".partial", dir=store / "staging"
    )
    os.close(descriptor)
    tmp = Path(temporary)
    cached = source_cache / name if source_cache else None
    result = None
    try:
        if cached and cached.is_file() and not cached.is_symlink():
            try:
                with cached.open("rb") as source:
                    result = sparse_copy(source, tmp)
            except OSError:
                result = None
            if result and result[0] != record["md5sum"]:
                result = None
        if result is None:
            url = record["url"]
            with urllib.request.urlopen(url, timeout=120) as response:
                zipped = record.get("is_zipped") in (True, "true")
                with (
                    gzip.GzipFile(fileobj=response)
                    if zipped
                    else contextlib.nullcontext(response)
                ) as source:
                    result = sparse_copy(source, tmp)
        if result[0] != record["md5sum"]:
            raise RuntimeError(
                "Downloaded resource failed verification: " + name
            )
        os.chmod(tmp, 0o644)
        os.replace(tmp, obj)
        sync_directory(obj.parent)
        return obj, {
            "name": name,
            "md5": result[0],
            "sha256": result[1],
            "size": result[2],
        }
    finally:
        tmp.unlink(missing_ok=True)


def directory_info(root):
    """Hash names and contents in gem5 md5_dir order."""
    md5 = hashlib.md5()
    sha256 = hashlib.sha256()
    size = 0

    def visit(directory):
        nonlocal size
        entries = sorted(directory.iterdir(), key=lambda p: p.name.lower())
        previous = None
        for entry in entries:
            if previous == entry.name.lower() or entry.is_symlink():
                raise ValueError(
                    "Ambiguous name or link in resource directory"
                )
            previous = entry.name.lower()
            md5.update(entry.name.encode())
            # Frame paths, types and lengths for the manifest SHA256.
            relative = entry.relative_to(root).as_posix().encode()
            sha256.update(relative + b"\0")
            if entry.is_dir():
                sha256.update(b"D")
                visit(entry)
            elif entry.is_file():
                length = entry.stat().st_size
                size += length
                sha256.update(b"F" + length.to_bytes(8, "big"))
                with entry.open("rb") as stream:
                    for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                        md5.update(chunk)
                        sha256.update(chunk)
            else:
                raise ValueError("Unsupported entry in resource directory")

    if root.is_symlink() or not root.is_dir():
        raise ValueError("Expected a published resource directory")
    visit(root)
    return {
        "name": root.name,
        "kind": "directory",
        "md5": md5.hexdigest(),
        "sha256": sha256.hexdigest(),
        "size": size,
    }


def unpack_directory(record, dest):
    dest.mkdir()
    remaining = record["max_unpacked_bytes"]
    if type(remaining) is not int or remaining <= 0:
        raise ValueError("Archive requires a positive unpacked byte limit")
    with urllib.request.urlopen(record["url"], timeout=120) as response:
        with tarfile.open(fileobj=response, mode="r|*") as archive:
            for count, member in enumerate(archive, start=1):
                if count > 100000:
                    raise ValueError("Archive member limit exceeded")
                path = Path(member.name)
                if path.is_absolute() or ".." in path.parts:
                    raise ValueError("Invalid archive path")
                target = dest / path
                if member.isdir():
                    target.mkdir(parents=True, exist_ok=True)
                elif member.type in (tarfile.REGTYPE, tarfile.AREGTYPE):
                    remaining -= member.size
                    if member.size < 0 or remaining < 0:
                        raise ValueError(
                            "Archive unpacked byte limit exceeded"
                        )
                    target.parent.mkdir(parents=True, exist_ok=True)
                    with target.open("xb") as out:
                        shutil.copyfileobj(archive.extractfile(member), out)
                        os.fchmod(
                            out.fileno(),
                            0o755 if member.mode & 0o111 else 0o644,
                        )
                        out.flush()
                        os.fsync(out.fileno())
                else:
                    raise ValueError(
                        "Archive entries must be regular files or directories"
                    )


def stage_directory(record, name, current, previous, staging):
    info = previous.get(name)
    if (
        info
        and info.get("kind") == "directory"
        and info["md5"] == record["md5sum"]
    ):
        source = current / name
        if directory_info(source) != info:
            raise RuntimeError(
                "Published directory failed verification: " + name
            )
        if staging is not None:
            shutil.copytree(source, staging / name, copy_function=os.link)
    else:
        if staging is None:
            raise RuntimeError("Missing published directory: " + name)
        dest = staging / name
        unpack_directory(record, dest)
        info = directory_info(dest)
        if info["md5"] != record["md5sum"]:
            raise RuntimeError(
                "Downloaded directory failed verification: " + name
            )
    if staging is not None:
        for directory, _, _ in os.walk(staging / name, topdown=False):
            os.chmod(directory, 0o755)
            sync_directory(directory)
    return info


def active_generations(leases):
    if leases is None:
        return None
    value = json.loads(leases.read_text())
    if (
        not isinstance(value, dict)
        or value.get("schema") != 1
        or not isinstance(value.get("leases"), dict)
    ):
        raise ValueError("Invalid generation lease state")
    active = set()
    for entry in value["leases"].values():
        if not isinstance(entry, dict):
            raise ValueError("Invalid generation lease entry")
        generation = entry.get("generation")
        if not isinstance(generation, str) or not re.fullmatch(
            r"gen-[A-Za-z0-9_-]+", generation
        ):
            raise ValueError("Invalid leased generation name")
        active.add(generation)
    return active


def generation_slots(store, leases, maximum, *, prune):
    generations = sorted(
        p for p in (store / "generations").iterdir() if p.is_dir()
    )
    if len(generations) < maximum:
        return
    active = active_generations(leases)
    if active is None:
        raise RuntimeError(
            "Generation cap reached without coordinated lease state"
        )
    known = {p.name for p in generations if not p.is_symlink()}
    if not active.issubset(known):
        raise ValueError("Lease references an unknown or unsafe generation")
    current = store / "current"
    if current.is_symlink():
        active.add(current.resolve(strict=True).name)
    candidates = [p for p in generations if p.name not in active]
    if len(generations) - len(candidates) >= maximum:
        raise RuntimeError(
            "Generation cap reached with all generations pinned"
        )
    if prune:
        for candidate in candidates:
            if len(generations) < maximum:
                break
            shutil.rmtree(candidate)
            generations.remove(candidate)
        sync_directory(store / "generations")


def publish(
    manifest,
    store,
    source_cache=None,
    *,
    leases=None,
    max_generations=3,
    force=False,
):
    store.mkdir(parents=True, exist_ok=True)
    for directory in ("objects", "generations", "staging"):
        (store / directory).mkdir(exist_ok=True)
    if max_generations < 2:
        raise ValueError("At least two generation slots are required")
    # Object I/O must not block a job acquiring a generation lease.
    with (store / "maintenance.lock").open("a+") as maintenance:
        fcntl.flock(maintenance, fcntl.LOCK_EX)
        # A process or host crash can bypass materialize/finally cleanup. This
        # lock excludes every live publisher; no staging inode is ever leased.
        for orphan in (store / "staging").iterdir():
            if orphan.is_symlink():
                raise RuntimeError("Unexpected symlink in publisher staging")
            if orphan.is_file() and orphan.name.endswith(".partial"):
                orphan.unlink()
            elif orphan.is_dir() and orphan.name.startswith("generation-"):
                shutil.rmtree(orphan)
            else:
                raise RuntimeError("Unexpected entry in publisher staging")
        sync_directory(store / "staging")
        records = manifest["resources"]
        for record in records:
            valid_record(record)
        spec_signature = hashlib.sha256(
            json.dumps(records, sort_keys=True).encode()
        ).hexdigest()
        if len(
            {r["id"] + "-" + r["resource_version"] for r in records}
        ) != len(records):
            raise ValueError("Duplicate pinned resource")
        current = store / "current"
        with (store / "publisher.lock").open("a+") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            previous = {}
            same = False
            if current.is_symlink():
                existing = json.loads((current / "manifest.json").read_text())
                previous = {r["name"]: r for r in existing["files"]}
                same = (
                    existing.get("spec_signature") == spec_signature
                    and not force
                )
            if not same:
                generation_slots(store, leases, max_generations, prune=False)
        files = []
        staging = None
        try:
            if not same:
                staging = Path(
                    tempfile.mkdtemp(
                        prefix="generation-", dir=store / "staging"
                    )
                )
            for record in records:
                name = record["id"] + "-" + record["resource_version"]
                if record.get("is_tar_archive") in (True, "true"):
                    info = stage_directory(
                        record, name, current, previous, staging
                    )
                else:
                    obj, info = materialize(record, store, source_cache)
                    if staging is not None:
                        os.link(obj, staging / name)
                files.append(info)
            signature = hashlib.sha256(
                json.dumps(files, sort_keys=True).encode()
            ).hexdigest()
            with (store / "publisher.lock").open("a+") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                if same:
                    return {
                        "generation": current.resolve(strict=True).name,
                        "changed": False,
                        "resources": len(files),
                    }
                generation_slots(store, leases, max_generations, prune=True)
                generation = datetime.datetime.now(
                    datetime.timezone.utc
                ).strftime("gen-%Y%m%dT%H%M%S%fZ")
                atomic_json(
                    staging / "manifest.json",
                    {
                        "generation": generation,
                        "signature": signature,
                        "spec_signature": spec_signature,
                        "files": files,
                    },
                )
                os.chmod(staging, 0o755)
                sync_directory(staging)
                final = store / "generations" / generation
                os.rename(staging, final)
                sync_directory(store / "generations")
                pointer = store / "current.new"
                if pointer.is_symlink():
                    pointer.unlink()
                pointer.symlink_to("generations/" + generation)
                os.replace(pointer, current)
                sync_directory(store)
                result = {
                    "generation": generation,
                    "changed": True,
                    "resources": len(files),
                    "logical_bytes": sum(i["size"] for i in files),
                }
                atomic_json(store / "publisher-status.json", result)
                return result
        finally:
            if staging and staging.exists():
                shutil.rmtree(staging)
            # Only unreachable objects may be collected; generations own links.
            for obj in (store / "objects").iterdir():
                if obj.is_file() and obj.stat().st_nlink == 1:
                    obj.unlink()
            sync_directory(store / "objects")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--store", type=Path, required=True)
    parser.add_argument("--source-cache", type=Path)
    parser.add_argument("--leases", type=Path)
    parser.add_argument("--max-generations", type=int, default=3)
    parser.add_argument("--force-generation", action="store_true")
    args = parser.parse_args()
    print(
        json.dumps(
            publish(
                json.loads(args.manifest.read_text()),
                args.store,
                args.source_cache,
                leases=args.leases,
                max_generations=args.max_generations,
                force=args.force_generation,
            )
        )
    )
