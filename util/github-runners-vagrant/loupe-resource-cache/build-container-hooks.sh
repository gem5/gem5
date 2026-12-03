#!/bin/bash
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

# Reconstruct the deployed hook from the pinned upstream tree and local patch.
set -euo pipefail
root=$(cd -- "$(dirname -- "$0")" && pwd)
if [[ $# != 1 ]]; then
    echo "Usage: $0 NEW_OUTPUT_DIRECTORY" >&2
    exit 2
fi
output=$1
if [[ -e "$output" ]]; then
    echo 'The output directory must not already exist.' >&2
    exit 2
fi
if [[ $(node --version) != v24.22.3 || $(npm --version) != 11.6.2 ]]; then
    echo 'The reproducible build requires Node v24.22.3 and npm 11.6.2.' >&2
    exit 2
fi
stage=$(mktemp -d)
trap 'rm -rf -- "$stage"' EXIT
source=$stage/source
git init -q "$source"
git -C "$source" fetch --quiet --depth=1 \
    https://github.com/actions/runner-container-hooks.git \
    651c52ab5265240edbabb400594e5e05505af57a
git -C "$source" checkout --quiet --detach FETCH_HEAD
git -C "$source" apply "$root/container-hooks.patch"
python3 - "$root/container-hooks-VERSION.json" \
    "$root/container-hooks.patch" "$source" <<'PY'
import hashlib
import json
from pathlib import Path
import sys

version, patch, source = map(Path, sys.argv[1:])
metadata = json.loads(version.read_text())
if (
    hashlib.sha256(patch.read_bytes()).hexdigest()
    != metadata["source_patch_sha256"]
):
    raise SystemExit("Container-hook patch digest mismatch")
for name, expected in metadata["source_sha256"].items():
    if hashlib.sha256((source / name).read_bytes()).hexdigest() != expected:
        raise SystemExit("Container-hook source digest mismatch: " + name)
PY
(
    cd "$source"
    npm ci --ignore-scripts --prefix packages/hooklib
    npm ci --ignore-scripts --prefix packages/docker
    npm run build --prefix packages/hooklib
    npm run build --prefix packages/docker
    npx --no-install --prefix packages/docker ncc build \
        packages/docker/lib/index.js --license licenses.txt \
        -o packages/docker/dist
    node --test packages/docker/tests/gem5-*-test.cjs
)
python3 - "$root/container-hooks-VERSION.json" \
    "$source/packages/docker/dist" <<'PY'
import hashlib
import json
from pathlib import Path
import sys

version, bundle = map(Path, sys.argv[1:])
metadata = json.loads(version.read_text())
expected = {
    "index.js": metadata["bundle_sha256"],
    "licenses.txt": (
        "5198631f1d2b1ada41141dfe943e6c409"
        "90a937f088ea704e6ffeb579e356686"
    ),
}
for name, digest in expected.items():
    if hashlib.sha256((bundle / name).read_bytes()).hexdigest() != digest:
        raise SystemExit("Container-hook bundle digest mismatch: " + name)
PY
mkdir -p -- "$output"
cp -- "$source/packages/docker/dist/index.js" \
    "$source/packages/docker/dist/licenses.txt" "$output/"
cp -- "$source/LICENSE" "$output/LICENSE"
cp -- "$source/NOTICE" "$output/NOTICE"
cp -- "$root/container-hooks-VERSION.json" "$output/VERSION.json"
printf 'Built verified hook files in %s\n' "$output"
