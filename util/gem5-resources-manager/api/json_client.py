# Copyright (c) 2023 The Regents of the University of California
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

import json
from copy import deepcopy
from pathlib import Path
from shutil import copymode
from tempfile import NamedTemporaryFile

from api.client import (
    Client,
    resource_key,
    version_key,
)


def validate_catalog(resources: list[dict]) -> None:
    """Check the identities needed for unambiguous resource edits."""
    if not isinstance(resources, list):
        raise ValueError("Expected a JSON array of resources")
    seen = set()
    for resource in resources:
        key = resource_key(resource)
        if key in seen:
            raise ValueError(f"Duplicate resource {key[0]} version {key[1]}")
        seen.add(key)


def write_catalog(path: Path, resources: list[dict]) -> None:
    """Replace a catalog only after the complete file has been written."""
    validate_catalog(resources)
    path = Path(path)
    output = NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=path.parent, delete=False
    )
    temporary = Path(output.name)
    try:
        with output:
            json.dump(resources, output, indent=4, allow_nan=False)
        if path.exists():
            copymode(path, temporary)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


class JSONClient(Client):
    def __init__(self, file_path):
        super().__init__()
        self.file_path = Path("database") / file_path
        self.resources = self._get_resources(self.file_path)

    def _get_resources(self, path: Path) -> list[dict]:
        with path.open(encoding="utf-8") as source:
            resources = json.load(source)
        validate_catalog(resources)
        return resources

    def _index(self, query: dict) -> int | None:
        key = resource_key(query)
        for index, resource in enumerate(self.resources):
            if (resource["id"], resource["resource_version"]) == key:
                return index
        return None

    def find_resource(self, query: dict) -> dict:
        if query.get("resource_version") in (None, "", "Latest"):
            matches = (r for r in self.resources if r["id"] == query["id"])
            result = max(matches, key=version_key, default=None)
        else:
            index = self._index(query)
            result = self.resources[index] if index is not None else None
        return deepcopy(result) if result is not None else {"exists": False}

    def get_versions(self, query: dict) -> list[dict]:
        versions = [
            {"resource_version": resource["resource_version"]}
            for resource in self.resources
            if resource["id"] == query["id"]
        ]
        return sorted(versions, key=version_key, reverse=True)

    def _replace_resource(self, resource: dict) -> dict:
        index = self._index(resource)
        if index is None:
            return {"status": "Resource does not exist"}
        updated = self.resources.copy()
        updated[index] = deepcopy(resource)
        self.write_to_file(updated)
        return {"status": "Updated"}

    def check_resource_exists(self, query: dict) -> dict:
        return {"exists": self._index(query) is not None}

    def insert_resource(self, query: dict) -> dict:
        if self.check_resource_exists(query)["exists"]:
            return {"status": "Resource already exists"}
        self.write_to_file([*self.resources, deepcopy(query)])
        return {"status": "Inserted"}

    def delete_resource(self, query: dict) -> dict:
        index = self._index(query)
        if index is None:
            return {"status": "Resource does not exist"}
        updated = self.resources.copy()
        del updated[index]
        self.write_to_file(updated)
        return {"status": "Deleted"}

    def write_to_file(self, resources: list[dict] | None = None) -> None:
        """Publish the new in-memory catalog only after saving succeeds."""
        if resources is None:
            resources = self.resources
        write_catalog(self.file_path, resources)
        self.resources = resources

    def save_session(self) -> dict:
        """
        This function saves the client session to a dictionary.
        :return: A dictionary containing the client session.
        """
        session = {
            "client": "json",
            "filename": self.file_path.name,
        }
        return session
