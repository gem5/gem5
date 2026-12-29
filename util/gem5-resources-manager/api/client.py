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

from abc import (
    ABC,
    abstractmethod,
)
from copy import deepcopy


def resource_key(resource: dict) -> tuple[str, str]:
    """Return the identity used for writes to both types of catalog."""
    if not isinstance(resource, dict):
        raise ValueError("Expected a resource object")
    for field in ("id", "resource_version"):
        value = resource.get(field)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"Expected a non-empty string for {field}")
    if resource["resource_version"] == "Latest":
        raise ValueError("Latest is a selector, not a resource version")
    return resource["id"], resource["resource_version"]


def version_key(resource: dict) -> tuple:
    """Compare dotted versions numerically, including multi-digit parts."""
    return tuple(
        (1, int(part)) if part.isdecimal() else (0, part.lower())
        for part in resource["resource_version"].split(".")
    )


class Client(ABC):
    def __init__(self):
        self.__undo_stack = []
        self.__redo_stack = []
        self.__undo_limit = 10

    @abstractmethod
    def find_resource(self, query: dict) -> dict:
        raise NotImplementedError

    @abstractmethod
    def get_versions(self, query: dict) -> list[dict]:
        raise NotImplementedError

    def update_resource(self, query: dict) -> dict:
        """Changing an ID or adding a new version requires an insert."""
        original = resource_key(query["original_resource"])
        resource = query["resource"]
        if original != resource_key(resource):
            return {"status": "Cannot change resource id or version"}
        return self._replace_resource(resource)

    @abstractmethod
    def _replace_resource(self, resource: dict) -> dict:
        raise NotImplementedError

    @abstractmethod
    def check_resource_exists(self, query: dict) -> dict:
        raise NotImplementedError

    @abstractmethod
    def insert_resource(self, query: dict) -> dict:
        raise NotImplementedError

    @abstractmethod
    def delete_resource(self, query: dict) -> dict:
        raise NotImplementedError

    @abstractmethod
    def save_session(self) -> dict:
        raise NotImplementedError

    def undo_operation(self) -> dict:
        if not self.__undo_stack:
            return {"status": "Nothing to undo"}
        return self._replay(self.__undo_stack, self.__redo_stack, undo=True)

    def redo_operation(self) -> dict:
        if not self.__redo_stack:
            return {"status": "No operations to redo"}
        return self._replay(self.__redo_stack, self.__undo_stack, undo=False)

    def _replay(self, source: list, target: list, undo: bool) -> dict:
        """Move a revision only after the corresponding write succeeds."""
        revision = source[-1]
        operation = revision["operation"]
        resource = revision["resource"]
        if undo:
            inverse = {"insert": "delete", "delete": "insert"}
            operation = inverse.get(operation, operation)
        if operation == "update":
            # The stored update restores the previous resource.
            if not undo:
                resource = {
                    "original_resource": resource["resource"],
                    "resource": resource["original_resource"],
                }
            original = resource["original_resource"]
            stored = self.find_resource(original)
            if stored != original:
                return {"status": "Resource changed or missing"}
            result = self.update_resource(resource)
            expected = "Updated"
        elif operation == "delete":
            stored = self.find_resource(resource)
            if stored == {"exists": False}:
                return {"status": "Resource does not exist"}
            if stored != resource:
                return {"status": "Resource changed"}
            result = self.delete_resource(resource)
            expected = "Deleted"
        elif operation == "insert":
            result = self.insert_resource(resource)
            expected = "Inserted"
        else:
            raise ValueError("Invalid operation")
        if result["status"] != expected:
            return result
        target.append(source.pop())
        return {"status": "Undone" if undo else "Redone"}

    def _add_to_stack(self, operation: dict) -> dict:
        if len(self.__undo_stack) == self.__undo_limit:
            self.__undo_stack.pop(0)
        self.__undo_stack.append(deepcopy(operation))
        self.__redo_stack.clear()
        return {"status": "Added to stack"}

    def get_revision_status(self) -> dict:
        """
        This function saves the status of revision operations to a dictionary.

        The revision operations whose statuses are saved are undo and redo.

        If the stack of a given revision operation is empty, the status of
        that operation is set to 1 else the status is set to 0.

        :return: A dictionary containing the status of revision operations.
        """
        return {
            "undo": 1 if len(self.__undo_stack) == 0 else 0,
            "redo": 1 if len(self.__redo_stack) == 0 else 0,
        }
