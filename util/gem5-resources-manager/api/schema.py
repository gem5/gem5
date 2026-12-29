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

"""Resource schema shared by the editor and catalog converter."""

import json
import os
from pathlib import Path

import jsonschema
import requests

SCHEMA_URL = "https://resources.gem5.org/gem5-resources-schema.json"


def load_schema(path=None):
    """Use a local schema when requested, otherwise fetch the published one."""
    path = path or os.environ.get("GEM5_RESOURCE_SCHEMA")
    try:
        if path:
            schema = json.loads(Path(path).read_text(encoding="utf-8"))
        else:
            response = requests.get(SCHEMA_URL, timeout=15)
            response.raise_for_status()
            schema = response.json()
        jsonschema.Draft7Validator.check_schema(schema)
        if not schema["properties"]["category"]["enum"]:
            raise ValueError("No categories in resource schema")
    except (
        OSError,
        ValueError,
        KeyError,
        TypeError,
        jsonschema.SchemaError,
    ) as error:
        raise ValueError(
            f"Cannot load gem5 resource schema from {path or SCHEMA_URL}. "
            "Check the source or set GEM5_RESOURCE_SCHEMA to a local file."
        ) from error
    return schema
