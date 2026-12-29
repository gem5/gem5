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

import re
from collections import defaultdict
from pathlib import Path

import requests
import yaml
from api.json_client import write_catalog
from api.schema import load_schema
from jsonschema import ValidationError
from jsonschema.validators import validator_for


class ResourceJsonCreator:
    """Convert the legacy grouped catalog into gem5 resource documents."""

    refs = {
        "dev": "develop",
        "22.1": "v22.1.0.0",
        "22.0": "v22.0.0.2",
        "21.2": "v21.2.1.1",
    }
    raw_url = "https://raw.githubusercontent.com/gem5/gem5-resources"

    def __init__(self):
        schema = load_schema()
        self.validator = validator_for(schema)(schema)

    def _get_size(self, url):
        """Size is optional. Some download servers do not support HEAD."""
        try:
            response = requests.head(url, timeout=10, allow_redirects=True)
            response.raise_for_status()
            return int(response.headers.get("content-length", 0))
        except (requests.RequestException, ValueError):
            return 0

    def _code_examples(self, source):
        """Scan each source file once rather than once per resource."""
        source = Path(source)
        configs = source / "configs"
        tests = source / "tests/gem5"
        if not configs.is_dir() or not tests.is_dir():
            raise ValueError(f"Expected configs and tests/gem5 in {source}")

        tested = set()
        for path in tests.rglob("*.py"):
            text = path.read_text(encoding="utf-8")
            tested.update(re.findall(r"[\w.-]+\.py\b", text))

        examples = defaultdict(list)
        for path in sorted(configs.rglob("*.py")):
            text = path.read_text(encoding="utf-8")
            ids = set(re.findall(r"""["']([\w.-]+)["']""", text))
            relative = path.relative_to(source).as_posix()
            for resource_id in ids:
                examples[resource_id].append(
                    {
                        "example": (
                            "https://github.com/gem5/gem5/blob/develop/"
                            + relative
                        ),
                        "tested": path.name in tested,
                    }
                )
        return examples

    def _change_type(self, resource):
        if resource["type"] == "workload":
            resource["architecture"] = (
                resource["name"].split("-")[0].replace("64", "").upper()
            )
            return
        # Only infer a category for generic legacy resources.
        if resource["type"] != "resource":
            return
        if "kernel" in resource["name"]:
            resource["type"] = "kernel"
        elif "bootloader" in resource["name"]:
            resource["type"] = "bootloader"
        elif "benchmark" in resource["documentation"]:
            resource["type"] = "disk-image"
            resource.setdefault("tags", []).append("benchmark")
        elif ".img.gz" in (resource.get("url") or ""):
            resource["type"] = "disk-image"
        elif "binary" in resource["documentation"]:
            resource["type"] = "binary"
        elif "checkpoint" in resource["documentation"]:
            resource["type"] = "checkpoint"
        elif "simpoint" in resource["documentation"]:
            resource["type"] = "simpoint"

    def _parse_readme(self, url):
        """Get optional metadata from a resource README's YAML front matter."""
        try:
            response = requests.get(url, timeout=10)
            response.raise_for_status()
            lines = response.text.splitlines()
            if not lines or lines[0] != "---":
                return {}
            end = lines.index("---", 1)
            metadata = yaml.safe_load("\n".join(lines[1:end]))
            return metadata if isinstance(metadata, dict) else {}
        except (requests.RequestException, ValueError, yaml.YAMLError):
            return {}

    def _add_fields(self, res, ref, url_base, examples, readmes):
        self._change_type(res)
        res["gem5_versions"] = ["23.0"]
        res["resource_version"] = "1.0.0"
        res["category"] = res.pop("type")
        res["id"] = res.pop("name")
        res["description"] = res.pop("documentation")
        res.update(res.pop("additional_metadata", {}))
        if res["category"] == "workload":
            res["example_usage"] = f'Workload("{res["id"]}")'
        else:
            res["example_usage"] = (
                f'obtain_resource(resource_id="{res["id"]}")'
            )

        metadata = {}
        res["source_url"] = ""
        if res.get("source"):
            path = f'{ref}/{res["source"]}'
            res["source_url"] = (
                f"https://github.com/gem5/gem5-resources/tree/{path}"
            )
            if path not in readmes:
                readmes[path] = self._parse_readme(
                    f"{self.raw_url}/{path}/README.md"
                )
            metadata = readmes[path]

        for field in ("tags", "author"):
            values = metadata.get(field) or []
            if isinstance(values, str):
                values = [values]
            if not isinstance(values, list) or not all(
                isinstance(item, str) for item in values
            ):
                values = []
            res[field] = list(dict.fromkeys(res.get(field, []) + values))
        res["license"] = metadata.get("license") or ""
        res["code_examples"] = examples.get(res["id"], [])
        res["size"] = 0
        if res.get("url"):
            res["url"] = res["url"].replace("{url_base}", url_base)
            res["size"] = self._get_size(res["url"])
        return {k: v for k, v in res.items() if v is not None}

    def create_json(self, version, source, output):
        examples = self._code_examples(source)
        ref = self.refs[version]
        response = requests.get(
            f"{self.raw_url}/{ref}/resources.json", timeout=30
        )
        response.raise_for_status()
        catalog = response.json()
        resources = []
        readmes = {}
        try:
            for entry in catalog["resources"]:
                if entry["type"] == "group":
                    entries = entry["contents"]
                else:
                    entries = [entry]
                for item in entries:
                    resource = self._add_fields(
                        item, ref, catalog["url_base"], examples, readmes
                    )
                    self.validator.validate(resource)
                    resources.append(resource)
        except ValidationError as error:
            raise ValueError(
                f'Invalid resource {resource["id"]}: {error.message}'
            ) from error
        except (KeyError, TypeError) as error:
            raise ValueError(f"Malformed legacy catalog: {error}") from error
        if not resources:
            raise ValueError("Empty legacy resource catalog")
        write_catalog(output, resources)
