# Copyright (c) 2026 Google LLC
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

"""Tests for configurable citations.bib generation."""

import importlib
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import m5
from m5.citations import (
    gather_citations,
    gem5_citations,
)
from m5.main import parse_options


class _FakeRoot:
    _citations = gem5_citations

    def descendants(self):
        return [self]


class CitationsBibTest(unittest.TestCase):
    def setUp(self):
        self.root = _FakeRoot()

    def test_default_constant_and_options_module_default(self):
        options_module = importlib.import_module("m5.options")
        self.assertEqual(options_module.DEFAULT_CITATIONS_BIB, "citations.bib")
        self.assertEqual(
            options_module.citations_bib,
            options_module.DEFAULT_CITATIONS_BIB,
        )

    def test_parse_options_citations_bib(self):
        cases = [
            (["gem5", "script.py"], "citations.bib"),
            (
                ["gem5", "--citations-bib=custom.bib", "script.py"],
                "custom.bib",
            ),
            (["gem5", "--citations-bib=", "script.py"], ""),
            (["gem5", "--citations-bib", "", "script.py"], ""),
        ]
        for argv, expected in cases:
            with self.subTest(argv=argv):
                with patch.object(sys, "argv", argv):
                    options, _ = parse_options()
                self.assertEqual(options.citations_bib, expected)

    def test_gather_citations_default_and_custom_filename(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            gather_citations(self.root, tmp_dir)
            default_path = Path(tmp_dir) / "citations.bib"
            self.assertTrue(default_path.is_file())
            self.assertIn("Binkert:2011:gem5", default_path.read_text())

        with tempfile.TemporaryDirectory() as tmp_dir:
            gather_citations(self.root, tmp_dir, "custom.bib")
            custom_path = Path(tmp_dir) / "custom.bib"
            self.assertTrue(custom_path.is_file())
            self.assertIn("Binkert:2011:gem5", custom_path.read_text())
            self.assertFalse((Path(tmp_dir) / "citations.bib").exists())

    def test_dump_configs_default_from_options_module(self):
        options_module = importlib.import_module("m5.options")
        with tempfile.TemporaryDirectory() as tmp_dir:
            with patch.object(m5, "options", options_module):
                m5._simulate_module._dump_configs(
                    self.root,
                    outdir=tmp_dir,
                    ini_config="",
                    json_config="",
                    dot_config="",
                )
            default_path = Path(tmp_dir) / "citations.bib"
            self.assertTrue(default_path.is_file())
            self.assertIn("Binkert:2011:gem5", default_path.read_text())

    def test_dump_configs_default_from_parsed_options(self):
        with patch.object(sys, "argv", ["gem5", "script.py"]):
            parsed_options, _ = parse_options()
        with tempfile.TemporaryDirectory() as tmp_dir:
            with patch.object(m5, "options", parsed_options):
                m5._simulate_module._dump_configs(
                    self.root,
                    outdir=tmp_dir,
                    ini_config="",
                    json_config="",
                    dot_config="",
                )
            default_path = Path(tmp_dir) / "citations.bib"
            self.assertTrue(default_path.is_file())
            self.assertIn("Binkert:2011:gem5", default_path.read_text())

    def test_dump_configs_custom_filename(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            m5._simulate_module._dump_configs(
                self.root,
                outdir=tmp_dir,
                ini_config="",
                json_config="",
                dot_config="",
                citations_bib="custom.bib",
            )
            custom_path = Path(tmp_dir) / "custom.bib"
            self.assertTrue(custom_path.is_file())
            self.assertIn("Binkert:2011:gem5", custom_path.read_text())
            self.assertFalse((Path(tmp_dir) / "citations.bib").exists())

        with patch.object(
            sys, "argv", ["gem5", "--citations-bib=from_cli.bib", "script.py"]
        ):
            parsed_options, _ = parse_options()
        with tempfile.TemporaryDirectory() as tmp_dir:
            with patch.object(m5, "options", parsed_options):
                m5._simulate_module._dump_configs(
                    self.root,
                    outdir=tmp_dir,
                    ini_config="",
                    json_config="",
                    dot_config="",
                )
            cli_path = Path(tmp_dir) / "from_cli.bib"
            self.assertTrue(cli_path.is_file())
            self.assertIn("Binkert:2011:gem5", cli_path.read_text())
            self.assertFalse((Path(tmp_dir) / "citations.bib").exists())

    def test_dump_configs_empty_string_disables_citations(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            m5._simulate_module._dump_configs(
                self.root,
                outdir=tmp_dir,
                ini_config="",
                json_config="",
                dot_config="",
                citations_bib="",
            )
            self.assertEqual(list(Path(tmp_dir).iterdir()), [])

        with patch.object(
            sys, "argv", ["gem5", "--citations-bib=", "script.py"]
        ):
            parsed_options, _ = parse_options()
        with tempfile.TemporaryDirectory() as tmp_dir:
            with patch.object(m5, "options", parsed_options):
                m5._simulate_module._dump_configs(
                    self.root,
                    outdir=tmp_dir,
                    ini_config="",
                    json_config="",
                    dot_config="",
                )
            self.assertEqual(list(Path(tmp_dir).iterdir()), [])
