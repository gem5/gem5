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

import configparser
import runpy
import unittest
import warnings
from pathlib import Path

SEIP = 1 << 9
SSIP = 1 << 1
MEIP = 1 << 11


class RiscvSeipCheckpointTestSuite(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        util_dir = Path(__file__).resolve().parents[3] / "util"
        cls.checkpoint_tools = runpy.run_path(
            str(util_dir / "cpt_upgrader.py")
        )
        cls.upgrader_class = cls.checkpoint_tools["Upgrader"]
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", ResourceWarning)
            cls.upgrader_class.load_all()

    def _checkpoint(self):
        checkpoint = configparser.ConfigParser()
        checkpoint.optionxform = str
        checkpoint["root"] = {"isa": "riscv"}
        checkpoint["root.globals"] = {
            "version_tags": " ".join(
                sorted(self.upgrader_class.tag_set - {"riscv-seip"})
            )
        }
        # A RISC-V core whose combined SEIP bit is set, and one with it clear.
        checkpoint["board.processor.cores0.core.isa"] = {"isaName": "riscv"}
        checkpoint["board.processor.cores0.core.interrupts"] = {
            "ip_ulong": str(SEIP | SSIP | MEIP),
            "hvip_ulong": "0",
            "ie_ulong": str(SEIP),
        }
        checkpoint["board.processor.cores1.core.isa"] = {"isaName": "riscv"}
        checkpoint["board.processor.cores1.core.interrupts"] = {
            "ip_ulong": str(SSIP),
            "hvip_ulong": "0",
            "ie_ulong": "0",
        }
        # A non-RISC-V core must be left untouched.
        checkpoint["board.processor.cores2.core.isa"] = {"isaName": "arm"}
        checkpoint["board.processor.cores2.core.interrupts"] = {
            "ip_ulong": str(SEIP),
        }
        return checkpoint

    def _upgrade(self, checkpoint):
        tags = set(checkpoint["root.globals"]["version_tags"].split())
        self.upgrader_class.get("riscv-seip").update(checkpoint, tags)

    def test_moves_seip_to_external_signal(self):
        cpt = self._checkpoint()
        self._upgrade(cpt)

        sec = cpt["board.processor.cores0.core.interrupts"]
        self.assertEqual(sec["ip_ulong"], str(SSIP | MEIP))
        self.assertEqual(sec["external_seip"], "true")
        self.assertEqual(sec["ie_ulong"], str(SEIP))

        sec = cpt["board.processor.cores1.core.interrupts"]
        self.assertEqual(sec["ip_ulong"], str(SSIP))
        self.assertEqual(sec["external_seip"], "false")

        sec = cpt["board.processor.cores2.core.interrupts"]
        self.assertEqual(dict(sec), {"ip_ulong": str(SEIP)})
