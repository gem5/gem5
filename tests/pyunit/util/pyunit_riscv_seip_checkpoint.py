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

# BaseCPU saves the interrupt controller state in the xc.<thread id>
# section, in addition to the interrupts section.
INTERRUPT_SECTIONS = ("interrupts", "xc.0")

# RISC-V CPUs with the combined SEIP bit set: a standard library core and
# a CPU outside the standard library, as in the bare-metal test config.
SEIP_CPUS = ("board.processor.cores0.core", "system.cpu")


def _plic(max_priority, queue_key, queued):
    """PLIC with the given output priorities and queued update count."""
    return {
        "output.maxID": "0 0",
        "output.maxPriority": max_priority,
        queue_key: str(queued),
    }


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

    def _checkpoint(self, plic=None):
        checkpoint = configparser.ConfigParser()
        checkpoint.optionxform = str
        checkpoint["root"] = {"isa": "riscv"}
        checkpoint["root.globals"] = {
            "version_tags": " ".join(
                sorted(self.upgrader_class.tag_set - {"riscv-seip"})
            )
        }
        # RISC-V CPUs whose combined SEIP bit is set, and one with it clear.
        for cpu in SEIP_CPUS:
            checkpoint[f"{cpu}.isa"] = {"isaName": "riscv"}
        checkpoint["board.processor.cores1.core.isa"] = {"isaName": "riscv"}
        # A non-RISC-V core must be left untouched.
        checkpoint["board.processor.cores2.core.isa"] = {"isaName": "arm"}
        for name in INTERRUPT_SECTIONS:
            for cpu in SEIP_CPUS:
                checkpoint[f"{cpu}.{name}"] = {
                    "ip_ulong": str(SEIP | SSIP | MEIP),
                    "hvip_ulong": "0",
                    "ie_ulong": str(SEIP),
                }
            checkpoint[f"board.processor.cores1.core.{name}"] = {
                "ip_ulong": str(SSIP),
                "hvip_ulong": "0",
                "ie_ulong": "0",
            }
            checkpoint[f"board.processor.cores2.core.{name}"] = {
                "ip_ulong": str(SEIP),
            }
        if plic is not None:
            checkpoint["board.platform.plic"] = plic
        return checkpoint

    def _upgrade(self, checkpoint):
        tags = set(checkpoint["root.globals"]["version_tags"].split())
        self.upgrader_class.get("riscv-seip").update(checkpoint, tags)

    def _check(self, cpt, keep_seip):
        seip = SEIP if keep_seip else 0
        external = "false" if keep_seip else "true"
        for name in INTERRUPT_SECTIONS:
            for cpu in SEIP_CPUS:
                with self.subTest(cpu=cpu, section=name):
                    sec = cpt[f"{cpu}.{name}"]
                    self.assertEqual(sec["ip_ulong"], str(SSIP | MEIP | seip))
                    self.assertEqual(sec["external_seip"], external)
                    self.assertEqual(sec["ie_ulong"], str(SEIP))

            with self.subTest(section=name):
                sec = cpt[f"board.processor.cores1.core.{name}"]
                self.assertEqual(sec["ip_ulong"], str(SSIP))
                self.assertEqual(sec["external_seip"], "false")

                sec = cpt[f"board.processor.cores2.core.{name}"]
                self.assertEqual(dict(sec), {"ip_ulong": str(SEIP)})

    def test_runs_before_plic_claim(self):
        self.assertIn(
            "riscv-seip", self.upgrader_class.get("riscv-plic-claim").depends
        )

    def test_keeps_software_seip_with_idle_plic(self):
        for queue_key in ("n_outputs", "n_inputs"):
            with self.subTest(queue_key=queue_key):
                cpt = self._checkpoint(_plic("0 0", queue_key, 0))
                self._upgrade(cpt)
                self._check(cpt, keep_seip=True)

    def test_moves_seip_with_active_plic(self):
        for plic in (
            _plic("0 3", "n_outputs", 0),
            _plic("0 0", "n_outputs", 1),
            _plic("0 0", "n_inputs", 1),
        ):
            with self.subTest(plic=plic):
                cpt = self._checkpoint(plic)
                self._upgrade(cpt)
                self._check(cpt, keep_seip=False)

    def test_keeps_software_seip_without_plic(self):
        cpt = self._checkpoint()
        self._upgrade(cpt)
        self._check(cpt, keep_seip=True)
