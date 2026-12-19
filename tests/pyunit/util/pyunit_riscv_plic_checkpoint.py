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


class RiscvPlicCheckpointTestSuite(unittest.TestCase):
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
                sorted(self.upgrader_class.tag_set - {"riscv-plic-claim"})
            )
        }
        # Simulate an old checkpoint after `post(5); claim(5); post(5)` plus
        # an unclaimed pending source 7, and one queued output event.
        pending0 = (1 << 5) | (1 << 7)
        pending_pri = [0] * 32
        pending_pri[5] = 3
        pending_pri[7] = 2
        eff_pri0 = list(pending_pri)
        eff_pri1 = [0] * 32
        eff_pri1[5] = 3

        checkpoint["board.platform.plic"] = {
            "pending0": str(pending0),
            "lastID": "5 0",
            "pendingPriority": " ".join(map(str, pending_pri)),
            "effPriority0": " ".join(map(str, eff_pri0)),
            "effPriority1": " ".join(map(str, eff_pri1)),
            "output.maxID": "0 0",
            "output.maxPriority": "0 0",
            "n_outputs": "1",
            "output_tick0": "3000",
            "output_id0": "7 0",
            "output_pri0": "2 0",
        }
        checkpoint["board.other"] = {"unrelated": "keep"}
        return checkpoint

    def _upgrade(self, checkpoint):
        tags = set(checkpoint["root.globals"]["version_tags"].split())
        self.upgrader_class.get("riscv-plic-claim").update(checkpoint, tags)

    def test_upgrades_claimed_pending_and_output_queue(self):
        cpt = self._checkpoint()
        self._upgrade(cpt)

        sec = cpt["board.platform.plic"]
        self.assertEqual(sec["claimedInt"], str(1 << 5))
        self.assertEqual(sec["srcLevel"], str((1 << 5) | (1 << 7)))
        self.assertEqual(sec["pending0"], str(1 << 7))
        self.assertEqual(sec["n_inputs"], "0")

        self.assertNotIn("lastID", sec)
        self.assertNotIn("n_outputs", sec)
        self.assertNotIn("output_tick0", sec)
        self.assertNotIn("output_id0", sec)
        self.assertNotIn("output_pri0", sec)

        pending_pri = list(map(int, sec["pendingPriority"].split()))
        eff_pri0 = list(map(int, sec["effPriority0"].split()))
        eff_pri1 = list(map(int, sec["effPriority1"].split()))

        self.assertEqual(pending_pri[5], 0)
        self.assertEqual(eff_pri0[5], 0)
        self.assertEqual(eff_pri1[5], 0)

        self.assertEqual(pending_pri[7], 2)
        self.assertEqual(eff_pri0[7], 2)
        self.assertEqual(eff_pri1[7], 0)

        self.assertEqual(dict(cpt["board.other"]), {"unrelated": "keep"})
