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

"""Fleet discovery must isolate guests without current DHCP leases."""

import unittest
from unittest.mock import patch

import host_guest


class Discovery(unittest.TestCase):
    def fake(self, *args):
        if args == ("net-dhcp-leases", "vagrant-libvirt"):
            return "2026-12-03 00:00:00 52:54:00:00:00:01 ipv4 192.168.121.10/24 name -\n"
        if args == ("list", "--all", "--name"):
            return "runners_loupe-1\nrunners_loupe-2\nrunners_loupe-3\n"
        if args[0] == "dumpxml":
            n = args[1].split("-")[-1]
            return (
                '<domain><devices><interface><mac address="52:54:00:00:00:0'
                + n
                + '"/><source network="vagrant-libvirt"/></interface></devices></domain>'
            )
        if args[0] == "domstate":
            return "shut off" if args[1].endswith("-2") else "running"
        raise AssertionError(args)

    def test_stopped_expired_lease_and_running_unresolved_are_isolated(self):
        with patch.object(host_guest, "virsh", self.fake):
            records = host_guest.inventory()
        self.assertEqual(len(records), 3)
        self.assertEqual(records[0]["address"], "192.168.121.10")
        self.assertEqual(records[1]["state"], "shut off")
        self.assertIsNone(records[1]["address"])
        self.assertEqual(records[2]["state"], "running")
        self.assertIsNone(records[2]["address"])
        self.assertEqual(records[2]["address_error"], "No unique DHCP address")

    def test_unavailable_target_fails_before_ssh(self):
        with (
            patch.object(host_guest, "virsh", self.fake),
            patch.object(host_guest.subprocess, "run") as run,
        ):
            for name in ("loupe-2", "loupe-3", "loupe-99"):
                with self.assertRaisesRegex(
                    RuntimeError, "VM unavailable for management SSH"
                ):
                    host_guest.guest(name, "true")
            run.assert_not_called()

    def test_resolved_target_keeps_strict_transport(self):
        with (
            patch.object(host_guest, "virsh", self.fake),
            patch.object(host_guest.subprocess, "run") as run,
        ):
            host_guest.guest("loupe-1", "true")
            argv = run.call_args.args[0]
            self.assertIn("StrictHostKeyChecking=yes", argv)
            self.assertIn("HostKeyAlias=loupe-1", argv)
            self.assertEqual(argv[-2:], ["vagrant@192.168.121.10", "true"])


if __name__ == "__main__":
    unittest.main()
