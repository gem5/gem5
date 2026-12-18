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

"""Authenticated guest transport using host-pinned public SSH keys."""

import ipaddress
import json
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

BASE = Path(__file__).resolve().parent / "control"


def virsh(*args):
    return subprocess.run(
        ["virsh", "-c", "qemu:///system", *args],
        capture_output=True,
        text=True,
        check=True,
        timeout=30,
    ).stdout


def inventory():
    # JSON lease output is not available on all installed virsh versions.
    leases = virsh("net-dhcp-leases", "vagrant-libvirt")
    addresses = {}
    for line in leases.splitlines():
        columns = line.split()
        if len(columns) >= 5 and re.fullmatch(r"[0-9a-f:]{17}", columns[2]):
            address = ipaddress.ip_interface(columns[4]).ip
            if address.version == 4:
                addresses[columns[2].lower()] = str(address)
    result = []
    for domain in virsh("list", "--all", "--name").split():
        if not re.fullmatch(r"runners_loupe-[1-9][0-9]*", domain):
            continue
        root = ET.fromstring(virsh("dumpxml", domain))
        interfaces = root.findall("./devices/interface")
        ips = [
            addresses.get(x.find("mac").get("address").lower())
            for x in interfaces
            if x.find("source") is not None
            and x.find("source").get("network") == "vagrant-libvirt"
        ]
        ips = sorted({x for x in ips if x})
        result.append(
            {
                "name": domain.removeprefix("runners_"),
                "domain": domain,
                "address": ips[0] if len(ips) == 1 else None,
                "address_error": (
                    None if len(ips) == 1 else "No unique DHCP address"
                ),
                "state": virsh("domstate", domain).strip(),
            }
        )
    if not result:
        raise RuntimeError("No runner VMs discovered")
    return result


def guest(name, command, *, data=None, timeout=120):
    if not re.fullmatch(r"loupe-[1-9][0-9]*", name):
        raise ValueError("Invalid guest name")
    record = next((x for x in inventory() if x["name"] == name), None)
    if not record or record["state"] != "running" or not record["address"]:
        raise RuntimeError("VM unavailable for management SSH: " + name)
    return subprocess.run(
        ssh_arguments(record) + ["vagrant@" + record["address"], command],
        input=data,
        capture_output=True,
        timeout=timeout,
    )


def ssh_arguments(record, known_hosts=None):
    name = record["name"]
    if not re.fullmatch(r"loupe-[1-9][0-9]*", name):
        raise ValueError("Invalid guest name")
    key = Path("/runners/.vagrant/machines") / name / "libvirt/private_key"
    return [
        "ssh",
        "-T",
        "-o",
        "BatchMode=yes",
        "-o",
        "IdentitiesOnly=yes",
        "-o",
        "StrictHostKeyChecking=yes",
        "-o",
        "UserKnownHostsFile=" + str(known_hosts or BASE / "known_hosts"),
        "-o",
        "HostKeyAlias=" + name,
        "-o",
        "ConnectTimeout=15",
        "-o",
        "ServerAliveInterval=15",
        "-o",
        "ServerAliveCountMax=2",
        "-i",
        str(key),
    ]
