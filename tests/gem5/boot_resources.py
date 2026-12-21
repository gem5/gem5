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

"""Resource options shared by the Arm, RISC-V and x86 boot tests."""

import os


def boot_resource_args(resource_path):
    """Build the resource arguments passed by TestLib to the boot scripts."""
    args = ["--resource-directory", resource_path]
    # Loupe verifies the images before publishing them. TestLib's default
    # resource directory is a symlink to the job's private cache mount.
    cache = "/opt/gem5-job-resources"
    if os.path.realpath(resource_path) == cache and os.path.ismount(cache):
        args.extend(
            ["--skip-cache-hash-check", "--resource-lock-timeout", "3600"]
        )
    return args


def add_boot_resource_args(parser):
    parser.add_argument(
        "-r",
        "--resource-directory",
        help="The directory in which resources will be downloaded or exist.",
    )
    parser.add_argument(
        "--skip-cache-hash-check",
        action="store_true",
        help="Trust a cached boot disk image without verifying its hash.",
    )
    parser.add_argument(
        "--resource-lock-timeout",
        type=float,
        default=900,
        help="Seconds to wait for a resource lock (default: %(default)g).",
    )


def obtain_boot_workload(args, resource_id, resource_version):
    # Only the simulator has access to the gem5 resource library.
    from gem5.resources.resource import obtain_resource

    workload = obtain_resource(
        resource_id,
        resource_version=resource_version,
        resource_directory=args.resource_directory,
        lock_timeout=args.resource_lock_timeout,
    )
    if args.skip_cache_hash_check:
        # Applying the option to the workload would also skip verification
        # of the kernel and bootloader. Replace only the lazy disk resource.
        disk = workload.get_parameters()["disk_image"]
        workload.set_parameter(
            "disk_image",
            obtain_resource(
                disk.get_id(),
                resource_version=disk.get_resource_version(),
                resource_directory=args.resource_directory,
                skip_cache_hash_check=True,
                lock_timeout=args.resource_lock_timeout,
            ),
        )
    return workload
