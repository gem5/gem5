# Vagrant GitHub Actions runners

Each VM runs one ephemeral GitHub registration at a time. The VM persists
between jobs. `action-run.sh` is supervised by the guest's
`gem5-runner.service`; logs go to the guest journal. This does not make the VM
disposable or establish a security boundary between jobs.

All `sudo` in the provisioning scripts is **inside the guest**. On Loupe, run
host commands as `vagrant` using the existing `sudo -u vagrant` access. These
tools use the installed Vagrant, libvirt, Python, qemu-img and libguestfs tools;
they do not require new host packages, host sysctls, or host administrator access.

## Configuration and operation

Set `RUNNER_IDS`, `PERSONAL_ACCESS_TOKEN`, `GITHUB_ORG`, and `HOSTNAME` in
`Vagrantfile`. Keep the real configuration private. On Loupe the authoritative
copy is `/runners/Vagrantfile`. The credential design is unchanged in scope:
registration uses the existing PAT. The guest service reads it from the
root-only `/etc/gem5-runner.env`; the controller removes it from the environment
before starting the runner. Never publish this file or package it in a box.

There are two separate resource stores. The historical `gem5-resource-cache`
directory remains the writable source cache, shared at `/gem5-resource-cache`.
The trusted publisher copies and verifies approved files into
`gem5-protected-resources`; this second store is exported read-only by QEMU at
`/mnt/gem5-resource-master`. A guest mount flag alone does not provide that
protection.

The [protected-cache tools](loupe-resource-cache/README.md) maintain immutable
generations and per-job writable overlays. Runner container hooks route ordinary
gem5 resource requests and TestLib's resource directory into each job's view.
This needs no gem5 code or GitHub workflow changes. Large approved disk images
remain pinned independently of Daily or Weekly test selection; private misses
and modifications are removed after the job.

When the protected store exists, provisioning requires a private enrollment
payload for each configured runner under
`loupe-resource-cache/control/enrollment/NAME.json`. Missing or publicly readable
payloads stop configuration before a runner can start without the protected
cache. The public installer preserves an existing drain and orders the protected
mount before the runner. Certificates, tokens and guest host-key enrollment
remain trusted host administration; they are not public repository contents.

Optional `runner-settings.json` overrides individual machines. For example:

```json
{
  "loupe-1": {
    "box": "gem5/runner-ubuntu2204",
    "box_version": "2026.9.8.2",
    "prebuilt": true,
    "storage_pool": "loupe-ssd",
    "disk_cache": "none",
    "cpus": 4,
    "memory": 32768
  }
}
```

A prebuilt box skips package provisioning; scripts and service configuration are
still installed. Changes to a VM's box require a replacement VM. Changing a
JSON field does not migrate an existing disk or update its guest kernel.

### Current Loupe deployment

As of December 16, 2026, Loupe has 11 runner VMs. The public template
starts with an empty list. The private Vagrantfile selects these VMs:

```ruby
HOSTNAME = "loupe"
RUNNER_IDS = [1, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13]
```

Using the full range from 1 to 13 would include the retired `loupe-2`
and `loupe-11`. Their disks and recovery state are preserved separately.
The current `loupe-13` was renamed from `loupe-14` and still uses its
original disk. Check the libvirt disk source before working on a VM.

During the capacity trial, `loupe-8` remains powered on with its runner
drained. The other ten VMs accept jobs. The drain is local service state,
so `loupe-8` stays in the VM list and the settings file.

[`runner-settings.loupe.json`](runner-settings.loupe.json) records the deployed
settings without credentials. Use it as `runner-settings.json` when setting up
an equivalent deployment. All runners have four vCPUs, 32 GiB of RAM and
256 GiB root disks. Runners 9 and 10 use the `loupe-ssd` pool with
`disk_cache: "none"`; the other nine use the HDD-backed `default` pool.
Runners 6 and 8 retain `disk_cache: "none"` after moving to HDD. The
settings select the prebuilt `gem5/runner-ubuntu2204` box version `2026.9.8.2`
for new VMs. Existing guests retain their original disks and kernels; changing
the selected box does not rebuild them. No extra runner labels are configured.

### Root-disk capacity

Weekly stdlib testing builds multiple ISA configurations in one workspace.
The December 5 run exhausted a runner's 128 GiB virtual root disk while the
host-backed resource store still had space. The virtual root disks now have
256 GiB capacity; their LVM root filesystems are approximately 250 GiB.
The provider setting controls virtual capacity. A prebuilt image's partition,
physical volume and filesystem also need growing if they still have the old
size; changing the provider setting alone does not grow an existing guest.

Budget maximum disk growth separately for every backing filesystem. Three
256 GiB roots would overcommit Loupe's SSD filesystem. Moving runners 6 and 8
to HDD keeps the remaining SSD roots' combined maximum capacity at 512 GiB.
Retain the old, detached disks as private HDD backups rather than consuming
the SSD space needed for growth. Live relocation uses libvirt `blockcopy`,
waits for mirroring, pivots to the new disk, and verifies both live and
persistent domain XML before archiving the detached original. Do not use
ordinary file copying or moving on an image that is still open by QEMU.
The moved roots are `runners_loupe-6-256g-20261206.img` and
`runners_loupe-8-256g-20261206.img` in `/runners/images`. Their original disks,
checksum manifests and pre-change configuration remain private under
`/runners/backups/disk-expansion-20261206`.

Measure guest free space and containerd storage directly when budgeting.
Docker's image-inspection size can exclude unpacked storage: on the failed
runner the retained-size log reported 19.5 GB, while containerd occupied
44.5 GB after cleanup. The image-size cap is not a physical disk-usage cap.

For the deployed ext4-on-LVM layout, save the partition table, LVM metadata
and domain XML before expanding. Use `virsh blockresize` for the running VM,
then run these commands inside that guest:

```sh
sudo growpart /dev/vda 3
sudo pvresize /dev/vda3
sudo lvextend -l +100%FREE /dev/ubuntu-vg/ubuntu-lv
sudo resize2fs /dev/ubuntu-vg/ubuntu-lv
```

Check the actual layout and available host capacity first; these commands are
specific to Loupe's single-root-volume layout. Verify the virtual disk, LVM,
mounted filesystem, boot ID, runner service and current worker afterward.
Online growth does not require a VM reboot or runner-service restart. Never
shrink an active disk or use `qemu-img resize` on an image opened by QEMU.

### Free-page reporting

The common libvirt provider block enables
`virtio-balloon-pci.free-page-reporting=on` for every runner, including future
IDs. This lets the host reclaim pages that the guest has already freed while
the guest retains its full RAM allocation. Vagrant-libvirt 0.12.2 uses QEMU
arguments for this option; existing Loupe domains also have the native libvirt
`freePageReporting="on"` attribute on their virtio balloon.

During the original rollout, all 13 guests negotiated reporting and passed
Docker, cache mount and runner-service checks. To activate reporting on
an existing VM, save the setting, drain the runner, confirm there are no remaining
workers, listeners, simulations or containers, gracefully shut down the VM,
and start the same domain. Verify the negotiated virtio feature, Docker and
cache mount before clearing the drain and starting the runner service. Never
force-stop a VM or use provisioning to activate this on a busy runner.

The canary returned approximately 1.98 GiB after freeing a 2 GiB allocation.
The fleet rollout confirms feature activation and runner health, but does not
establish a CI throughput gain or justify increasing the fleet: guest restarts
and changing job workloads limit before/after memory comparisons, and HDD
contention still needs separate measurement.

Run Vagrant from the deployment directory with the correct `VAGRANT_HOME`.
Provisioning refuses to overwrite an active controller. For a new VM:

```sh
cd /runners
VAGRANT_HOME=/runners vagrant up loupe-1 --provider=libvirt
```

Inside a guest, inspect the service and its explicit state:

```sh
cat ~/runner-state/status
sudo journalctl -u gem5-runner.service --since '1 hour ago'
sudo systemctl status gem5-runner.service
```

Health gates check Docker access **as the runner user**, free bytes and inodes,
container execution, bidirectional workspace bind mounts, and the shared cache.
After three failed health attempts, failures persist `~/runner-state/quarantine` and stop registration. After fixing
the reported issue, run `./runner-health.sh`, remove that marker, and start the
service. Do not repeatedly restart a quarantined runner without fixing it.

To drain:

```sh
mkdir -p ~/runner-state
touch ~/runner-state/drain
# Wait until runner-state/status says "drained" and the service is inactive.
```

An already idle listener can take **one final job** before draining. The marker
is checked at registration boundaries; it intentionally does not cancel an idle
listener based on a potentially stale GitHub busy flag. After draining, perform
maintenance, remove the marker and start the service. `systemctl stop` itself is
not a safe drain: it can terminate a running job.

## Updating the health image to Ubuntu 26.04

Existing VMs need `ubuntu:26.04` before installing the updated health and
cleanup scripts. The health gate uses `--pull=never`, so a workflow cannot
download the missing image to recover registration. New VM provisioning pulls
the image through `provision_runner.sh`.

For each existing runner, use the drain procedure above and wait for the
service to become inactive. Then, as the runner user inside the guest:

```sh
cd /home/vagrant
docker pull ubuntu:26.04
docker image inspect ubuntu:26.04 >/dev/null
```

Install the updated runner scripts while the service remains drained. Run
`./runner-health.sh` as the runner user and require it to pass before removing
`~/runner-state/drain` and starting `gem5-runner.service`. If `HEALTH_IMAGE` is
overridden in the service environment, use that same value for the pull,
inspection, and manual health check. Complete this preparation on each runner
before switching workflows to the new default. Pulling before the drain is
insufficient: the old cleanup script can remove the new image after a job.

## Cleanup and image retention

After a job and after confirming no Worker remains, the controller removes all
of the dedicated VM's containers, unmounts private resource views and releases
their host generation leases, then deletes `_work`. Startup performs the same
recovery before registration when the protected-cache helper is installed.
An existing drain or quarantine prevents startup cleanup. A busy unmount or an
uncertain lease release stops cleanup and preserves recovery state.

The controller also removes unused volumes/networks and limits Docker builder
cache to 4 GB. It retains `ghcr.io/gem5/*` images and the small health image,
subject to a 32 GiB total of Docker image-inspection sizes and a 20 GiB actual
free-space floor. Shared layers are counted repeatedly, but that size metric
can exclude unpacked containerd storage; it is not a physical disk-usage cap.
Oldest-created images are evicted first when a limit is exceeded. Other images
are removed.
This deliberately avoids an age filter that would repeatedly delete an old but
frequently pulled image. Recent diagnostic logs are retained for seven days.

The environment settings `RUNNER_IMAGE_CACHE_GIB`, `RUNNER_MIN_FREE_GIB`, and
`HEALTH_IMAGE` can override these defaults. Job containers continue pulling their
configured tags through GitHub Actions, so retaining a layer does not freeze
`:latest` permanently. Retained images share the existing VM trust model.

## Migrating an existing legacy loop

Copy the new scripts, unit file, and `migrate-runner.py` into a guest staging
directory such as `~/.runner-update`. Then, as the guest `vagrant` user:

```sh
cd ~/.runner-update
nohup python3 migrate-runner.py > migration.log 2>&1 < /dev/null &
```

The migration first saves the old scripts and private recovery arguments in
`~/runner-backups/<UTC timestamp>/`. It pauses only the outer legacy shell,
leaving its listener and job running. After all its live children and runner
workers exit, it replaces the shell, cleans the completed job, checks health,
and installs the service. Ordinary termination signals resume the old shell
if replacement has not begun. Do not SIGKILL the migration during a drain; if
that happens, inspect its log and resume the recorded legacy PID with SIGCONT
only after confirming its command still matches the backed-up controller.

An unexpected controller count, changed process, or installation failure stops
the migration rather than guessing. A failed installation after replacement
leaves the runner offline for inspection; its backup remains available.

## SSD canaries and versioned images

Keep the existing default pool. A separate directory pool on Loupe's existing
`/nobackup` SSD permits a canary without moving the fleet or `/nobackup/docker`.
Create the directory and pool as `vagrant` using libvirt's existing access:

```sh
mkdir -m 0711 /nobackup/loupe-ssd
virsh -c qemu:///system pool-define-as loupe-ssd dir --target /nobackup/loupe-ssd
virsh -c qemu:///system pool-start loupe-ssd
virsh -c qemu:///system pool-autostart loupe-ssd
```

Do not rerun creation over an existing pool. Use per-VM `storage_pool` and
`disk_cache: "none"` overrides for new canaries, and confirm the resulting XML.
A fast root disk can improve local extraction and Docker I/O; the shared 9p
resource cache still resides on the original disk. Measure real job preparation
and execution times before increasing fleet size or moving more VMs.

Build boxes in a **separate directory and Vagrant home**. Vagrant merges the
Vagrantfile in `VAGRANT_HOME` with the project's file; pointing a builder at
Loupe's `/runners` home also loads the fleet definition. A private home can reuse
the existing `gems` and `boxes` through symlinks, without copying
`/runners/Vagrantfile`. Give it a local `plugins.json` copied from the existing
registry with only `vagrant-libvirt` and `vagrant-reload` enabled. Loupe also has
an unrelated `reload` plugin which loads Rails and breaks `vagrant box add`;
exclude that entry from the private registry. The production registry need not
change. A separate SSD-backed `boxes` directory can avoid copying new boxes
through the busy fleet disk. Copy this directory's scripts and `Vagrantfile-image`
into the builder directory, naming that file `Vagrantfile` there.

The image recipe updates kernel dependencies, installs Docker and runner
2.337.0 with a SHA-256 check, reboots, prewarms the common Ubuntu gem5 image,
and runs a container health check. It records package and Docker inventories
inside the guest. It never registers a runner or receives a PAT. Test real
container compilation and cleanup before packaging.

After shutting down the builder, package a **new version**:

```sh
python3 package-image.py BUILDER_DOMAIN loupe-ssd 2026.9.8.1 \
  /nobackup/loupe-boxes/2026.9.8.1 /path/to/vagrant.pub
VAGRANT_HOME=/path/to/private-vagrant-home vagrant box add \
  /nobackup/loupe-boxes/2026.9.8.1/box-catalog.json
```

Loupe's `/boot/vmlinuz-*` files are root-only. For libguestfs, extract a
user-owned copy of the matching **already installed** kernel package and point
supermin at it and the matching, readable host modules. For example, as vagrant:

```sh
mkdir -p /var/lib/vagrant/loupe-libguestfs-kernel
cd /var/lib/vagrant/loupe-libguestfs-kernel
apt-get download linux-image-6.8.0-139-generic=6.8.0-139.139
dpkg-deb -x linux-image-6.8.0-139-generic_6.8.0-139.139_amd64.deb extracted
chmod u+r extracted/boot/vmlinuz-6.8.0-139-generic
export SUPERMIN_KERNEL="$PWD/extracted/boot/vmlinuz-6.8.0-139-generic"
export SUPERMIN_MODULES=/lib/modules/6.8.0-139-generic
```

Refresh the version/path together if the installed host kernel changes. This
extracts a package into a private directory; it does not install a host package
or change `/boot` permissions.

The packaging command requires Python 3.11+, installed on Loupe. It refuses a
running VM or an image containing runner credentials/workspace. It uses libvirt
to flatten a separate volume, sanitizes that copy, replaces the builder's SSH
authorization with the bootstrap public key, and regenerates host keys at first
boot. The original builder disk is preserved. The catalog pins the version and
archive checksum. Boot a fresh VM from that catalog, verify its new machine ID,
SSH identity, Docker and mount behavior, and test an ordinary guest reboot before
allowing jobs. Keep the prior box and cold VM disk until the canary is accepted.

## Backups and rollback

Before editing Loupe, keep a mode-0700 backup directory with a mode-0600 archive
of deployment scripts, Vagrant state (including keys), runner settings, and
plugin metadata. Save each domain XML and pool XML separately. These backups
contain credentials; never attach them to issues or PRs. Do not copy live qcow2
files as a purported consistent VM backup. Preserve a stopped original disk or
use a new canary, leaving existing disks untouched.

For a service rollback, first drain it. Save current settings, disable the new
service inside the guest, restore the backed-up scripts, and launch the legacy
script with its private `legacy-arguments.json` using a subprocess argument
array (never paste credentials into logs). The controller backup is per guest;
restoring `/runners` alone does not replace scripts already copied into guests.

For an image rollback, drain and shut down the canary, retain its disk for
inspection, and restore the previous version/settings or preserved cold domain.
Do not delete the old box or disk before verifying the replacement. Deleting the
new SSD pool is not necessary for rollback and must never delete an active VM's
storage.

## Validation

On Linux, `python3 test_runner.py -v` tests failure gates, cleanup bounds,
credential environment removal, duplicate-loop protection, and migration drain
recovery without making Docker or GitHub writes. `ruby test_vagrant.rb` renders
both cache branches through a probe DSL and checks export, credential-upload
and original-backup ordering without invoking Vagrant. Also run ShellCheck on the
shell scripts and `ruby -c` on both Vagrantfiles. Real Docker, mount, reboot,
packaging, and fresh-box tests are still required for a deployment.
