# Protected Loupe resource cache

These are the host publisher, lease coordinator, guest lifecycle helper and
installer used by Loupe's runners. The controller scripts remain one directory
above. The container-hook implementation is reconstructed from a pinned upstream
revision and a complete local patch; generated JavaScript is not committed.

## Resource and job lifecycle

The host publishes the approved `pinned-resources.json` files into
`/runners/gem5-protected-resources`. It verifies each resource's pinned gem5 MD5
and records SHA256 and expanded size. A historical writable-cache hit is copied
and verified into an independent inode. A miss is downloaded from an approved
HTTPS gem5 distribution endpoint and decompressed when requested by metadata.
For tar resources the publisher extracts regular files and directories in private
staging, verifies the tree using gem5's directory MD5, and publishes the tree
at the resource path. Later generations can hardlink the verified member files.
The MI355X smoke checkpoint uses this layout. Publication never trusts
an unverified guest cache entry or hardlinks from the writable source cache.

Single-file resources live in immutable content-addressed objects. Each generation
hardlinks those objects into the flat `RESOURCE_ID-RESOURCE_VERSION` layout
expected by gem5; the host changes `current` atomically after publication. The
pinned manifest includes the large Ubuntu 24.04 images for ARM, x86 and RISC-V,
GAPBS, NPB, Ubuntu 18.04, GPU/NPB images and their kernels. Retention is independent
of whether Daily or Weekly workflows request them. Updating resource metadata
requires a trusted operator to review and update the pinned manifest.

At job-container preparation, the guest helper acquires a durable host lease for
one specific generation, then mounts a private OverlayFS view. Its lower is that
immutable generation; its writable upper and work directories are local to the
VM and unique to the job. The hook binds the merged view into job and action
containers, defaults `GEM5_RESOURCE_DIR` when not explicitly set, remaps existing
`/gem5-resource-cache` mounts, and supplies TestLib's conventional
`tests/gem5/resources` path through an untracked temporary symlink. Checkout
removes and recreates only its own alias. Tracked files, nonempty directories
and unexpected symlinks are never replaced. Explicit resource directories are
preserved, including the workflows' local CPU/FDP/m5threads fixtures.

Cached images are read directly without an initial per-job copy. Writes can
cause OverlayFS copy-up and consume private VM space. Missing resources download
into the private upper. Those misses and modifications are discarded after the
job; they do not update the host's trusted store. Small legacy fixtures retain
their ordinary download and remote timestamp-check paths. Workflows and gem5
source do not need changes.

Hook completion only marks the session finished. After `Runner.Worker` exits,
the controller removes **all** Docker containers, including nested unlabeled
consumers, then invokes `gem5-resource-view cleanup-all`. The helper verifies
there are no workers or containers, unmounts each view without lazy detachment,
releases its lease and removes private state. Only then is `_work` deleted.
Startup performs the same recovery before registering another runner. Busy
mounts, unknown process state or uncertain lease replies retain recovery state
and stop the controller. An existing drain or quarantine prevents startup work.

The publisher and lease coordinator serialize generation selection, lease
persistence and pruning with `publisher.lock`. Large object I/O uses a separate
maintenance lock so it does not hold that short publication lock. Current and
leased generations cannot be pruned. There are three generation slots; when
all slots are protected, publication stops and retains the working generation.
Leases have **no automatic expiry**. A genuinely orphaned lease requires an
operator to prove its VM session has no remaining consumers before reconciling
it under the same lock. Process-crash staging files are reclaimed by the next
publisher under the exclusive maintenance lock. Objects disappear only after
no generation links them.

The historical `/runners/gem5-resource-cache` is a separate source cache. Its
existing export is preserved. The publisher reads it but does not populate or
prune it; its historical accumulation is not governed by generation retention.

## Host and guest protection

The protected store has a separate libvirt filesystem export with `<readonly/>`
on the QEMU backend. The guest additionally mounts it read-only at
`/mnt/gem5-resource-master`, with `cache=loose` for immutable payloads. The helper
gets the generation name from the coordinator rather than resolving a cached
`current` symlink in the guest. An ordinary generation refresh needs **no VM
reboot**: existing jobs keep their leased lower and new jobs acquire the newly
published generation.

Private control data is outside the entire exported store:
`/runners/loupe-resource-cache/control`, mode 0700. It contains the token map,
TLS key, leases, authenticated guest known-host keys and private enrollments.
The coordinator listens only on host `127.0.0.1:8444`. The host supervisor opens
strictly authenticated SSH reverse forwards to each configured running VM:
`127.0.0.1:18444` in the guest forwards to host `127.0.0.1:8444`. Guest requests
use `https://127.0.0.1:18444`, a pinned CA and a distinct per-VM bearer token.
The server certificate includes the IP SAN `127.0.0.1`. No host firewall change
or unauthenticated network listener is needed.

The API exposes health, acquire and release only. Token authentication scopes
leases to a VM, bodies and socket/lock waits are bounded, and request credentials
are not logged. The guest config is root-only. QEMU's read-only export protects
the host master even from guest root; the existing VM trust model still applies
to job-private data and the legacy writable export.

## Source and installation map

| Maintained source | Installation or generated counterpart |
| --- | --- |
| `publish_resources.py`, `lease_service.py`, `host_maintenance.py`, `host_guest.py`, `pinned-resources.json` | `/runners/loupe-resource-cache/` |
| `host-config.example.json` | Private `host-config.json` with deployment paths |
| `runtime-manifest.json` | Frozen public source and artifact hashes on the host |
| Parent `action-run.sh`, `runner-cleanup.py` | Host `/runners/`, then guest `/home/vagrant/` |
| `gem5_resource_view.py` | Guest `/usr/local/sbin/gem5-resource-view` |
| `install_guest.py` | Trusted drained-guest installation, using private stdin |
| `rollback_guest.py` | Private per-guest pre-install backup directory |
| `container-hooks.patch`, `container-hooks-VERSION.json` | Verified generated hook bundle in `/opt/gem5-resource-hooks/` |
| Parent `Vagrantfile` | Private deployment substitutions and read-only export |

The installer generates the protected mount unit, module-load file and runner
service drop-in. It records the actual mount tag and the private per-VM TLS/token
configuration. Installation saves durable original ownership/modes and atomic
backups before overwriting live files. It refuses Workers, Listeners, any Docker
containers or prior resource sessions. It never starts the runner itself.

The public Vagrant template contains placeholders for VM IDs, host prefix,
GitHub organization and PAT. Select enrollment payloads using the
[current Loupe VM list](../README.md#current-loupe-deployment).
Keep private configurations, keys, enrollments and generated state outside
the repository.
Do not copy a rendered credential-bearing Vagrantfile into a public checkout.

## Build the container hooks

The local changes retain upstream MIT licensing; `container-hooks.LICENSE` and
`container-hooks.NOTICE` accompany the patch. `container-hooks-VERSION.json`
records the upstream commit, source and bundle digests and exact build tools.
The complete patch includes the new tests and source files.

With Node v24.22.3, npm 11.6.2, Git and Python available:

```sh
./build-container-hooks.sh /tmp/loupe-hooks-built
```

The output directory must not already exist. The script fetches the pinned
upstream commit, applies the complete patch, verifies all recorded source hashes,
uses the unchanged upstream npm lockfiles, builds and tests the hook, and verifies
the resulting JavaScript and dependency-license digests. It writes `index.js`,
`licenses.txt`, `LICENSE`, `NOTICE` and `VERSION.json`. No Node/npm installation
is required inside guests; their installed Actions runner supplies Node.

`runtime-manifest.json` records the deployed artifact hashes. A newly packed tar
can differ in metadata while its five installed files remain byte-identical.

Package exactly these five regular files for the installer:

```sh
tar -C /tmp/loupe-hooks-built -czf container-hook-bundle.tar.gz \
    index.js licenses.txt LICENSE NOTICE VERSION.json
```

## Script failures in job containers

For `run_script_step`, Docker can return the same status for a failed
`docker exec` and for a command that ran and failed. A small `sh` wrapper
inside the job container runs the original argument vector and reports its
exit status on failure. The hook checks that the report matches the Docker
status. Failures during setup, resource alias handling or Docker execution
still fail the hook.

Stock Actions runner v2.338.2 treats every nonzero hook status as a container
implementation failure. On that runner, the hook prints the step failure and
preserves the exit code, so the runner still appends its administrator warning.
Removing the warning requires the companion [runner patch](runner-step-exit.patch)
for [actions/runner v2.338.2](https://github.com/actions/runner/tree/v2.338.2)
(`d1eb12d4b115c301201de27d667284e1a80f2ab5`, MIT, see
[license](runner-step-exit.LICENSE)). Apply it with `git apply` in that
source tree and build the worker separately from the hook.

The patched worker advertises `supportsStepExitCode` in the script request.
Only then can the hook report a failed step through `stepExitCode` in the
response file and return success itself. The worker passes that status to
the normal step handler. An unwritable response file fails the hook. Neither
patch changes the handling of separate Docker container actions.

Before rollout, verify a passing script, a script exiting 17, and an
unavailable container on a canary. The second should fail the step with
code 17 and no administrator warning. The third should fail the hook.
An unpatched worker update restores the stock warning. The deployment
hashes in `runtime-manifest.json` describe the previous bundle until rollout.

## Initial host setup and new runners

Run host operations as the existing trusted `vagrant` account. Guest root
operations are separate. Keep all control data private before creating any
credentials. Copy the maintained tools to `/runners/loupe-resource-cache`, the
parent controller scripts to `/runners`, and a reviewed private Vagrantfile and
settings to the deployment directory. Use `host-config.example.json` as the
host-config template. Do not replace an existing installation's tokens or CA
while it has outstanding sessions.

Keep the host tools directory and its control directory mode 0700. The deployed
TLS identity uses `control/server-cert.pem` as both the public server certificate
and pinned guest trust anchor, with its private key at `control/server-key.pem`.
For a new installation, create a self-signed server certificate containing the IP
SAN `127.0.0.1`, and keep the private key mode 0600. Never include the private key
in an enrollment payload. Preserve an existing installation's certificate and
client tokens during ordinary source updates.

Create `control/clients.json` as a mode-0600 regular file with this schema:

```json
{"clients": {"loupe-1": "REPLACE_WITH_A_DISTINCT_RANDOM_TOKEN_AT_LEAST_32_CHARACTERS"}}
```

Use a different cryptographically random token for each configured VM. Populate
`control/known_hosts` with each guest's authenticated SSH host key under its
`loupe-N` alias. Use a previously trusted key or retrieve it through an
authenticated host/console path; an unauthenticated scan alone is not enrollment.
The transport uses existing private keys under
`/runners/.vagrant/machines/NAME/libvirt/private_key` and refuses changed host
keys. Keep archived recovery state for the older retired `loupe-13`
separate from the active machine's current Vagrant/cache identity.

Publish the first generation before enabling jobs:

```sh
cd /runners/loupe-resource-cache
python3 publish_resources.py --manifest pinned-resources.json \
    --store /runners/gem5-protected-resources \
    --source-cache /runners/gem5-resource-cache \
    --leases control/leases.json
python3 host_maintenance.py ensure
```

The host supervisor maintains the lease service and reverse forwards, restarts
failed children and terminates them if the supervisor dies. It bounds logs.
Install these entries in the maintenance account's crontab, preserving existing
entries:

```cron
@reboot /usr/bin/python3 /runners/loupe-resource-cache/host_maintenance.py ensure
* * * * * /usr/bin/python3 /runners/loupe-resource-cache/host_maintenance.py ensure
23 */6 * * * /usr/bin/python3 /runners/loupe-resource-cache/host_maintenance.py maintain
```

For every configured VM, prepare a private mode-0600
`control/enrollment/NAME.json` inside a mode-0700 enrollment directory. Its schema
is:

```text
{
  "files": {"PUBLIC_FILENAME": "BASE64_ENCODED_PUBLIC_FILE_BYTES", ...},
  "master_tag": "FIRST_31_HEX_CHARACTERS_OF_MD5_OF_ABSOLUTE_STORE_PATH",
  "lease_ca": "PUBLIC_CA_PEM",
  "config": {
    "vm": "loupe-N",
    "token": "THIS_VM_TOKEN_FROM_CLIENTS_JSON",
    "lease_url": "https://127.0.0.1:18444"
  }
}
```

The six `files` entries are `install_guest.py`, `gem5_resource_view.py`,
`rollback_guest.py`, parent `action-run.sh`, parent `runner-cleanup.py`, and
`container-hook-bundle.tar.gz`. Include the final reviewed public sources and
verified bundle, not files copied from a running credential-bearing guest.
Vagrant reads only the selected VM's private payload, uploads it into an already
private guest directory, and deletes it after installation. Its trusted wrapper
replaces `master_tag` with the actual mounted 9p device tag and supplies
`expected_drain_marker` from the existing drain. A preexisting drain is retained;
a newly created provisioning drain is removed only after successful installation
and only if its marker still matches. Failure keeps the VM drained.

For example, from `/runners/loupe-resource-cache`, this regenerates payloads
using the existing identities without printing credentials. Build the verified
bundle first. The server's public certificate is the pinned guest trust anchor;
its private key is never read into a payload.

```sh
python3 - <<'PY'
import base64
import hashlib
import json
import os
import re
import tempfile
from pathlib import Path

root = Path.cwd()
settings = json.loads((root / "host-config.json").read_text())
control = Path(settings["control"])
clients = json.loads((control / "clients.json").read_text())["clients"]
for name, token in clients.items():
    if not re.fullmatch(r"loupe-[1-9][0-9]*", name) or len(token) < 32:
        raise ValueError("Invalid existing client configuration")
paths = {name: root / name for name in (
    "install_guest.py", "gem5_resource_view.py", "rollback_guest.py",
    "container-hook-bundle.tar.gz",
)}
for name in ("action-run.sh", "runner-cleanup.py"):
    paths[name] = root.parent / name
files = {name: base64.b64encode(path.read_bytes()).decode()
         for name, path in paths.items()}
certificate = (control / "server-cert.pem").read_text()
enrollment = control / "enrollment"
enrollment.mkdir(mode=0o700, exist_ok=True)
enrollment.chmod(0o700)
for name, token in clients.items():
    payload = {
        "files": files,
        "master_tag": hashlib.md5(settings["store"].encode()).hexdigest()[:31],
        "lease_ca": certificate,
        "config": {"vm": name, "token": token,
                   "lease_url": "https://127.0.0.1:18444"},
    }
    fd, temporary = tempfile.mkstemp(prefix="." + name, dir=enrollment)
    try:
        with os.fdopen(fd, "w") as output:
            json.dump(payload, output)
            output.write("\n")
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, enrollment / (name + ".json"))
        directory = os.open(enrollment, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    finally:
        Path(temporary).unlink(missing_ok=True)
PY
```

Adding a new token to `clients.json` also requires an intentional coordinator
restart under the host supervisor so it loads the new client map. Verify the
existing process identity before stopping it; preserve the durable lease file.
`ensure` checks supervision but intentionally does not reload client credentials.
Keep the new VM drained until its authenticated forward and lease requests pass.
Do not rotate an existing VM's token while it has outstanding sessions.

For a new VM, create its private enrollment first and boot it without provisioning
so its new SSH identity can be authenticated. Keep the guest drained, provision
only after key enrollment, verify mounts, service configuration and cache access,
then explicitly resume it. Provisioning refuses an active controller. Existing
VMs require a natural job-boundary drain; stop neither a busy service nor a VM.

The persistent libvirt filesystem element is equivalent to:

```xml
<filesystem type="mount" accessmode="mapped">
  <driver type="path" wrpolicy="immediate"/>
  <source dir="/runners/gem5-protected-resources"/>
  <target dir="FIRST_31_HEX_CHARACTERS_OF_MD5_OF_ABSOLUTE_STORE_PATH"/>
  <readonly/>
</filesystem>
```

The installed vagrant-libvirt 0.12.2 provider generates this backend protection
from `readonly: true`. Adding the filesystem to an existing domain requires a
saved inactive definition and a graceful shutdown/start after draining; a normal
generation refresh does not. Save the original inactive XML first. The root guest
installer mounts the share read-only, applies its unit/drop-in and checks it.
Never rebuild or destroy an existing VM to activate this cache.

## Updates, recovery and rollback

To refresh approved payloads, update the reviewed pinned manifest and run
`python3 host_maintenance.py maintain`. Scheduled maintenance does the same every
six hours. An unchanged manifest verifies existing objects and keeps its
generation. New publication is atomic, and active leases keep older generations
available. Do not manually replace files inside a published generation.

Inspect `publisher-status.json` in the store and private logs in the control
directory. Inside a guest, `sudo /usr/local/sbin/gem5-resource-view status` reports
sessions without credentials. If cleanup fails, leave its state and drain in
place; resolve the remaining Worker, Docker consumer, mount or transport failure
before rerunning cleanup. Do not erase an upper directory, lazily detach a view
or delete a lease to bypass a failed cleanup.

Runtime script or hook upgrades require drained guests and refreshed private
enrollments. Replacing only host source does not replace guest installed copies.
Preserve the current private token/CA identity during an ordinary source upgrade.
A changed read-only export definition additionally needs a graceful VM restart.

The deployment installer saves pre-install originals and metadata under
`/var/backups/gem5-resource-cache-20261202`. To roll back, drain the guest, wait
for Worker and Listener exit, remove all containers and clean its resource views,
then run the backed-up `rollback.py` as root. It restores exact original files,
ownership and modes, disables the protected mount and reloads systemd. It never
starts the runner. Restore the separately saved inactive host XML only after a
graceful shutdown if removing the protected export. Keep the protected store,
private backups and control state until no guest or lease still needs them.

## Offline verification

From the parent directory on Linux:

```sh
python3 test_runner.py -v
ruby test_vagrant.rb
python3 -m unittest discover -s loupe-resource-cache -p 'test_*.py' -v
```

These exercise mocked controller/guest operations, actual loopback TLS, durable
lease serialization, publisher verification/GC/recovery and failure ordering.
They do not contact GitHub or make production Docker/libvirt changes. Hook tests
are included in the verified build above. Real deployment additionally requires
read-only-backend, OverlayFS, cancellation/recovery, actual runner-hook and
ordinary TestLib cache-hit checks before a VM is resumed.

## Docker image cache

The eleven VMs keep their own Docker stores. To avoid fetching the same
large layers from GHCR on each VM, the host mirrors the Linux amd64
objects of `ghcr.io/gem5/ubuntu-26.04_all-dependencies:latest` under
`/runners/gem5-protected-resources/docker/v2`. These are separate from
the leased gem5 resource generations. Only the host writes the mirror.

The host uses anonymous read access to this public package. Every five
minutes it checks the OCI index, reuses previously verified digest files
of the expected size and downloads missing manifests, configuration,
attestation and layers. The publisher checks descriptor sizes and SHA256
before publishing, limits referenced objects to 4 GiB per refresh and
removes obsolete digests after a successful refresh. A failed download
leaves the last complete mirror available.

Each guest serves the files with BusyBox on `127.0.0.1:987` from the
read-only 9p mount. Docker's containerd image store consults this endpoint
for pull requests by digest under `ghcr.io`. **GHCR resolves tags.** The
mirror cannot push or resolve tags. Missing objects, including objects
from other repositories and new layers awaiting refresh, fall through
to GHCR. The mirror cannot make an offline `:latest` pull succeed.

### Installation and rollback

On Loupe, install `cache_image.py` alongside `host_maintenance.py` and
run it once as the host's `vagrant` user with Python 3 and curl. Add the
following line to the same user's crontab, preserving existing entries.

```cron
*/5 * * * * /usr/bin/python3 /runners/loupe-resource-cache/cache_image.py
```

After provisioning the protected mount, check that guest Docker uses the
containerd image store and that BusyBox provides `httpd`. Check that port
987 on loopback and the two destination files are unused. From a trusted
copy of this directory in each guest, install the service before enabling
the mirror. Existing per-registry settings require separate reconciliation.

```sh
sudo install -m 0644 gem5-image-cache.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now gem5-image-cache.service
sudo systemctl is-active gem5-image-cache.service
# Wait for the listener and verify a known digest from the host store.
url=http://127.0.0.1:987/v2/gem5/ubuntu-26.04_all-dependencies
curl -fsS --retry 5 --retry-connrefused "$url/manifests/${digest:?}" |
    sha256sum
# Check that the returned SHA256 matches before proceeding.
sudo install -d -m 0755 /etc/docker/certs.d/ghcr.io
sudo install -m 0644 ghcr-hosts.toml /etc/docker/certs.d/ghcr.io/hosts.toml
docker pull ghcr.io/gem5/ubuntu-26.04_all-dependencies:latest
```

Verify the digest against GHCR. A warm pull does not exercise layer
downloads. For a cold test, use an isolated Docker daemon with its own
empty containerd store. Check its debug log for blob requests to the
loopback endpoint and tag resolution at GHCR. Test a different image to
verify fallback. Do not clear a working runner's Docker store for a test.

To revert, remove only the installed `ghcr.io/hosts.toml` after checking
its hash, disable and stop `gem5-image-cache.service`, remove its unit and
reload systemd. Remove the publisher's crontab line after all guests have
switched back. The independent eviction policy can be reverted by restoring
the saved `runner-cleanup.py` in both host locations and on each guest.
Neither change requires a Docker restart on the deployed versions.
