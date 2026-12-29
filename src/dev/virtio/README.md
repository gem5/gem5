# VirtIO 9P UFS Backend

gem5 can build an optional VirtIO 9P backend backed by npfs/ufs. This backend
exports a host directory directly to the guest and serializes the npfs state in
gem5 checkpoints, which allows a 9P-mounted root filesystem to survive
checkpoint and restore.

A checkpoint saves the 9P connection state but not the exported directory.
On restore the server reopens the guest's files by path: a file changed since
the checkpoint comes back with its new contents, without warning, and gem5
exits if a file the guest was using is gone or cannot be opened. For a
reproducible restore, save a copy of the directory when taking the checkpoint
and put it back at the same path before restoring. Restore with the same
`confine` setting too, since a confined server saves paths relative to the
exported directory and an unconfined one saves full host paths.

The backend is written against npfs revision
`4a958e1f49cafac996ddc650ec6261d344d7966d`. Earlier revisions neither
interrupt a request that the drain for a checkpoint flushes, so the
checkpoint waits for the request to finish, up to `drainTimeout`, nor ensure
that a reply reaches gem5 before the flush's answer. Later revisions may
change the `ufs_start` interface. Build the two libraries gem5 links against,
then pass the npfs source directory to SCons:

```sh
git clone https://github.com/lionkov/npfs.git /path/to/npfs
git -C /path/to/npfs checkout 4a958e1f49cafac996ddc650ec6261d344d7966d
make -C /path/to/npfs/libnpfs
make -C /path/to/npfs/libufs
scons -j8 build/ARM/gem5.opt NPFS_PATH=/path/to/npfs
```

`NPFS_PATH` must point at a tree containing `include/`, `libnpfs/libnpfs.a`,
and `libufs/libufs.a`. Builds without `NPFS_PATH` still include the existing
VirtIO 9P proxy classes, but the `VirtIO9PUfs` SimObject is not available.

Only exporting a host directory requires this backend. `--vio-9p` on its own
still uses the diod server and works in any build.

A checkpoint may be taken while a guest request is blocked at the server, for
example a lock that another host process holds. The drain then interrupts the
request and sends it again after the simulation resumes or is restored, so
the guest never sees the checkpoint. `tests/gem5/virtio_9p_tests` checks this;
it runs when `NPFS_PATH` is set in the environment of the test run.

Replay covers a lock request still waiting at the server, not a lock the guest
already holds. npfs takes the guest's locks with `fcntl` in the gem5 process,
and a restore, even with a saved copy of the directory put back, reopens the
file without taking the lock again. The lock stays with the gem5 process that
took it until that process exits; after that, another process can take a lock
that the restored guest believes it holds.

npfs answers the drain's flushes within milliseconds, so a longer wait means
that a server thread is stuck where a signal cannot reach it, such as in a hung
host file system. If the server has not taken the flushes and answered them
within the device's `drainTimeout`, 60 seconds by default, gem5 exits without
taking the checkpoint and names the requests still at the server.

For ARM full-system boots with `configs/example/arm/fs_bigLITTLE.py`, use a
host directory as the guest root filesystem with:

```sh
build/ARM/gem5.opt configs/example/arm/fs_bigLITTLE.py \
    --kernel /path/to/vmlinux \
    --bootloader /path/to/boot.arm64 \
    --bootloader /path/to/boot.arm \
    --rootfs-dir /path/to/root-directory
```

`--rootfs-dir` exports the directory through VirtIO 9P, sets the 9P mount tag
to `/dev/root`, and adds the kernel arguments needed for a 9P root mount:
`rootfstype=9p` and `rootflags=trans=virtio,version=9p2000.L`.

Use `--vio-9p-root DIR` to export a directory without making it the guest root,
and `--vio-9p-tag TAG` to override the mount tag. Pass
`--debug-flags=VIO9PUfs` for verbose output from the embedded npfs/ufs server.

By default the server resolves guest paths under the exported directory but
does not stop a path, through `..` or a symlink, from naming a host file
outside it. Set the device's `confine` parameter to make the exported
directory the root directory of the server's worker threads. Confinement calls
`unshare(CLONE_FS)` and `chroot`, so gem5 then needs `CAP_SYS_CHROOT` and, in
a container, a seccomp profile that allows `unshare`; Docker's default profile
does not. Without either, gem5 exits at startup.
