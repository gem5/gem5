# VirtIO 9P tests

These tests exercise the npfs-backed VirtIO 9P device (`VirtIO9PUfs`).

`test_lock_checkpoint.py` checks that a 9P request blocked at the server
survives a checkpoint. The guest boots from a host directory exported by
the device; its init, the gem5 resource `arm64-virtio-9p-lock-init`,
waits for a lock that a host process holds, and takes a checkpoint while
its request is outstanding.
The guest must get the lock, with no error, once the host releases it:
first in the simulation that took the checkpoint, then in one restored
from it.

The test is defined only when `NPFS_PATH` names an npfs source tree, at
the revision given in `src/dev/virtio/README.md`, so that the test's gem5
build includes the device. It downloads the guest's init, the kernel and
the bootloader from gem5 resources. The init's source and build
instructions are in `src/arm64-virtio-9p-lock-init` of the
[gem5-resources](https://github.com/gem5/gem5-resources) repository.

To run it by itself, run the following command in the tests directory:

```bash
NPFS_PATH=/path/to/npfs ./main.py run gem5/virtio_9p_tests
```
