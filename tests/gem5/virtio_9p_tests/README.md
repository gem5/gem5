# VirtIO 9P tests

These tests exercise the npfs-backed VirtIO 9P device (`VirtIO9PUfs`).

`test_lock_checkpoint.py` checks that a 9P request blocked at the server
survives a checkpoint. The guest boots from a host directory exported by
the device; its init (`guest/lock_init.c`) waits for a lock that a host
process holds, and takes a checkpoint while its request is outstanding.
The guest must get the lock, with no error, once the host releases it:
first in the simulation that took the checkpoint, then in one restored
from it.

The test is defined only when `NPFS_PATH` names an npfs source tree, at
the revision given in `src/dev/virtio/README.md`, so that the test's gem5
build includes the device. It also needs a C compiler for static aarch64
Linux programs: `aarch64-linux-gnu-gcc`, or `gcc` on an aarch64 host. It
downloads the kernel and bootloader from gem5 resources.

To run it by itself, run the following command in the tests directory:

```bash
NPFS_PATH=/path/to/npfs ./main.py run gem5/virtio_9p_tests
```
