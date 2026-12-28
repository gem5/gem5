# Scalar RISC-V page table tests

`test_mmu.py` runs a subset of the [RISC-V Architectural Certification
Tests][act] (ACT4) in full-system mode. The `riscv-mmu-act-suite` resource
groups 33 workloads at version `1.0.0`. Each workload pins a single ELF
and supplies its CPU profile and extensions. TestLib lists each workload ID
and version so discovery works offline and each run fetches only its ELF.
See [gem5-resources][src] for sources, build instructions, input groups
and the local resource catalog.

Each ACT test runs on an atomic CPU with V disabled. Both walkers connect
to the memory bus. The Sv39 A/D and PMP tests also run on a timing CPU.
The Sv39 Svadu S-mode test also runs on O3. It stores through one
virtual address and loads through another mapping of the same physical
word, so the load must observe the older store even if it translates
first. The H extension currently requires atomic operation.

- Sv39 covers invalid leaves, reserved R/W/X combinations, non-leaf
  D/A/U bits, misaligned superpages, MXR, SUM and U/S permissions.
  Sv48 and Sv57 repeat invalid PTE, misalignment and MXR checks.
- PMP tests deny access to page tables in S and U mode. Svnapot tests
  cover valid mappings, reserved encodings and a CPU without Svnapot.
- Svade and Svadu test faulting versus hardware updates of A/D bits,
  including faults that must leave the PTE unchanged. The Svadu tests
  set `menvcfg.ADUE` themselves.
- Sv39x4 tests cover G-stage permissions and PTEs, guest address width,
  combined VS/G translation, implicit VS page table accesses, guest
  faults and the interaction of `menvcfg.ADUE` with `henvcfg.ADUE`.

ACT compares data and trap signatures against Sail results. A passing
run requires a semihosting application exit with status 0 and the ACT
pass summary for the requested source in `system.platform.terminal`.
On failure check that file for ACT's signature diagnostics.

## O3 split accesses

The [two scalar O3 tests][split] in `riscv-o3-split-suite` supplement
ACT4. The Svadu alias uses an aligned word. The misaligned-page tests
check superpage mappings. Neither exercises an eight-byte access split
across two nonadjacent physical pages.

Only these two workloads enable misaligned accesses to RAM. Both ELFs
check the loaded values and return a nonzero semihosting status on a
mismatch or trap. TestLib also checks the following O3 statistics.

- `riscv-o3-split-replay-run` requires a memory ordering violation. A
  younger split load must replay when an older store aliases only the
  second half of the load.
- `riscv-o3-split-forward-run` requires two forwarded loads. One reads
  the upper word of a split store. The other reads the full doubleword
  through a different pair of virtual pages.

## Running the tests

From `tests/`, with `build/ALL/gem5.opt` built, run

```sh
./main.py list gem5/riscv-unittests/riscv_baremetal -q --suites
./main.py run gem5/riscv-unittests/riscv_baremetal --skip-build
```

To trace two-stage walks and PTE updates, run from the gem5 root

```sh
build/ALL/gem5.opt --debug-flags=PageTableWalker,Faults,CoherentXBar \
    --debug-file=walker.trace \
    tests/gem5/riscv-unittests/riscv_baremetal/configs/riscv_baremetal.py \
    --workload riscv-mmu-act-svadu-h-sv39x4-implicit-adue-run 1.0.0 \
    --max-insts=100000
```

Look for `[GSTAGE]` and walker `SwapReq` packets in `m5out/walker.trace`.
The total number of swaps is in `system.membus.transDist::SwapReq` in
`m5out/stats.txt`.

[act]: https://github.com/riscv/riscv-arch-test
[src]: https://github.com/gem5/gem5-resources/tree/ad2eb7f0a24b0030d8709b7575274475a1c1dffc/src/riscv-mmu
[split]: https://github.com/gem5/gem5-resources/tree/f68a1b31616e3fdd2392aeb13795189f7cb73ce2/src/riscv-o3-split
