# RISC-V Bare-Metal Unit Tests

This directory contains gem5 testlib tests for small RISC-V bare-metal
programs. Each test program should exit through RISC-V semihosting with status
0 on success and a non-zero status on failure.

The [scalar MMU tests](MMU.md) use individual workload resources. They
check the ACT4 pass message or the O3 load/store queue counters. Reaching
the instruction limit fails.

The shared `configs/riscv_baremetal.py` config accepts the binary path as its
first argument, so new tests can reuse the same system setup. Use `--cpu` to
select the `atomic` (default), `timing`, `minor`, or `o3` CPU. Add new prebuilt
binaries under `tests/test-progs/<name>/bin/riscv/baremetal/`, then add a
`(test_name, binary_path)` entry to `test.py`.

## ACT4 vector workloads

`test_rvv.py` runs 19 ACT4 workloads from `riscv-rvv-act-suite`
version `2.0.0` and two focused workloads from
`riscv-rvv-memory-suite` version `1.0.0`. One workload supplies
one ELF to the shared bare-metal runner. TestLib requires the ACT4 pass
message for each upstream ELF. For the focused tests, scalar checks and
a zero-status semihosting exit verify the result.

The ACT4 set includes unit-stride segmented, strided, strided segmented,
ordered indexed, and unordered indexed operations, plus vector addition
and reductions. Masking and short vectors with EMUL at least two occur
in selected sources. The ACT4 fault-only-first test uses valid memory.
Its conditional fault cases are omitted because the pinned gem5 ACT4
profile does not define the fault address. The focused
`segmented-ff` ELF checks an element-zero trap and a later suppressed
fault with the expected `vl` and data. The
`masked-index-stride` ELF checks suppressed accesses to a PMP-protected
page and verifies the faults when the same page is accessed without
masking.

Four two-field indexed ACT4 ELFs fail on gem5 and are kept as source
reproducers in [gem5-resources][rvv]. In the `masked-segment` reproducer
the fully masked store completes, then the fully masked `vlseg2e8.v`
takes a load access fault on the PMP-protected page. These cases are
excluded from Quick until their simulator behavior is corrected.

Run the focused suites from `tests/` with

```sh
./main.py list gem5/riscv-unittests/riscv_baremetal -q --suites |
    grep '/test_rvv.py:'
```

For local builds set `GEM5_RESOURCE_JSON` to the generated
`build/local.json` and use `--bin-path` for a separate resource cache.

[rvv]: https://github.com/gem5/gem5-resources/pull/95
