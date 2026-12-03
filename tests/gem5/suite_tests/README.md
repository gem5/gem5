# Suite Tests

These tests load the RISC-V vertical microbenchmark suite and the x86 Ubuntu
24.04 NPB and GAPBS suites, and run their first workload to 10 billion ticks.
The legacy `npb-benchmark-suite` and `gapbs-benchmark-suite` resources select
Ubuntu 18.04 disks; these tests use their Ubuntu 24.04 replacements.

`x86-ubuntu-24.04-gapbs-suite` 1.0.0 contains 40 workloads: eight algorithms
with test, train, set, facebook and LiveJournal1 inputs. The suite pins each
workload to version 1.0.0, which uses `x86-ubuntu-24.04-gapbs-img` 1.0.0 and
`x86-linux-kernel-6.8.0-52-generic` 1.0.0. Input groups select an algorithm
(e.g., `cc`) or an input (e.g., `test`). Its first workload is the CC test
input, so the smoke test uses a small graph.

These smoke tests check that the workload is loaded correctly.
To run these tests by themselves, run the following command in the tests
directory:

```
./main.py run gem5/suite_tests
```
