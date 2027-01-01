# gem5 to Streamline converter

**Deprecated.** The [Streamline converter](m5stats2streamline.py) may be
removed in a future release. It expects the statistics `final_tick` and
`sim_freq`. Current gem5 runs produce `finalTick` and `simFreq`, so the
converter cannot determine the simulation frequency.

This deprecation only affects the converter. gem5 can still record Arm
context switches.
