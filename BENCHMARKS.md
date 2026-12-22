# Benchmarks

## Full-step timing

The same engine runs through integration, pair search, exact disk-distance checks, contact solving, and both wall projections. One mode uses sweep-and-prune. The reference mode checks every unordered pair and uses the same contact geometry and solver. It streams pairs in ID order without building a quadratic list.

| Disks | Sweep p50 | All pairs p50 | Sweep p95 | All pairs p95 |
| ---: | ---: | ---: | ---: | ---: |
| 100 | 0.010 ms | 0.040 ms | 0.030 ms | 0.072 ms |
| 1,000 | 0.248 ms | 4.642 ms | 0.430 ms | 5.817 ms |
| 10,000 | 4.932 ms | 454.086 ms | 10.247 ms | 590.174 ms |

At 100 disks both paths finish in tens of microseconds at the median. At 10,000 disks, sweep-and-prune's median fits within the 8.333 ms interval for a 120 Hz simulation. Its p95 exceeds that interval on this host.

### Method and reproduction

- Intel Xeon Platinum 8370C at 2.80 GHz, Debian 13 Linux x86-64 (kernel 6.18.64), GCC 14.2. A single benchmark thread was pinned to logical CPU 4 on a shared VM.
- Build flags `-O3 -std=c++20 -Wall -Wextra -Wpedantic -Werror -fno-fast-math -ffp-contract=off`.
- One seeded, jittered near-contact lattice per size, with gravity and both disk and wall contacts. The 1.02 m spacing stays fixed as the arena grows. The fixed seed is `20261221`.
- Three fresh processes each measured 30 ticks per mode and disk count after five warm-up ticks. The two modes started from matched worlds and alternated which ran first. Outside the timed region, the harness compared body state bit for bit and verified matching disk and wall contact counts after every tick.
- Each table entry is the median of the three process-level statistics. The p95 uses nearest rank per 30 ticks. At 10,000 disks, sweep p95 ranged from 6.432 to 11.643 ms across processes. The all-pairs p95 ranged from 579.575 to 783.025 ms. These results characterize this workload and reference algorithm.

Run `make benchmark-steps` for three trials. To match the isolation of the recorded run, build with `make build/step-benchmark` and run `taskset -c <allowed-cpu> build/step-benchmark 30 1` in three fresh processes. The [raw timing samples](step-benchmark-results.json) include per-trial candidate, disk contact, and wall contact counts.

## Memory layout

The microbenchmark runs the same fixed-step free-flight integration loop over 262,144 bodies. The array-of-structs (AoS) layout stores complete body records together. The struct-of-arrays (SoA) layout stores each field in a contiguous array and lets the integration loop traverse only position and velocity.

| Metric | Array of structs | Struct of arrays |
| --- | ---: | ---: |
| Median tick time (p50) | 1.471 ms | 0.605 ms |
| p95 tick time | 3.028 ms | 1.218 ms |
| p99 tick time | 5.436 ms | 2.336 ms |
| p99 minus p50 | 3.965 ms | 1.751 ms |
| Estimated throughput at p50 | 178 million body updates/s | 433 million body updates/s |
| Body storage | 16 MiB | 15 MiB |

Each latency cell is the median of the corresponding statistic from three trials. Throughput divides 262,144 bodies by p50. Storage uses allocated element capacity and excludes the process, allocator metadata, and timing buffers. Each trial compared every final body field across layouts to verify equal results.

### Method and reproduction

- Linux x86-64, Debian 13, kernel 6.18.64, GCC 14.2.0. Intel Xeon Platinum 8370C at 2.80 GHz, single-threaded, pinned to one logical CPU in a shared VM.
- Three separate process runs with fixed seed 739391. Each run did 32 warm-up ticks and timed 240 ticks per layout. The layout that ran first alternated. The timers exclude allocation, initialization, and final state validation.
- Run `make reproduce` for a new trial. For repeated trials, run `build/physics_benchmark` three times. On Linux, optionally prefix each run with `taskset -c <allowed-cpu>` to fix CPU affinity. [Recorded trial JSON](benchmark-results.json).
- This workload excludes broadphase, contacts, wall constraints, and graphics. Results estimate one memory-access pattern. Measurements ran in a shared VM. Observed p99 ranges were 3.784–6.290 ms for AoS and 1.840–2.567 ms for SoA.

## Collision candidate filtering

The 48-disk scene executes 720 ticks with gravity, disk contacts, and arena walls. It produced 23,427 bounding-box candidates versus 812,160 hypothetical all-pairs narrowphase checks. The narrowphase found 13,891 disk contacts. The wall projections handled 15,904 axis contacts. These are event counts, and the same pair or wall can appear across multiple ticks.

Sweep-and-prune still performs its own bounds comparisons and ordering work. The 97.1% reduction measures the number of pairs sent to narrowphase.
