# Benchmarks

## Full-step timing

The same engine runs through integration, pair search, contact detection, and iterative disk and wall solving. One mode uses sweep-and-prune. The reference mode streams every unordered pair in ID order without building a quadratic list. Both modes use the fast squared-distance rejection and the same contact solver.

| Disks | Sweep p50 | All pairs p50 | Sweep p95 | All pairs p95 |
| ---: | ---: | ---: | ---: | ---: |
| 100 | 0.018 ms | 0.020 ms | 0.030 ms | 0.033 ms |
| 1,000 | 0.315 ms | 1.289 ms | 0.682 ms | 2.071 ms |
| 10,000 | 5.282 ms | 123.499 ms | 6.878 ms | 158.061 ms |

At 100 disks, the timing ranges overlap. At 10,000 disks, sweep-and-prune’s median was 23.4 times faster in this scene. On the measured host its median and p95 were within an 8.333 ms interval, the budget for a 120 Hz tick. This includes engine work and leaves rendering and application work outside the measurement.

### Method and reproduction

- Intel Xeon Platinum 8370C at 2.80 GHz, Debian 13 Linux x86-64 (kernel 6.18.64), GCC 14.2. A single benchmark thread was pinned to logical CPU 4 on a shared VM.
- Build flags `-O3 -std=c++20 -Wall -Wextra -Wpedantic -Werror -fno-fast-math -ffp-contract=off`.
- One seeded, jittered near-contact lattice per size, with gravity and both disk and wall contacts. The 1.02 m spacing stays fixed as the arena grows. The fixed seed is `20261221`.
- Three fresh processes each measured 30 ticks per mode and disk count after five warm-up ticks. The two modes started from matched worlds and alternated which ran first. Outside the timed region, the harness compared body state bit for bit and verified matching disk and wall contact counts after every tick.
- Each table entry is the median of the three process-level statistics. The p95 uses nearest rank per 30 ticks. At 10,000 disks, sweep p95 ranged from 6.440 to 7.239 ms across processes. The all-pairs p95 ranged from 144.768 to 242.551 ms. These results characterize this workload and reference algorithm.

Run `make benchmark-steps` for three trials. To match the isolation of the recorded run, build with `make build/step-benchmark` and run `taskset -c <allowed-cpu> build/step-benchmark 30 1` in three fresh processes. The [raw timing samples](step-benchmark-results.json) include per-trial candidate, disk contact, and wall contact counts.

## Isolating the distance optimization

The original reference used `std::hypot` on every candidate. In a separate rerun, only `add_contact` changed. The squared-distance rejection cheaply removes separated pairs and retains `std::hypot` near the boundary and when it needs the contact normal. The 48-disk recording was byte-identical across these two builds.

| 10,000 disks, median | Prior solver with hypot first | Same solver with squared-distance rejection |
| --- | ---: | ---: |
| Sweep-and-prune | 4.856 ms | 4.772 ms |
| Direct all-pairs | 466.730 ms | 135.182 ms |
| All-pairs time divided by sweep time | 96.1× | 28.3× |

This controlled comparison isolates the cheaper rejection on the previous solver. The full-step table above measures the current engine including the extra solver work. Three paired processes alternated variant order and used the same scene, compiler flags, and CPU affinity. [Paired raw measurements](distance-optimization-results.json).

## Stack stability

Rest 1 m diameter disks in a vertical column on the floor with zero initial velocity and zero restitution. Apply gravity for 1,200 ticks at 120 Hz. Measure the center of the initially highest disk at the end and the largest disk overlap seen across the run.

| Disks | Ideal top center | Top before | Top after | Peak overlap before | Peak overlap after |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 10 | 9.500 m | 8.934 m | 9.498 m | 175.08 mm | 0.58 mm |
| 20 | 19.500 m | 13.343 m | 19.468 m | 894.90 mm | 4.51 mm |
| 40 | 39.500 m | 5.474 m | 38.979 m | 974.78 mm | 35.66 mm |

The 10-disk regression fails on the prior solver and passes with repeated disk and wall correction. The 40-disk column still compresses by 0.521 m. Its initially highest disk was descending at 1.95 m/s at the end, so the result measures reduced collapse over 10 seconds. Reproduce with `make build/stack-probe` and `build/stack-probe`. The [raw before and after measurements](stack-results.json) come from compiling that same probe against each solver.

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

The 48-disk scene executes 720 ticks with gravity, disk contacts, and arena walls. It produced 21,192 bounding-box candidates versus 812,160 hypothetical all-pairs narrowphase checks and found 8,959 disk contacts. Repeated wall projections count each axis response separately, so the wall counter can include several responses to the same disk and wall within one tick.

Sweep-and-prune still performs its own bounds comparisons and ordering work. See the full-step timing for the effect on latency.
