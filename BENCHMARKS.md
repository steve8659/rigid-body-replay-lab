# Benchmarks

## Full-step timing

The same engine runs through integration, initial contact detection, and iterative disk and wall solving. The initial pair search uses either sweep-and-prune or direct all-pairs traversal in stable ID order. Both modes use the fast squared-distance rejection and the same padded sweep-and-prune refresh during position correction. The table measures the full step while varying the initial search.

| Disks | Sweep p50 | All pairs p50 | Sweep p95 | All pairs p95 |
| ---: | ---: | ---: | ---: | ---: |
| 100 | 0.071 ms | 0.083 ms | 0.174 ms | 0.207 ms |
| 1,000 | 1.157 ms | 2.188 ms | 1.565 ms | 3.029 ms |
| 10,000 | 18.586 ms | 136.118 ms | 24.349 ms | 225.464 ms |

Refreshing positions and neighbors adds work. The earlier solver measured 5.282 ms median with sweep-and-prune at 10,000 disks. The current 18.586 ms median exceeds the 8.333 ms interval for a 120 Hz tick on this workload. This includes engine work and leaves rendering and application work outside the measurement.

### Method and reproduction

- Intel Xeon Platinum 8370C at 2.80 GHz, Debian 13 Linux x86-64 (kernel 6.18.64), GCC 14.2. A single benchmark thread was pinned to logical CPU 4 on a shared VM.
- Build flags `-O3 -std=c++20 -Wall -Wextra -Wpedantic -Werror -fno-fast-math -ffp-contract=off`.
- One seeded, jittered near-contact lattice per size, with gravity and both disk and wall contacts. The 1.02 m spacing stays fixed as the arena grows. The fixed seed is `20261221`.
- Three fresh processes each measured 30 ticks per mode and disk count after five warm-up ticks. The two modes started from matched worlds and alternated which ran first. Outside the timed region, the harness compared body state bit for bit and verified matching disk and wall contact counts after every tick.
- Each table entry is the median of the three process-level statistics. The p95 uses nearest rank per 30 ticks. At 10,000 disks, sweep p95 ranged from 21.571 to 54.809 ms across processes. The all-pairs p95 ranged from 165.543 to 233.700 ms. These results characterize this workload and reference algorithm.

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

The 10-disk regression fails on the original solver and passes with repeated disk and wall correction. The pile and energy update preserves the three stack results above. The 40-disk column still compresses by 0.521 m. Its initially highest disk was descending at 1.95 m/s at the end, so the result measures reduced collapse over 10 seconds. Reproduce with `make build/stack-probe` and `build/stack-probe`. The [raw stack measurements](stack-results.json) come from compiling that same probe against each solver.

## Wide piles and elastic energy

The reviewer reported failures in a 12 m wide pile and in a 100-disk elastic scene. The lab has a reproducible version of each. Each run lasts 2,400 ticks, or 20 simulated seconds, and uses 1 m diameter, 1 kg disks. Seeds 1–10 jitter the initial layout with an explicit conversion from the seeded generator output.

For the pile, disks fall from rows of ten in a 12 m × 45 m arena under gravity with zero restitution. The probe measures the worst overlap over **all** pairs, independent of the contact solver. Final overlap is measured at tick 2,400. The sampled peak is the largest observed every 60 ticks during the drop.

| Disks | Median final overlap before | Median final overlap after | Worst sampled overlap before | Worst sampled overlap after |
| ---: | ---: | ---: | ---: | ---: |
| 60 | 1.687 mm | 0.224 mm | 253.174 mm | 2.139 mm |
| 120 | 579.833 mm | 4.196 mm | 953.327 mm | 11.144 mm |
| 200 | 790.678 mm | 17.571 mm | 996.311 mm | 36.546 mm |

The elastic fixture places 100 disks in a 12 m × 12 m arena with no gravity and restitution of one. Seeded starting velocities are in the range ±3 m/s on each axis. The probe checks kinetic energy after every tick. Across ten runs the prior solver ranged from **−23.61% to +11.38%** relative energy change. The updated solver’s largest absolute relative error was **2.56 × 10⁻¹⁵**. Seed 1 exercised 16,159 disk contacts and 6,821 wall responses with the updated solver.

Run `make stress-report` for the full sample. `make test` checks fixed 120- and 200-disk pile cases and a 100-disk elastic case. Both regression checks fail against the previous solver. [Paired measurements for all 40 cases](pile-energy-results.json).

## Near-elastic contacts

The exact-elastic check had missed energy gains at restitution just below one. The prior solver targeted a rebound speed calculated before other contacts changed the velocities. The new solver applies restitution to the normal speed of the current approach, including on later sweeps. A separating pair receives no new impact impulse.

The same 100-disk, zero-gravity fixture ran for 2,400 ticks over ten seeds per coefficient. The metric is the largest positive kinetic-energy change from one tick to the next.

| Restitution | Previous solver | Current solver |
| ---: | ---: | ---: |
| 0.99 | 5.517% | 0 observed |
| 0.999 | 6.234% | 0 observed |

As an additional observation, four 120-disk piles at restitution 0.3 ran for 120 simulated seconds. At the final tick, the RMS disk speed ranged from 0.270 to 0.423 m/s before this change and from 0.069 to 0.186 m/s after it. The piles retain some motion. [Seeded energy and resting-pile measurements](near-elastic-results.json)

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

The 48-disk scene executes 720 ticks with gravity, disk contacts, and arena walls. It produced 23,594 initial bounding-box candidates versus 812,160 hypothetical direct all-pairs checks and found 11,498 initial disk contacts. Those counts describe the initial search. The position solver may identify later overlaps and count repeated wall corrections within one tick.

Sweep-and-prune still performs its own bounds comparisons and ordering work. See the full-step timing for the effect on latency.
