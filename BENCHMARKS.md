# Benchmarks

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
- This workload excludes broadphase, contacts, wall constraints, and graphics. Results estimate one memory-access pattern. Shared VM scheduling contributed to tail variability. Observed p99 ranges were 3.784–6.290 ms for AoS and 1.840–2.567 ms for SoA.

## Collision candidate filtering

The 48-disk scene executes 720 ticks with gravity, disk contacts, and arena walls. It produced 23,427 bounding-box candidates versus 812,160 hypothetical all-pairs narrowphase checks. The narrowphase found 13,891 disk contacts. The wall projections handled 15,904 axis contacts. These are event counts, and the same pair or wall can appear across multiple ticks.

Sweep-and-prune still performs its own bounds comparisons and ordering work. The 97.1% reduction measures the number of pairs sent to narrowphase.
