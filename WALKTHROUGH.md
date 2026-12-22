# Interview practice

Use the lab to demonstrate what you can reason about and change at the keyboard. Codex implemented the lab and solver updates at Steve’s request. Describe the work you personally reproduce, explain, and write.

## Explain the historical floor bug

Two disks start overlapped, with the lower disk resting on the floor. The disk solver separates them by moving both centers. That pushes the lower disk through the floor after the first wall check has finished. The final wall projection puts the lower disk back on the floor before the tick returns.

That wall projection pushes the lower disk back toward the upper one. In the historical GIF, the centers start 0.70 m apart. With the one-pass floor fix, the disks still overlapped by 0.180004 m after tick 1. The overlap fell to 0.001824 m by tick 10. These measurements describe the solver shown in the GIF.

`disk_contact_correction_keeps_floor_supported_body_in_bounds` starts the centers 0.75 m apart and checks floor clearance. That fixture had 0.150004 m of overlap after one tick with the historical solver. The current `floor_supported_pair_relaxes_over_successive_ticks` test uses the GIF’s 0.70 m spacing and checks clearance and overlap across several ticks.

## Explain collision rejection and stacks

The distance between two disk centers and the sum of their radii are nonnegative. Squaring preserves their order. Compute `dx * dx + dy * dy` and compare it with the squared sum of radii. A greater value rules out contact before computing a square root. Equality still counts as contact. Pairs that pass the check still need a normal for the solver.

For the stack, gravity keeps loading the bottom contacts. The disk corrections change neighboring contacts, and the floor can undo part of a separation. Repeating the two kinds of position correction within each tick lets later passes respond to earlier ones. Use the top disk’s height and the worst adjacent overlap over the measured run when explaining the improvement.

For a wide pile, a disk can be nudged sideways by a different neighbor. An old collision direction can make a separated pair look like it still overlaps. Show where the current solver measures the actual distance and refreshes the nearby-pair list. Then explain the cost using the full-step benchmark.

For the energy test, distinguish changes to position from changes to velocity. A perfectly elastic collision reflects the approaching normal motion, and positioning a disk inside the wall leaves its speed alone. The test compares total kinetic energy at every tick in a scene without gravity.

## Find the code you need

| Location | What to explain |
| --- | --- |
| [`include/physics.hpp`](include/physics.hpp) | What each body stores and what one fixed timestep means. |
| [`src/physics.cpp`](src/physics.cpp) | Integration, broadphase, the squared-distance precheck, impulses, and repeated disk and wall position correction. |
| [`src/main.cpp`](src/main.cpp) | How recording captures the initial scene and verification locates the first differing tick. |
| [`src/benchmark.cpp`](src/benchmark.cpp) | Why this layout test measures free-flight integration and matches final state before reporting. |
| [`src/step_benchmark.cpp`](src/step_benchmark.cpp) | How the two pair-search modes receive the same scene and how the timed region is bounded. |
| [`src/stack_probe.cpp`](src/stack_probe.cpp) | How the stack scene measures the top disk's height and peak overlap after 1,200 ticks. |
| [`tests/physics_tests.cpp`](tests/physics_tests.cpp) and [`tests/replay_test.py`](tests/replay_test.py) | Which checks establish correctness against a physical expectation and which checks establish repeatability. |
| [`demo/`](demo) | How the demo loads a historical revision, builds the controlled before variant, and draws measured positions. |
| [`Makefile`](Makefile) and [CI workflow](.github/workflows/ci.yml) | How to reproduce locally and where to find machine-generated outputs from each compiler. |
| [Benchmarks](BENCHMARKS.md) and [postmortem](POSTMORTEM.md) | What was measured, how the benchmark was run, and what invariant the fix protects. |

## Practice at the keyboard

1. Run `make test`. Find the two floor fixtures above, and trace which assertions check floor clearance and overlap.
2. In a full clone with Pillow installed, run `python3 demo/render_floor_contact.py` to reproduce the historical failure and correction. It compiles both versions in a temporary directory and prints the floor penetration and residual overlap.
3. Use `make benchmark-steps` to reproduce the full-step comparison. Explain where the timer starts and ends and what the matched-state checks prove.
4. Pick one small change to write and commit yourself. For example, add a CLI report for the smallest wall clearance observed in a replay and test it with a known scene.

When asked about performance, start with the full-step results. The comparison switches the initial pair search while both modes use the same position-neighbor refresh. Explain why the 10,000-disk run costs more after the fix and which checks it now passes.
