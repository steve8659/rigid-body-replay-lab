# Interview practice

Use the lab to demonstrate what you can reason about and change at the keyboard. The initial implementation and these validation tools were built with Codex. Describe your own decisions, verification, and changes as you make them.

## Explain the floor bug

Two disks start overlapped, with the lower disk resting on the floor. The disk solver separates them by moving both centers. That pushes the lower disk through the floor after the first wall check has finished. The final wall projection puts the lower disk back on the floor before the tick returns.

The final projection can also push it back toward the upper disk. The regression scene still has about 0.18 m of disk overlap. The current correction protects the wall boundary, and a more complete positional solver would iterate the wall and disk constraints together and report how much overlap remains.

## Find the code you need

| Location | What to explain |
| --- | --- |
| [`include/physics.hpp`](include/physics.hpp) | What each body stores and what one fixed timestep means. |
| [`src/physics.cpp`](src/physics.cpp) | Integration, broadphase, exact disk contact detection, impulses, and position correction. Locate both calls to the wall pass. |
| [`src/main.cpp`](src/main.cpp) | How recording captures the initial scene and verification locates the first differing tick. |
| [`src/benchmark.cpp`](src/benchmark.cpp) | Why this layout test measures free-flight integration and matches final state before reporting. |
| [`src/step_benchmark.cpp`](src/step_benchmark.cpp) | How the two pair-search modes receive the same scene and how the timed region is bounded. |
| [`tests/physics_tests.cpp`](tests/physics_tests.cpp) and [`tests/replay_test.py`](tests/replay_test.py) | Which checks establish correctness against a physical expectation and which checks establish repeatability. |
| [`demo/`](demo) | How the demo builds the fixed engine and the controlled before variant, then draws their measured positions. |
| [`Makefile`](Makefile) and [CI workflow](.github/workflows/ci.yml) | How to reproduce locally and where to find machine-generated outputs from each compiler. |
| [Benchmarks](BENCHMARKS.md) and [postmortem](POSTMORTEM.md) | What was measured, how the benchmark was run, and what invariant the fix protects. |

## Practice at the keyboard

1. Run `make test` and find `disk_contact_correction_keeps_floor_supported_body_in_bounds`.
2. In a scratch branch, remove the wall projection that follows disk contact solving. Run the same test and explain which check fails.
3. Use the invariant that the disk center must be at least one radius above the floor to restore the logic. Re-run the tests and explain why a deterministic replay could still reproduce the faulty behavior.
4. Pick one small change to write and commit yourself. For example, add a CLI report for the smallest wall clearance observed in a replay and test it with a known scene.

When asked about performance, start with the full-step results. Explain why the all-pairs loop can compete at small sizes and why the density of the scene matters to sweep-and-prune.
