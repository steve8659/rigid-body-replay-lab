# 2D Disk Collision and Replay Lab

**CS bachelor’s portfolio track · C++ Simulation Software Engineering**

A headless C++20 simulator for translating disks and static arena walls. It checks collision responses against hand calculations and can replay a bad step from a recorded scene.

![Measured floor-contact regression before and after the wall fix](demo/floor-contact.gif)

The lower disk penetrated the floor by 0.120 m in the before build. The fixed build keeps it above the floor. The disks still overlap by about 0.180 m after that step. [Postmortem](POSTMORTEM.md)

[![Physics checks](https://github.com/steve8659/rigid-body-replay-lab/actions/workflows/ci.yml/badge.svg)](https://github.com/steve8659/rigid-body-replay-lab/actions/workflows/ci.yml)

**Target roles** · Junior Simulation Software Engineer · C++ Software Engineer · Robotics Test and Integration Engineer

**Development credit.** Codex generated the initial implementation and helped write the tests, benchmarks, and documentation. The [interview practice guide](WALKTHROUGH.md) covers tracing the code, reproducing the defect, and making an independent change.

## Quickstart

With a C++20 compiler, GNU Make and Python 3 installed, run this from the repository root on Linux or macOS.

```sh
make reproduce
```

The command runs the physics and replay tests, writes and verifies `build/demo.trace`, and generates an integration benchmark and a short full-step comparison. Use `make benchmark-steps` for the longer run. On Windows, use WSL with the same prerequisites.

## Results

| Check | Observed result |
| --- | --- |
| Fixed-step replay | All 721 states matched in the 48-disk demo, including tick zero. Two independent recordings were byte-identical. |
| First divergence | An intentionally changed fingerprint was located at tick 137. A truncated trace was rejected. |
| Full simulation step | At 10,000 disks, median step time was 4.932 ms with sweep-and-prune and 454.086 ms with the direct all-pairs reference. [All three sizes and tail timings](BENCHMARKS.md#full-step-timing). |
| Physics validation | 14 C++ checks, including hand-calculated elastic and inelastic disk impacts, floor bounce, and the remaining disk overlap. Four CLI checks cover recording and replay. |
| Memory layout | Median integration tick fell from 1.471 ms to 0.605 ms with contiguous fields in a separate free-flight workload. |

The 48-disk replay counted 23,427 narrowphase candidates over 720 ticks, out of 812,160 possible pairs. That 97.1% reduction is a pair count from the small demo. Hardware, full-step timings, and raw measurements are in the [benchmark report](BENCHMARKS.md).

## Design decisions

```mermaid
flowchart LR
    A["120 Hz tick"] --> B["Integrate motion"]
    B --> C["Sweep disk bounds"]
    C --> D["Solve contacts by ID"]
    D --> E["Recheck walls and record"]
```

- Fixed ticks give the simulator the same integration interval regardless of how fast the host runs.
- Sweep-and-prune discards pairs whose bounding boxes cannot overlap. Exact circle distances are checked only for candidates. The broadphase test compares its output against an independent all-pairs oracle.
- Contact pairs use a stable ID order because each impulse changes the velocity seen by the next contact. The solver iterates impulses and corrects disk penetration. A final wall pass enforces the boundary and can leave residual overlap with nearby disks.
- A trace stores the initial scene and one state fingerprint per tick. Verification rebuilds the scene in a fresh process. The fingerprint identifies changed state for debugging.

## Limitations

The engine supports translating disks and static arena walls. It uses discrete contacts without angular motion, friction, or continuous collision detection. A fast disk can cross another disk between ticks. Dense scenes can still approach quadratic candidate counts. Bit-for-bit replay is tested within the same build and platform. Floating-point differences can change results across builds.

## What I'd do next

Iterate wall and disk position constraints together, then measure residual overlap. Add swept-circle time-of-impact tests for fast disks. Broaden the timing comparison to denser scenes before optimizing the solver.

## Interview walkthrough

Start with the two-disk scene. Explain why the first wall pass succeeds, how disk separation can undo it, and what the final pass guarantees. Then show the regression test and describe the residual disk overlap. [Practice the walkthrough](WALKTHROUGH.md).
