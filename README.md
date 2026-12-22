# 2D Disk Collision and Replay Lab

**CS bachelor’s portfolio track · C++ Simulation Software Engineering**

A headless C++20 simulator for translating disks and static arena walls. It checks collision responses against hand calculations and can replay a bad step from a recorded scene.

![Measured floor-contact regression before and after the wall fix](demo/floor-contact.gif)

The historical GIF shows the first floor fix. It eliminated 0.120 m of floor penetration and left 0.180 m of disk overlap after one tick. The [postmortem](POSTMORTEM.md) separates that result from the current iterative solver.

[![Physics checks](https://github.com/steve8659/rigid-body-replay-lab/actions/workflows/ci.yml/badge.svg)](https://github.com/steve8659/rigid-body-replay-lab/actions/workflows/ci.yml)

**Target roles** · Junior Simulation Software Engineer · C++ Software Engineer · Robotics Test and Integration Engineer

**Development credit.** Codex implemented the initial lab, the squared-distance optimization, and the stack solver update at Steve’s request. The [interview practice guide](WALKTHROUGH.md) covers tracing the code, reproducing the defect, and making an independent change.

## Quickstart

With a C++20 compiler, GNU Make and Python 3 installed, run this from the repository root on Linux or macOS.

```sh
make reproduce
```

The command runs the physics and replay tests, verifies `build/demo.trace`, and generates timing and stack reports. Use `make benchmark-steps` for the longer timing run. Run `build/stack-probe` to print the three stack measurements again. On Windows, use WSL with the same prerequisites.

## Results

| Check | Observed result |
| --- | --- |
| Fixed-step replay | All 721 states matched in the 48-disk demo, including tick zero. Two independent recordings were byte-identical. |
| First divergence | An intentionally changed fingerprint was located at tick 137. A truncated trace was rejected. |
| Full simulation step | At 10,000 disks, median step time was 5.282 ms with sweep-and-prune and 123.499 ms with direct all-pairs. Both paths use the squared-distance rejection. [All three sizes and tail timings](BENCHMARKS.md#full-step-timing). |
| Stack recovery | In the 20-disk fixture, peak overlap fell from 0.895 m to 0.0045 m over 10 simulated seconds. A 10-disk regression fails on the prior solver and passes on the current one. [Measured stack results](BENCHMARKS.md#stack-stability). |
| Physics validation | 16 C++ checks cover impacts, wall bounce, exact tangency, and stack behavior. Four CLI checks cover recording and replay. |
| Memory layout | Median integration tick fell from 1.471 ms to 0.605 ms with contiguous fields in a separate free-flight workload. |

The 48-disk replay sent 21,192 of 812,160 possible pairs to the contact check over 720 ticks. The [benchmark report](BENCHMARKS.md) measures the time saved separately.

## Design decisions

```mermaid
flowchart LR
    A["120 Hz tick"] --> B["Integrate motion"]
    B --> C["Sweep disk bounds"]
    C --> D["Solve contacts by ID"]
    D --> E["Recheck walls and record"]
```

- Fixed ticks give the simulator the same integration interval regardless of how fast the host runs.
- Sweep-and-prune discards pairs whose bounding boxes cannot overlap. Both search modes use the squared center distance to reject clearly separated disks. Borderline comparisons and contact normals use the scaled distance calculation.
- Contact pairs use a stable ID order. The solver allows up to 32 velocity passes and 32 position passes, with early exit once changes are small. As each contact updates a disk, the solver enforces the wall constraint again.
- A trace stores the initial scene and one state fingerprint per tick. Verification rebuilds the scene in a fresh process. The fingerprint identifies changed state for debugging.

## Limitations

The engine supports translating disks and static arena walls. It uses discrete contacts without angular motion, friction, or continuous collision detection. A fast disk can cross another disk between ticks. Dense scenes can still approach quadratic candidate counts. Bit-for-bit replay is tested within the same build and platform. Floating-point differences can change results across builds.

The solver reuses the contact list and normals within each tick. Finite iterations leave stack compression. In the 40-disk test at 10 simulated seconds, the highest disk was about 0.52 m below ideal height and still moving downward.

## What I'd do next

Measure stack compression over longer runs and test whether carrying contact impulses between ticks helps. Add swept-circle time-of-impact tests for fast disks.

## Interview walkthrough

Start with the two-disk scene. Explain why clamping a disk to the floor can undo some of its separation from its neighbor. Then show what repeated constraints changed in the stack test and what error remains. [Practice the walkthrough](WALKTHROUGH.md).
