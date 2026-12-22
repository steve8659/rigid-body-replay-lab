# 2D Rigid-Body Replay Lab

**CS bachelor’s portfolio track · C++ Simulation Software Engineering**

[![Physics checks](https://github.com/steve8659/rigid-body-replay-lab/actions/workflows/ci.yml/badge.svg)](https://github.com/steve8659/rigid-body-replay-lab/actions/workflows/ci.yml)

A headless C++20 physics engine that finds and resolves 2D disk collisions, then verifies every simulated tick from a recorded scene.
The 48-body demo reproduced all 721 recorded states and reduced the list of possible disk pairs from 812,160 to 23,427 for narrowphase checks.

**Target roles** · Junior Simulation Software Engineer · C++ Software Engineer · Robotics Test and Integration Engineer

## Quickstart

With a C++20 compiler, GNU Make and Python 3 installed, run this from the repository root on Linux or macOS.

```sh
make reproduce
```

The command builds the engine, runs the physics and replay regression tests, writes and verifies `build/demo.trace`, and saves `build/benchmark.json`. On Windows, use WSL with the same prerequisites.

## Results

| Check | Observed result |
| --- | --- |
| Fixed-step replay | All 721 states matched, including tick zero. Two independent recordings were byte-identical. |
| First divergence | An intentionally changed fingerprint was located at tick 137. A truncated trace was rejected. |
| Collision filtering | 23,427 candidate pairs across 720 ticks, 97.1% fewer than sending every pair to narrowphase. |
| Physics tests | 10 behavior checks, including an exhaustive broadphase oracle over 24 seeded scenes and a floor-contact regression. |
| Memory layout | Median integration tick fell from 1.471 ms to 0.605 ms with contiguous fields in a separate free-flight workload. |

Counts come from the [replay demo](src/main.cpp). Hardware, tail latency, throughput, and underlying data are in the [benchmark report](BENCHMARKS.md).

## Design decisions

```mermaid
flowchart LR
    A["120 Hz tick"] --> B["Integrate motion"]
    B --> C["Sweep disk bounds"]
    C --> D["Solve contacts by ID"]
    D --> E["Record state fingerprint"]
```

- Fixed ticks give the simulator the same integration interval regardless of how fast the host runs.
- Sweep-and-prune discards pairs whose bounding boxes cannot overlap. Exact circle distances are checked only for candidates. The broadphase test compares its output against an independent all-pairs oracle.
- Contact pairs use a stable ID order because each impulse changes the velocity seen by the next contact. The solver iterates impulses and corrects disk penetration. A final wall pass keeps disk correction from pushing a body through the floor.
- A trace stores the initial scene and one state fingerprint per tick. Verification rebuilds the scene in a fresh process. The fingerprint identifies changed state for debugging.

## Limitations

The engine supports translating disks and static arena walls. It uses discrete contacts without angular motion, friction, or continuous collision detection. A fast disk can cross another disk between ticks. Dense scenes can still approach quadratic candidate counts. Bit-for-bit replay is tested within the same build and platform. Floating-point differences can change results across builds.

## What I'd do next

Add swept-circle time-of-impact tests for fast disks, then introduce angular dynamics and oriented boxes. Measure whole-engine tail latency on sparse and dense scenes before optimizing the contact solver.

## Interview walkthrough

“I built a small physics engine that can replay a collision bug down to the tick. Each step moves the bodies, rejects pairs that are too far apart, then resolves real contacts in a stable order. I checked the collision filter against an all-pairs reference and replayed the same scene in a fresh process. One regression caught the solver pushing a resting disk through the floor. I added a second wall check and a test that fails if the bug returns.”

[Read the floor-contact postmortem](POSTMORTEM.md).
