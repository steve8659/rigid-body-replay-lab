# 2D Disk Collision and Replay Lab

**CS bachelor’s portfolio track · C++ Simulation Software Engineering**

A headless C++20 simulator for translating disks and static arena walls. It checks collision responses against hand calculations and can replay a bad step from a recorded scene.

![Measured floor-contact regression before and after the wall fix](demo/floor-contact.gif)

The historical GIF shows the first floor fix. It eliminated 0.120 m of floor penetration and left 0.180 m of disk overlap after one tick. The [postmortem](POSTMORTEM.md) separates that result from the current iterative solver.

[![Physics checks](https://github.com/steve8659/rigid-body-replay-lab/actions/workflows/ci.yml/badge.svg)](https://github.com/steve8659/rigid-body-replay-lab/actions/workflows/ci.yml)

**Target roles** · Junior Simulation Software Engineer · C++ Software Engineer · Robotics Test and Integration Engineer

**Development credit.** Codex implemented the lab and the collision solver updates at Steve’s request. Reviewer feedback identified the pile and energy regressions. The [interview practice guide](WALKTHROUGH.md) covers tracing the code, reproducing the defects, and making an independent change.

## Quickstart

With a C++20 compiler, GNU Make and Python 3 installed, run this from the repository root on Linux or macOS.

```sh
make reproduce
```

The command runs the physics and replay tests, verifies `build/demo.trace`, and generates timing and stack reports. Use `make benchmark-steps` for the longer timing run and `make stress-report` for ten seeded pile and energy runs per configuration. On Windows, use WSL with the same prerequisites.

## Results

| Check | Observed result |
| --- | --- |
| Fixed-step replay | All 721 states matched in the 48-disk demo, including tick zero. Two independent recordings were byte-identical. |
| First divergence | An intentionally changed fingerprint was located at tick 137. A truncated trace was rejected. |
| Wide piles | Across 10 starts of the 200-disk pile, median worst overlap at 20 seconds fell from 0.791 m to 0.0176 m. [Pile and energy results](BENCHMARKS.md#wide-piles-and-elastic-energy). |
| Restitution checks | The exact-elastic trials hold relative kinetic-energy drift below 3 × 10⁻¹⁵. The 0.99 and 0.999 trials recorded no positive energy steps. All use 100 disks with zero gravity. |
| Stack stability | The 20-disk fixture stayed at 0.0045 m peak overlap over 10 simulated seconds. [Measured stack results](BENCHMARKS.md#stack-stability). |
| Full simulation step | The 10,000-disk sweep median was 18.586 ms, above the 8.333 ms budget for a 120 Hz tick. The direct all-pairs reference measured 136.118 ms with the same refreshed position solver. [Timing and tradeoffs](BENCHMARKS.md#full-step-timing). |
| Physics validation | 19 C++ checks include seeded pile, elastic, and near-elastic regressions. Four CLI checks cover recording and replay. |
| Memory layout | Median integration tick fell from 1.471 ms to 0.605 ms with contiguous fields in a separate free-flight workload. |

The 48-disk replay sent 23,594 of 812,160 possible pairs to the initial contact check over 720 ticks. The [benchmark report](BENCHMARKS.md) measures the full step separately.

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
- Contact pairs use a stable ID order. Position correction recomputes the actual distance and direction between the disks. Padded position candidates are refreshed when jostled disks move past their padding.
- Velocity contacts use the current approaching normal speed and the contact's restitution rule. Position-only wall clamping leaves velocities alone. Both solver phases have bounded iteration and early exit.
- A trace stores the initial scene and one state fingerprint per tick. Verification rebuilds the scene in a fresh process. The fingerprint identifies changed state for debugging.

## Limitations

The engine supports translating disks and static arena walls. It uses discrete contacts without angular motion, friction, or continuous collision detection. A fast disk can cross another disk between ticks. Dense scenes can still approach quadratic candidate counts. Bit-for-bit replay is tested within the same build and platform. Floating-point differences can change results across builds.

Finite iterations leave stack compression. In the 40-disk test at 10 simulated seconds, the highest disk was about 0.52 m below ideal height and still moving downward. Resting piles can retain motion. In four 120-disk starts at restitution 0.3, final RMS speed after two simulated minutes was 0.069–0.186 m/s. Energy measurements cover the cited zero-gravity fixtures. [Raw observations](near-elastic-results.json)

## What I'd do next

Measure stack compression over longer runs and test whether carrying contact impulses between ticks helps. Add swept-circle time-of-impact tests for fast disks.

## Interview walkthrough

Start with the two-disk scene. Explain why clamping a disk to the floor can undo some of its separation from its neighbor. Then show what repeated constraints changed in the stack test and what error remains. [Practice the walkthrough](WALKTHROUGH.md).
