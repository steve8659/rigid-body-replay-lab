# A collision correction pushed a disk through the floor

## Impact

A resting disk could finish a tick outside the arena after another disk overlapped it. Replaying that tick consistently reproduced the wrong result. This was a development defect caught before the original solver was published.

## Reproduction

Set gravity to zero, use a floor at `y = -12 m`, and place equal 0.5 m radius disks with the same horizontal coordinate and centers at `y = -11.5 m` and `y = -10.8 m`. Start both at rest. Take one fixed step.

| Build variant | Bottom of the lower disk after one tick | Result |
| --- | ---: | --- |
| Wall projection only before solving disk contacts | −12.119996 m | Penetrates the floor by about 0.12 m |
| Original fix with one post-contact projection | −12.000000 m | Leaves the lower disk inside the arena |

Both builds detected one disk contact. The before measurement comes from a controlled build with the post-contact projection removed. The [side-by-side demo](demo/floor-contact.gif) uses the wall and disk positions from the two builds.

## Cause and fix

The first wall pass did its job. The disk contact solver then split penetration correction between the two bodies by inverse mass. Moving the lower body down undid the floor correction. The first fix projected bodies back inside the arena after disk correction.

## Prevention

`disk_contact_correction_keeps_floor_supported_body_in_bounds` gives the regression a small, fixed scene in the test suite. CI runs it on every push and pull request.

The original wall projection moved the lower disk back toward its neighbor. In the GIF fixture with 0.70 m of initial center spacing, overlap was 0.180004 m after tick 1 and 0.001824 m after tick 10. The floor-clearance regression uses 0.75 m of starting center spacing and had 0.150004 m of first-tick overlap with that historical solver.

The current solver revisits the disk and wall constraints within the tick. The 0.70 m fixture retained the floor boundary and left about 0.000010 m overlap after the first tick. [Stack results](BENCHMARKS.md#stack-stability) show the effect over 1,200 ticks for taller scenes.

## Follow-up · Wide piles and elastic energy

The stack test exercised disks in a straight line. In a wide pile, resolving one collision can move a disk sideways relative to another contact. The solver used the original contact normal to measure the separation even after both centers moved. That projection could indicate penetration for a pair whose centers were already far enough apart, leading to an extra correction that pushed a disk into another part of the pile.

The velocity solver could also change kinetic energy in a fully elastic scene. It reused rebound targets captured before other contact impulses and could set velocity to zero against an elastic wall during a later pass. The zero-gravity energy regression measures the whole scene over thousands of ticks, including both disk and wall collisions. The updated elastic path applies each reflection to the velocities at that instant, and position-only wall correction leaves those velocities alone.

The pile regression measures the strongest remaining overlap across all disk pairs at a fixed simulated time. The stress report records both the final overlap and sampled overlap during the drop. The [regression evidence](BENCHMARKS.md#wide-piles-and-elastic-energy) records both the benefit and the remaining limits.

## Follow-up · Restitution below one

The exact-elastic fix left a second path that used cached rebound speeds for restitution below one. The new zero-gravity regression compares each tick with the immediately preceding tick so earlier energy loss cannot hide a later gain. It fails on the prior engine.

The solver now takes the approaching speed at the time of each impulse and uses the same contact rule across the supported range of restitution. Both near-elastic seed sets recorded no positive energy steps with the new solver. [Measurements and setup](BENCHMARKS.md#near-elastic-contacts)
