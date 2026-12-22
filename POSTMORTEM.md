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
