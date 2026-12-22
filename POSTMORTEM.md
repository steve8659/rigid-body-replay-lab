# A collision correction pushed a disk through the floor

## Impact

A resting disk could finish a tick outside the arena after another disk overlapped it. Replaying that tick consistently reproduced the wrong result. This was a development defect in the lab, caught before publication.

## Reproduction

Set gravity to zero, use a floor at `y = -12 m`, and place equal 0.5 m radius disks with the same horizontal coordinate and centers at `y = -11.5 m` and `y = -10.8 m`. Start both at rest. Take one fixed step.

| Build variant | Bottom of the lower disk after one tick | Result |
| --- | ---: | --- |
| Wall projection only before solving disk contacts | −12.119996 m | Penetrates the floor by about 0.12 m |
| Wall projection before and after solving disk contacts | −12.000000 m | Leaves the lower disk inside the arena |

Both builds detected one disk contact. The before measurement comes from a controlled build with the post-contact projection removed.

## Cause and fix

The first wall pass did its job. The disk contact solver then split penetration correction between the two bodies by inverse mass. Moving the lower body down undid the floor correction. The engine now projects bodies back inside the arena after disk correction, before returning the final state.

## Prevention

`disk_contact_correction_keeps_floor_supported_body_in_bounds` gives the regression a small, fixed scene in the test suite. CI runs it on every push and pull request. The second wall projection enforces the bounds invariant for this case. A stack can still retain residual disk overlap because the engine uses a finite number of solver passes.
