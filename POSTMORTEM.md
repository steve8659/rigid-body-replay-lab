# A collision correction pushed a disk through the floor

## Impact

A resting disk could finish a tick outside the arena after another disk overlapped it. Replaying that tick consistently reproduced the wrong result. This was a development defect in the lab, caught before publication.

## Reproduction

Set gravity to zero, use a floor at `y = -12 m`, and place equal 0.5 m radius disks with the same horizontal coordinate and centers at `y = -11.5 m` and `y = -10.8 m`. Start both at rest. Take one fixed step.

| Build variant | Bottom of the lower disk after one tick | Result |
| --- | ---: | --- |
| Wall projection only before solving disk contacts | −12.119996 m | Penetrates the floor by about 0.12 m |
| Wall projection before and after solving disk contacts | −12.000000 m | Leaves the lower disk inside the arena |

Both builds detected one disk contact. The before measurement comes from a controlled build with the post-contact projection removed. The [side-by-side demo](demo/floor-contact.gif) uses the wall and disk positions from the two builds.

## Cause and fix

The first wall pass did its job. The disk contact solver then split penetration correction between the two bodies by inverse mass. Moving the lower body down undid the floor correction. The engine now projects bodies back inside the arena after disk correction, before returning the final state.

## Prevention

`disk_contact_correction_keeps_floor_supported_body_in_bounds` gives the regression a small, fixed scene in the test suite. CI runs it on every push and pull request.

The final wall projection can push a disk toward its neighbor. In the two-disk scene, the restored floor constraint leaves the disk centers about 0.82 m apart. With 0.5 m radii, that still leaves about 0.18 m of overlap. The wall and disk constraints therefore need to be resolved together in a more complete solver. A next experiment would iterate both corrections, then measure remaining overlap and stack stability at a fixed iteration budget.
