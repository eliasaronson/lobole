# The car's routes over a motion take their studies at once

## Problem

`route_report` now takes `studies`, each check its worst over them, naming
the study and the sample (docs/assemblies/routing.md#over-a-motion), but
`stage_systems.routes_over_motion` still runs the route report once per
study (a heave study per rack position, the suspension flexible in the car)
and takes the worst of the three itself. The car's wheel and corner checks
already read their studies this way (`corner_motion`, motion_clearance
requirements over `studies`).

## Shape of the fix

`routes_over_motion` makes its three studies, asks one `route_report
{studies}` per hose and reads the worst check and where it fell from the
answer; its own worst-of loop goes.

## Files

generators/fs_ev/stage_systems.py.

## Verification

`systems.json`'s runs over the travel and the lock match the per-study
ones (each hose's reach, tightest bend and wheel clearance, and the study
and sample of each), and T 6.1.8 hoses reads as before.
