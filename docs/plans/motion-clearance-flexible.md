# The car adopts clearance over a motion

## Problem

The app now reads a motion study through flexible placements
(docs/assemblies/README.md#nearest-approach-over-a-motion,
docs/assemblies/README.md#holding-a-second-mate,
docs/requirements/README.md#over-several-studies),
but generators/fs_ev still does that work in Python:

- `corner_motion.car_wheels_over_motion` makes a configuration per rack
  position and a study per configuration, reads the inner poses, screens
  pairs by boxes, leaves the car at the worst sample and asks
  `interference` pair by pair;
- `corner_motion.run` picks the pairs for its clearance requirements by its
  own box screen;
- `riders` finds the parts that should have moved with the corner and drops
  them from the answer;
- `stage_systems.routes_over_motion` re-anchors each hose end on a Frame of
  the upright and takes the worst of three studies itself.

## Shape of the fix

- One heave study per rack position with `holds: [{mate: rack, value_mm}]`
  in place of the per-rack configurations.
- `car_wheels_over_motion` becomes `motion_clearance` requirements over
  those `studies` (`of`: the corner's wheel and tyre chains, `within_mm`
  the design clearance): no box screen, no `leave_at` + `interference` loop.
- `corner_motion.run`'s pair screen goes: its clearance requirements take
  `studies` and name the inner parts by chain.
- `riders` goes: a fitting fitted with `fit_fastener` into a hole of the
  upright (seat `inner_path` on the moving upright) rides on it; a part of
  another unit that belongs on the upright is mated from the car by
  `inner_path` and lifted.
- `routes_over_motion` takes its three studies as `route_report {studies}`
  (each check its worst over them, naming the study and sample), and its
  ends sit on the fittings once those ride on the upright.

## Files

generators/fs_ev/corner_motion.py, stage_systems.py, stage_suspension.py.

## Verification

The car's wheel rows match the Python ones within the mesh deflection
before the Python is deleted; the car's requirements pass as before.
