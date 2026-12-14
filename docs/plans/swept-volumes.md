# Swept volumes in the car

## Problem

A `SweptVolume` feature makes the space moving parts pass through as a
mesh body of a part, the assembly's clearance checks read it, a drawing
sheet draws it and a tool makes it
(docs/assemblies/README.md#reading-an-envelope). The car still builds its
suspension openings and the steering wheel's reach in Python:
`fs_bodywork.suspension_obstacles` (:1426) poses every link as a capsule
over 5 heave x 3 rack positions and `openings` (:1527) hulls discs of
radius + 6 mm into a cut-out polygon; `fs_wheel.swept` (:248) is the wheel
outline's farthest reach.

## Shape of the fix

`suspension_obstacles` and `openings` become one SweptVolume per corner
over the heave studies at three rack positions (each holding the rack:
docs/assemblies/README.md#holding-a-second-mate) with `clearance_mm: 6`,
its sections the panel openings; `fs_wheel.swept` an `extent` requirement.
`motor_poses`/`_seg_cloud`/`part_clearance` stay while the hardpoint search
runs before parts exist (kinematic-points-and-optimize.md); their
after-the-fact checks become `motion_clearance` requirements.
`fs_templates.tire_koz` is a static rule box and stays.

## Files

generators/fs_ev/fs_bodywork.py, fs_wheel.py.

## Verification

The panel openings from sections contain the Python polygons' link
crossings at every sampled pose.
