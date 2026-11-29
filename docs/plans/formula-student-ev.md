# A Formula Student EV: the second design round

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)). This plan is what the
review of the first round asked for and what the app now makes possible.

## The problem

- **The suspension is a stick model**: arms are bare rods, joints are
  annulus stand-ins, inboard "tabs" float 15-40 mm off their tubes, and a
  gap fails no check. Camber, toe and motion ratio are variables the
  generator writes, so they go stale when a pickup moves.
- **The wheels are envelopes**: a solid tire torus and a generic rim. The
  bought Hoosier 43075 and Keizer 10" shells (fs_spec `TIRE_BOUGHT`,
  `RIM_BOUGHT`, scratch/fs_ev/wheels.md) move the disc and caliper inboard.
- **The accumulator cannot meet the power it was sized for**: the P45B's
  45 A trips the AMS (EV 5.8.10) at 64 kW. The decision (README "Power and
  the cells"): P50B 140s3p in six sections, a power map, forced air at
  >= 0.10 W/K a cell, which needs a wider cell pitch.
- **No body panels**: T 2.3.1 wants no openings into the cockpit, T 4.7 a
  floor closeout, and the tractive system an enclosure.
- **Right-hand parts** are Derived mirror copies; mirrored occurrences now
  exist.

## The shape of the fix

Each stage is integrated into the car as it lands (`build.py` through
`stage_car.py`), not at the end, so a fault found is fixed by its owner.

2. **Accumulator** (`fs_accumulator.py`): P50B, six sections, cell pitch and
   ducts for the cooling the power map needs, inside the box the frame now
   reserves (fs_spec `ACCUMULATOR_SIZE_MM`, README "Power and the cells"),
   bolted at the four nodes the frame's floor is triangulated for
   (`fs_frame.tsac_mount_nodes`).
3. **Corners** (`fs_corner.py`, `corner_*.py`): the Keizer shells and a
   machined centre, the Hoosier tire with its mass by `set_mass_override`,
   disc and caliper inboard of the rim's flanges; right-hand corners as
   mirrored occurrences; the rear upright thinned (its FoS is 7.5).
4. **Suspension hardware** (`fs_suspension.py`): rod ends and spherical
   bearings from the standard parts (`add_rod_end`, `GE..E`), welded
   wishbone outer ends, double-shear tabs welded to the tubes; a `contact`
   requirement at every joint so a gap fails; camber gain, bump steer and
   motion ratio as `motion_value` requirements instead of written variables.
5. **Body panels** (`fs_bodywork.py`): side panels from nose to sidepods,
   the cockpit surround, the footwell floor closeout (T 4.7), the tractive
   system's cover; T 2.4.1 and T 8.2 as `min_radius` and `contained_in`
   requirements.
7. **Bought parts**: vendor STEPs where fetchable (motor, caliper, damper),
   checked against the envelopes they replace.

## Verification

`python3 generators/fs_ev/build.py --port <port>`: the rules report has no
failing row; the car receipt's `clash.to_resolve` is 0 and every suspension
joint's contact requirement passes; the accumulator receipt carries the
P50B pack and its cooling; the car's mass and CoG are reported against
205 kg and 270 mm.
