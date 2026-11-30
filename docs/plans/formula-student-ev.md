# A Formula Student EV: the second design round

The car is built and checked in `generators/fs_ev/`
([its README](../../generators/fs_ev/README.md)). This plan is what the
review of the first round asked for and what the app now makes possible.

## The problem

- **The accumulator cannot meet the power it was sized for**: the P45B's
  45 A trips the AMS (EV 5.8.10) at 64 kW. The decision (README "Power and
  the cells"): P50B 140s3p in six sections, a power map, forced air at
  >= 0.10 W/K a cell, which needs a wider cell pitch.
- **No body panels**: T 2.3.1 wants no openings into the cockpit, T 4.7 a
  floor closeout, and the tractive system an enclosure.
- **The stages after the corners have not re-run on them**: the rack moved
  15 mm back (x 85), the tires are the bought ones (OD 411.5, 211 wide), the
  suspension carries its hardware (README "The corners and the joints").

## The shape of the fix

Each stage is integrated into the car as it lands (`build.py` through
`stage_car.py`), not at the end, so a fault found is fixed by its owner.

2. **Accumulator** (`fs_accumulator.py`): P50B, six sections, cell pitch and
   ducts for the cooling the power map needs, inside the box the frame now
   reserves (fs_spec `ACCUMULATOR_SIZE_MM`, README "Power and the cells"),
   bolted at the four nodes the frame's floor is triangulated for
   (`fs_frame.tsac_mount_nodes`).
3. **Controls and aero on the new corners**: the controls stage re-runs on
   the rack's new place (the pinion), the aero stage on the bought tires
   (the aero box's tire-top plane, the undertray's edge against the wider
   rear tires).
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
