# The FS car's loads from its reaction cases

## Problem

The app keeps reaction cases on an assembly
(docs/assemblies/README.md#reaction-cases), loads a part study or a beam
study from them (docs/simulation/README.md#a-load-from-a-reaction-case,
`load_cases_from_reactions`), checks a mate's load against a bound
(docs/requirements/README.md#mate-reactions) and shares a load over bolt
points (docs/simulation/README.md#a-spread-load). generators/fs_ev still
solves the statics by hand and types the answers in as loads:

- `fs_frame_beam.corner_loads`: the upright's equilibrium under a tyre
  force, then the rocker's and the wishbone's pivots; `on_tabs` moves each
  to the nearest tube with its offset moment and `add_load` puts a force
  and a moment at a point of the beam study.
- `susp_hardware.joint_loads`: the largest force at each joint over the
  cases, for a bolt's double shear and a tab's bearing, printed in a
  receipt.
- `fs_accumulator.mount_loads` and `fs_frame_beam.bolt_group`: a mass at
  its centre of gravity under 40 g / 40 g / 20 g shared over N bolts by
  least norm.

Each is a copy of geometry the document holds, taken at one pose, and goes
stale without saying so when a pickup moves.

## Shape of the fix

The corner's cases become reaction cases on the suspension assembly with
the damper held; the frame's car cases come from
`load_cases_from_reactions`; the bolt and tab checks become `mate_reaction`
requirements; the accumulator's and the TSAC tabs' loads become `spread`
loads or an `acceleration_g` case. `corner_loads`, `joint_loads`,
`mount_loads` and `bolt_group` go.

## Files

generators/fs_ev/fs_frame_beam.py, susp_hardware.py, fs_accumulator.py,
stage_suspension.py, stage_frame.py, and docs/generators or the fs_ev
README where they describe those loads.

## Verification

The car's stages rerun: the frame study's reactions and the joint checks
agree with the numbers the hand statics gave (the `bolt_group` share is
already checked against `fem::beam::SpreadForces` in
tests/test_fem_beam.cpp), and moving a pickup variable makes the frame
study and the joint requirements stale.
