# The car on the app's searches

Constructed points in a motion value, a sweep that measures assemblies,
`optimize` and the sizing of a frame's members are built
(docs/requirements/README.md#motion-values, #assemblies-at-every-point,
#optimize, docs/simulation/README.md#sizing-the-members). What is left is
moving generators/fs_ev onto them.

## Problem

`fs_frame_beam.size` (:874) sizes the frame in Python: the Euler ratio worked
out there from each member's end nodes' motion, each case's allowable kept in
a table beside it, every round rebuilding every Pipe it changed and reading
every study back over the RPC. The app holds all of it now, and two readings
of one frame can drift.

fs_ev also still computes `analyse_roll`/`analyse_heave` in Python and
writes the numbers into `susp_*` variables, and runs `fs_dynamics.solve`
(:785) and `fs_hardpoints` (:1029-:2000) as searches of its own.

## Shape of the fix

### Measured first

One evaluation of a corner on the sweep's copies (skeleton variables moved,
the assembly re-solved over 25 samples, ten readings taken), timed. It
sizes what `optimize` over the hardpoints can afford, and decides the last
step of the car below.

### The frame

`fs_frame_beam.add_studies` states what each study allows (`set_study
{allowable_mpa, buckling_safety_factor}`: 290 MPa and 1.5 on the design
studies, each rule case its own 180 or 300 MPa), so the beam rows and their
requirements judge what `need_ratios` does. `size` becomes `size_members
{apply: true}` over the design studies and the rule study, with `LADDERS` as
its ladders, the left and right pairs as its groups and the torsional
stiffness requirement as its `stiffness`; `stage_frame.size_members` writes
fs_frame_sizes.json from its answer. `member_rows`, `_buckling_lengths`,
`_end_nodes`, `need_ratios`, `_relieve` and `_stiffen` go, and the receipt
reads the rows' `stress_ratio` and `buckling_ratio`.

### The suspension and the dynamics

`analyse_roll`/`analyse_heave`'s constructed numbers become
`motion_value` requirements and the `susp_*` result variables go;
`fs_dynamics.solve` an `optimize` over spring and bar tables. The hardpoint
search moves to `optimize` over the skeleton's variables
(skeleton-modelling.md) only if the measurement above says a run fits its
budget; until then `fs_hardpoints`' solver stays as the search's inner loop
and the app's readings are its check. Parts that follow Derived links to the
skeleton need the sweep's copies to carry those links first: today what reads
such a part is not swept (docs/requirements/README.md#not-done).

## Files

1. src/core/DesignSweep.cpp (links between the copies, for the skeleton).
2. generators/fs_ev/fs_frame_beam.py, stage_frame.py, stage_suspension.py,
   fs_dynamics.py, fs_hardpoints.py.
3. generators/fs_ev/README.md, docs/requirements/README.md, docs/roadmap.md.

No format change: a search writes nothing but variables and Pipe sizes.

## Verification

- A sweep over a skeleton variable measures a part that follows a link to
  it as setting the variable by hand does.
- `refused_calls_smoke`, `rpc_units_gate`, `tools/test-fast.sh`,
  `tools/ctest -L 'fem|requirements'`.
- fs_ev: the app's roll-centre, anti and Ackermann requirements agree
  with the receipt's Python numbers before the Python goes; the sized
  frame matches `fs_frame_beam.size`'s within one ladder step a member,
  each difference explained.
