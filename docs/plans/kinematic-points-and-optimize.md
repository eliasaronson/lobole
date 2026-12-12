# Member sizing, and the car on the app's searches

Constructed points in a motion value, a sweep that measures assemblies and
`optimize` are built (docs/requirements/README.md#motion-values,
#assemblies-at-every-point, #optimize). What is left is a beam study's own
search and moving generators/fs_ev onto all three.

## Problem

`fs_frame_beam.size` (:874) sizes the frame in Python: every tube starts at
its role's smallest size and steps up a ladder of (OD, wall) until every
beam case holds, with Euler buckling computed in Python (a beam result's
`axial_n` is unsigned) and a stiffness target met by upsizing the members
with the most strain energy per added mass. `optimize` does not fit it:
its variables would be every member's size, and the step rule is monotone
and known.

fs_ev also still computes `analyse_roll`/`analyse_heave` in Python and
writes the numbers into `susp_*` variables, and runs `fs_dynamics.solve`
(:785) and `fs_hardpoints` (:1029-:2000) as searches of its own.

## Shape of the fix

### Measured first

One evaluation of a corner on the sweep's copies (skeleton variables moved,
the assembly re-solved over 25 samples, ten readings taken), timed. It
sizes what `optimize` over the hardpoints can afford, and decides the last
step of the car below.

### Member sizing from a ladder

`size_members {studies, ladders?, groups?, stiffness?, max_rounds?,
apply?}` (src/remote/RemoteBeam.cpp, core in
src/core/fem/FemBeamSizing.{h,cpp}):

- A beam result's member rows gain signed `axial_n` (tension positive),
  `buckling_ratio` (compression over the Euler load of the member's
  longest span between joints, pinned ends, from its section) and
  `strain_energy_mj`; `stress_ratio` against the case's allowable. Useful
  without the search, and `study_result` can bound each.
- `ladders`: per group, stocked designations in order (default: every
  size of the member's material in `tube::SizeTable` from its present
  one up). `groups`: members sized together; a Mirror's two bodies are
  one group without being named.
- A round solves every study, steps each group whose worst ratio exceeds
  1 one size up; a group at the top of its ladder steps the groups
  sharing its joints by their strain energy in that case; with every
  ratio under 1 and a `stiffness` requirement unmet, the groups with the
  most strain energy per added gram step. It ends when all hold, when
  nothing can step (answered `feasible: false`, naming the members and
  cases), or at `max_rounds`.
- Answer: per group its size before and after and the ratio that set it,
  the rounds, the mass before and after. `apply: true` edits the Pipes in
  one undo step.

### The car

`analyse_roll`/`analyse_heave`'s constructed numbers become
`motion_value` requirements and the `susp_*` result variables go;
`fs_frame_beam.size` becomes `size_members`; `fs_dynamics.solve` an
`optimize` over spring and bar tables. The hardpoint search moves to
`optimize` over the skeleton's variables (skeleton-modelling.md) only if
the measurement above says a run fits its budget; until then
`fs_hardpoints`' solver stays as the search's inner loop and the app's
readings are its check. Parts that follow Derived links to the skeleton
need the sweep's copies to carry those links first: today what reads such
a part is not swept (docs/requirements/README.md#not-done).

## Files

1. src/core/fem/FemBeam.{h,cpp}, FemBeamStudy.{h,cpp},
   FemBeamSizing.{h,cpp} (new), src/remote/RemoteBeam.cpp; their
   `MethodDoc` rows, api/rpc-surface.json, python/lobole/rpc.py.
2. src/core/DesignSweep.cpp (links between the copies, for the skeleton).
3. generators/fs_ev/stage_suspension.py, fs_frame_beam.py,
   fs_dynamics.py, fs_hardpoints.py.
4. docs/simulation/README.md, docs/requirements/README.md, docs/roadmap.md.

No format change: a search writes nothing but variables and Pipe sizes.

## Verification

- Beam rows: a strut's `buckling_ratio` against Euler; signed `axial_n` on
  a two-bar truss; `size_members` on a three-member frame lands on the
  sizes a hand walk of the ladder gives, a mirrored pair moves together,
  a ladder too short answers infeasible naming the member.
- A sweep over a skeleton variable measures a part that follows a link to
  it as setting the variable by hand does.
- `refused_calls_smoke`, `rpc_units_gate`, `tools/test-fast.sh`,
  `tools/ctest -L 'fem|requirements'`.
- fs_ev: the app's roll-centre, anti and Ackermann requirements agree
  with the receipt's Python numbers before the Python goes; the sized
  frame matches `fs_frame_beam.size`'s within one ladder step a member,
  each difference explained.
