# Member sizing, and the car on the app's searches

Constructed points in a motion value, a sweep that measures assemblies and
`optimize` are built (docs/requirements/README.md#motion-values,
#assemblies-at-every-point, #optimize). What is left is a beam study's own
search and moving generators/fs_ev onto all three.

## Problem

`fs_frame_beam.size` (:874) sizes the frame in Python: every tube starts at
its role's smallest size and steps up a ladder of (OD, wall) until every
beam case holds, with Euler buckling computed in Python (from its end
nodes' motion, though a beam result already carries the axial force signed
as `axial_max_n` and `axial_min_n`), each case's allowable kept in Python
(a load case has none of its own), every round rebuilding every Pipe it
changed, and a stiffness target met by upsizing the members with the most
strain energy per added mass. `optimize` does not fit it: its variables
would be every member's size, and the step rule is monotone and known.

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

- **What a case allows** is saved with it, so the rows, the requirements
  and the sizing read one number: a beam study, and each of its load cases
  over it, takes `allowable_mpa` (default: each member's own yield) and
  `buckling_safety_factor` (default 1), both expressions of the variables,
  through `set_study`.
- A beam result's member rows gain `stress_ratio` (the combined stress over
  that allowable), `buckling_ratio` (the largest compression, times the
  factor, over the Euler load of the member's longest span between joints,
  pinned ends, from its section; null on a bent member, which Euler's load
  does not describe), `buckling_length_mm` and `strain_energy_mj`.
  `axial_n` stays the magnitude it is: the signed force is `axial_max_n`
  and `axial_min_n`, and `fs_frame_beam.member_rows` takes `axial_n > 1` as
  its test for a compressed member, so a signed `axial_n` would drop that
  check in silence.
- `study_result` bounds each: `member_axial_max`, `member_axial_min`
  (signed), `member_stress_ratio`, `member_buckling_ratio`,
  `member_strain_energy` with a `member`, and `stress_ratio` and
  `buckling_ratio` over every member.

`size_members {studies, ladders?, groups?, stiffness?, max_rounds?, apply?,
async?, outlive_client?}` and `size_members_result {job?}`
(src/remote/RemoteBeamSizing.cpp, core in
src/core/fem/FemBeamSizing.{h,cpp}):

- `studies`: beam studies, each an id in the simulation in front or
  {simulation, study}; they may be of several parts (a frame, and the
  members of it a rule counts). `stiffness`: requirement ids on those
  studies (`torsional_stiffness` at least, `max_displacement` or
  `displacement_at` at most), so the target is stated once, as the
  requirement.
- `ladders` [{members, sizes}]: stocked designations in order, each a
  larger section than the one before. Default: every stocked size of the
  member's material from its present one up that is larger in area and in
  second moment and that its bends take. A member never steps down.
- `groups` [[names]]: members sized together. The bodies of one Pipe, and a
  name two of the studied parts share, are one group without being named.
- A round solves every study, steps each group whose worst ratio exceeds 1
  one size up; when every such group is at the top of its ladder, the
  group sharing a joint with it that has the most strain energy in that
  case steps; with every ratio at or under 1 and a stiffness requirement
  unmet, the group with the most strain energy per added gram. It ends when
  all hold, when nothing can step, or at `max_rounds` (default: the steps
  the ladders hold).
- The search changes sizes in the beam model alone (paths, joints and
  loads are the design's), so no round rebuilds a Pipe. `apply: true`
  edits the Pipes of every part in one undo step, then solves the studies
  on the rebuilt parts; a ratio over 1 there takes the edit back.
- Answer: `feasible`, and when not, the members and cases that do not hold;
  per group its size before and after and the ratio that set it; the
  rounds; each part's mass before and after; the bent members in
  compression, which nothing judged for buckling.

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
   FemBeamSizing.{h,cpp} (new), FemStudy.{h,cpp}, SimStudy.{h,cpp},
   src/core/io/SerializeStudies.cpp, src/core/Requirements.cpp,
   src/remote/RemoteBeam.cpp, RemoteBeamSizing.{h,cpp} (new), the rows in
   RemoteSimulation.cpp and RemoteRequirements.cpp, api/rpc-surface.json,
   python/lobole/rpc.py.
2. src/core/DesignSweep.cpp (links between the copies, for the skeleton).
3. generators/fs_ev/stage_suspension.py, fs_frame_beam.py,
   fs_dynamics.py, fs_hardpoints.py.
4. docs/simulation/README.md, docs/requirements/README.md,
   docs/versioning/format.md, docs/roadmap.md.

The format moves (vNEXT): a beam study's and a load case's allowable and
buckling factor. A search writes nothing but variables and Pipe sizes.

## Verification

- Beam rows: a strut's `buckling_ratio` against Euler; the signed axial
  force on a two-bar truss; the members' strain energy against the work the
  loads do; `size_members` on a three-member frame lands on the sizes a
  hand walk of the ladder gives, a mirrored pair moves together, a ladder
  too short answers infeasible naming the member, a stiffness requirement
  is reached, a cancelled search changes nothing; the applied sizes, solved
  again on the rebuilt part, hold every ratio at or under 1.
- A sweep over a skeleton variable measures a part that follows a link to
  it as setting the variable by hand does.
- `refused_calls_smoke`, `rpc_units_gate`, `tools/test-fast.sh`,
  `tools/ctest -L 'fem|requirements'`.
- fs_ev: the app's roll-centre, anti and Ackermann requirements agree
  with the receipt's Python numbers before the Python goes; the sized
  frame matches `fs_frame_beam.size`'s within one ladder step a member,
  each difference explained.
