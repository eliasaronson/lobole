# Constructed kinematic points, and an optimize verb

## Problem

Two things a mechanism is designed to are computed outside the app.

**Points the links construct.** `motion_value` reads points and
directions that ride on parts. A roll centre, an instant centre and an
anti-dive angle are built FROM those: lines through moving points, their
intersections, the direction a point moves in. generators/fs_ev reads the
app's poses (`run_motion_study {include_poses}`) and does the geometry in
Python (`stage_suspension.analyse_roll` :185, `analyse_heave` :113: the
contact patch's velocity by `np.gradient`, the line square to it, two such
lines intersected), then writes the numbers into project variables that
`expression` requirements bound. A pickup moved in the app moves none of
them.

**A search.** `design_sweep` samples and bisects; it does not look for
the values that meet the requirements. fs_ev does that three times in
Python:

- `fs_hardpoints` (:1029-:2000): Levenberg-Marquardt over 12 then 5
  hardpoint coordinates with multistart, residuals (achieved - target) /
  tolerance over camber gain, roll-centre height and migration, KPI,
  scrub, caster, trail, anti %, toe over travel, plus clearance
  penalties; then a 108k-point grid for the rocker. It carries its own
  kinematic solver (`solve_pose` :410) because one evaluation must cost
  milliseconds and run before any part exists.
- `fs_frame_beam.size` (:874): every tube starts at its role's smallest
  size and steps up a ladder of (OD, wall) until every beam case holds,
  with Euler buckling computed in Python (a beam result's `axial_n` is
  unsigned) and a stiffness target met by upsizing the members with the
  most strain energy per added mass.
- `fs_dynamics.solve` (:785): a grid over catalogue springs and bar
  diameters against a dozen targets.

A sweep also cannot measure a motion or an assembly at its points
(docs/requirements/README.md#not-done), so even a hand-written search
over `design_sweep` could not see camber gain.

## Shape of the fix

### A. Constructions in a motion value

A point or direction in a reading may be CONSTRUCTED from others, at
every sample (`motionvalue::Point`/`Direction` become small expression
trees, parsed by `ParseSpec`, evaluated by `Evaluate`):

| construction | keys | is |
|---|---|---|
| a line | `{through: [point, point]}` or `{point, direction}` | an operand of the two below |
| `intersect` | two lines, `plane: {normal, through?}` | the point where the lines, projected into the plane, cross; unresolved when they are parallel within 1e-9 |
| `velocity` | `of` (a point), `relative_to?` (an occurrence) | a direction: the point's move per unit of the driver, from the parabola through the three samples round it (what `take: slope` fits) |
| `square_to` | a direction, `in: {normal}` | the direction turned a quarter in the plane: the line from a point toward its instant centre |
| `instant_centre` | `of` (an occurrence), `relative_to?`, `plane` | the point of the body's plane motion that does not move: from its pose's rate at the sample; unresolved where it only translates, saying so |
| `lowest_on` | `circle: {centre, axis, radius_mm}`, `along` | the circle's point farthest along a direction: a tyre's contact patch from its hub |
| `mirror` | a point, `plane` | its mirror image: the other side's point on a half model |

A roll centre is `intersect` of the two lines from each contact patch
`square_to` its `velocity`, in the front plane; its height a `position`
reading; its migration that reading's `slope` or `span` against roll
angle or wheel travel, which `against` and `take` already do. A
side-view instant centre and the anti-dive line are the same in the side
plane.

Anti-dive percent is a formula over readings and variables (tan of the
angle x wheelbase / CG height x brake share): `motion_value` takes
`readings: {name: reading}` and `expression`, as `study_probe` takes a
formula over several faces, evaluated per sample before `take`.

The `motion_value` RPC answers the constructed point's coordinates per
sample (`points_mm`) beside the curve, so its path can be drawn. With
`path` operands (motion-clearance-flexible.md) the readings work on the
car, not only on the corner's own document.

### B. A sweep's points measure the assembly

The enabling step for a search, and a gap of `design_sweep` on its own:
at each point the worker also holds copies of the assemblies whose
requirements it measures (`ui::CopySubtree`'s walk, the saved form read
back as parts are), applies the variables, re-solves, and measures
`motion_value`, `clearance`, `motion_clearance` and a beam
study's `study_result` through the functions the check calls. A motion
study at a point runs kinematics-only unless a measured requirement
reads its clashes. `not_swept` shrinks accordingly. A motion-reading
sweep states `motion_budget_s`, as a study-solving one states
`study_budget_s`.

Measured first, before the rest is built: one evaluation of a corner
(skeleton variables moved, the assembly re-solved over 25 samples, ten
readings taken) on a copy. The search below is sized by that number.

### C. `optimize`

`optimize {variables, minimise?, satisfy?, method?, starts?, seed?,
max_evaluations, budget_s, apply?, async?}`
(src/core/Optimize.{h,cpp}; the request and the job beside the sweep's in
RemoteRequirements.cpp), on the sweep's copies:

- `variables [{name, min, max, scope?} | {name, values: [...]} | {name,
  table, column}]`: a range, a list, or a lookup table's column (a
  catalogue: the variable is set to each row's value).
- `satisfy`: requirement ids that must pass (default: every requirement
  the points can measure). `minimise`: requirement ids, or `{expression}`
  over the variables, to make small once those hold.
- **The residual of a requirement** comes from its bound, so nothing is
  restated: `within {min, max}` reads (value - middle) / half-width,
  `at_least`/`at_most` the shortfall over the bound's own magnitude (0
  when met), an unresolved one a fixed large residual with its reason
  kept. A regeneration that breaks is the same.
- `method`: `lm` (continuous variables: Levenberg-Marquardt, bounds by
  projection, forward differences, `starts` restarts from seeded points
  in the box and from the model's own values), `grid` (discrete
  variables, exhaustive when it fits `max_evaluations`, else refused
  naming the count), `pattern` (mixed: coordinate steps, a discrete
  variable to its neighbour). Derived when unset from the variables'
  kinds.
- Evaluations are cached by the variable values; workers evaluate a
  Jacobian's columns and a grid's points in parallel on their own copies.
- `max_evaluations` and `budget_s` are required. It stops at the first
  of: every `satisfy` passing and the step below tolerance, the cap, the
  budget, cancel.
- Answer: `best {values, requirements [{id, state, value, residual}],
  cost}`, `feasible`, `starts [{values, cost, evaluations}]`,
  `evaluations`, `stopped_by`, and what it could not measure
  (`not_measured`, refused up front when a `satisfy` id is among them).
  Nothing is written unless `apply: true`, which sets the variables as
  one undo step and answers `regen` and the requirements as
  `set_variable` does. `optimize_result {job?}` keeps the last few.

The SDK's `App.optimize(...)`; the Design sweep window gains a Search
button over the same rows.

### D. Member sizing from a ladder

`size_members {studies, ladders?, groups?, stiffness?, max_rounds?,
apply?}` (src/remote/RemoteBeam.cpp, core in
src/core/fem/FemBeamSizing.{h,cpp}), a beam study's own search because
its variables are stock sizes and its step rule is monotone:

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

### E. The car

`analyse_roll`/`analyse_heave`'s constructed numbers become
`motion_value` requirements and the `susp_*` result variables go;
`fs_frame_beam.size` becomes `size_members`; `fs_dynamics.solve` an
`optimize` over spring and bar tables. The hardpoint search moves to
`optimize` over the skeleton's variables (skeleton-modelling.md) only if
step B's measurement says a stage-A run fits its budget; until then
`fs_hardpoints`' solver stays as the search's inner loop and the app's
readings are its check.

## Files

1. src/core/MotionValue.{h,cpp}; src/remote/RemoteMotion.cpp,
   RemoteRequirements.cpp (the `motion_value` rows, the formula).
2. src/core/DesignSweep.{h,cpp}, src/remote/RemoteRequirements.cpp
   (assembly copies at a point), src/ui/DesignSweepPanel.cpp.
3. src/core/Optimize.{h,cpp} (new), its job kind
   (docs/ui/long-operations.md), python/lobole/sdk.py.
4. src/core/fem/FemBeam.{h,cpp}, FemBeamStudy.{h,cpp},
   FemBeamSizing.{h,cpp} (new), src/remote/RemoteBeam.cpp.
5. `MethodDoc` rows, api/rpc-surface.json, python/lobole/rpc.py.
6. generators/fs_ev/stage_suspension.py, fs_frame_beam.py,
   fs_dynamics.py, fs_hardpoints.py.
7. docs/requirements/README.md, docs/assemblies/README.md,
   docs/simulation/README.md, docs/scripting/sdk.md, docs/roadmap.md.

No format change: a requirement's measure is stored as it is written,
and a search writes nothing but variables.

## Verification

- A four-bar's coupler: `instant_centre` against the intersection of its
  two cranks' lines at every sample, and against `intersect` of the two
  `square_to`-`velocity` lines; unresolved at a parallelogram, saying so.
- A symmetric double wishbone built from Frames: roll-centre height
  against the closed-form construction from the pickups at static, and
  its migration's sign and slope against a finite difference of that
  construction.
- `lowest_on` and `mirror` against closed forms; a formula reading
  against the same arithmetic on its named readings; each refusal names
  the constructions accepted.
- A sweep over a link length measures a `motion_value` at every point and
  matches setting the variable by hand and checking.
- `optimize` on a slider-crank: two link lengths found for a stated
  stroke and a stated ratio, from three starts; a `satisfy` that cannot
  hold answers `feasible: false` with the nearest point; `grid` over a
  table picks the row a brute-force loop picks; the cap, the budget and
  cancel each stop it keeping the best so far; `apply` is one undo step
  and nothing moves without it.
- Beam rows: a strut's `buckling_ratio` against Euler; signed `axial_n` on
  a two-bar truss; `size_members` on a three-member frame lands on the
  sizes a hand walk of the ladder gives, a mirrored pair moves together,
  a ladder too short answers infeasible naming the member.
- `refused_calls_smoke`, `rpc_units_gate`, `tools/test-fast.sh`,
  `tools/ctest -L 'motion|fem|requirements'`, the GUI suite for the
  panel.
- fs_ev: the app's roll-centre, anti and Ackermann requirements agree
  with the receipt's Python numbers before the Python goes; the sized
  frame matches `fs_frame_beam.size`'s within one ladder step a member,
  each difference explained.
