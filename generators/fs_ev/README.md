# A Formula Student EV to the 2027 rules

A whole car, designed and checked against FS Rules 2027 v1.1: a steel space
frame, pushrod suspension on double wishbones, four corners with a hub motor
and a planetary reduction in a machined upright, a 140s3p accumulator in a
welded aluminium container, steering, pedals, seat, firewall and head
restraint, front and rear wings, the undertray with its diffuser, the nose
and the sidepods, the inverters, cooling, low-voltage and shutdown systems,
the dash and the harness, and the assembled car with a driver in it.
Every dimension comes from a few choices in `fs_spec.py` and carries its
source: a rule ID, a datasheet, or the computation it came from. What the app
measures is the app's; what the generator computes itself is labelled so.

What is not built yet (the inverter's vendor STEP, the envelopes the
datasheets corrected) is in [the plan](../../docs/plans/formula-student-ev.md);
what the dynamics round left (the front roll centre's migration, the roll
damping and the bars' span, the front coolant tails and motor lead over
the motion) in [its own](../../docs/plans/fs-dynamics.md); the rules no
row checks yet, by area, in [the coverage plans](../../docs/plans/fs-coverage.md).

## Running it

**A geometry question is a probe, not a build.** "Does the eye bolt hit
the pivot at +1.8 deg?", "how far does the wishbone swing before it meets
the motor?", "what is the gap between these two at a 3 mm move?": ask
`probe.py` first ([the probe](#the-probe)), in seconds on the project a
stage already saved. Build only for what the saved project cannot express.

Against your own instance, never the human's:

```sh
port=$(python3 tools/scratch_port.py)
systemd-run --user --scope -p MemoryMax=8G tools/headless-preview.sh --start $port
tools/nix-run "python3 generators/fs_ev/build.py --port $port"
tools/headless-preview.sh --stop $port
```

`build.py` runs the stages in pipeline order (frame, suspension, corner,
accumulator, controls, aero, the car's chain of sub-stages and its merge
`car` ([the car's stages](#the-cars-stages)), equipment, systems) through
[staged pipelines](../../docs/scripting/sdk.md#staged-pipelines)
(`lobole.stages.Pipeline`). Each stage runs in its own subprocess with module
and file tracing enabled, and is keyed on what it used, not on whole files
([what a stage is keyed on](../../docs/scripting/sdk.md#what-a-stage-is-keyed-on)):
the functions of each module that ran in it and the module-level constants
something that ran reads (a comment or a docstring is in no key), the
values it read of `fs_hardpoints.json` and `fs_hardpoints_frame.json`
(read through `S.load_json`), the stage parameters, the mode, the upstream
stage outputs (`after=`), and the content of every project it opened or
wrote. A stage whose receipt is still fresh is skipped, so an edit re-runs
only the stages whose code, constants or data it touched, or that sit
downstream of a changed stage ([what an edit reruns](#what-an-edit-reruns)).
A stage whose rerun hands on the same output (`rebuilt, unchanged`: the
same project, or for a stage that saves none the same numbers) stops the
chain there, and `--dry-run` names every stage that waits on a stale one,
and for a data file the first key path that moved. A stage that failed
last time runs first among those that can run, and what used to fail
late in a stage is checked early in it ([checks first](#checks-first)).

**Studies are off by default.** Iterating on geometry, `st.study(...)` and
`st.motion(...)` adopt matching cached study results from the stage's previous
`.lob` via `adopt_results` (marked `reused` in the receipt); any study without
a matching cached result is reported `unchecked (studies not run)`, and so is
every rule or requirement it backs, in the receipt and the rules report: never
pass.

- `build.py --port P`: iterate. Runs only stale stages in `default` mode (no
  studies solved).
- `build.py --port P --studies`: the same, solving any missing or stale
  studies (`--studies` mode).
- `build.py --port P --check`: opens each stage's saved `.lob` in place,
  recomputes every study (`--check` mode), checks requirements, and runs
  stage check hooks (such as `check_frame`).
- `build.py --port P --recompute --force`: clean rebuild solving every study
  and memo again (`--force` with no names forces all stages; `--recompute`
  re-solves studies and memos).
- `--only car_checks,report` / `--from car_parts` / `--skip equipment`
  select subsets of the DAG (`--only car` runs only the car's merge; the
  whole car is `--from car_parts`); `--only report` rebuilds the rules
  report from existing receipts without an app instance.
- `--force frame` runs a named stage whose inputs did not change.
- `--keep-going` continues independent stages after a failure.
- `--dry-run` prints `fresh` / `stale` per stage and exits without running or
  writing receipts (`LOBOLE_SCRATCH=/path` isolates outputs outside
  `scratch/fs_ev/`).
- Each stage but the car's runs standalone too (`python3
  generators/fs_ev/stage_<x>.py --port <port>`); the car's sub-stages read
  each other's receipts and run only in the pipeline (`--only <name>`), and `--studies` / `--recompute` / `--check` are supported
  where studies live (`frame`, `accumulator`, `controls`, `aero`, `corner`).

**What a build costs** (measured on this machine, a full `--studies`
build after the round of 2026-12, with other agents building beside it):
frame 109 s, suspension 854 s (817 of it `check_requirements` over 289
contact requirements: one app call), corner 251 s, accumulator 445 s
(EV 5.5.8's studies 267), controls 20 s, aero 434-545 s (the wings'
fused bodies and fillets ~265, the laminate shell studies 71-128 when
they solve, nothing when cached), car 900-1320 s (the longer with other
builds on the machine): aero parts 192-308, systems 120-197, mounting
212-326, the clash sweep 150-177 (~4300 leaf pairs, ~3050 of them
cleared on their meshes first, ~1215 to the exact interference), renders
~60. Without `--studies` a stage's studies cost nothing; the car stage
(1618 s before) lost its time to Python, not the app: the bodywork's
point-in-polygon loops (~145 s, vectorized) and an exact interference
call for every touching leaf pair (786 s, now screened on the meshes).
What remains in the car stage is the app's: the boolean fuses and their
geometry checks of the wings, the mounting's mates, the exact pairs.

Without studies (2026-12-05): suspension 204 -> 74 s,
its `check_requirements` 124 -> 28 s (the check measures its clearances and
contacts on workers side by side,
[checking is a job](../../docs/requirements/README.md#checking-is-a-job));
car 467 -> 400-427 s, its mounting 125 -> 71-87 s (the longer with another
agent building beside it): a bolt hole in a wing re-bounds
only the faces it made
([bounding boxes](../../docs/modeling/README.md#bounding-boxes-are-memoized-on-the-shape)),
and `fs_mount.touching` asks the meshes (`measure` mode mesh) whether two
sheets, or a part and a nearby tube, can touch before it asks the exact
distance, which between two far parallel walls ties over every face pair.
What the mounting still spends: ~23 s of exact measures (the steering column
and the damper springs ~1 s each), 14 s of bolt-hole cuts, 11 s of drawing
views (the rear wing's 4 s), the BOM 5 s.

A forced car run, timed per RPC (2026-12-13, memos cleared, a shared
machine): 1345 -> 764 s, the receipt identical but for its timings.
`check_fasteners` judges the car's 615 screws side by side (298 -> 16 s),
and the axis traversal every `fit_fastener` derives from casts the bodies
it reaches side by side (620 fits, 129 -> 61 s)
([fitting a fastener](../../docs/parts/README.md#fitting-a-fastener-what-the-axis-crosses));
`fs_dynamics`' spring search no longer computes the damping it discards
(135 -> 34 s); the systems' sheets sample each layout body once and the
panels' tabs test the frame's nodes in one pass (systems 169 -> 61 s,
bodywork 67 -> 38 s). The stage is now a chain of sub-stages:
[the car's stages](#the-cars-stages).

### The probe

`probe.py` opens a copy of a stage's saved project (`scratch/fs_ev/probe/`;
never the stage's own file, which a stage's freshness checks by content),
applies a change where the saved model expresses it, and asks a geometry
question:

```sh
# where the lower wishbone first meets something, each way (heave: both
# sides moving, the rack held; the limits the stage wrote cleared)
tools/nix-run "python3 generators/fs_ev/probe.py --port P --project suspension \
    --asm susp_front --config heave --no-limits --range lca_L"
#   lca_L min: -5.37°: chassis_front hits rocker_FL
#   lca_L max: 4.37°: damper_body_FL hits damper_shaft_FL      (23 s)
# the wheel at +4 deg of the lower wishbone: the gap between two parts
tools/nix-run "python3 generators/fs_ev/probe.py --port P --project suspension \
    --asm susp_front --config heave --mate 'lca_L:rotation_deg=4.0' \
    --clearance uca_FL rocker_FL --clash uca_FL rocker_FL"            # (2 s)
# the front lower pickup 3 mm up: the range again, and what did not follow
tools/nix-run "python3 generators/fs_ev/probe.py --port P --project suspension \
    --asm susp_front --config heave --no-limits --hp 'f.lca_f=0,0,3' \
    --range lca_L"                                                     # (25 s)
```

Against the 6-18 min of a suspension stage per try, that is the
difference between asking ten questions and asking one.

- `--project`: `suspension` (`suspension.lob`), `corner`
  (`corner_on_suspension.lob`: the suspension with the left corners),
  `car` (`cache/car_joints.lob`: the car as mounted), or a path.
- Changes: `--hp f.<point>=dx,dy,dz` moves a suspension point (the left
  one; the right is its mirror) through its `hp_*` variables
  ([the skeleton](#the-skeleton)); `--var NAME=EXPR` any project variable;
  `--feature PART/FEATURE key=value ...` a feature's field (its row from
  `get_state`, changed and sent back); `--mate NAME:key=value` a mate's
  value in `--asm`, then the assembly solved; `--config NAME` a
  configuration (the suspension's ranges are found under `heave`: in the
  active one, `corners free`, each wishbone moves alone and the other
  side does not follow); `--no-limits` clears
  `--asm`'s mate limits, so a range ends where the parts first touch, not
  on a limit a stage wrote.
- Questions: `--range MATE` (`mate_range`: each end, what it meets, where);
  `--clash A B` (exact `interference` of two occurrences, by name or id
  chain); `--clearance A B` (`measure` between them). `--json` prints the
  answer as one object.
- **What it cannot express it refuses**, naming the stage to rebuild (exit
  2): a point or a variable the project does not hold, a part, feature,
  mate or configuration it does not have. A moved point that a part's
  baked rest was computed from (a tab's ears, the rocker plates' outline,
  the dampers' lengths: `fs_skeleton --stale`) is answered, and the parts
  that did not follow are named: until the suspension stage runs, their
  shapes are the old ones.

### What an edit reruns

`build.py --dry-run` after a full build names every stage an edit can
rerun: `stale` ones run, and `fresh, unless X hands on a new output` ones
run only if X's rerun moves its output. Counted after a full build of the
same car (2026-12-16), before (every stage keyed on whole files) and after
(keyed on what it ran and read,
[what a stage is keyed on](../../docs/scripting/sdk.md#what-a-stage-is-keyed-on)),
of the 18 stages:

| edit | before | after |
|---|---|---|
| a rear wishbone pivot's slide (`solution.rear.slides.UIR` in `fs_hardpoints.json`; no frame code reads it) | 15 + 3 | 9 + 7, the frame, accumulator and controls not among them |
| the dampers' static length (`AXES.rear.damper_static_len_mm`; nothing reads it) | 15 + 3 | 0 |
| a front inboard pickup (`PICKUPS.front.*.uca_front`; the frame stands on it) | 15 + 3 | 12 + 6 |
| `BUMP_STOP_MM` in `fs_hardpoints.py` (the suspension and the dynamics read it) | 15 + 3 | 2 + 13 |
| `SPRING_MODEL_OVER` in `fs_hardpoints.py` (the search's) | 15 + 3 | 0 |
| a body only the search runs (`fs_hardpoints.pivot_tab_rods`) | 15 + 3 | 0 |
| a body the suspension runs (`fs_suspension.outrigger`) | 13 + 5 | 1 + 14 |
| a docstring and a comment in `vendor_step.py` | 13 + 5 | 0 |
| a docstring and a comment in `fs_systems.py` | 11 + 4 | 0 |
| a docstring and a comment in `fs_hardpoints.py` | 15 + 3 | 0 |

(stale + waiting.) A stage that waits runs only if the one before it
hands on a new output: `BUMP_STOP_MM` runs the suspension and
`car_dynamics`, and the corner and the car's chain only if the
suspension's project moved. `--dry-run` itself takes ~6 s.

A docstring edited in `vendor_step.py` was a 13-stage rebuild; run for
real it is now an 8 s pass that reuses all 18. A forced full build costs
what it did: 62 -> 48 min and 44 -> 40 min in two pairs run alternately
on a shared machine (load 7-19: most of the difference is the load), with
the same rules (174 pass, 4 fail, 63 not checked), clash `to_resolve` 0,
683 of 683 parts attached and 331.68 kg. The keys cost a few seconds a
stage: the first content digest of a car-sized project 1.5 s, parsing a
stage's 43 modules 2 s, both cached after (`<out>/.content-digests.json`,
`<out>/.py-units/`).

### Checks first

What failed late in a build is checked where it costs least:

- **A stage that failed last time runs first** among the stages that can
  run (with what it waits for): a re-failing aero is found in the first
  minutes, not after frame, suspension, corner and accumulator.
- **The aero stage builds the bodywork before the wings**: a panel's round
  the app refuses (a radius that does not fit) is found before the wings'
  fused bodies and fillets.
- **`car_parts` checks the corner's project as it opens it**: both
  suspensions and the four motor end caps `car_assemble` fastens the
  systems' parts to (`car_stage.check_corner`), so a corner project that
  lacks one is refused there, not after `car_parts`' build by a KeyError in
  `car_assemble`.
- **The suspension refuses an assembly that does not solve at rest** (its
  parts and mates built, ~30 s in), a lower wishbone whose range found by
  `mate_range` ends inside the travel the motion studies drive (as soon as
  that range is found, not after the other mates' ranges, ~8-12 s each), and
  a motion study that solved no pose, by name, where an empty analysis used
  to fail after the mate ranges.

### The car's stages

The car is built and judged by ten sub-stages and a merge, each a script
(`stage_car_*.py`) that opens the project the one before it saved, so an
edit reruns only the sub-stages that read the edited module, and a
sub-stage that rebuilds the same project (or the same numbers) stops the
chain:

| stage | what | opens -> saves | hands on |
|---|---|---|---|
| `car_parts` | the suspension's materials, the frame, the cockpit's parts and the wings imported from their stages' projects (`import_parts`), then the accumulator, bodywork, driver and the systems' parts from the stages' build functions | `corner_on_suspension.lob` -> `cache/car_parts.lob` | the project; the systems' part and occurrence ids (`ids`) |
| `car_assemble` | `Car` and `Car with driver`, the stand-ins hidden, the parts the motors carry, the systems' tabs welded to the frame | -> `cache/car_premount.lob` | the project |
| `car_mount` | `fs_car_mount.mount_car`: what holds every part, and every part's source | -> `cache/car_mount.lob` | the project |
| `car_joints` | the routes, the accelerator's pivot, the cockpit's, systems' and harness joints, the tab folders, the mass budget's groups and requirements ([the mass budget](#the-mass-budget)); then every requirement the car's stages moved checked again (the suspension's and the corner's rows, checked where they were made, are about parts the car later gives materials, masses, sources and fittings) | -> `cache/car_joints.lob` (what the systems stage opens) | the project |
| `car_mass` | the app's mass, CoG and inertia of `Car` and `Car with driver`, its groups and the budget's requirements; splits, tilt, ground clearance | `car_joints`', saves nothing | its numbers, the project's input hash it read |
| `car_loads` | the frame under the car's design cases (braking 1.5 g, cornering 1.6 g, bump 3 g, traction 1 g) on the car as `car_mass` weighed it, loaded through the suspensions' own mates ([the frame under the car's loads](#the-frame-under-the-cars-loads)) | `car_joints`' -> `cache/car_loads.lob` | the cases' wrenches on the Frame, the studies' rows |
| `car_dynamics` | `fs_dynamics.check()` on `car_mass`'s numbers, a requirement row per achieved value (no app) | nothing | its numbers |
| `car_checks` | the clash sweep, the wheels at lock x travel, the BOM and the cost BOM (S 3.4.1), `check_fasteners`, the critical fasteners (T 10: `fs_critical`), `attached` and `sourced` | `car_joints`', saves nothing | its findings, the project's input hash it read |
| `car_rules` | what `car_mass`, `car_dynamics` and `car_checks` computed, as `reported` requirements of the car ([the rules as requirements](#the-rules-as-requirements)) | `car_joints`' -> `car.lob` | the app's rows |
| `car_present` | the renders and the film, memoized on the documents and the views | `car_joints`', saves nothing | its files |
| `car` | `car.json` in the shape every reader has (no app), `fit_fastener` summed over the build, `build_failures` | nothing | `car.json` |

What crosses a boundary crosses as a project or a receipt the next stage
runs `after`; nothing is carried in Python. A project is keyed on its
content where it is written and where it is opened: `corner_on_suspension.lob`
is the corner stage's output and `car_parts`' input, so one changed after
the corner wrote it (an instance that opened and saved it, a damaged
copy) reruns the corner, and `car_parts` reruns whenever the file differs
from the one it read, even if the corner's rerun handed on the same input
hash; a save's own times (`checked_at`, a study's `seconds`) are not
content. `fs_frame.design` (its post
settling) and `fs_systems.design`, which half the stages need, are
computed once for the whole pipeline (`code_memo`,
[staged pipelines](../../docs/scripting/sdk.md#staged-pipelines)), not once
a process: the controls stage 77 -> 13 s, the car's ~120 s of Python that
recomputed them in each sub-stage gone. A sub-stage that fails (a body the
app refused, a weld or a joint that did not attach, a route that did not
solve) fails there, and every stage after it gets a failed receipt naming
it. The dynamics' achieved values are `car_dynamics`' receipt
(`requirement_rows`: the value to 6 significant digits, its bound, unit and
rule), which `car_rules` reports into `car.lob` for the app to judge, not
`dyn_*` variables written into the project the checks and pictures read, so
they do not wait on them. `equipment` reads the car's mass from `car_mass`
and runs after it.

**Why `car_rules` saves `car.lob`.** A reported requirement must live in a
project that holds what it declares it read (the car with its driver, the
suspension's variables), and a stage that saved over `car_joints`' project
would make `car_joints` itself stale (its saved file moved) and rerun the
whole chain. So `car_joints` saves `cache/car_joints.lob`, which the
numbers, the checks, the pictures and the systems open, and `car_rules`,
after the three stages whose lines it reports, opens it, holds it to the
input hash `car_mass` and `car_checks` recorded as they opened it (a car
that moved since is refused, not reported on), states the rows and saves
`car.lob`: the same car (requirements are not in a project's input hash)
with its rules. The pictures are not among its inputs, so a camera moved
reruns `car_present` and the merge as before.

Measured 2026-12-13 (`build.py --port P` on a shared machine, load average
12-34, studies off):

- **A full build** 1930 s (2245 s before the split, the same day). The car's
  chain 632 s (the single car stage 807 s): `car_parts` 241, `car_assemble`
  18, `car_mount` 118, `car_joints` 45, `car_mass` 36, `car_dynamics` 19,
  `car_checks` 130, `car_present` 25, `car` 0.1. The receipts are the
  single stage's but for timings: mass 329.89 kg with the driver, the CoG,
  clash `to_resolve` 0, every `check_fasteners` finding, the
  `fit_fastener` counts, the rules report byte for byte (128 pass, 9
  unchecked, 1 fail; extra 57 pass, 4 fail).
- **The rules reported** (the next build the same day, load ~20-30):
  `car_rules` 19.7 s (opening `car_joints`' project 9.2 s, the 40 rows
  3.1 s, the save the rest); every other stage's reporting 0.1-0.4 s.
  The chain then: `car_parts` 429, `car_assemble` 18, `car_mount` 156,
  `car_joints` 78, `car_mass` 94, `car_dynamics` 44, `car_checks` 186,
  `car_present` 5.8.
- **A camera moved** (`stage_car_present.py`): `car_present` and the merge,
  32 s; `--dry-run` still names only `car_present` with `car_rules` in.
- **A comment in `fs_car_mount.py`**: `car_mount` reruns, `rebuilt,
  unchanged`, and nothing after it but the merge: 105-170 s.
- **The dash's cowl lip** (`fs_cockpit.py`, a real change, 12 -> 14 mm):
  it enters at `car_parts` (the systems' layout reads it) and `systems`;
  `--dry-run` names `car_parts`, `car_assemble`, `car_joints` and `systems`
  stale and every other car stage waiting. The chain runs to the end,
  `car_dynamics` and `equipment` `rebuilt, unchanged` (the mass did not
  move at 10 g): 1011 s with the machine at load ~30, where the single
  car stage and the equipment and systems after it were ~1170 s.

- **The lines of sight on the app** (2026-12-13, load 13-20): the
  stage modules every stage reads changed, so all but `car` ran: 3026 s
  (`car_parts` 664, `aero` 466, `systems` 395, `corner` 309). Then
  `stage_systems.py` alone (its steps reordered): `controls`, `car_parts`
  to `car_joints`, `equipment` and `systems`, each `rebuilt, unchanged`
  but the systems, 1559 s; `car_mass` to `car_present` reused (the car's
  input hash had not moved).

- **The parts imported** (2026-12-14, load 12-22): `car_parts` takes
  `Frame` from `frame.lob`, the wings from `aero.lob` and the controls'
  fifteen parts from `controls.lob` by `import_parts`
  ([importing parts](../../docs/modeling/README.md#importing-parts)), read
  from their baked geometry: the three steps 24 + 34 + 91 s -> 2.2 + 7.5 +
  4.4 s, `car_parts` 439 -> 338 s, no part rebuilt (`imported` in the
  receipt names any that was), each imported part's input hash the one the
  built part had and `car.json` the same. The stages those projects come
  from save once no heavy feature builds off the frame (`S.save_built`),
  so what the car imports holds its geometry.
- **Where the car stages' time goes** (each step's `app_cpu_s`, the app's
  CPU on every thread, beside its wall time; same day): `car_joints` 729 s
  wall, of which the clips 333 s (903 s CPU, the app's clip sites on every
  run) and the requirements checked again 100 s (663 s CPU); `car_checks`
  464 s with the old Python wheel check run beside the new one for the
  comparison (289 s wall, 408 CPU), the new one 85 s (168 CPU); `systems`
  763 s, the routes over the travel 296 s (325 CPU) and the envelopes and
  lines of sight 290 s (2240 CPU). The wall times of a loaded machine
  (load 15-30) are mostly the load: the same steps' CPU is what moved.
  Part of what moved was the app's: every toggle of a suspension's
  `flexible` or its configuration re-solved 7-11 routes on the frame
  (5-8 s each, every one landing on the run it had), 467 s over the build;
  a route now keys its inputs to the nanometre
  ([where the solve runs](../../docs/assemblies/routing.md#where-the-solve-runs)).

- **The speed round's cheap ones** (2026-12-16, each measured alone):
  the systems' parts are built a part at a time in one `batch` each
  where no feature needs an answer before the next
  (`stage_systems.body_calls`: a box, a revolved profile, a plate and
  its tapped holes): built twice each way, alternated, in the car's
  project, 56 and 37 s against 70 and 161 (in a fresh project the two
  are even, ~20-26 s: the cost is the car's size per call). The systems
  stage checks the runs over the motion on a model it then drops: it
  saves the car (1.8 s) and opens it again (1.0 s) where putting the 28
  runs back as built, the temporary cables and their markers took 31.5
  s. T 7.2.3's lines are sampled at 50 mm ([lines of sight and
  envelopes](#lines-of-sight-and-envelopes)): the sight step's app CPU
  2153 -> 1793 s. A clip's spacer casts its six rays in one `ray_cast`.

## Modules

| module | what |
|---|---|
| `fs_spec.py` | the top-level choices, the targets (`TARGET`), the cell, the accumulator's envelope, the suspension's pickup envelope |
| `fs_rules.py` | the rulebook as data: every T, EV and IN design rule the digest lists, each with its values, its kind (a check, `doc`, `test` or `n/a`) and which module checks it; the design checks no rule asks (`DESIGN`); the digest's and rules.txt's ids ([the rules as requirements](#the-rules-as-requirements)) |
| `fs_templates.py` | Percy (T 4.3), the cockpit opening and cross-section templates, the tire keep-out zones and the aero box, as bodies |
| `fs_frame.py` (+ `fs_frame_sizes.json`) | the frame's node graph designed from the templates, the pickups and the accumulator, each member's role and its tube; built with the tube system |
| `fs_frame_beam.py` | the frame's analysis on the app's beam study: the torsion, every rule load case, the sprung car's masses in the design cases, the sizing |
| `fs_frame_loads.py` | the car's design cases on the frame through the suspension's own mates: the tires' forces, the load path's configuration, the reaction cases (`stage_car_loads.py`) |
| `fs_frame_fem.py` | the generator's own beam model, kept for the torsion's cross-check |
| `fs_hardpoints.py` (+ `.json`) | the suspension hardpoints, searched against kinematic targets inside the frame's pickup envelope; the JSON read through `S.load_json`, so a stage is keyed on the values it reads of it ([what an edit reruns](#what-an-edit-reruns)) |
| `fs_suspension.py` | the suspension's parts and assembly: wishbones with their welded housings, links with threaded inserts, the rocker's plates, the frame's tabs; its mates, motion studies and requirements |
| `susp_hardware.py` | what each joint is (the bought bearing or rod end, its bolt, which part holds which), and the joints' loads |
| `fs_corner.py`, `corner_upright.py`, `corner_assembly.py` | motor, planetary, bearings, the brake's layout inside the bought rim; the upright's topology study and its machined form; the corners on the suspension, the right ones mirrored |
| `corner_wheel.py` | the wheel's two purchases: the Hoosier's section (flat tread, square shoulders, the bead on the Keizer seats) as `tire`, the Keizer shells imported from Keizer's STEP (or revolved from its sections) as `rim`; our centre |
| `vendor_step.py` | the vendor STEP files the car imports (in scratch, never in the repo) and what is done to them first: Öhlins' damper split into its body and its shaft, converted once to BREP |
| `fs_accumulator.py` | the P50B pack: cells, segments, the container in sheet metal with its air slots, its mounts and the frame's tabs, the hand checks (cell stress, tab bending, bolt-group loads) |
| `fs_acc_thermal.py` | the accumulator's cooling row by row: the fans against the cell bank's pressure drop, the cells' conductance, endurance with the air warming along the pack and the power map's derate; no app |
| `fs_controls.py` | steering geometry, pedal box and master cylinders, seat, firewall, head restraint |
| `fs_aero.py` | front and rear wings from the Selig S1223, endplates, pylons, flap brackets |
| `aero_studies.py`, `fs_laminates.py` | the wings' and the undertray's studies as laminate shells, every case of a part on one factor; the plies (a twill prepreg, a Nomex core) and their mass per area ([laminate shells](#the-wings-and-the-undertrays-studies-are-laminate-shells)) |
| `fs_cockpit.py` | the dash's layout under the front hoop's line and its checks: the sightline, the screen over the wheel, the cockpit shutdown button beside it ([dash](#dash-and-driver-controls)) |
| `fs_bodywork.py` | the undertray and diffuser (sandwich zones, mounts, vents, its T 8.3 cases), the nose over the impact attenuator (T 2.3.4), the sidepods; T 2.3.1's origins inside the cockpit and where an escaping ray left |
| `fs_hv.py` | the tractive system outside the TSAC: the TS junction box (the HVD, the officials' logger, the discharge circuit, the TSMPs' resistors), the HV DC runs through it, the TSMP leads, the front phase cables' firewalled duct and its footwell cover, the TS bay's skirt, the grounding; the checks that read them without the app (the rating walk, the discharge, the HVD's height and reach) and the rules rows (the RPE and the firewalls' lines are `fs_sight`'s) ([the tractive system outside the TSAC](#the-tractive-system-outside-the-tsac)) |
| `fs_systems.py` | the systems round's layout as data: the inverters and their TS bay, the cooling, the LV battery and electronics, the shutdown circuit's parts, the dash, the accelerator, the harness; every part's source, its weld-on tabs, fasteners and joints |
| `fs_brakes.py` | the brake lines: hard lines, unions, the rear tee, the flex hoses from the frame's unions to a union in each motor end cap's ear, and the hard line on each corner from there into the caliper; fs_systems data (their check over the travel and the lock is `stage_systems.routes_over_motion`); the brake test's lock forces (`lock_forces`, IN 11.1.1: [the brake test](#the-brake-test-in-111)) |
| `fs_safety.py` | the IA (sized by hand) and its AIP, the six-point harness and its anchors, the seat's cuts for it, the rear jacking bar and the push bar's eyes; fs_systems data |
| `fs_lugs.py` | the frame's bolted joints as parts: where each fork and tongue stands, its bodies, what it carries ([the bolted joints](#the-bolted-joints)) |
| `fs_joints.py` | the frame's bolted joints as rows (T 3.16.1's 30 kN in any direction as `fs_lugs`' capacity, T 3.16.3/3.16.4's fasteners), the harness's anchors (T 4.5.2, 4.5.3) and the head restraint's plate at its corners (T 5.7.3), by hand; stage_frame reports them |
| `fs_fit.py` | every bolted joint through `fit_fastener` (the hole's rim nearest the stated head over every part there, dry-run, placed when it agrees with the designed grip, so the parts it clamps are mated where they stand; where the axis carries on past the joint -- a nut in a fan's open corner, a box's far wall behind its front -- the fit is ended at the rim on the stack's far face, `far_end`), else placed as stated with `add_fastener`; the corner, car and equipment receipts' `fit_fastener` count the joints fitted, their mates and why the rest were not, each fallback joint named with where its head bears. A part's own thread is a tapped hole (`fs_mount.tap`, `fs_systems.plate(taps=...)`: a Hole with a tapped fit, which ends the joint at its thread); a Hole drills every body down its axis, so a thread meant to stop inside one body is drilled short of the next. The suspension's pivot bolts, the pedal pivots, the clevis pins, the wing-stay turnbuckles and the accumulator's pre-drilled brackets/rivnuts/inserts stay direct `add_fastener` / point fits where pattern mates do not apply (mechanisms, blind inserts or pre-drilled parts shared across stage documents). Every pattern-compatible bolted joint across the bodywork panels/shells, cockpit (tabs and master cylinders), aero mounts, brakes, HV, loom, cooling and systems uses hole patterns: `fill` fills one (`fit_fastener {pattern}`), and `pattern_joint` / `pattern_batch` draws each joint in the part that owns it (a Frame at the face the parts meet, an M-size HolePattern, drilled), copies it into each mating/spacer part (`facing: same`), mates them by `add_mate {patterns}` in the lowest assembly holding both and fills every hole there (the body panels' own patterns are `fs_bodywork`'s). Those pattern joints have no coordinate fallback: a refusal stops the build |
| `fs_critical.py` | T 10 from the screws as placed (no app): which are critical (T 10.1.1, by the parts they join), their grade and type, their locking (lock nuts, or the declared safety wire where tapped: `LOCKS`), the thread past every lock nut, the rod ends and spherical bearings, what touches the ground first; each check with its negative control ([critical fasteners](#the-systems)) |
| `fs_dv.py` | the driverless hardware (T 14, T 15): the stereo camera on the main hoop, the three ASSIs, the RES vehicle module, their brackets and tabs; fs_systems data, and the rows the layout answers (T 14.3.1, T 14.9.1) ([the driverless hardware](#the-driverless-hardware)) |
| `fs_cov2.py` | the coverage round's rows from the systems' layout (no app): the TSAL (one lamp, hard-wired), the BOTS and the springs, the guards, the sound, the wheel's outline, the footwell's covers, the padding, the hoops' plates; stage_systems reports them (the TSAL's visibility, the envelopes' contents and the plain water's lines are `fs_sight`'s) |
| `fs_sight.py` | the rules the app answers on the built car by lines of sight and convex hulls: the RPE (T 1.1.16) and the surface envelope (T 1.1.18) as `ConvexHull`s of a Derived copy of the frame's primary tubes in reference parts, a `contained_in` row per part a rule keeps inside one, EV 4.10.8's eyes, T 4.8.2's and T 7.2.3's lines to the driver (`line_of_sight` requirements; a firewall's and a cover's own fasteners picked by the occurrence each rides, `riding`; the tubes the firewall is cut round, `firewall_members`; a cover's rating read from its part, `rated_covers`), T 2.3.1's rays from inside the cockpit (`ray_cast`); stage_systems adds and checks them ([lines of sight and envelopes](#lines-of-sight-and-envelopes)) |
| `fs_seen.py` | what is seen of the car and from it, and where its outside may stand: the lamps' and the numbers' lines of sight, the driver's field of vision (T 4.10.1), the wheels in side view and the zones round them on the whole car (T 2.1.3), the bodywork's side sections (T 2.3.2) ([the outside](#the-outside-what-is-seen-marked-and-shaped)) |
| `fs_markings.py` | the cut films on the car -- numbers, the university's name, the switches' discs, the warning stickers -- and their rows, measured on the built films |
| `fs_probe.py` | EV 4.5.1 on the built car: the 6 x 100 mm probe pushed along the sides' normals into the inverter enclosure, the TS junction box and the covered measuring points, a row each with its cover off as the control |
| `fs_dynamics.py` | the springs, the bars and the dampers' clicks (`SETUP`, chosen by `--solve` from Hyperco's and Öhlins' catalogues) against ride frequency, platform, roll gradient, load transfer distribution, damping and balance targets; `check()` on the car as measured (no app); the `car_dynamics` stage reports it ([Dynamics](#dynamics)) |
| `fs_tilt.py` | T 2.9.3 / IN 7: the tilt table with the tallest driver, the fluids full and the roll the springs, bars and tires allow (no app); the `car_mass` stage reports it |
| `corner_motion.py` | each corner held off what moves relative to its upright over the lock and the travel (T 2.6.4, T 2.8.3), in the corner stage, and in the car against the wings, the bodywork and the frame |
| `fs_equipment.py`, `stage_equipment.py` | the team's equipment in its own project (`equipment.lob`): the push bar with the gloves, the meter and the HVD's dummy, the two lever jacks, the TSAC hand cart, the charger; fs_systems data from the car's numbers, built and checked by its stage ([team equipment](#team-equipment-t-13-ev-71-ev-81)) |
| `fs_shapes.py` | the shapes bought and made parts are drawn with (a revolved profile about any axis, a prism with rounded corners) and the parts made of them: hose barbs and spigots, worm-drive clamps, AN fittings, Eaton M22 pilot devices, connectors, housings with ears; their looks |
| `fs_wheel.py` | the steering wheel's layout: its D plate, grips, buttons, rotary, paddles and connector, and its swept reach against the round rim the frame was drawn for |
| `fs_wing_brace.py` | the rear wing's crossed stays, and the lateral load case both wings are checked under (the aero stage's studies) |
| `closeups.py` | close-up renders of each subsystem (`scratch/fs_ev/<prefix>_<view>.png`), to look at against photographs |
| `fs_skeleton.py` (+ `skeleton_moves.json`) | the skeleton: the hardpoints as project variables and the `Skeleton` part's Frames on them (`sync`, `read`), a part's shape on them (`Anchors`), the record of what stayed computed and `--stale`, `--pull` of a GUI edit back into the generator ([the skeleton](#the-skeleton)) |
| `skeleton_follow.py` | a hardpoint moved 5 mm in a copy of a project and set back: what changed, what is stale, what moved, what the edit's answer named, and what a variable nothing reads costs ([the skeleton](#the-skeleton)) |
| `prestudy_skeleton.py` | how far the app carries a skeleton today: one front wishbone rebuilt on hardpoint variables in a copy of `corner_on_suspension.lob`, a pickup moved over RPC and in the Variables panel, and the floor and ceiling of a variable edit on a copy of `car.lob`; writes `scratch/fs_ev/prestudy-skeleton.md` ([skeleton modelling](../../docs/plans/skeleton-modelling.md)) |
| `mount_views.py` | a close-up of every suspension tab on the frame, from the joints themselves (`scratch/fs_ev/<prefix>_<corner>_<joint>.png`) |
| `fs_folders.py` | the bottom tab bar's folders: every stage files its tabs by subsystem before it saves ([Folders](#folders)) |
| `fs_systems_calc.py` | the numbers that chose them: the motors' and inverters' losses on the lap model's endurance lap, the cooling circuit through endurance, the pump against the loop, the LV budget, the cables' masses; no app |
| `fs_snapshots.py` | reads `snapshots/bodywork_systems.json` (what the systems ask of the bodywork and the controls: the sidepods' inlet, the panels' and the firewall's pass-throughs, the pedal tray's holes), so the reader imports nothing of the writer |
| `fs_car.py` | the whole car in one project, from the stages' build functions (below); the car's sub-stages (`stage_car_*.py`, [the car's stages](#the-cars-stages)) run it, `car_stage.py` holds what they share |
| `fs_laptime.py` | the generator's own lap-time, energy and cell-heating model (point-mass QSS) behind the accumulator and power-map decision; no app |
| `cfd/` | the car's aerodynamics in OpenFOAM (external): the case made from the app's export of the car, its runs, forces and pictures; `cfd/aero_cfd.json` is what fs_laptime and the aero stage read ([its README](cfd/README.md), [aero](#aero-cfd)) |
| `fs_car_mount.py`, `fs_mount.py`, `corner_mounting.py` | what holds every part to the frame (welds, bolts, press fits, clamps, the tabs and brackets they need) and where every part comes from (bought or made, with its output), as the car stage's last build step ([How the car is held together](#how-the-car-is-held-together)) |
| `fs_tree.py` | the leaves of an assembly with their world placement and id chain (the mounting's `Tree`, the ground clearance's walk) |
| `probe.py` | a geometry question asked of a stage's saved project in seconds: a change applied in place where the model expresses it (a hardpoint's variables, a variable, a feature's field, a mate), then `mate_range`, a clash or a clearance on a named pair; what it cannot express refused, naming the stage to rebuild ([the probe](#the-probe)) |
| `stage_*.py` | one script per stage: build, check, write the receipt |
| `build.py` | every stage in order, the overall receipt, the rules report |

## Receipts

Everything lands in `scratch/fs_ev/` (generated, untracked):

- `<stage>.json` per stage (`lobole.stage-receipt/1`): stage `standing`,
  input/output hashes, `studies`, `memos`, `steps`, `failures`, and domain
  `data` (including checks, the `fs_rules.report` `rules` lines the stage
  computed, and `rule_requirements`: its project's requirements that carry
  a rule, as the app answered them, [the rules as
  requirements](#the-rules-as-requirements)).
- `fs_ev.json` (`lobole.pipeline-summary/1`): per stage `ran`, `standing`,
  `wall_s`, study totals and `headline` numbers; the car's targets table; the
  rules report's totals.
- `rules_report.md` / `.json`: one table, every row of `fs_rules.py`
  (the rulebook's, then the design checks) with its kind and its status
  (a check's pass / fail / unchecked / stale / not checked, a document's
  name, a test's prediction, why a rule does not apply), and the stage
  and value that decided it, read from the projects' requirements
  (`rule_requirements`), not from the lines in the receipts; its header
  counts the rows by kind ([the rules as
  requirements](#the-rules-as-requirements)).
- `car.json`: the car's mass (as modelled and corrected), CoG, inertia,
  splits, tilt, ground clearance, the clash sweep, the BOM, the renders:
  the `car` stage's merge of its sub-stages' receipts (`car_parts.json` ..
  `car_present.json`), whose projects are `cache/car_parts.lob`,
  `cache/car_premount.lob`, `cache/car_mount.lob`, `cache/car_joints.lob`
  and `car.lob`.
- `car.lob` (the car with its rules as requirements, `car_rules`),
  `fs_ev_bom.csv`, `renders/` (3/4 front, side, top, a section through the
  cockpit, `front_steer.mp4`).
- `systems.json`: the systems' check in a copy of the car (`systems.lob`):
  `check_sources` on `Systems (car)`, `check_attachment` with the frame as
  the ground, the rules' zones as requirements, the TSAL's rays, EV 4.4.3's
  cable lengths, and the numbers (`cooling`, `lv`, `pump`).
- `dynamics.json`: `fs_dynamics.check()`: the inputs and their sources,
  the targets, the setup, every achieved number, the assumptions, the
  tire's load sensitivity swept, `lat_grip` by speed (fs_laptime reads
  it).
- `laptime.json`: `fs_laptime.py`'s events, endurance sweep (power limit x
  braking strategy x cooling), points and sensitivities, and the price of
  a kg in points against a held yardstick (`mass_price`). Written by the
  `lap_model` stage (`stage_laptime.py`, no app, after `car_mass`,
  `car_dynamics` and `aero`), keyed on what the model reads
  (`fs_laptime.external_inputs` less the scoring it writes itself), so it
  reruns when the car's mass, CoG, lateral grip or aero moves: its `car`
  block is the car the build last weighed, not an older one (round 23's
  said 256.3 kg and ClA 1.55 against a car of 268.2 and 1.61).
- `accumulator_thermal.json`: `fs_acc_thermal.py`'s operating point, the
  cells' conductance, the fan arrangements compared, endurance lap by lap
  (the accumulator stage runs it, memoized on its modules and on what
  the lap model reads of the car: `car_mass`' mass, CoG and split, the
  aero, the CFD's summary and `dynamics.json`'s lateral grip,
  `fs_laptime.external_inputs`; those values are the stage's params too,
  so a car that weighs more reruns it and EV 5.8.4's hottest cell is
  never the lighter car's).
- `friction-*.md`: what the app made hard, per stage; `coordination.md`:
  what the stages asked of each other.

### The rules as requirements

A rule a stage checks is a requirement of the project that stage saves,
with the rule's clause as its `rule`
([reported requirements](../../docs/requirements/README.md#reported)).
What the app measures itself (a clearance, a beam case, a zone, a hose's
expression) is stated with `rule=` as before; what a stage computes in
Python (`fs_rules.report`'s lines, `extra_rules`, `extra_checks`, the
dynamics' targets) is reported through `fs_rules.publish`, a `reported`
row named `<clause> by <module>`, `by` `fs_ev/<module>`, carrying the
line's values (and its limits as `limit <key>`) and declaring the
documents it read:

| stage | project | declares |
|---|---|---|
| `frame` | `frame.lob` | `Frame and templates` (the beam rows and T 3.16.1 the frame part) |
| `suspension` | `suspension.lob` | app rows (T 2.5.1's travel); its static numbers against `fs_hardpoints.TARGETS` (no rule) on the variable that carries each and the axle's hardpoints ([the skeleton](#the-skeleton)) |
| `corner` | `corner.lob` | both suspensions' assemblies and their motion studies |
| `accumulator` | `accumulator.lob` | `Accumulator in frame`, and its structural study for EV 5.5.8 |
| `controls` | `controls.lob` | `Cockpit` |
| `aero` | `aero.lob` | `Aero in the car`; the panels' edge radii as numbers (mm, at least the rule's) on each panel |
| `car_rules` | `car.lob` | the car's mass and tilt lines and the dynamics on `Car with driver` (the dynamics also on `susp_{f,r}_rc_height_mm`, `susp_{f,r}_anti_pct` and every hardpoint they came from), the checks on `Car` |
| `equipment` | `equipment.lob` | `Team equipment` |
| `systems` | `systems.lob` | `Car` |

A line `fs_rules.py` marks unchecked (its study not run) is stated and
left unchecked rather than reported; a `not checked` line is reported as
an error, so it reads `unresolved` with its reason; a `doc` line is not a
requirement and the report lists it from the table. A line that only
restates a clause another row already holds (the aero's T 8.2.x, the
accumulator's EV 5.3.4) is not reported twice.

Each stage puts `rule_requirements` in its receipt: its project's rows
that carry a rule, as `list_requirements` answered them after the
reporting, and the `rules` roll-up. Rows a project inherited from the one
it opened (the corner's in `car.lob`) are left out, so a rule is counted
where it was checked. `systems.lob`, a copy of the car, does not carry the
car's rows at all: the stage removes them on opening the copy
(`car_requirements_dropped` in its receipt; they were 400-odd rows read
stale once the stage moved what they read), and the project holds only
what the systems stage states; before it saves, it checks again what its
later steps moved (the `sourced` rows, checked before the routes and the
hulls), so `systems.lob` reopens with no row stale (`recheck`).
`build.rules_report` reads only those: a check is `fail` if any row
under it fails, else `unchecked` (studies not run), `stale`, or `pass`
with the stages and value that showed it; `fs_rules.COVERS` lets a
requirement under `T 8.2` answer `T 8.2.1`-`.3`. The corner re-checks its
own app-measured rows that went stale while it built the other axle
before it records them.

**The table carries the rulebook, not what is checked.** Every T, EV and
IN design rule the digest (`scratch/fs_ev/rules/digest.md`, from
`rules.txt`; the rulebook is not in the repository) lists is a row of
`fs_rules.RULES`, with a kind:

- a check (`geo`, `koz`, `fem`, `mass`, `calc`): a stage reports it, or
  the row is `not checked` and its `note` names the plan that will check
  it, or says no plan holds it, or says what in the design meets it that
  no row reads yet;
- `doc`: a document the team submits, named in `note` (the SES, SE3D and
  ASES, the IAD, the ESF);
- `test`: a physical test at the event, `predicts` naming the check row
  that predicts it (its status is that row's: `predicted pass`), or
  `not predicted` with `note` saying why nothing in the model can
  (egress in 5 s, the steering's free play, the firewall's screwdriver,
  the rain test until fs-ts-wiring's prediction);
- `n/a`: a rule that applies to no part of this car, `note` saying why (a
  composite, CGS, pouch-cell or monocoque rule, an exemption).

A row's `covers` lists the digest's ids it answers besides its own (a
section it is the core of: `T 11.4` under `T 11.4.3`). `DESIGN` holds
the checks no rule asks (the frame's design cases and the SES main hoop
case, the dynamics' targets, the routes over the motion), rows of the
same table, counted apart.

`build.py` refuses three things before it writes the report: a rule the
digest lists that no row carries (`fs_rules.check_against`, naming each:
the table cannot fall behind the rulebook again), a row whose clause
`rules.txt` does not state, and a project's requirement whose `rule` the
table does not carry (a stage reports against the carried id: the
pedal box's case is `T 6.1.10`, the brake hoses' `T 6.1.8`, not a
qualified name a second table would list). The report's header counts
the rows by kind and the checks, tests and design checks by status.

What a row declared is what makes it stale: in `car.lob`, raising
`susp_f_rc_height_mm` moves the input hash of the 32 dynamics rows and the
suspension's own `front rc_height_mm` row, and of no other reported row
(the tilt, mass and checks rows read only the assembly); moving a front
hardpoint turns the front axle's nine numbers stale and the dynamics with
them.

## The skeleton

The car is becoming a top-down model ([skeleton
modelling](../../docs/plans/skeleton-modelling.md) holds the areas left):
Python still searches, but writes its answer as project variables and the
`Skeleton` part's Frames, and the parts read them live, so a hardpoint
moved in the app regenerates what stands on it and the app says what no
longer holds. The suspension is converted; the frame, the systems and the
rest are still baked.

- **The variables are the design.** `fs_skeleton.py` writes one project
  variable per coordinate of each suspension point,
  `hp_<f|r>_<point>_<x|y|z>` (the left side, car frame, mm, six decimals;
  the right side is its mirror): the pickups (`lca_f`, `lca_r`, `uca_f`,
  `uca_r`), the ball joints, the tie rod's ends, the pushrod's lower end,
  the rocker's pivot and its three eyes, the damper's frame eye, the ARB's
  journal and arm end, the wheel centre, and the rocker's and the wheel's
  axes as a second point 100 mm along each (`rkx`, `wcx`), so every
  number the search chose is a point a person can drag. The suspension
  stage writes them (`sync`: only what differs, in one batch) and reads
  them back (`read`) before it builds or measures anything, so the Python
  beside the live parts reads the numbers the parts do.
- **The `Skeleton`** is a reference part (no BOM row, no mass, no clash)
  with a `through` Frame per point and side, `<f|r>_<point>_<L|R>`: its
  origin on the point's variables, Z toward a neighbour, X to another's
  side (`fs_skeleton.ORIENT`: a pivot toward the other pivot of its
  wishbone, a ball joint toward the other along the kingpin). It is placed
  fixed at the identity in `susp_front` and `susp_rear`. `sync` adds a
  missing Frame and never deletes or recreates one: the ids are what the
  mates name. Both axles' Frames are added before anything is built.
- **A part takes its shape from the variables.** `Builder.part(name, axle,
  anchors)` gives the part its own copy of the Skeleton's Frames at the
  points it joins (`@lca_f L`), and from then on every Frame of the part is
  an Offset of the nearest one, every sketch stands on such a Frame and
  every path's point is one (`fs_skeleton.Anchors`): with no variable moved
  each feature is where the literals put it, and a moved point carries what
  is nearest it, turned as its neighbours turn its Frame, and stretches a
  path that runs to another point. The wishbones, the links, the upright
  stand-ins, the rockers, the dampers' halves, the ARB's arms, the rack and
  the chassis stand-in's mate Frames stand on their points.
- **A part takes its place from the skeleton through a mate.** Each of the
  30 frame tabs carries a Frame where the Skeleton's Frame of its point
  stands and is fastened to it in its suspension, no longer fixed; what
  the tab carries follows it. Every joint's bought parts (bearings, rod
  ends, bolts, washers, nuts) are fastened to a Frame `j <joint> <side>` in
  each part the joint joins, not to its origin, so they follow the joint's
  point when the part's shape moves it.
- **What stays computed is recorded.** A tab's ears, notches and cope to
  its tube, the rocker's plates' outline, the dampers' lengths, the
  spring's helix (a helix has no path on Frames), the pushrod's clevis on
  the lower wishbone and the chassis stand-in's tubes are Python's. The
  suspension stage records per part the variables it follows (`follows`)
  and the ones its baked rest was computed from, with their values
  (`computed`), in its receipt (`skeleton`) and in
  `scratch/fs_ev/skeleton.json`; `fs_skeleton.py --stale [PROJECT.lob]`
  (or `--port P` for an open instance) lists the parts whose computed
  values no longer match the project's variables: the parts that did not
  follow.
- **The numbers stay Python's and read stale.** The suspension's roll
  centres, anti, KPI, scrub, caster, trail and Ackermann are `reported`
  rows on the variable that carries each and on the axle's hardpoints, and
  the car's dynamics rows declare every hardpoint beside the four
  suspension variables they read (`stage_car_rules.DYN_VARIABLES`): a point
  moved turns them stale, where the expression rows they replace read the
  old number as true. The `motion_value` rows (camber and its gain, bump
  steer, the motion ratio, T 2.5.1's travel) re-read the studies and
  answer the new geometry by themselves.
- **A GUI edit back into the generator.** `fs_skeleton.py --pull --port P`
  writes the hardpoints the open project holds that differ from the
  search's into `skeleton_moves.json`, which `fs_suspension.corner_geometry`
  puts over the search's answer: a file the pipeline hashes, so the stages
  that read the suspension rerun from it. The stages keep starting from a
  new project, as before: their builds are deterministic, so a rebuilt
  suspension has the same feature, occurrence and mate ids as the last,
  and the pipeline's freshness and hand-on are unchanged.

`skeleton_follow.py --port P [--project scratch/fs_ev/car.lob]` holds a
copy of a project to it: each of a fixed set of points (a front inboard
pickup, a lower ball joint, a rocker eye, a rear pickup, a damper eye)
moved 5 mm by `set_variable` and set back; every part the record says
reads the variable changed its input hash or is on `--stale`'s list, no
other part changed, every occurrence on a moved Skeleton Frame moved
without a solve, the edit's own answer names the requirements it turned
stale, and set back every part's hash and every occurrence's placement
returns (an assembly whose loop the solver closed again from the moved
state lands within its tolerance, not on the same bits, so its hash alone
is reported, not failed); then a variable nothing reads re-meshes nothing.
A route's part re-solves round what moved by itself and is listed apart
(`routes_resolved`), as are the requirement rows each edit turned and
whether they came back. `--solve` solves the top assembly after each edit
and fails a joint held apart that the edit's own answer did not name.
`skeleton_follow.py gui --port Q` does the first point through the
Variables panel of a windowed instance.

On the car a 5 mm move costs 2-4.5 s wall (most of it the routes), on the
suspension alone 0.1-0.7 s, and a variable nothing reads about 0.1 s. A
front inboard pickup moved changes the two wishbones it holds, moves its
four tabs and re-solves ten routes (the brake lines and hoses, the phase
cables, the motor's coolant), and turns 58 rows stale: the axle's nine
numbers, the 32 dynamics rows, twelve bolt contacts and five rules that
read the track and ride (T 2.2.1, T 2.8.3, T 2.9.3, T 10.2.1, T 10.2.4).
A solve after it reports the frame tabs the move holds off their tubes,
by name, in the edit's answer: the frame is still baked
([skeleton modelling](../../docs/plans/skeleton-modelling.md), area 2).

## How the car is put together

`fs_car.py` designs nothing. It starts from the corner stage's project
(`corner_on_suspension.lob`: the suspension with the left corners fastened to
its uprights, mates and motion studies included) and calls each stage's own
build functions into it: `stage_frame.build_frame`, `stage_accumulator`'s
part builders and assemblies, `stage_controls`' builders,
`fs_aero.build_wing`, `fs_bodywork`'s builders. The top assembly `Car`
places sub-assemblies at the identity (every stage models in the car
frame): `Frame (car)` (the frame and the accumulator's weld-on tabs),
`susp_front`, `susp_rear`, `Accumulator`, `Cockpit (car)`, `Aero (car)`,
`Bodywork (car)` (two sub-assemblies: the body panels with their tabs,
floor and screws; the undertray, nose and sidepods with theirs) and
`Systems (car)` (one sub-assembly per system: [the systems](#the-systems)). The driver is no part of the car (nothing
bought or made): `Car with driver` places `Car` and `Driver`, and the
harness's joint to the driver is made there. Once they are placed, every
weld-on tab of the systems is welded to its frame tube and the systems'
other joints are made. The
suspension's frame and upright stand-ins are hidden, which also takes them
out of the mass.

- **A joint lives in the lowest assembly that holds both its parts.**
  Every joint the generator makes goes through one helper,
  `fs_mount.join`: given the two sides as paths of names from the
  assembly it was asked in (the `Car`, `Car with driver`, a suspension,
  `Team equipment`), it authors the joint in the deepest sub-assembly
  every path passes through, in that sub-assembly's own document, the
  paths shortened to start there. Two walls of the TSAC box are welded
  in `TSAC box`, a tab of the frame to its tube in `Frame (car)`, a hose
  on its barb in its system's sub-assembly; only a joint between two of
  the `Car`'s placements (a suspension tab on the frame, a system's part
  on a frame tube) stays in the `Car`. A sub-assembly placed twice keeps
  none (the joint would hold in both placements). The kinds and the faces
  are the same wherever a joint lives; `check_attachment`, the BOM's
  weldments and the studies read them through the placements.
- **What a motor carries moves with it.** The coolant fittings in each
  motor's end cap, the lead's gland in its power port, the brake union in
  the cap's ear and the flex hose's end on it are each one part per axle
  (`fs_systems.motor_part`: `..., front`, `..., rear`; `Design.part
  on_motor`), placed in that axle's suspension assembly where they stand
  and fastened to the motor's end cap (`stage_systems.place_on_motors`,
  `derive: pose`; the right one mirrored on the right cap), so their
  joints to the cap are the suspension's own and the suspension's studies
  carry them. They stay in their systems' rows of the mass budget and the
  BOM (by name: `fs_systems.group_of`) and in the systems'
  `check_attachment`. A part clamped to both motors on its side could
  follow neither.

- **The right corners are mirrored occurrences** of the left corner parts,
  placed by the corner stage ([The corners](#the-right-hand-corners-are-mirrored-occurrences)),
  so they come with `corner_on_suspension.lob`.
- **The driver** is a body per segment, sized on Percy (hip and shoulder
  discs 200 mm, helmet 300 mm), legs to the pedal face, hands on the wheel's
  rim. Its 75 kg is set per segment by Winter's fractions in the mass model,
  not by a material.
- **The planetaries** live in the corner stage's own project; the car
  carries them as a mass item each (`add_mass_item`, at the upright's spin
  frame: `corner_assembly.planetary_items`), the app's mass of the
  gearbox's sun, 3 planets on their pins, ring and carrier in
  `corner.lob` (`stage_corner.planetary_mass`: 1.81 kg a corner).

## How the car is held together

A mate places a part; what holds it is a weld, a bolt, a press fit or a
clamp, and `check_attachment` credits only those
([joints and attachment](../../docs/assemblies/README.md#joints-and-attachment)).
The car stage's last build step, `fs_car_mount.mount_car` (helpers in
`fs_mount.py`, the corners' features in `corner_mounting.py`), adds them
to the assembled car. Every hole is cut before any joint is made: a hole
cut through a face renames it, and a joint made on it before no longer
finds it. Fasteners are standard parts (ISO 4017/4762/7380 and lock nuts, ISO
7042 all-metal from M5 and ISO 7040 nylon insert at M4, 8.8 or better:
T 10's critical fasteners), each fastened to
the part it rides on so the suspension's studies carry it. Every weld,
bond, press fit, clamp and clip is the app's joined sets
(`fs_mount.join`: `add_mate {joint, a: [...], b: [...]}`, in the lowest
sub-assembly holding both sides): the app finds the faces where the
parts touch, a mate a face pair, and names any leaf -- or with
`per_body` any body -- that touches nothing, which the receipt lists as
a problem; the generator looks up no face by a point. A declared
systems joint (`Design.joint`) is the same call on its two parts
(`stage_systems.join_declared`).

- **The frame's tabs** (the suspension's 30, the accumulator's four, the
  body panels') are welded to every tube they touch; a suspension tab or
  a panel's tab by each of its bodies (an ear, a web), so an ear standing
  off its tube is a problem in the receipt, not a tab welded by its other
  ear. A body that meets its tube on an edge only (within the weld's 0.1
  mm, no face of it facing the tube's) is not welded either: the four
  rail tabs of the floor closeout and the front brake union tabs are,
  and the receipt names them (`car_mount`'s `problems`, `car_assemble`'s
  `weld_edges`); each is a part another body of which is welded. Steel parts that sit
  on a tube are welded; an aluminium or CFRP part is bolted to steel tabs
  welded beside the tube (no frame tube is drilled): `fs_mount.tube_tab`
  lays a 4 mm plate beside a horizontal tube, its face flush with the
  part's, coped to the tube (its inner edge a face on the tube's
  surface: a straight edge 0.05 mm off it along one line read as a
  plate floating beside the tube).
- **Corners** (`corner_mounting.mount_axle`, run by the corner stage in its own
  project, `corner_on_suspension.lob`, which the car starts from): the wheel's shells to our centre with
  Keizer's 12 holes, drilled to their drawings' 0.281 in (the STEP's
  0.3125 in holes plugged and drilled again, `corner_wheel.STEP_PLUG_MM`):
  12 x ASME B18.3 1/4-20 socket cap screws with ASME B18.16.6 nylon-insert
  lock nuts (T 10.2.1), every one fitted; the centre to the hub on
  six M8 studs and nuts on the centre's 96 mm PCD, not a centre lock (a
  lock's nut, pegs and larger hub weigh ~0.4 kg a corner more, and nothing
  in FS scores a wheel change; six M8 8.8 at ~17 kN preload hold 0.98 kN m
  by friction, 3.8x the motor's 260 N m at the wheel); the disc's bell
  carried on to a 3 mm flange on the hub's disc flange, thickened to
  12 mm, six ISO 4762 M6x10 into it, tapped 7 mm blind (the bell met the
  hub only at an edge); the caliper's two M8 (ISR's 56 mm pitch) from
  inboard through the upright's lug into the caliper's tapped holes; the
  motor clamped against the web by a 7075 end cap on the sleeve's end (four M5 into the motor's face; the sleeve
  is the T 7.3.4 shield and is not drilled); the bearings pressed into the
  upright and onto the hub.
- **Accumulator** (EV 5.5): the container's sheets TIG-welded where they
  meet, the gussets to the brackets and the brackets to the walls; each
  bracket on its frame tab with an M8 8.8 (fs_accumulator's hand checks);
  each segment screwed down through the floor into heat-set inserts in its
  holder's bottom cap (four ISO 7380 M5 at interstitial points, 6 mm from
  the nearest bore, each insert's thread a tapped hole 9 mm deep: the
  stage's EV 5.5.8 cases put both vertical senses on the floor); the lid
  on ten M5 into closed-end rivnuts in the walls (a barrel 3 mm proud of
  the wall's inside, through the compartments' liners; the front pair
  outboard of the fan stacks, which stand 2.45 mm off the front wall);
  the liners and the AIRs' FR4 box bonded to the floor (the box stood 2 mm
  off it); each fan by its flanges (`fs_accumulator.FAN_FLANGE`: a flange
  at each face, the corners open between): the top fan's to the lid, the
  lower fan's top flange to the top fan's bottom one, an ISO 4762 M4 and
  its nut in the open corner each (one M4 through the lid and both fans
  was 85 mm, past the 40 an M4 is made to); the HV connector on two M5 through
  the wall; the maintenance plugs clipped on their segments (they hung
  1.5 mm over them).
- **Cockpit**: the pedal tray, the rack's strip and the seat bolted down
  onto tabs (M6), each joint a hole pattern on the frame tabs part copied
  into the part and mated and filled in the car (`fs_fit.pattern_joint`;
  the rack strip's right tab had stood 30 mm aft of the strip, its rail's
  y negated twice); the brake pedal on an M12 pivot bolt through the
  clevises (the modelled shaft suppressed); the master cylinders on their
  flanges' two M8 (`fs_fit.pattern_batch` in `Cockpit (car)`), the bracket
  bored for their bodies (they ran through it); the column's support plate
  welded to the
  front hoop's bar (it stood 1 mm under it); the wheel on its quick
  release (a clip); the head restraint's stand-offs clamped round the
  main hoop's V legs, its pad bonded to the plate; the firewall's two
  layers bonded and screwed (M5) to seven stand-offs welded to the main
  hoop, its base and the plane cross; each tube through them in a split
  silicone grommet (`Firewall grommets`, one body a tube:
  `stage_controls.build_tube_grommets`), the tube's OD inside and the
  hole's outside (`fs_controls.FW_GROMMET`, 3 mm), a 1 mm lip past each
  face (T 4.8.5).
- **Wings**: the front pylons each on a bracket welded to the lower front
  rail at x -500 (a web over the rail, a flange on the pylon's inner
  face), two M6 a side: one at the pylon's fix -- the point the aero
  stage's T 8.3 study holds it, and the fuse T 3.19.4 asks for -- and one
  30 mm ahead of it on the middle of the pylon's foot (one a side, the
  two on one axis, left the wing free to pitch about it: the app refuses
  a pattern mate like that now); the rear pylons each in two clevises (ears
  either side of the pylon) welded on the rear top cross and the rear top,
  an M6 through each; the rear wing's two crossed stays on their rod ends,
  pinned (M6) in clevises each bolted through a pylon with two M6, the rod
  ends screwed into the stays' inserts ([the wings
  sideways](#parts-that-look-like-the-real-thing)). The panels open round
  the brackets.
- **Bodywork**: the panels on their welded tabs as before (no tab within
  a bend's reach of a hoop corner: those stood 1.4-3.5 mm off the tube);
  the undertray on 19 tabs beside the lower rails and ahead of the floor
  crosses, an ISO 7380 M6 from above into an insert in the 5 mm sandwich
  (nothing below the floor: the ground clearance is unchanged), the T 8.3
  study's fixed patches at those screws (`fs_bodywork.mount_points`); the
  nose on three steel wedges welded to the bulkhead's front (M5 through
  the skin); each sidepod hung from its cockpit surround panel on three
  M5 and nuts, 4 mm in from the pod's inner edge (the nut inboard of the
  coolant shield's lid under the pod's top), the surround reaching 2 d
  past them (`fs_bodywork.POD_SCREW_IN`, `SURROUND_OVER`: 10 mm over the
  pod, the holes ran into the surround's rounded edge), a place not found
  on both parts refused rather than left out.
- **The driver** is held by the harness ([Brakes, restraint,
  ...](#the-drivers-harness-t-45-t-5)).

Where every part comes from is `fs_car_mount.SOURCES` (the first prefix
that matches): the frame from its cut list; plates under 5 mm laser-cut
(`made sheet`, with their flat patterns); thicker plates, the uprights,
hubs, discs, centres, rockers and the brackets machined, the wishbones,
links and tabs welded, the CFRP parts laid up, each with a drawing; the
bought parts with vendor and part number (AMK DD5-14-10-POW-18600-B5,
ISR 22-048 and 22-049, Öhlins GTTX25, Tilton 76-750, 76-875 and 72-577, SKF 71816 CDGB/P4 +
61814-2RS1, the Keizer KA-08-08-9 / KA-08-07-8 shells and the Hoosier
43075 as two rows, a Kirkey SFI 45.2 sheet for the pad), the motor,
caliper, dampers, rim shells and tire weighed at their catalogue mass by a
mass override.

## The car as measured (2026-12-07, the frame round)

Mass, CoG and inertia are the app's: the assembly totals of `Car` and
`Car with driver` (`stage_car_mass.measure`), the planetaries' and the
accumulator's mass items included ([the mass budget](#the-mass-budget)).
What a solid weighs where it is an envelope is a mass override set where its
part is built, so the app's total is the car's: the motor 3.55 kg and the
caliper and the Hoosier by their catalogue masses, the seat and the body
panels by their layups' densities (`fs_spec.set_part_density`), the head
restraint pad as foam, the cells, caps, FR4, liners and envelopes of the
accumulator at their datasheet masses (`stage_accumulator.real_masses`),
the wings and the undertray at the laid-up mass the aero stage's shell
studies give, shared by mass (`fs_car.weigh_laid_up`), and the driver's
segments at the Winter fractions of 75 kg (`fs_car.driver_masses`, the
neck sharing the head's). A bought part weighs its source's catalogue
mass (`set_part_mass {from_source}`: `fs_spec.weigh_part`), a made one
its estimate where its solid is an envelope.

### The mass budget

The budget is the app's own: mass items, groups and requirements
([mass budgets](../../docs/requirements/README.md#mass-budgets)), so the
total the app shows for `Car` is the receipt's.

- **What is not a solid** is a mass item: each corner's planetary at its
  upright's spin frame (above), and the 0.7 kg the accumulator's split
  parts no longer carry (its internal HV leads, busbars and AMS harness:
  `fs_car.NOT_MODELLED`) spread over the segments, so it sits in the CoG
  where it is.
- **The systems** are groups of `Car` (`fs_car.mass_groups`, called by
  `car_joints`): each leaf's group by its folder or part name
  (`fs_systems.group_of`), a sub-assembly named for the group most of its
  leaves are in. `car_mass` reads `mass_properties`' `groups` as the
  receipt's `by_system` and the driver as a selection of
  `Car with driver`.
- **The targets** are requirements (`fs_car.mass_budget`): the car's mass
  <= 205 kg, the frame's group <= 30 kg, the accumulator's <= the 51 kg
  the frame's EV 5.5.8 case carries, and with the driver the CoG's z <=
  270 mm and its x in 51-55 % of the wheelbase (45-49 % on the front
  axle). `car_mass` reports their states; the car and the frame miss
  (the car by 65.8 kg, the frame by 23.9: [Mass round](#mass-round)
  says why) and, since round 26, the CoG's height by 0.4 mm ([the main
  hoop's top](#the-tsal-and-ev-4108s-reading)); the others pass.

| what | value | target | result |
|---|---|---|---|
| mass without driver (0.7 kg of it for what is not modelled) | 270.8 kg | <= 205 (the spec); 241 is this layout's ([Mass round](#mass-round)) | miss |
| mass with driver | 345.8 kg | | |
| CoG with driver (x from the front axle, z up) | 836.7, 1.8, 270.4 mm | z <= 270 | miss, by 0.4 |
| CoG without driver | 919.3, 2.3, 244.5 mm | | |
| front / rear, with driver | 45.7 / 54.3 % | 45-49 % front | pass |
| tilt (T 2.9.3): the tallest driver (104.5 kg), the fluids full, the roll the springs, bars and tires allow (`fs_tilt`, cov2) | the front lifts at 65.2 deg (the rigid car 65.5) | 60 deg | pass |
| lowest non-tire point, static with driver | 35.5 mm (the catch cans' vent hoses; the undertray 36.0, the front wing 42.8) | >= 30 (T 2.2.1), 35 target | pass |
| yaw / pitch / roll inertia about the CoG, without driver (app) | 163 / 140 / 42 kg m^2 | | |

The frame round against the raised bulkhead round: +0.20 kg (the
frame's tubes -0.14 as sized again on the corrected design cases, the
harness's two-bolt anchors the rest), the CoG with the driver 1.0 mm
further back, the same height; 47.2 % on the front axle.

The raised bulkhead round against the car before it (the split front wing
and the standard IA): +0.71 kg (the continuous front wing +0.43, the
suspension's longer ARB housing plates and bolts +0.15, the frame's group
+0.07: its tubes -0.24, the pedal tray's rear blocks and the wing mounts
more; the bodywork +0.07), the CoG with the driver 4.0 mm higher (the
pedals, the driver's feet and legs 60 mm up with the footwell's floor;
the bulkhead, the IA and the nose 70 mm up), 47.3 % on the front axle
(47.2).
| with driver (app) | 175 / 153 / 43 kg m^2 | | |
| torsional stiffness (frame, app beam study) | 3191 Nm/deg | >= 2500 | pass |
| frame mass with tabs | 39.13 kg | <= 30 | miss |

**The harness round** (2026-12-06: the LV loom held and its bends
passing, the front motor leads as car routes on LAPP's cable, the braced
pedal box): 242.36 -> 242.42 kg modelled (the pedal box -0.34, the
loom's eleven clips, fins and screws, the phase cables' trefoil and the
brake line's re-run the rest); CoG with the driver 256.0 -> 256.2 mm high,
x 809.8 -> 810.6; front 47.42 -> 47.36 % (45-49).

The realism round ([Parts that look like the real thing](#parts-that-look-like-the-real-thing))
added 2.5 kg to the mass round's 241.0 (244.2 against its 241.7 with the
allowance): cooling +2.6 (the pump lines 3/4 in, since the EBP40's
spigots are 20 mm; the hoses hollow with their water, 62 clamps, the
fittings and unions, the hollow tanks with necks and caps; the pump
brackets), the rear wing's stays, rod ends and clevises +0.5, the dash
panel and the wheel's buttons and paddles +0.4, the harness's connector
and glands with its fasteners now in its folder +1.0 (the systems'
fasteners row is gone: each system's are in its folder); LV -0.5 and
controls -0.8 (the drawn units and the D wheel weigh less than their
envelopes). CoG with the driver 0.8 mm lower.

The mass round's run (every stage re-run) was 7.0 kg under
round 4's 248.0, of which 3.7 kg is design and 3.3 kg envelopes that were
weighed as solids ([Mass round](#mass-round)). Round 4 against round 3 (242.7
kg modelled, 246.7 with its 4 kg allowance): +5.3 kg modelled, +2.0 with
the allowance, which went from 4 kg (brake lines 1, belts and IA 3) to
0.7 (`fs_car.NOT_MODELLED`, an estimate: the TSAC's internal HV
leads, busbars and AMS harness, which its split parts no longer carry).
What came in: the IA, its AIP and front plate 1.84 kg (the AIP alone 1.37:
the allowance had no AIP), the harness and its anchors 1.8, the jacking
bar and push bar eyes 0.6, the brake lines and hoses with fluid 0.7, the
frame's MH base 25.4 x 2.4 and 12 mm accumulator tabs 0.4, the brake's
reservoirs, shelf and balance bar ~0.3; the accumulator +0.04 (its
structure +1.04, its split -1.12). CoG with the driver 0.5 mm lower.

### Mass budget per system

| system | corrected kg | app kg (as modelled) | of it bought | CoG z mm |
|---|---|---|---|---|
| frame (84 members; the accumulator's, the cockpit's, the undertray's tabs, the wings' mounts, the firewall's stand-offs, the nose's brackets) | 40.7 | 40.7 | 0 | 310 |
| suspension (wishbones, links, rockers, dampers, ARBs, rack, its tabs and bought joints, and the corners' fasteners) | 17.0 | 17.0 | 6.9 | 225 |
| corners x4 (wheel, tire, upright, motor and its end cap, planetary, hub, bearings, disc, caliper) | 62.2 | 62.2 | 40.5 | 199 |
| accumulator (cells, container, bay items, mounts and their fasteners: [The accumulator](#mass)) | 50.1 | 48.4 | 40.0 | 157 |
| controls and cockpit (with the rack's mount and their bolts, the brake's bought parts; the accelerator is the systems') | 10.5 | 20.1 | 1.5 | 302 |
| aero (two wings, the rear's stays, their bolts) | 8.7 | 8.7 | 0.2 | 480 |
| bodywork (undertray, sidepods, nose, ten panels, the floor closeout, tabs and their screws) | 9.0 | 29.6 | 0.3 | 156 |
| systems: inverters (two AMK 2WD units, the enclosure and the TS bay's layers) | 16.2 | 16.2 | 12.8 | 125 |
| systems: cooling (radiators, fans, shrouds, pumps, tanks, hollow hoses with water, fittings, clamps) | 12.0 | 12.0 | 10.5 | 195 |
| systems: LV and shutdown (LV battery, electronics, switches, buttons, TSAL, brake light) | 6.9 | 6.9 | 4.9 | 246 |
| systems: dash and controls (dash panel, display, lamps, switch panel, QR, the wheel's buttons and paddles, accelerator, APPS, BSE) | 2.2 | 2.2 | 1.3 | 436 |
| systems: harness (HV, phase, LV, conduit, clips, glands) | 2.8 | 2.8 | 2.6 | 253 |
| systems: brake lines (hard lines, unions, tee, hoses, with fluid) | 0.7 | 0.7 | 0.6 | 193 |
| systems: safety (IA, AIP, harness and its anchors, jacking bar, push bar eyes) | 4.4 | 4.4 | 2.2 | 245 |
| driver | 75.0 | 64.0 | | 357 |

The suspension doubled (8.1 -> 16.6 kg): the 30 frame tabs are 3.8 kg
(the box brackets and the wide tabs a wishbone's oblique legs need, with
their long spacer bosses, are most of it: the first thing to lighten), the
bought joints, bolts and nuts 4.0 kg, the wishbones' housings and the
links' inserts the rest; the dampers weigh Öhlins' 394 g each since the
mass round (the solid envelopes were 624 g). The app's rod ends
weigh 36 % over SKF's (a SAKAC 8 M is 43.5 g as modelled, 32 g in the
catalogue: no wrench flats), 0.3 kg over the car's 24: left uncorrected.

"Bought" is the motors, bearings, calipers, wheels and tires, dampers,
master cylinders, the cells and the TSAC's electrical parts, the steering
wheel, and the systems' bought parts (their `set_part_source`). No competitive car's budget is cited: the reference is the spec's own
target (205 kg without driver, 30 kg frame).

### Mass round

**What a kg is worth.** `fs_laptime.mass_price` runs the built pack on the
car as measured with 10 kg off and on, scored against a held yardstick
(`laptime.json` `mass_price`; the packs' own points are relative to the
best modelled time, which moves with the car): **0.70 points a kg** over
the five dynamic events, about half of it endurance and efficiency. So a
reduction pays when it costs no points elsewhere and no risk worth more
than 0.7 points a kg; 0.1 kg is 0.07 points, so the round went after the
large items and the envelopes.

**Taken** (`car.json` per part, before and after; every check re-run):

| what | kg | points | its check |
|---|---|---|---|
| wing skins 1.2 -> 0.9 mm (four 0.22 mm plies), endplates 3.0 -> 2.5 mm (`fs_aero.SKIN`, `PLATE`) | -1.05 | +0.7 | T 8.3: front 1.1-5.7 mm, rear 0.06-3.0 mm of 10 / 25 (the aero stage's studies, E smeared to the skin: upper bounds); the skin's bending stress at 33 m/s ~6 MPa by hand (945 N on the rear wing, a third on the main element cantilevered 567 mm from its stay, I 116 000 mm^4) against a first-ply 300 |
| nose and sidepod shells 1.2 -> 0.9 mm (`fs_bodywork.SHELL`) | -0.57 | +0.4 | the aero stage's fit, panel and cockpit-ray requirements; the car's clash sweep |
| disc bells in Ti-6Al-4V, the same 2.5 mm section (the ring stays steel, riveted) | -0.78 | +0.5 | geometry unchanged: the corner stage's clearances (T 2.6.4 5.79 mm) and the car's clash sweep; titanium's 880 MPa over the steel's |
| TS bay: enclosure floor 3 -> 2 mm, walls 2 -> 1.5, lid 2 -> 1 (`fs_systems.ENC`) | -1.28 | +0.9 | the walls are 140 mm deep beams between the ears (3 g bump ~2 MPa), the floor carries each screw's 46 N 35 mm to a wall (~30 MPa against 5052's welded 89.6); the lid stays over T 4.8.7's 0.5 mm; clash and attachment |
| **design, total** | **-3.69** | **+2.6** | |
| header tanks: a 60 x 1.5 tube with 2 mm caps, not a solid cylinder | -1.02 | (model) | 0.2 L inside; the hoses' clamps on it |
| printed BSPD and SDC housings in PETG at their stated 90 g, not solid aluminium | -0.39 | (model) | sources: printed, PETG |
| Öhlins TTX25 at 394 g (the envelope 624 g) | -0.92 | (model) | Öhlins' catalogue |
| SKF 71816 + 61814 at 0.15 + 0.14 kg (the envelope 0.42) | -0.52 | (model) | SKF's catalogue |
| steering U-joints at ~385 g (the solid 631 g) | -0.49 | (model) | a retailer's 0.85 lb for a 3/4 in steel needle joint: an estimate |
| **envelopes weighed as solids, total** | **-3.34** | | the car was always this light; the model now says so |

248.0 -> **241.0 kg** modelled (241.7 with the allowance). The lap model
scores the car 376.6 -> 381.5 points against round 4's yardstick: +4.8,
of which +2.6 is the design (the rest is the model catching up with the
car). CoG with the driver 255.9 -> 255.7 mm.

**Rejected, with the numbers:**

- **Fewer cells.** Same box, fewer series groups (`fs_laptime`, each cell
  71 g plus its 16.5 g share of holder and busbar): 132s3p saves 2.1 kg
  and loses 1.7 points (76.8 kW at full charge, not 80; the hottest cell
  2 K warmer); 126s3p -3.7 kg, -7.8 points; 120s3p -5.3 kg, -10.7. The
  pack's power and thermal margin are worth more than its mass. The other
  way pays: pack D (P50B 140s4p, eight sections) scores 381.2 against C's
  376.5 in `laptime.json` despite its +12 kg, because 50 kW finishes
  endurance with it; on the accumulator's row model it holds thermally
  but nets +2.5 points and does not fit this layout ([Pack D against
  C](#pack-d-against-c-the-plans-item-12)).
- **The frame's tubes**: every primary member is at its T 3.2.1 row's
  area (25.4 x 1.65 has 123.1 mm^2 against the row's 119): 25.4 x 1.6,
  the row's own section, would take 0.7 kg off the 24.5 kg of impact and
  harness tube, but 0.065 in (1.65) is the wall stocked in 4130; not
  verified to be bought. What holds the frame at 40 kg is its layout
  ([What holds the frame above 30 kg](#what-holds-the-frame-above-30-kg)).
- **The LV battery as 8s4p**: -0.7 kg (+0.5 points) at 86 % depth of
  discharge after endurance and 15 minutes standing; a flat LV battery
  ends endurance (~210 points), so a 0.2 % chance of it costs more than
  the mass is worth. A DC-DC from the TS instead costs 7 % of the scored
  energy.
- **Titanium suspension bolts** (-1.4 kg of the 3.3 kg of steel bolts):
  T 10.1's critical fasteners are 8.8 or better, a property class titanium
  is not graded in; an equivalence argument at scrutineering for 1 point.
- **The inverters**: AMK's older quad unit is 1.6 kg lighter and no longer
  in AMK's kit list; another make loses the AMK motors' encoder and
  parameter integration.
- **One cooling circuit**: 2.1 kW into one sidepod's core needs a core the
  172 mm sidepod does not hold; the two radiators run the water at 39.2 C
  against the motors' 40 C on a 30 C day, so neither shrinks.
- **The accumulator's walls**: 6ga walls hold EV 5.5.8 at 1.72 against
  the 1.5 design target; 3.2 mm would put ~1.64 times the stress there
  (FoS ~1.1). **The uprights** at FoS 3.4-3.65: round 4's thinner arms
  failed the target of 2 (1.49-1.79).
- **Not done then**: the suspension's frame tabs, the pedal tray and the
  rear wing's pylons: the [mass round 2](#mass-round-2) studied them. The
  steering's housings are built now (the column 1.62 -> 1.38 kg).

**The target.** 205 kg is not reachable without losing points. Of the
241.7 kg, 146.6 are items the round kept for a reason: the frame at the
rules' tube areas 40.7, the pack (cells, segments, container, bay) 50.1
(fewer cells lose points), the bought wheels 21.8, motors 14.2, inverters
12.6 and the planetaries 7.2. 205 would take 36.7 kg out of the other
95 (suspension, controls, wings and body, cooling, LV, harness, safety
items): 39 % of all of them, the wings' downforce among them. **The
target that maximises points for this layout is the car as built,
241.7 kg**, less what the "not done" list above finds (~2-3 kg); the next
points are in the pack (D), not in mass.

### Pack D against C (the plan's item 12)

`fs_acc_thermal.pack_d` (`accumulator_thermal.json` `pack_d`): D (P50B
140s4p, eight sections) as C's bank grown along the air, 20 rows of 28
cells for C's 15, the same four fans re-solved on the longer bank, both
packs at the lap model's best endurance maps, derate on.

| pack, map | endurance | hottest row | derated laps | endurance + efficiency |
|---|---|---|---|---|
| C, 35 kW, braking 0.5 | 1337.1 s | 51.8 C | 5 | 205.4 |
| C, 35 kW, braking 0.4 (its best) | 1346.0 s | 51.4 C | 3 | 209.1 |
| D, 35 kW | 1337.9 s | 47.6 C | 0 | 209.3 |
| D, 45 kW | 1318.2 s | 52.1 C | 5 | 214.2 |
| D, 50 kW (its best) | 1314.5 s | 52.7 C | 8 | 214.7 |

**D holds thermally**: no row reaches the derate's 58 C cut-off at 50 kW,
the hottest 52.7 C. On the row model it is worth +5.6 points in
endurance and efficiency over C's best, 2.2 fewer than the lap model's
uniform-air +7.8; with the lap model's other events (acceleration and
autocross and skidpad lose 3.1 to D's +12 kg) **+2.5 points net**.

**Not built: it does not fit this layout.** D's box is a third longer
(640 mm for 480) and can only grow rearward (the main hoop and the
firewall are ahead of it): the rear bay and the frame's rear plane move
160 mm back, past the rear axle further, with the undertray's diffuser,
the rear wing's T 8.2.3a box and the jacking bar after them. Its 12 kg
at x ~1650 and the pack's centre 80 mm further back put the CoG at x
~850 (from 807): **44.8 % on the front axle against the 45-49 % target**
(47.6 % now), before the longer bay's own tube (~1 kg, -0.7 points). A
pack that pays 2.5 points and breaks the balance is a wheelbase change,
which re-runs every stage from the hardpoints up: not this round's.

### Mass round 2

The three levers the first round left (the plan's item 12), each with its
study run once. `car.json` before and after, every stage re-run:

| what | before | after | kg | its check |
|---|---|---|---|---|
| rear wing's flap brackets 6 -> 3 mm (laid up) | 5.234 (the wing) | 5.102 | -0.13 | the laminate shell study: the lateral case 0.62 mm, FoS 17.9, 44.2 Hz; T 8.3 as before |
| upper wishbones' legs 5/8 -> 1/2 x 0.035 in (`fs_suspension.UCA_TUBE`) | | | -0.15 (the suspension row) | Euler 13 kN at 300 mm against their 0.5-1.4 kN; the suspension stage's clearances |
| **the car, modelled** | **242.64** | **242.35** | **-0.29** | |

CoG with the driver 256.2 -> 256.0 mm high, x 810.2 -> 809.8; front 47.39 -> 47.42 % (45-49). At `mass_price`'s 0.70
points a kg the round is worth 0.2 points. What it found is worth more:

- **The pedal box fails T 6.1.10 as built** (FoS 0.67 on the plain plate
  at 2 kN; it had no study until now) and its braced fix (FoS 2.0) is also 0.34 kg lighter;
  built in the harness round, once the front right brake line left the
  tray's front edge ([Cockpit and controls](#cockpit-and-controls-on-the-new-frame)).
- **The frame tabs are not thinned.** A static study of each tab as the
  tab alone (fixed on its tube, its joint's worst force on its bores, 3 mm
  ears) read 470-1200 MPa where the pivot's axial share (1.2 kN of the
  front lower wishbone's 4.8 kN in braking) bends an ear out of its plane,
  and two of seven front tabs moved freely (a support found on one ear
  only). What carries that share is the clamped stack (ears, spacers and
  the bearing's inner ring under a ~40 kN bolt preload), which the tab
  alone does not model; until a study does (the plan's item 12), the ears
  stay 4 mm and their check stays the bearing's by hand.
- **The rear wing's pylons stay 8 mm.** At 4 mm (with a bead on the
  forward edge for T 2.4.1's R 3, which a 4 mm plate cannot take) a
  pylon holds by hand (Euler 3.6 kN between the stays' pins against 1.0
  kN, `fs_wing_brace.pylon_hand_check`, now in the lateral case's row),
  but the shell study refused the wing: a skin face the thinner pylon's
  top merged with read a 17.4 mm wall.

### Rules

`rules_report.md` (a build after the frame's and the aero's studies,
2026-12-18, the lines of sight and envelopes the app's): `fs_rules.py`
carries 361 rules (190 geo, 20 koz, 8 fem, 1 mass, 33 calc, 66 doc, 12
test, 31 n/a). Of the 252 checks 202 pass, 48 are not checked (each names
the plan that will check it, or says none holds it) and 2 fail: EV
4.10.8 (the TSAL, read per direction: [the
TSAL](#the-tsal-and-ev-4108s-reading)) and S 3.4.1 (the cost BOM: 17 parts
are more than one purchase each, and four order codes are combined).
T 4.8.2 passes since the firewall's joint grommet is cut round the
joints' pieces and the bolts' hex heads as the car places them (cut round
each piece's section across the stack, it stood off the heads where the
bolts cross the firewall aslant, and 0.02 % of the lines from the TS bay
to the driver passed there). Of the
12 tests 2 are predicted to pass (IN 11.1 by the lock forces, [the brake
test](#the-brake-test-in-111); IN 7 by T 2.9.3's tilt) and 10 are not
predicted (IN 9 and EV 4.5.4 wait for fs-ts-wiring's rain prediction;
egress, free play, the screwdriver and the rest no model can).
Of the 32 design checks 29 pass and 3 fail:
- the dynamics' front bar span (49.3-53.7 % of the roll stiffness front
  across its three holes, against 46-54 either way): no catalogue set
  with the front hole the solve keeps reaches both ends;
- the phase cables over the motion: the front motor's lead out of the
  motor's own gland (in the rear cover's face) folds on 30.8 mm (43.2
  allowed) at 265 mm (its worst reach 259), and the rear left one changes
  side of the TSAC's segment 4 between two poses;
- T 7.2 hoses: the hose from the inverters to the tee stands 2.33 mm off
  the TS bay's front plate, 2.5 asked.

**Mass**: the first build on main read 280 kg because the mass model
gave every body of `motor_*` the datasheet's 3.55 kg: the real motor has
three bodies (housing, rear cover, plate), so each weighed 10.65 kg (+28.4
kg on the four). Fixed: the datasheet's mass shared by volume.

### Bodywork

`fs_bodywork.py`, checked in the aero stage (`aero.json` `bodywork`,
`panels`, `requirements`, `studies`; T 2.3.1 in the systems stage),
placed in the car as
`Bodywork (car)`. **Does the car not need body panels? It does, and has
them now**: T 2.3.1 wants no openings into the cockpit but the cockpit
opening, T 4.7 a floor closeout from the bulkhead to the firewall; and the
frame's open bays, the footwell's especially, are what the driver's legs
would otherwise face.

- **The panels**: flat plates laid on the frame's faces, each in a plane
  fitted to its tubes and moved out until every tube is inside it plus a
  2 mm standoff (the tab under it): the footwell's sides from the AIP to
  the front hoop, the slant from the bulkhead's top corner to the hoop's
  bend, the footwell's top on the hoop braces, the bay from the front hoop
  to 60 mm under the sidepods, a cockpit surround on each SIS upper (the
  cockpit opening's edge, lapping 0.5 mm over the sidepods' top), and the
  tractive system's cover on the rear upper rails from the firewall to the
  rear plane. Ten panels, 1.49 kg by their layup.
- **Their material**: a 3.5 mm sandwich of two 0.3 mm CFRP faces on 2.9 mm
  of Rohacell 51, 1.08 kg/m^2, against 1.55 for a 1 mm solid CFRP skin and
  2.68 for 1 mm 5052. The thickness is what T 2.4.1 needs: a 1 mm edge
  rounds to 0.5 at most, the rule asks 1 everywhere and 3 forward-facing;
  every outer edge here is rounded 3.2. And it is 17 times the solid
  skin's bending stiffness, so a panel needs no rib between its tabs.
- **The floor closeout (T 4.7)**: one 0.5 mm 5052-H32 sheet under the lower
  rails, its top on their underside, from the bulkhead's face (x -577) to
  the firewall (1173), out under the side panels' bottom edges: 0.92 m^2,
  1.23 kg. It is bent at the lower rail's kink (x -101): ahead of it the
  footwell's part rises with the lower front rails to the raised
  bulkhead (`fs_bodywork.footwell_floor`, 2.5 mm under them: laid tangent
  to the inclined tubes, the car's exact interference read it into them,
  scratch friction notes), behind it the sheet lies on the level rails. Aluminium because T 4.7.3 asks "solid, non-brittle" and a CFRP
  sheet is brittle by any reading; 0.5 mm because nothing rests on it (the
  heels are on the pedal tray, the seat on its cross) and behind x 290 the
  undertray lies 0.3 mm under it.
- **Openings**: where a suspension or steering part (over +-30 mm of
  travel and the rack to either lock, from fs_hardpoints' kinematics), the
  suspension's built hardware (its tabs, bolts, nuts and bearings: their
  boxes from the car, `snapshots/bodywork_hardware.json`, refreshed with
  `fs_bodywork.py --snapshot`) or a frame member passes through a panel, a
  hull 6 mm round it is cut (`fs_bodywork.openings`), opened through the
  edge where it comes within 10 mm of it. The footwell's sides have five
  each (0.041 m^2: the wishbones' legs and pickups, the tie rod, the
  damper, the rocker with its pushrod, drop link and ARB), the bay one (a
  pickup's tab), the TS cover six (the bolted struts and braces, the rear
  wing's pylons, the rear rockers' tabs). The slant, the top and the
  surrounds have none. A hull of discs has sides of a few micrometres
  where two discs' points nearly meet, and the app refuses the outer
  face's R3.2 round over such an opening. The builder closed that corner
  with a 0.32 mm tolerance reaching the inner face, a solid that crosses
  itself ([the modeling docs](../../docs/modeling/README.md#a-blend-that-leaves-a-gap-is-refused)).
  So each side shorter than the round is merged into its neighbours
  (`fs_bodywork._no_short_sides`): the opening grows by a fraction of a
  millimetre. The sides of a hull of discs also meet at a few degrees,
  and the round's blend at each such vertex left tolerances closing a
  0.2-0.3 mm gap (each of the front side panel's openings alone, at 0.23
  to 0.30), which the app refuses since it draws that line at 0.1 mm: so
  each opening's corners are arcs of 4 mm in the sheet's plane
  (`fs_bodywork.OPEN_CORNER_R`; at most 1.7 mm off the 6 at a square
  corner, under 0.1 at a hull's), and the round runs on loops whose edges
  meet tangent: the front side panels take 219 edges, the TS cover 283,
  none rounded under R3.2. A round that is not made, or that leaves an edge out,
  fails the stage, naming the panel and the app's refusal
  (`build_panel`). An edge rounded alone under R3.2 is listed in the
  receipt's `panel_build` (aero) and `bodywork.panel_rounds` (car_parts).
- **Fasteners**: 61 M5 ISO 7380 button heads through the panels into M5
  weld nuts on steel tabs welded to the tubes under them (a 2 mm plate,
  and a 2 mm web down to the tube where it sits deeper), 3-8 a panel,
  farthest-point spread at least 170 mm apart, clear of the openings, the
  other panels and 30 mm of every frame node (the tube ends' copes);
  0.52 kg of tabs. The floor is screwed the same way ahead of the
  undertray and clamped by the undertray's mounts behind. Each panel's
  joint is drawn once (`fs_bodywork.tab_pattern`): in the tabs part a
  Frame in the panel's plane carries an M5 HolePattern of the screws'
  points, the tabs drilled on it (normal clearance, blind: a through hole
  would carry on into the tabs opposite); the panel carries the same Frame
  and a copy of the pattern (`facing: same`), drilled through
  (`panel_pattern`). The panel is not fixed: `add_mate {patterns}` in the
  assembly that holds it and the tabs places it by its holes, and
  `fit_fastener {pattern}` fills every hole with its screw and weld nut
  (`place_fasteners`, `fs_fit.fill`), so a tab point moved moves the
  panel's hole and its screw with it. The car's clash sweep checks the
  screws in their holes; T 2.4.1's outer-edge radius is measured with
  `min_radius {covered_in}` (a rim under a button head is no edge a
  pedestrian reaches).
- **Rules, the app's**: per panel, `min_radius` >= 1 mm on its outer edges
  (within 60 deg of its outward normal: the inner face's edges lie against
  the frame) and >= 3 mm forward-facing (within 30 deg of -x): all read
  3.2. Every panel, the floor, the nose, the sidepods and the undertray
  `contained_in` the bodywork envelope (a box above 30 mm less T 2.1.3's
  tire keep-outs and T 2.1.4's cuboids): 0 mm outside. The wings, the
  undertray and the sidepods `contained_in` T 8.2's allowed volume: 0 mm.
  Negative controls fail as they must: the undertray lowered 10 mm reads 4
  mm outside the envelope, the undertray measured unfiltered reads 0
  against a 3 mm bound.
- **T 2.3.1** is the app's now, cast in the systems stage on the built
  car ([lines of sight and envelopes](#lines-of-sight-and-envelopes)):
  71 040 rays, 24 (0.034 %) leak; passes, with the coolant shields among
  the cockpit's closers (before them, 621 leaked low at the sides into
  the sidepods). The generator's own cast (74 400 rays against the panels
  as slabs, 6 leaks, 0.008 %) closed its gaps by taking the sidepods to
  1 mm of the main hoop (an 8 mm slot was open behind them), their inner
  edge 12 mm off the side tubes and their top to the surround.
- **T 2.3.4 [reading]**: the footwell's panels start ahead of the front
  wheels; their forward-facing ends (3.5 mm, R 3.2) lie inside the nose's
  rear section in front view, so the nose meets a pedestrian first. Below
  the nose's rear bottom (z 103) the side panels' front edge is cut back
  at 45 deg: an end face at 45 deg is not "above 45 deg"; it leaves a
  ~50 mm^2 corner open at each side of the bulkhead's foot.
- **Undertray**: its underside at z 36 from x 290 to the diffuser, |y| <=
  479.5, 10 mm inside the bought rear tires' inboard plane (it was 490, 0.5
  mm into the 211 mm Hoosier: 4400 mm^3 each side). The ramp now starts 3
  mm behind the rear plane's tubes (x 1731.5; it started at 1700, under
  the moved rear bottom tube, 22 300 mm^3 in it, and left the 1.7 mm step
  no fillet built on): every edge rounds again. 3.6 kg laid up (the BOM
  over its sandwich shells). T 8.3 as a Nomex-sandwich shell, the six
  cases on one factor ([laminate shells](#the-wings-and-the-undertrays-studies-are-laminate-shells)):
  1.5-2.1 mm under 200 N at the load (<= 10), 1.3-2.9 mm under 50 N
  (<= 25), the core's shear now in it (the old solid model read
  0.9-3.0 mm without it).
- **Nose**: drawn round the standard IA (Type 12, `fs_bodywork.IA_*`):
  its tip 42 mm ahead of the IA's front (x -880), its rear 3 mm ahead of
  the AIP (x -586.5), its rear section |y| 217 (the panels' front ends)
  and z 125-462, the IA's base corners 3 mm inside the skin's corner rounds
  (`nose_rear_z0`), its tip's heights from the IA's centre
  (`nose_tip`: it rose with the bulkhead). The front wing's main element
  runs under it. Every surface slopes 17-19 deg from the forward
  direction, the tip's perimeter rounded 40 (T 2.3.4). 0.9 mm skin.
- **Sidepods**: 0.9 mm CFRP skins (four 0.22 mm plies; 1.2 until the mass
  round) from x 320 to 1137, 12 mm outboard of the side impact tubes to
  |y| 480 front and rear (the front was 465: the front motor's coolant
  tails need the room, "Cooling"), their top at z 386.2.
- **The wings on the new frame**: the rear pylons at |y| 130 (they were at
  170, where the main hoop brace ran through their front edge: 3443 mm^3),
  24 mm clear of it now; the front pylons at |y| 232, bolted to the lower
  front rails at x -500 (`fs_aero.FW_PYLON_X`: the rail's axis height
  there, their foot rising with the rail, its top edge 5 mm under the
  flap), the front flaps' inner ends at 226; the main element runs across
  the car under the AIP in front view (T 3.19.4). The front wing's main
  at 5 deg and its flap 225 mm at 28 deg; the rear's flaps at 25 / 45 deg
  (the balance: [Aero (CFD)](#aero-cfd), round 3). T 8.3 on both wings
  as laminate shells: the table under
  [laminate shells](#the-wings-and-the-undertrays-studies-are-laminate-shells).
- **Aero forces: CFD** (OpenFOAM, external: [Aero (CFD)](#aero-cfd)):
  ClA 1.76 m^2, CdA 1.20 m^2, 49 % of the downforce on the front axle;
  `aero.json` `aero_forces.cfd` gives each part at 15 and 25 m/s. The
  hand estimate (`aero_forces.rows`: the planforms at a 2D section CL
  of 1.8, 133 / 370 N front and 195 / 543 N rear at 15 / 25 m/s) stays
  beside it as the cross-check, and as the load the pylons' and the
  lateral case's hand checks take: it is 20-26 % over the CFD's wings,
  so they stay on the safe side.

### The wings' and the undertray's studies are laminate shells

`aero_studies.py`, run by the aero stage (`aero.json` `studies`,
`lateral`, `solid_crosscheck`, `laid_up`). Each part is solved as what it
is, its skins and plates as shells with their plies (`fs_laminates`;
docs/simulation/README.md#shell-studies, #laminates):

- **The wings**: the elements' skins a 0.9 mm four-ply twill (0/45/45/0,
  the 0 along the span), the endplates 2.5 mm (ten plies), the pylons
  8 mm (32), the flap brackets 6 mm (24) at the front and 3 mm (12) at
  the rear (the mass round 2), the trailing-edge rounds at the
  wall measured under them (they lie over the filled trailing edge, which
  the model ties across and does not stiffen). The rear wing's model
  (`Rear wing (shell model)`) carries its crossed stays as steel strips
  of the tube's area fused to the pylons (pinned in the car, their
  bending carries nothing).
- **The undertray**: its 5 mm and 10 mm zones and the diffuser as Nomex
  sandwiches (0.6 mm twill faces, HRH-10-1/8-3.0 core: its L and W shear
  and wrinkling read), the fences 3 mm twill.
- **Every case of a part is a load case of ONE static study**: the mesh
  and the factor are made once. The wings: T 8.3.1's 200 N on the first
  and last elements, T 8.3.2's 50 N at the last element's trailing edge
  and at the endplate's corner, and the lateral case (the wing's inertia
  at 2.4 g over the elements' skins by area, the endplates' side force at
  25 m/s and 15 deg of yaw on them). The undertray: its six cases.
- **Each case reads** its deflection (anywhere) and the laminate's
  governing failure index (Tsai-Wu or max stress of every ply, a core's
  shear and its faces' wrinkling) as a factor of safety.
- **The cross-check**: the front wing's T 8.3.1 on the main element on
  the solid model it was checked on before (the elements solid at their
  skin's bending stiffness), beside the shell's answer.
- **Laid-up mass**: the BOM weighs each laminated part by its layup (each
  face's area times its plies' mass per area, the rest of the body
  solid); the car's wings and undertray weigh it, each body's mass
  override its share (`fs_car.weigh_laid_up`).

`aero.json` (T 8.3.1 read at the loaded area in the load-carrying
direction, T 8.3.2 the point's motion: the rule's words; the largest
motion anywhere beside it; FoS the laminate's governing index inverted):

| part, case | deflection | anywhere | FoS | limit |
|---|---|---|---|---|
| front wing, 200 N on the main element | 1.9 mm | 2.8 | 8.6 | 10 |
| front wing, 200 N on the flap | 2.3 | 3.0 | 3.9 | 10 |
| front wing, 50 N at the flap's trailing edge | 1.2 | 1.3 | 12.2 | 25 |
| front wing, 50 N at the endplate's corner | 0.4 | 0.4 | 4.2 | 25 |
| rear wing, 200 N on the main / on flap 2 | 0.6 / 2.1 | 1.0 / 3.0 | 14.7 / 4.5 | 10 |
| rear wing, 50 N at flap 2's trailing edge / the endplate | 1.2 / 0.4 | | 16.8 / 5.3 | 25 |
| undertray, 200 N (three places) | 1.5-2.1 | 1.7-3.2 | 6.7-16.7 | 10 |
| undertray, 50 N (three points) | 1.3-2.9 | | 9.6-15.6 | 25 |

**The continuous front wing passes T 8.3** (round 3): its main element
ties the pylons into a frame (round 2's split halves each hung on one
pylon and rolled about its foot, 251 mm and FoS 0.3). The lateral case:
0.08 mm, FoS 67, the sideways mode 105 Hz (front); 0.6 mm, FoS 18, 70 Hz
(rear). The endplate's corner patch sits 30 mm ahead of its rear edge and
6 mm under its top (at 20 / 20 it reached the flap's end fused into the
plate); the pylons' bolted patches and the corner pick their face on its
plane (`fs_aero.plane_face_on`). The studies
take 46 s (front wing, five cases), 96 s (rear, five) and 74 s
(undertray, six) on one factor each, against ~460 s for the T 8.3 cases
one study a case before.

### Aero (CFD)

The car as assembled, exported from the app (`export_visual`, OBJ) and
solved in OpenFOAM: half the car on a symmetry plane, a moving road and
turning wheels, steady k-omega SST, two meshes; the scripts, the model
and every number are in [cfd/README.md](cfd/README.md), the summary the
generator reads in `cfd/aero_cfd.json`. The whole car as built at 20
m/s on the fine mesh (round 3: the bulkhead raised, the front wing's main
element continuous under it, `aero_cfd.json` config `m2`): **422 N of
downforce (205 front, 217 rear: 48.7 % front) and 287 N of drag; ClA
1.757, CdA 1.197**. Round 2's car (the front wing split for the standard
IA, config `r2`) made 309 N (21.4 % front) and 264 N; round 1's (the
continuous wing on the low bulkhead and the tested IA, `diff12`) 423 N
(33.8 %) and 293 N.

| per part, ClA / CdA m^2 (FINE) | front wing | rear wing | floor | diffuser | body | wheels | chassis, suspension | driver | car |
|---|---|---|---|---|---|---|---|---|---|
| **built (round 3: continuous front wing under the raised AIP, flap 28 deg; rear flaps 25 / 45)** | 1.06 / 0.12 | 0.92 / 0.34 | 0.20 / 0.01 | 0.03 / 0.01 | -0.25 / 0.13 | -0.15 / 0.17 | -0.03 / 0.46 | -0.02 / -0.03 | **1.76 / 1.20** |
| round 2 (front wing split for the standard IA, rear flaps 22 / 42 deg) | 0.50 / 0.17 | 0.86 / 0.29 | 0.22 / 0.00 | 0.01 / 0.01 | -0.05 / 0.12 | -0.20 / 0.14 | -0.03 / 0.41 | -0.02 / -0.04 | 1.29 / 1.10 |
| round 1 (diffuser 12 deg) | 0.83 / 0.11 | 1.15 / 0.39 | 0.16 / 0.00 | 0.01 / 0.01 | -0.16 / 0.14 | -0.18 / 0.18 | -0.02 / 0.42 | -0.02 / -0.03 | 1.76 / 1.22 |
| round 1, no diffuser | 0.82 / 0.11 | 1.11 / 0.39 | 0.10 / 0.01 | | -0.16 / 0.14 | -0.17 / 0.17 | -0.02 / 0.41 | -0.02 / -0.03 | 1.67 / 1.20 |

- **The diffuser stays, at 12 deg.** It adds 0.093 m^2 of ClA for 0.023
  m^2 of CdA and 0.78 kg of layup (fine mesh; 0.059 and 0.022 on the
  coarse one). In points (`laptime.json` `aero_price`: 2.3 points per
  0.1 m^2 ClA, -6.4 per 0.1 m^2 CdA, 0.62 per kg) it is a wash: +0.26
  points on the fine mesh, -0.52 on the coarse one. What decides it is
  what it is for: its downforce comes at L/D 4, the rear wing's at 3, so
  when the balance below takes downforce off the rear wing, the diffuser
  is the rear's cheapest. Most of its gain is the floor ahead of it
  (39 N against 24 without) and the rear wing (+10 N), not the ramp
  (3 N). 8 deg gives the same (coarse mesh): the angle stays.
- **The aero balance is 48.7 % front against the weight's 47.3 %**
  (round 3, below): the front wing's centre section is back under the
  raised AIP, and the balance came from taking its flap down (34 -> 28
  deg) and the rear flaps back up (22 / 42 -> 25 / 45). Round 2's split
  wing had left it at 21.4 %.
- **In points**: `laptime.json` `aero_price` (one run's yardstick, the
  differences are what it says): the built car 376.79, round 2's split
  wing 372.15 (+4.64 now), round 1's 375.05 (+1.74: the same ClA for
  0.023 m^2 less CdA). A 0.1 m^2 of ClA is worth 2.3 points, of CdA -6.3.
  The model is a point mass: the balance is in no lap time.
- **Against the hand estimate** (round 1's car): the wings make 16-20 % less downforce
  than it says (309 / 432 N at 25 m/s against 370 / 543), and the rear
  wing 40 % more drag (146 N against 104; the front wing 42 against 67);
  the body, the wheels, the chassis and the driver lift 148 N, the floor
  and the diffuser push 66.
  The car's ClA is 1.76, not the 2.41 the lap model used, and its CdA
  1.22, not the 1.09 it assumed: pack C's autocross lap goes 53.71 ->
  54.46 s and the skidpad 4.48 -> 4.52 s in `fs_laptime`.
- **T 8.3 passes on the continuous front wing** (round 3): the main
  element ties the two pylons into a frame again, each pylon bolted to
  its lower front rail at x -500: 1.9 mm under 200 N on the main, 2.3 on
  the flap, 1.2 under 50 N at the flap's trailing edge, 0.4 at the
  endplate (FoS 3.9-12), the lateral case 0.08 mm at FoS 67, its sideways
  mode 105 Hz (the split wing read 251 mm, FoS 0.3, 2.8 Hz). The rear
  wing (0.6 / 2.1 mm under 200 N, 1.2 / 0.4 under 50) and the undertray
  pass. T 8.2.1-3 pass.

#### Round 2: the underbody, the standard IA's front wing, the balance

Every case at 20 m/s, the whole car; COARSE unless said. The scripts'
variants are `cfd/geometry.py` `VARIANTS`.

**The underbody: walled tunnels do not pay here.** A diffuser between the
rear wheels with walls and strakes (`fs_bodywork.DIFFUSER`, `tunnels`:
two side tunnels outboard of the rear bay's rails from ahead of the rear
axle, an outer and an inner wall each, two strakes in each, a centre ramp
with two strakes behind the rear plane) against round 1's single ramp, on
the UNDER mesh (the floor's 36 mm gap at 5 mm; COARSE's 10 mm ranked them
the other way round):

| underbody (UNDER mesh, round 1's car) | floor + diffuser N | car ClA / CdA | layup kg |
|---|---|---|---|
| round 1: one 12 deg ramp behind the rear plane, fences | 49.1 | 1.812 / 1.214 | 3.73 |
| tunnels from x 1200, 2 deg under the wishbone, 16 deg behind it | 55.0 | (rear wing unsteady) | 4.53 |
| tunnels from x 1140, 6 deg to 1290, flat, 16 deg behind (t6) | 58.8 | 1.833 / 1.204 | 4.61 |

The best of them, +9.7 N and 0.021 m^2 of ClA and -0.010 of CdA for 0.87 kg,
is +0.6 points (2.3 a 0.1 ClA, -6.4 a 0.1 CdA, 0.62 a kg), inside the
CFD's own spread (1 % of ClA between averaging windows). What caps it is
the rear lower wishbone: its legs cross every tunnel at z 85-117, so at
droop the roof stays under ~52 mm until x 1650, and the expansion (3.9 to
1) comes in the last 300 mm behind the axle, where the rear wheels' wakes
are. The rear brake hoses cross that region too, 5 mm over the floor. The
**round 1 ramp stays** (`DIFFUSER["tunnels"]` False, the same solid as
before); the walled build is kept in the generator for a car whose
wishbone sits higher. Floor edge skirts were not tried: T 2.2.1 leaves 6 mm
under the floor's 36, and neither mesh resolves a lip that size.

**The front wing, split for the standard IA, loses half its downforce.**
T 3.19.4 asks a physical test when a non-crushable object is in front view
of the AIP; the main element ran across the AIP's lower 45 mm. Split at
|y| 225 (clear of the AIP and of the nose, which now comes down round the
standard IA's base), the front wing makes 100 N instead of 204: the centre
section under the nose was the wing's best part (in ground effect, with
the nose above it). Tried to win it back:

| front wing / rear wing | front wing N | rear wing N | floor N | car ClA / CdA | front % |
|---|---|---|---|---|---|
| round 1: continuous main / 25, 45 deg | 203.6 | 249.6 | 55.7 | 1.763 / 1.167 | 39.7 |
| split, flap 200 at 28 deg / as round 1 | 99.8 | 203.2 | 67.6 | 1.272 / 1.092 | 12.5 |
| split, main 5 deg, flap 225 at 34 / 22, 38 deg | 118.8 | 180.8 | 66.0 | 1.243 / 1.040 | 26.7 |
| split, three elements, inner endplates / as round 1 | 109.2 | 211.9 | 50.8 | 1.254 / 1.083 | 11.5 |
| split, main 5 deg, flap 225 at 34, inner endplates / as round 1 | 99.2 | 210.3 | 64.2 | 1.266 / 1.076 | 8.4 |

Inner endplates on the halves' inner ends make it worse (they wall off the
flow under the nose that the outer halves still use). Round 2 built the
third row's front with the rear's flaps at 22 / 42 deg (`aero_cfd.json`
config `r2`), and the split wing failed T 8.3 (each half on one pylon).

#### Round 3: the bulkhead raised, the front wing continuous, the balance

The front bulkhead's bottom rose to z 125 so the main element passes
under the AIP in front view (T 3.19.4; [the frame](#what-changed-and-why))
and runs across the car again. Under the raised bulkhead the continuous
wing makes more than round 1's on the low bulkhead and the tested IA: 290
N at the round 2 settings (main 5, flap 225 at 34 deg), against 204, and
the car went 70 % front. The balance came from the flap and the rear
flaps:

| front flap / rear flaps (main 5 deg, flap 225 mm) | mesh | front wing N | rear wing N | car ClA / CdA | front % |
|---|---|---|---|---|---|
| 34 deg / 22, 42 deg (round 2's angles) | COARSE | 290.3 | 168.7 | 1.705 / 1.101 | 69.5 |
| 40 deg / rear main 3 deg, 22, 42 | COARSE | 326.3 | 133.8 | 1.706 / 1.076 | 85.1 |
| 25 deg / 25, 45 deg | COARSE | 233.9 | 203.2 | 1.592 / 1.153 | 46.7 |
| 28 deg / 25, 45 deg | COARSE | 255.1 | 206.7 | 1.758 / 1.154 | 51.0 |
| **28 deg / 25, 45 deg (built)** | **FINE** | **255.4** | **221.6** | **1.757 / 1.197** | **48.7** |

- **Built: the flap at 28 deg, the rear flaps at 25 / 45** (round 1's):
  48.7 % front on FINE against the weight's 47.3, the car as round 1's
  in ClA for 0.023 m^2 less CdA. The flap at 25 deg would put the
  balance near 44 % (COARSE 46.7, FINE ~2 points under COARSE here) for
  0.17 m^2 less ClA, 3.8 points in the lap model: 28 is kept. A flap at
  22 deg did not build (the app refused the wing's fuse:
  scratch friction notes).
- **COARSE against FINE**: here FINE reads the front share 2.3 points
  under COARSE (round 1's car: 5.9); the rear wing gets 7 % more on FINE,
  the floor 21 % less.
- **The pylons' top edge** is 9 mm lower in the car than in the CFD's
  geometry (under the flap at 28 deg; the shell study needed it, the
  CFD ran the round before): a few cm^2 of an 8 mm plate's side.

#### The car after the dynamics and followers rounds

The car as built now (`aero_cfd.json` config `fol`, FINE, 20 m/s): **372
N of downforce (52.7 % front) and 288 N of drag; ClA 1.551, CdA 1.198**,
against round 3's 1.757 / 1.197 at 48.7 %. The front wing, 7 mm higher
for the braking case (`fs_aero.GROUND_MIN` 52), makes 247 N against 255
(-3 %); the rest of the change is the car since round 3, which this case
separates from the wing in one more case (below): the rear wing 203 N
against 222, the floor 32 against 47, the rear wheels' lift 24 N against
15 (the dynamics round's rear plane, 50 mm wider, its suspension and
rockers). In
`fs_dynamics` the braking case's front wing keeps 10.2 mm with these
numbers (it reads the CFD's ClA and front share), and the setup is the
solve's again. (The first FINE case of
this round sent the one-body tires to the suspension's patch, a fixed
wall: `cfd/geometry.py` now refuses a wheel patch that does not reach
the tire's top.)

**The drop split** (FINE, 20 m/s, the same export: `cfd/geometry.py`
variant `fol45`, the car's own front wing patch moved 7 mm down to round
3's `GROUND_MIN` 45, its pylons and stays with it; not the design):

| case | front wing N | rear wing N | floor + diffuser N | rear wheels N | car ClA / CdA | front % |
|---|---|---|---|---|---|---|
| round 3 (`m2`) | 255.4 | 221.6 | 53.0 | -15.1 | 1.757 / 1.197 | 48.7 |
| this car, the wing at 45 (`fol45`) | 255.1 | 205.5 | 38.3 | -21.7 | 1.607 / 1.189 | 53.0 |
| this car as built, at 52 (`fol`) | 247.3 | 203.2 | 35.5 | -24.3 | 1.551 / 1.198 | 52.7 |

Of the 0.206 m^2 of ClA lost, **0.150 (73 %) is the car's** (the front
wing at 45 makes what it made in round 3: the dynamics round's rear
plane, suspension and rockers take 16 N off the rear wing, 15 off the
floor and the diffuser and add 7 N of rear wheel lift) and **0.056 (27 %)
the wing's 7 mm** (8 N off the front wing, 3 off the floor, 3 more rear
wheel lift; the balance 0.3 points rearward, CdA +0.009). One FINE case
answered it against the two FINE cases there were; COARSE would have
needed its own `fol` case beside it, the same cost.

#### The car after round 20

The car after rounds 19 and 20 (`aero_cfd.json` config `r20`, now the
`built` one; FINE, 20 m/s, 2.61 M cells a half, its export the car as
mounted in round 20): the front wing 1.2 mm higher (`fs_aero.GROUND_MIN`
53.5), the rear wing's pylon tops inside the main element to 79 % of its
chord, the rear ARB behind the rear plane. **385.7 N of downforce (51.3 %
front) and 287.1 N of drag; ClA 1.607, CdA 1.196** against `fol`'s 1.551
/ 1.198 at 52.7 %:

| case | front wing N | rear wing N | floor + diffuser N | body N | rear wheels N | car ClA / CdA | front % |
|---|---|---|---|---|---|---|---|
| `fol` (the followers round) | 247.3 | 203.2 | 35.5 | -56.5 | -24.3 | 1.551 / 1.198 | 52.7 |
| `r20` (as built) | 246.9 | 210.7 | 33.5 | -48.6 | -26.5 | 1.607 / 1.196 | 51.3 |

The front wing's 1.2 mm cost it nothing measurable (246.9 against 247.3
N); the rear wing makes 7.5 N more (the pylons' tops inside the element
instead of under it) and the body 7.9 N less lift, its drag 13.6 N more
and the chassis' 16.4 N less (the patches split the car differently
where the bodies moved: their sum is what holds, CdA -0.002). The
balance moves 1.4 points rearward. `fs_dynamics`, `fs_laptime` and the
brake balance read it.

### Cockpit and controls on the new frame

`fs_controls.cockpit(g)` designs them from the frame; `stage_controls.py`
builds and checks them (`controls.json`), the car builds the same.

- **Steering**: the rack moved to x 85 and its travel to lock grew 29.2 ->
  34.8 mm (the corner round). On the 20-tooth module-1.5 pinion that is
  133 deg of wheel at lock, 5.7:1 to the mean road wheel (25 / 21.6 deg),
  past the ~120 deg a driver turns with both hands on the grips at the
  4.5 m hairpin. A 24-tooth pinion (36 mm, 113 mm of rack a turn) holds
  the first round's 111 deg (222 lock to lock, 4.8:1) for 20 % more wheel
  torque per rack force; its housing grows to 48 mm, inside T 4.2's 50 mm
  band. The hairpin round's lock (29.5 / 23.0 deg) takes the rack 37.7 mm:
  on 24 teeth 120.1 deg of wheel, past the hands' 120, so the pinion has
  25 (37.5 mm, 117.8 mm of rack a turn): 115 deg, 4.4:1 to the mean road
  wheel, its tip circle 40.5 mm in the same housing. The wheel sits 30 mm under the shoulder now (seat back 50 deg):
  the two U-joints run at 30.7 deg (limit 35).
- **The rack's mount**: two 6061 clamps on the housing (a saddle to its
  axis and a 2 mm strap over it), 25 mm in from its ends, on a 4 mm strip
  laid across the lower rails' tops under it: the footwell has no cross
  tube at x 85 (the floor cross is at -100, the front hoop's base at 161).
  0.58 kg; on the housing and on the rails by app contact requirements.
- **The pedal box on the raised footwell floor**: the lower front rails
  rise to the raised bulkhead, so the whole box stands 60 mm higher than
  on a level floor (`fs_controls.PEDAL_DZ`; its tray rests on the rails
  where it first reaches over them, 1 mm clear there) and the ball of the
  foot with it (`fs_spec.PEDAL_FACE_Z` 280); the pedals' geometry, ratio
  (4.12:1) and travel are unchanged. The tray's rear tabs are 30 mm steel
  blocks from the rail's axis up to the tray (the rail falls away 28 mm
  under the tray's length; `fs_controls.tray_tabs`), its front ones 4 mm
  plates. The points the systems lay round the box (the BSE manifold,
  the front right line's run, the loom's vias) move with it
  (`fs_controls.PEDAL_DX`, `PEDAL_DZ`).
- **The pedal box under T 6.1.10** (the mass round 2): "the brake pedal and
  its mounting" carry 2 kN. Only the pedal had a study; the box as built
  (tray, MC bracket, the pivot's clevises) reads **FoS 0.67** on the plain
  plate (415 MPa where the bracket stands on the tray; 0.44 at the raw
  peak), 20 mm at the bracket's top (`stage_controls.pedal_box_study`, 6061-T6; the
  extra rule "T 6.1.10 (pedal box)" failed): the push sits 146 mm over the
  tray and its 290 N m goes through a 6 mm plate to four bolts on the
  rails, 160-190 mm beside the box. The pedal at 4.2:1 puts 8.4 kN on the
  cylinders and 6.4 kN back on the pivot. **The box is braced**
  (`fs_controls.PEDAL_BOX_BRACED`, on since the harness round): the brake
  pedal's clevises run forward and are welded to the bracket's rear face
  (the cylinders' push and the pivot's reaction close through them), a
  16 x 1.5 6061 tube from each of the bracket's top corners runs down to
  a pad on the tray's front edge over a bolt into a tab on the bulkhead's
  bottom tube (the push goes into the bulkhead, near its corner nodes),
  the tray is 4 mm (its top where the 6 mm plate's was) with three
  pockets where nothing stands and the study reads it lightly loaded,
  fillet welds modelled. Judged on the plain plate (a 4 mm grid over the
  tray 1 t clear of the welds and bolts, and the bracket's own readings:
  the raw peak is a brace foot's weld wedge, singular) at **138 MPa, FoS
  2.0**; the braces by hand (1.3 / 1.9 kN, FoS 4.0 on welded 6061's 110,
  their fillet welds 3.7, Euler 29 x); 1.548 -> 1.206 kg. As built
  (the harness round) it reads 146.6 MPa, **FoS 1.88**: "T 6.1.10 (pedal
  box)" passed, but on the wrong yield beside the welds: the grid
  excluded only 1 t from a weld's toe and judged the rest on 6061-T6's
  276 MPa, while the plate within ~25 mm of a weld is annealed to the
  HAZ's 110 (ADM's 1 in; EN 1999's 20-30 mm). **Round 20 judges the plate
  within 25 mm of a weld's footprint on 110** (`stage_controls.HAZ_MM`,
  `tray_scan`'s `haz_max_mpa`; the bracket's probes are all within it, so
  110 too). On that reading the 4 mm tray read 180 MPa by the right
  brace's pad, FoS 0.61; 4.5 mm 116, 0.95. **The tray is 6 mm again**
  (`fs_controls.TRAY_T`) and the whole box 1.5 mm higher
  (`fs_controls.TRAY_RISE`, in `PEDAL_DZ`: under the tray's front the
  rails rise to 1.3 mm over a 6 mm plate's underside at the old height;
  the tray alone raised put the cylinders' flange nuts in the BOTS
  hinge's lock nuts under the shelf): in the HAZ 71.9 MPa, **FoS
  1.53**; outside 111.6 (2.47); the bracket's probes 13-49 MPa. The front
  pocket starts 60 mm behind the tray's front edge, past the pads' HAZ
  (`fs_controls.FRONT_BAND`): at 40 its corner stood 8 mm behind the right
  pad's weld, and round 26's mesh read 79 MPa there (FoS 1.39) that round
  25's had not shown; the
  cylinders' force 8.14 kN (was 8.24: the pivot higher). The summary
  prints the computed force, no longer a written 8.4 kN.
  Each front bolt stands 16 mm outboard of its brace's foot
  (`fs_controls.FRONT_BOLT_DY`; under the foot its head stood in the
  brace's plugged end, which the car's clash sweep found), the pad 56 mm
  wide round both; the BSE manifold's front foot is 14 mm (at 18 it
  reached the left pad). The front right brake line, which ran along the tray's
  front edge 8 mm over it across both braces' feet and front bolts, now
  leaves the BSE manifold's right face low and crosses the tray 122.7 mm
  ahead of the pedal face (`fs_brakes.FR_X`): behind the feet's pads,
  ahead of the accelerator stop's foot, 8 mm over the tray
  and under both braces and the cylinders, P-clipped to the tray at y -40.
- **Seat**: at 50 deg its back reached the firewall at z 581 (two clashes,
  9000 / 3000 mm^3). It is trimmed where its outer face comes 5 mm short
  of the firewall: its top at z 570, 23 mm under Percy's shoulder top (the
  head restraint takes the head above). App clearance seat-firewall 5 mm.
- **Firewall**: the new MH plane cross lies in the hoop's plane, its rear
  face 7.3 mm ahead of the firewall: no hole or notch is needed (app
  clearance to the cockpit members 5.0 mm).
- **Head restraint**: the main hoop's V legs are at |y| 160 at the helmet's
  height; the backing plate now spans them (|y| 181, it was the pad's
  110: the stand-offs stood beside it unjoined, and the 890 N study ran
  on a plate held by nothing). T 5.7.3: 177 MPa, FoS 1.56 (GPU, 12 s).
  The hand check at the plate's corners (`fs_joints.head_restraint_corner`)
  spread the corner's 890 N over twice the arm, as if the plate went on
  both sides of the load; at a corner one side is the plate's edge, so the
  width is the arm and the stress twice what it read (4 mm: 334 MPa, not
  167), and it used fy 240 where the study's row uses 276. On one yield
  (`fs_controls.AL6061`, 276) and the one-sided spread **the plate is 5
  mm** (`fs_controls.HR_PLATE_T`): 213.6 MPa, FoS 1.29 by hand (the
  corner a lower bound: it ignores the pad's own stiffness); the study's
  row (the load at the pad's top) 146.8 MPa, FoS 1.88.

### Clashes

The whole car at static: a mesh-screened sweep over every level of the tree,
then the exact boolean for each flagged pair, resolved to its leaves by
their id chains (a bought bolt's occurrences all share its name): ~1260
leaf pairs, ~30 s. Eight overlaps are by design (`stage_car_checks.DESIGNED`: each
damper's shaft in its body, the pedal box's master cylinders, the driver
stand-in, matched by its whole occurrence name: a substring match also
exempted the `Driver safety` system and the `Driver harness`). 1193 pairs touch: the suspension's joints (every ball on its
bolt, every bolt in its clevis, every tab on the frame), the frame's
joints (every bolt in its fork, every tongue in its tube) and the
accumulator's four tabs on their tubes and brackets on their tabs among
them.

**None are left to resolve** (round 20): the six at the rear node,
the rear top V's rear fork, tongue and washers in the rear ARB's bar
(587, 696 and 48 mm3 a side), went with the bar behind the rear plane
([the bolted joints](#the-bolted-joints)). The other ten the frame's joints brought in
went: the harness strut's rear fork in the rocker's pivot tab with the
in-line joint and the tab cut round the fork, the struts' forks in the
shoulder belts' tabs and the harness plane V's in the webbing with the
struts' nodes 30 mm outboard of the anchors, and the washer in the
firewall grommet with the grommet cut round the hex heads. Before them: none (the
followers round cleared the 78 the dynamics round left: "The followers
round in the car"). The
bodywork round's eight (the rear wing's pylons and the nose and the
undertray in the new frame, the undertray in both rear tires, the master
cylinders in the nose, the seat in the firewall's two layers) went with
the derived nose, floor edge and diffuser start, the pylons at |y| 130 and
the seat trimmed at the firewall; what the panels brought in (their tabs
at the frame's nodes, their screws' nuts under the tubes, the openings
against the suspension's built tabs and bolts) went with the hardware
snapshot and the tabs' checks. The panels' 61 screws through their
uncut clearance holes and into their nuts are among the designed overlaps
(74 then). Mounted (2026-12-02): ~1900 leaf pairs, ~9 min; 71 designed,
793 touching (every new fastener in its drilled hole, every tab on its
tube), none to resolve. The mounting round's own clashes, found by this
sweep and fixed in `fs_car_mount`: the rack strip's nuts in the rails,
the nose's top bracket in the top panel, the rim bolts' nuts 0.2 mm into
the shell's flange, the master cylinders' bolts in each other and in the
brake pedal's pivot bolt, an undertray tab on the rear floor diagonal. The
nose brackets stop short of the side front panel's outer skin outboard of
its inner face: the panel's outline is drawn on its inner face at the
bulkhead's face and the panel leans 4.5 degrees forward, so its skin
stands 0.28 mm ahead of that face (6.5 mm3 into the left bracket). The
side rear panel's front edge met the side front's at the front hoop
(0.2 mm3 a side) while the side front panel stood unrounded (L) or with
173 of its edges left out (R), its rounds refused. Rounded whole, the two
panels are clear of each other at the hoop, and nothing is left to
resolve.

### Folders

Every stage files its project's tabs before it saves (`fs_folders.file_tabs`,
by name, first rule wins): Frame, Suspension tabs, Wishbones and links,
Rockers dampers ARB, Wheels, Uprights hubs motors, Brakes, Steering,
Accumulator and its cells, Cockpit safety jacking, Aero, Bodywork, the
systems' (TS bay and inverters, Cooling, LV system, Shutdown and lights,
Dash and driver controls, Harness and cables), Drawings and
Sub-assemblies; the app's Standard parts stays. The main assemblies
(`Car`, `Car with driver`, each stage's own) stay at the top level. A tab
no rule names goes in `Unfiled` and the receipt's `tab_folders.unfiled`
lists it.

### Renders

`scratch/fs_ev/renders/`: path-traced 3/4 front, side and top views, a
section on the centre plane through the cockpit (driver, seat, pedals,
steering column, firewall, the TSAC's cells), and `front_steer.mp4`, the
front suspension steered lock to lock with its four corners (the
suspension's own study; a study cannot be driven from the car's assembly).
`renders/dyn-round/` (`closeups.py --prefix renders/dyn-round/dyn`): the
dampers front and rear on their rockers, the pickups, the rear plane from
behind, the front corner's inboard end, the front motor's coolant.
`renders/fol-round/` (`closeups.py --prefix renders/fol-round/fol`, and
`fol_rocker_tab`, `fol_rear_bay_side`, `fol_front_hoses`): the followers
round's areas (the front rocker and its pivot's notched tab, the motors'
hoses, the rear bay's clips, the footwell cover, the rear plane).

## The systems

`fs_systems.py` lays out the systems the car had as a 22 kg allowance --
the inverters, the cooling, the LV system, the shutdown circuit's parts, the
dash and the accelerator, the harness -- as data from the frame's graph;
`fs_systems_calc.py` holds the numbers that chose them (generator models,
no app); `stage_systems.py` builds them (the car calls it:
`fs_car.build_systems`, the `Systems (car)` assembly) and, after the car
stage, checks them in a copy of the car (`scratch/fs_ev/systems.json`,
`systems.lob`).

**Nothing floats.** Every part is bolted -- a standard screw through
clearance holes, an ISO 7089 washer and an ISO 4032 nut (a nyloc in
practice, T 10.2; the library has the plain nut's geometry) -- to a steel
tab that lies on a frame tube 0.05 mm off it and is WELDED to it (the
joined sets: every body of every weld-on tab on the frame,
`stage_systems.weld_tabs`), or to a part that is. A part set
further off its tab than the tab's face stands on a turned spacer. Where
no screw holds, a joint says what does: a hose's end on its barb (`clamp`,
the worm-drive clip), a cable's end on its terminal, a button in its panel
(the M22 fixing adapter), the cell block in its case (`bond`), a sensor in
its manifold. `check_attachment` with the frame as the ground, restricted
to `Systems (car)` and the systems' parts the motors carry: **all 676
leaves reach the frame**, and the car's
`attached` requirement (in `Car with driver`: every system and the
driver) holds 1610 of 1610.

**Every part has a source** (`set_part_source`): bought with the vendor's
part number (and its catalogue mass where the vendor gives one, the
envelope's mass overridden to it), or made with the process and what makes
it: a laser-cut part is a flat sheet part (its own blank, with sheet rules),
a weldment, layup, machined or turned part has a drawing, the TSAL's housing
a print process. `check_sources` on `Systems (car)`: **214 rows, all
passing** (the parts the motors carry are the suspensions' rows), and its
`sourced` requirement passes, as does the whole car's (494 rows). Part numbers that are
a catalogue designation not yet confirmed with the vendor are marked so in
`systems.json` `design.sources` (`_verified`).

### Inverters: the AMK kit, under the seat's back

**Choice: AMKmotion RACING KIT 4WD, i.e. two 2WD inverters (KW26-S5-FSE,
two channels on one liquid-cooled plate each), 339 x 183 x 131 mm and 6.3
kg each** (PDK 205481 2022/15, `vendor/amk_kw26/`). **Each kit is AMK's
own CAD**: the R25 STEP (`vendor/amk_fse_r25/`) is the 4WD kit, product
47541, made of two uses of the 2WD kit 47540 (a 339 x 180 x 20 cold plate
and its two inverters on one face), the second turned over under the
plate. `vendor_step.amk_2wd_step` drops both uses from the file (so
47540 is a root of its own, in its own frame) and writes it into the
cache, which the systems stage imports into `AMK 2WD inverter`
(`stage_systems.build_body`'s `step` kind, 94 solids in 5 s; drawn from
the datasheet as before when the file is not in scratch). **Its
electronics are their boxes**: the kit's 71 000 faces are 97 % its
boards, modules, blocks, DC link and busbar (the components on them),
and the app's fastener search reads every face of what it passes near
once a face (`CADShape::FaceSnapPoints` under `assembly::FindHoleSeat`):
with the whole kit one LV plate screw over it did not answer in five
minutes, with the boards, modules and side blocks out still in 82 s
(`fit_fastener`'s 60 s). So the file keeps AMK's plate, top frames,
posts, studs, screws and plugs (~2 300 faces), and those six products
are drawn as the boxes the file gives them (`fs_systems.INV_STEP
["boxes"]`; each block over its module short of its U/V/W studs, where
the leads land). It is placed turned 90 deg about z (`fs_systems.inv_car`), the
plate's G 1/4 coolant ports forward, and the file fixes what the drawing
had guessed: the ports at y 159.5 and 39.5 on the plate's mid-height (the
cold plate pipes go to them), the eight M5 holes tapped 15 deep into the
plate's free face, which the 4WD kit's second plate used (the floor's
screws go in them, eight a kit for four), and each inverter's U/V/W studs
at its outer end, under its boards (I1's at the front, I2's at the rear,
the middle stud at y 77 and 122; each an M5 on a hex collar): each lead
rests on its stud and runs on over it (the front ones forward into the
20 mm before the front wall, along it over the coolant pipes and out of
the left wall; the rear ones aft and down through the rear wall). **No
joint holds a lead on its stud**: the app refuses a fastened joint
between the leads' part and AMK's solids, "a side's face does not
resolve to a connector frame", whether the faces in contact are the
stud's end and the lead's end (both planes, `add_mate {dry_run}` finds
the pair) or a ring lug's bore and the stud's shank (both cylinders),
while the cold plate pipes' ends join the same solids' port bores; each
lead is held by its wall gland and its clips. The cold plate pipes end in brazed G 1/4
male ends 8 mm into the ports. The kit's HV+ / HV- leave it as 10 mm2
pigtails (~30 cm, PDK 205481 7.1.2, from the connection board in its
middle): our 16 mm2 DC cables meet them on a splice block screwed to the
plate's rear end, in the 17.5 mm before the rear wall (`HV splice block
(the kit's pigtails onto the DC cables)`, ESTIMATED), where the drawn
kit had a DC terminal block of its own. The kit's catalogue mass by
override, shared by volume. The right
kit is the left one's mirror image, as every mirrored part of the car: a
bought kit's chirality is not kept. The
motors are AMK's DD5-14-10-POW, whose encoder and parameters the AMK
firmware reads; the kit's older quad unit (241 x 339 x 183, 11 kg, 1.6 kg
lighter) is no longer in AMK's 2023 kit list. The 7 kg allowance was 5.6 kg
short.

**Where:** EV 4.4.1 wants every TS part inside the rollover protection
envelope and EV 4.4.2 every TS part under 350 mm inside an impact
structure. The sidepods are outside both; above the accumulator the bolted
harness struts, the rear top V's and the RPE's plane from the main hoop's
top to the rear structure leave no 131 mm box (the largest fit was 220 mm
long against 339). The one place inside both is the wedge under the
seat's 50 deg back: x 760-1138 (the seat's underside at x 760 is 227 mm
up; the main hoop's base at 1140), between the lower rails, z 72-212. The
two units lie there side by side (y +-8 to +-191), cold plates down, in a
welded 1.5 mm 5052 enclosure (`Inverter enclosure`: floor 2 mm, a flange and
a rib under the lid; 2 / 3 mm until the mass round), 20 mm ahead of them for the cold plates' coolant
elbows. Their CoG is at z ~140: the low place is also the right one for
the car's 270 mm target. Each unit drives the motors of its side (left unit:
FL and RL), so its phase leads run out of its own side.

**Mounting:** the enclosure's floor has four ears bolted (M6) to 4 mm tabs
welded on the lower rails' tops at x 790 and 1105; each kit's cold plate
to the floor by eight M5 from below, into the plate's own tapped holes. **HV:** the TSAC's HV connector (left
wall, an Amphenol ePower-Lite 2-pole header with HVIL) takes its plug; two
Coroplast 9-2611 16 mm2 orange shielded cables run up to the TS junction
box over the TSAC (DC+ through the HVD, DC- through the officials' data
logger) and two back down through grommets in the firewall and the
enclosure's rear wall to the units' DC terminals (a 16 mm2 for 80 kW /
480 V = 167 A peak, 73 A at 35 kW): [the tractive system outside the
TSAC](#the-tractive-system-outside-the-tsac). **LV:** 24 V +-15 %, <= 0.5
A per channel (X08), from the LV plate.

**The TS bay closed to the cockpit (T 4.8):** the enclosure's lid is the
bay's top (1 mm Al lid under 1.5 mm FR4, 755-1171, obround cut-outs round
the main hoop's low V legs) and a front plate closes the bay from the floor
to the lid (0.5 Al + 1.5 FR4, bolted to the enclosure's front wall,
overlapped 3 mm by the lid), and beside the LV battery a skirt of the same
two layers hangs from the lid's left edge to the battery's feet, round the
SIS's rear diagonal where it crosses (lines from the battery's outboard
side passed under the lid's edge to the driver's elbows). Ahead of x 805
under the diagonal the cold plates' two hoses cross it: the app cuts a
round hole in each layer round each hose as it lays it, 0.5 mm all round
and a split silicone grommet's 1 mm more (`stage_systems.skirt_openings`,
in `car_joints`: the app lays those hoses up to 15 mm off their drawn
path, so a hole drawn beforehand missed them). Ahead of where the SIS
diagonal crosses the skirt's plane the band round it is a moulded
silicone grommet whose bore is the tube's own section (`Firewall grommet
(TS bay skirt, SIS diagonal)`, as the lid's round the hoop's legs), and
the skirt's front edge turns in over the front plate's face (a 2.5 mm
slit between the plate's edge, |y| 259, and the skirt let the battery's
lines out ahead of the plate). Everything in
the bay -- the units, the LV battery, the coolant pipes, the HV cables --
is behind two layers; what leaves it does so in glands in the front plate
or grommets in the firewall.

### Cooling: two circuits, a radiator in each sidepod

**The heat** (`fs_systems_calc.losses`, one endurance lap of the lap
model's 35 kW map): each motor's copper loss from AMK's data sheet (kt 0.26
Nm/A, 0.135 ohm terminal: 1.5 R I^2) plus an iron and friction loss
ASSUMED 400 W at the rated 12 000 rpm (~n^1.6; the rated point is then
94.7 %), each inverter channel at the data sheet's ~98 % plus 20 W:
**415 W mean (793 W peak) a motor, 241 W an inverter unit: 1.07 kW a
circuit, 2.1 kW the car** in endurance. The windings' thermal resistance
to the water, 0.175 K/W, is the data sheet's S1 (100 K at the 13.8 Nm
stall current).

**The topology:** one circuit a side, plain water (T 7.2.2): radiator ->
pump -> the side's inverter unit (the coldest water: AMK rate the unit at a
25 C flow and want its plate under 40 C) -> a Y -> the front and rear
motors in parallel -> back to the radiator's top tank; a 0.2 L header
tank on the SIS upper (the circuit's high point, its cap venting to a 0.5 L
catch can behind the firewall, T 7.2.6/7.2.8).

**The pump** (`fs_systems_calc.pump`): Davies Craig EBP40 24 V (9041: 37
L/min free, 0.85 bar shut-off; 0.57 kg) against the loop (1/2 in main run,
3/8 in to the motors; the cold plate's and the jackets' drops ASSUMED,
0.25 / 0.10 bar at their rated flows): **10.4 L/min**, 0.63 bar: the
inverter's 10 L/min and 5.2 L/min a motor (>= 4). The 24 V Pierburg CWA
pumps catalogued are 12 V.

**The radiator** (`fs_systems_calc.cooling_options`; no core in reach has a
catalogued heat rejection, so the core's conductance is a louvered-fin
core's, every constant stated: j 0.016, 900 m2/m3, a 0.3 ram ratio through
the sidepod's inlet): the sidepod is 172-177 mm wide inside, so Setrab's
catalogue STD 125 (193 across) does not fit, and the SLM 250-14 that does
(250 x 122 x 31) peaks at 44.9 C of water on a 30 C day. **A Setrab ProLine
STD core 240 long x 154 high x 50 deep** (inside the STD range's 210-280 x
154-294; the end tanks ESTIMATED 20 mm), vertical, its inlet the cut in the
sidepod's front cap, a San Ace 140 (9GV1424P1G001, 24 V, 55.2 W, 640 Pa)
on a CFRP shroud behind it:

| endurance, one circuit | water peak | inverter inlet | motor inlet | winding |
|---|---|---|---|---|
| 25 C day | 34.2 C | 33.7 | 34.2 | 108 |
| **30 C day** | **39.2 C** | **38.7** | **39.2** | **113** |
| 35 C day | 44.2 C | 43.7 | 44.2 | 118 |
| 30 C, no fan | 39.2 C | 38.7 | 39.2 | 113 |
| 30 C, half the ram air | 46.1 C | 45.4 | 46.0 | 120 |

On a 30 C day the motors run without derating (40 C flow, AMK) and the
windings 40 K under class F; the inverters see 38.7 C water against a 25 C
rating and a 40 C plate limit: they run near their limit, which their own
temperature derating covers; a 35 C day costs ~4 % motor torque (1 %/K over
40 C). The fan does nothing at endurance speeds; it is for the queue and
the pits (it holds 25 W/K standing). The ram ratio is the uncertain
number: half of it puts the water at 46 C. Fans in the car: TSAC 4 x 60 W +
radiators 2 x 55.2 W = 350 W rated against T 11.11.1's 500 W.

**Mounting:** the radiator's four lugs bolted (M6) through turned spacers
to tabs on the lower rail and the SIS upper; the shroud screwed into the
tanks, the fan through the shroud; the pump in a welded band bracket whose
foot is screwed to a tab on the SIS rear diagonal; the header tank on a
tab on the SIS upper; the catch can's bracket on a tab on the main hoop's
leg behind the firewall.

**The plumbing** (`plumbing`): every hose hollow (silicone, its wall),
drawn on from its barb's root, a worm-drive clamp on each end, each end
jointed to what its barb is on. Radiator (its welded 3/4 in outlet tail,
low on the bottom tank so the hose passes under the shroud) -> pump (the
EBP40's 20 mm spigots: these two lines are 3/4 in; `fs_systems_calc.pump`
still prices the main run as 1/2 in, so its 10.4 L/min is low) -> the
TS bay's upper bulkhead union (3/4 in tail, jam-nutted through the
enclosure's wall, its inner end the cold plate's pipe) -> the lower
union -> a 3/4 to 2 x 3/8 in tee -> each motor's jacket -> a 2 x 3/8 to
1/2 in return Y -> the radiator's top tank. **The motors' jackets**:
AMK leaves the jacket to the user; here it is the 1.5 mm annulus between
the motor and the sleeve (fs_corner.SHIELD_GAP), O-ring sealed, fed
through two G 1/8 ports in bosses on the end cap's inboard face
(`corner_mounting.PORT_*`: r 42, 70 and 110 deg, either side of the top),
each with a 3/8 in tail; supply into the front port, return from the rear.
The header tank's outlet feeds the radiator's outlet tank (1/4 in), its
overflow (a tail out of the neck's rear) the catch can's side inlet.

**The catch cans and the vents** (T 7.2.6, T 7.2.8, T 7.2.9; rows in
`stage_systems.catch_can_rows` and the `Zone T 7.2.8 catch cans` box of
`stage_systems.zones`):

- **Size**: the OBP can holds 0.5 L against the most its circuit can push
  into it, the coolant's expansion from 20 to 100 C (1.3 L x (998.2 /
  958.4 - 1) = 0.054 L), and T 7.2.6's 10 % of the circuit (0.13 L).
- **Place**: a `contained_in` row against a box from the firewall's rear
  face (the hoop's rear surface, the stand-off and both layers, x 1175.1)
  to 400 mm behind the frame, under the centre of Percy's shoulder circle (z
  493). Its inlet barb, the can's foremost point, stood 1.1 mm ahead of
  that face; the can moved 3 mm aft.
- **The vent hose** (`fs_systems.catch_can_vent`, `Catch can vent hose (1/4
  in silicone)`, a route): from the breather's barb up over the can, back
  to x 1300 beside the rear bay's second diagonal, clamped to it, down
  outboard of it to z 130, back over the hose to the rear motor (which
  holds y 318-336 at z 85-105 from x 1283 to 1345, where the first drop
  ran through it) to x 1365 and y 328, and straight down outboard of the
  rear lower rail through a hole in the undertray where its floor is flat
  (it steps from 5 to 10 mm thick at y 317.5, and `add_opening` cuts only
  through a wall with two flat faces: at y 317.4 the hole went 959 mm
  through the panel's ends) (`stage_systems.vent_openings`: an
  `add_opening` through the hose, round, 1 mm all round) to 0.5 mm under
  the undertray's underside (z 35.5; the chassis' bottom 42.3). The row
  checks its bore (6.35 mm, T 7.2.9's 3 mm), its end under the chassis,
  a `ray_cast` down from it meeting nothing, and one up from under its
  wall meeting the hose first: the first ray alone passed an end inside
  the undertray, since a ray starting in a solid does not see it.
- **At the tilt** (T 2.9.3's `vents` row, `fs_tilt.vents`, in
  `car_mass.json` `tilt_vents`): each vented volume's inside (the header
  tanks, the catch cans, the brake reservoirs) sampled as coaxial
  cylinders, tilted 60 deg plus the body's roll to either side, filled to
  its fill (the header tank to its cold line, half its body; the catch can
  to the 0.054 L it can receive, 10.8 %; a brake reservoir to its MAX
  line, 80 %): the vent must stand over the fluid's surface. The header
  tanks keep 22.3 mm, the catch cans 49.8, the brake reservoirs 4.0 (the
  cap's vent over the diaphragm, on its axis).

**Moulded where a straight hose has no room.** A 3/4 in Samco straight
hose bends no tighter than 77 mm; the runs between parts fixed to the car
(radiator to pump, pump to the enclosure's upper union, its lower union
to the tee) are 140-330 mm with an S or a U in them, so they are moulded
silicone hoses made to the route's shape (`moulded_type`: Viper
Performance's bespoke moulded hose, its bends no tighter than their
moulded 90 deg elbows' centreline radius, 18 mm for the 19 mm bore, off
their CLR table). The pump sits 30 mm further back and 15 lower than it
did (its axis z 95, the can 8 mm over the undertray), so the radiator's
low outlet reaches it in one gentle S (53 mm). The return Y stands level
with the radiator's inlet tail and in line with it: the 1/2 in return is
straight.

**The motors' hoses** are straight Samco 3/8 in (33 mm). Each ends on an
elbow in the motor's cap and has its last clip where the tail from there
to the elbow stays off the suspension over the travel and the lock
([the check](#the-hoses-over-the-suspensions-travel)). The front pair run
outboard of the radiator through two P-clips each on the shroud's outboard
wall, ahead out of the sidepod's inlet, and up to a clip each on a post
welded to the front hoop's leg, through an opening in the footwell's side
panel: the return's the higher (z 437), the supply's 31 mm under it. From
there the tails hang over the upper wishbone to the cap, the supply's
elbow up and aft in the rear port, the return's up in the front one. The
rear supply is clipped on the lower rail behind the bay's first post, its
elbow forward and down; the rear return's elbow points aft, its tail
climbs behind the rocker to a clip over the upper rail aft of it, and the
hose runs forward over the damper's reservoir (a second clip, 10 mm higher
than it was, off the damper body), outboard of the catch can and under its
guard into the sidepod. Its run comes into the strut's clip from
(1320, 393, 340) (`fs_systems.RETURN_DOWN`): at y 394 it touches T
2.1.3c's zone over the rear tyre. The tail lay free from the strut's
clip, and its lay flipped with the run: from y 390 down, or the point
lowered to z 325-334, it lay 10 mm into the rear ARB's drop link at full
bump (7 mm off it at 393).

**The tail's own clip is on the rear upper rail.** With the bar behind
the rear plane the drop link runs aft at y 333, z 368 from the rocker to
x 1744, and the old tail's loop behind the rocker stood in it. Round 20
clipped the tail on the main hoop brace's foot: 45 mm outside the RPE on
a brace (T 3.8.7), the tail 216 mm3 into T 2.1.3c's zone over the rear
tyre and 4.7 mm into the link near full droop. The clip is now on the
rail's upper outboard flank 65 mm ahead of its joint with the brace, an
8 mm weld-on post under the link (`fs_systems.RETURN_TAIL_CLIP`, the app's
site at (1646, 313, 356)): the tail loops from the cap's rear port aft
and up outboard of the rail and under the link to it, and the run leaves
it forward, up and inboard over the rail, square to the post, to the
strut's clip. Cut 274 mm (`TAIL_LEN`, its shortest run 261.5 at full
droop), the hose keeps 11.2 mm off the rear suspension over the travel
(the drop link, at full bump) and its 33 mm radius; T 3.8.7, T 2.1.3c and
`coolant hoses off the suspension (design)` pass. The sites that did not
work, by the app's `route_report` over the rear heave against the whole
rear suspension: along the rear bay under the rocker (its tab and the
upper wishbone's rear tab leave 2-3.6 mm and no way between them);
beside the rail under the link, where a post square to the rail turns
the run up outboard into the link (3 mm off it) or the app finds no
place for a clip; and with the clip turned further up, where the tail
folds at full bump.

**The clips are the app's** (`fs_clips.place_routes`, in `car_joints`):
`plumbing()` names each hose's clip sites (on the shroud's wall and beside
the front hoop's leg, beside the rear bay's rails), one `route_clip_sites`
along the built hose
at a 20 mm spacing gives every place a clip holds it, and `clip_route`
places a 16.5 mm P-clip at each site (the named point when the app holds
it there, else its nearest place within 40 mm, the tail cut that much
longer or shorter) -- seated on the shroud, or on a welded stand-off by
the rails and the hoop. A site beside a tube says which way its clip's ear
goes (`EAR_TO`: the front return's post met the supply's hose with it the
other way). The run is laid for the clips: stops on the smooth curve
through the sites at 30, 75 and 140 mm, so that it passes each site
straight and square to its post (a P-clip's bore takes 5 degrees), dropped
once the clips hold it. **Each motor hose is one route**:
from the tee (or to the Y) through its clips to the cap's fitting, taut
through the points it is laid along (`TAIL_VIAS`), its tail from the clip
nearest the motor to the fitting a span stating its cut length
(`TAIL_LEN`, docs/assemblies/routing.md#flexible-routes): the rest of the
run keeps the length it solves to, and only the tail carries the length
the motor's travel needs. The app checks it over a motion study
(docs/assemblies/routing.md#over-a-motion): the suspension placed flexible
in the car, a study per rack position (either lock and straight ahead)
driving the lower wishbone over T 2.5.1's +-30 mm, nine samples each; the
tail ending on its fitting, which the motor carries
([what a motor carries](#how-the-car-is-put-together)), free from its
clip to the fitting (its via points are where it lies at static, not what
holds it) at its cut length. It must reach with 2 % to spare over the
shortest run keeping its 33 mm radius (the app's `reach_mm`), bend no
tighter than 33 mm, keep 10 mm off the wheel, and 5 off everything else
of the suspension.

#### The hoses over the suspension's travel

`coolant hoses off the suspension (design)` (`stage_systems.susp_clear`)
asks the app's `route_report` for each motor hose's clearance to the whole
of its suspension assembly at every pose of the motion above, and keeps
the car's default 5 mm. A pose the report does not measure fails the row.
It was added against the hoses as round 16 left them and failed all eight:
the front returns 8.7 mm into the suspension at the worst pose, the rear
returns 5.3 (the upper wishbone at full bump and the rocker at full
droop), the front supplies 2.7, the rear supplies 2.4 mm clear. The tails'
elbows, last clips and lengths were then searched together, off the
suspension's bodies at every pose, off each other and off the posts.

| hose (both sides alike) | before, mm | now, mm | nearest, where |
|---|---|---|---|
| to the front motor (supply) | -2.7 | 5.5 | the upper wishbone, an end of the travel, straight ahead |
| from the front motor (return) | -8.7 | 10.4 | the upper wishbone, the travel's other end, straight ahead |
| to the rear motor (supply) | 2.4 | 10.0 | the upper wishbone, an end of the travel |
| from the rear motor (return) | -5.3 | 7.0 (round 20: -4.7, the drop link moved aft) | the rear ARB's drop link, full droop |

Not measured by it: the brake hoses and the motors' phase leads against
the suspension (their rows read the wheel), and the hoses' sag.

The harness round's tries for the front tails,
before the sidepod moved (`scratch/fs_ev/friction-harness.md`):

- **clipped along the upper wishbone** (a clip on its rear or front leg
  15-45 % out, or a fin on the footwell's post inboard of the port): the
  180-235 mm free tail sees the port's +-45 mm at lock as a 45-55 mm
  change of its shortest run; cut to reach, it bends on 9-17 mm at the
  short poses. The port's distance from the kingpin (109 mm: the cap is
  100 mm inboard of it) is what moves it, and no place on the cap is
  nearer;
- **cut to length, the sidepod as it was**: the length had nowhere to lie
  (into the radiator, or bowed into the wall).

### The plain water's cover (T 7.2.3)

T 7.2.3: "Cooling systems using plain water (except outboard wheel motors
and their cooling hoses) must have a heat resistant (Permanently rated for
at least 100 °C), rigid and securely mounted cover which covers any part
of the tallest driver below a plane 100 mm above the bottom of the
helmet." Checked by the app's lines
([lines of sight and envelopes](#lines-of-sight-and-envelopes)): from the
radiators, the pumps, the header tanks, the catch cans, the fittings in
the hoses and every hose but the motors' (the rule's exception) to the
tallest driver's body under that plane, against the TS firewalls and the
covers below (`fs_sight.WATER_COVERS`), each counted only with its
rating recorded on its part (`service_max_c`: the aluminium 100 C, the FR-4
130 C, the silicone 200 C, the cover panels', sidepods' and cockpit
surround's layup 100 C). On the built car **it passes**: no line from
any of the 28 sources reaches the driver (5 262 025 lines; before the
trims 114 467 of the same lines did, from 26 of them). What closed it, in the order
of the lines each took: the cut-outs' trims, the closing plate's wing
ahead of the sidepod, the tubes' sleeves and seals at the shrouds, and
the openings one sheet's notch had cut in its neighbours.

- **Edge trims** (`fs_systems.edge_trims`, `Coolant cover edge trims
  (silicone)`, a body per cut-out): each of the shield wall's cut-outs
  that closes round a part passing it is filled with silicone cast in
  place (DOWSIL 736 RTV: 260 C continuous, `service_max_c` 200) round
  that part's own solid and bonded to the cut-out's edges (a `bond`
  joint to the wall: unjoined, the attachment check read them floating),
  over the cut-outs of what passes alone (filled corner to corner, a
  cut-out that had taken in a screw's hole took the screw in). A bolt that
  runs in a spacer or a foot leaves the trim cast on that: cut for the
  bolt's washer too, it stood 1 mm off the spacer all round. A wall's own
  cut-out is not widened for the trim of the wall beside it.
  The inverter hoses' shrouds have them too, where their front, rear and
  top close round the frame's lower rail and the SIS rear diagonal (the
  ground stud's tab stands clear of the rear face: it is on the left
  only, and its notch left the right's mirrored trim in the right's
  sheet). A frame tube is no cover, and the diagonal crosses
  the shroud's corner: a silicone sleeve on it between the front and the
  top (`SLEEVE_T`) closes what came in through its section. The catch
  cans' guards have one, the closing plate a strip along its edge by the
  side panel, the header tanks' bolts a seal in their holes. The lid has
  none: its cut-outs are round the cockpit surround's and the sidepods'
  screws, which other stages make. No clip
  stands in a trim (`no_clip_points`, the trim's half-diagonal and 12 mm:
  the brake line's P-clip, its stand-off and screw, were placed on the
  frame's tube where the line crosses the wall, inside the trim cast before
  the clips are found; `fs_clips` passes those sites over). Both
  shrouds' fronts turn back to the plate at |y| 245
  (`SHROUD_RETURN_Y`; the right's inner face notched for it).
- **The coolant shield** (`fs_systems.coolant_shield`, one part a side):
  1 mm 5052-H32, bent and riveted. Its wall stands on the faces of tabs on
  the SIS upper and, on 6061 spacers, the SIS rear diagonal (5 a side, M5
  8.8), 1 mm off them, from under the sidepod's front (x 375) to the main
  hoop's rear face; its lid lies under the sidepod's top from the front
  hoop to the main hoop, holed round the cockpit surround's tabs, screws
  and weld nuts and the sidepods' top screws; at the elbow (x 560-830),
  where the driver's arm reaches |y| 298 over the SIS upper, the wall
  stops at z 335 and a recess (a ledge out to y 305, a wall there up to
  the lid, its two ends) keeps the arm outside it; ahead of the wall a
  strip over the side panel's top and a closing plate at x 186 from the
  side panel out to y 350 (z 90 to 370, `SHIELD["wing"]`; y 305 above and
  below), a silicone bead on its outer edge: the radiators saw the
  driver's feet past its edge and through the side panel's openings for
  the suspension. It shades the sidepod's inlet by 45 mm of its inner
  side, which the cooling numbers do not know (they take the inlet's
  area); the suspension stays 45 mm off it. The pump, the radiator and the header tank stand outboard of
  it: the pump's foot 18 mm (was 6), the header tank's plate on the
  shield's outer face, both through cut-outs that close round them; every
  tab, foot and tube that crosses it passes through such a cut-out
  (`fs_systems._sheet_cutouts`). The right shield is the left's mirror,
  and the left duct's two harness clips pass the wall on the left only: on
  the right the two openings have blanking plates bonded over them
  (`Coolant shield blanking plates (right)`). The lid reaches the wall all
  along (`by_outline`): one cut-out merged round everything near its inner
  edge had taken 27 mm off it.
- **The inverter hoses' shrouds**: the hoses leave the sidepod through an
  opening in the shield into a 1 mm channel (front, rear and top faces,
  its flanges on the shield) to the TS bay; on the left the bay's skirt
  closes it, on the right (no skirt) its own inner face up past the TS
  bay lid, the hoses through grommeted holes. Its edges stand 0.1 mm off
  the shield's wall and the wall's opening starts 6 mm behind its front:
  at 0.5 and 1 mm lines ran round the edge. The right inner face starts
  at the top's level, fitted to the SIS diagonal.
- **A sheet's notch is cut from that sheet alone** (`stage_systems`'s
  plate, `cuts`): it was an extrusion that cut every body its part had by
  then, so the right inner face's slotted the shroud's front 2 mm wide
  over its whole height (half of what T 7.2.3 had left), the top's
  slotted it too, and the wall's at a duct clip the ledge over it.
- **The catch cans' guards**: a 1 mm plate on a tab on each main hoop leg's
  rear face, in the hoop's plane ahead of the catch can (moved 10 mm
  aft for it, and 3 more so its inlet barb is behind the firewall's rear
  face, T 7.2.8), trimmed round the can's tab and the rear bay's tubes,
  the overflow hose through a grommet of 16 mm bore.
- **The footwell's side and slant panels and the side panel behind the
  front hoop** (`fs_bodywork.COOLANT_COVER_PANELS`) are the cover ahead
  of the shield: the radiators see the driver's feet through the sidepod
  inlet and those panels. Their layup is specified for it: a 120 C-cure
  prepreg (Tg >= 120 C) on Rohacell IG-F (processed at up to 180 C),
  ASSUMED from the makers' classes, to confirm on the chosen prepreg's
  sheet. Aluminium there instead was tried in the rays (a plate across
  the sidepod's inlet at the front hoop: 30 % of the inlet's width) and
  left out for the cooling.
- **The rays**: 0 of 1 148 736 lines reach the driver (465 015 of 659 184
  before, without the radiators); tried first in the rays alone
  (`scratch/fs_ev/sysround/water_try.py`): a cover on the frame's side
  left the arms over the SIS uppers and the inverter hoses' runs, the
  lid's inner edge 2 mm short of the wall let lines through at the
  corner, and the right side's open TS bay let the hoses be seen under
  the lid's edge.

### The LV system

24 V, because the AMK logic (X08, 24 V +-15 %) and the TSAC's four San Ace
9HV fans are 24 V parts. **The load** (`fs_systems_calc.lv_budget`): 525 W
driving (TSAC fans 240, radiator fans 110, pumps 77, inverter logic 48, AIRs
18, the rest 32), 131 W standing with the TS on; endurance (1330 s) plus 15
minutes standing is 227 Wh. **A battery, not a DC-DC from the TS:** a TS-fed
DC-DC would draw 0.21 kWh in endurance from the energy the officials'
logger counts (+7 % on the 3.0 kWh scored); the battery carries it for ~2
kg more of cells. **8s5p of A123 ANR26650M1B LiFePO4** (26.4 V, 330 Wh,
3.04 kg of cells, 260 A continuous against a 22 A peak; LFP is outside T
11.7.7's BMS requirements): 69 % depth of discharge at the end of
endurance. Four slices of 2 x 5 cells, axes fore-aft, in a welded 2 mm
case (56 x 268 x 134 mm) in the TS bay's left side (behind the bay's
firewall, T 4.8.1; inside the RPE, T 11.7.2), on two feet bolted to tabs on
the left lower rail; the main fuse in its case (T 11.7.6).

**The LV electronics** on a 2 mm plate over the bay's lid, under the seat's
back (cockpit side: LV parts need no firewall), on four spacers through
the lid: the VCU (AEM VCU200, 30-8000, 210 x 137.5 x 37.2), a 24-12 V
DC-DC for the VCU and the dash (both 9-16 V), the fuse and relay box, the
BSPD (standalone board, T 11.6) and the shutdown-circuit board in printed
housings, the inertia switch (Sensata's resettable crash sensor, T 11.5).
The AMS master and the IMD (Bender IR155-3204) stay in the TSAC's bay where
the accumulator put them.

### Shutdown circuit and the rules' positions

| part | what | where | rule, checked as |
|---|---|---|---|
| LVMS, TSMS | 2 x HELLA 6EK 002 843-052 (removable red key) on a 3 mm panel; two TSMPs (red) and GND (black) beside them under a hinged PETG hood (EV 4.7) | right side behind the main hoop and the firewall, the panel on two tabs inboard of the rear upper rail (its TSMPs inside the RPE), centres z 475 | T 11.2.2: zone requirement (>= 0.8 x 493 = 394, near the hoop); EV 4.7.1: `fs_hv` |
| side shutdown buttons | Eaton M22-PVT45P-MPI (45 mm) on a panel each side | the V in the main hoop's plane, behind its legs, z 700 | T 11.4.3: zone requirement (behind the hoop, head +-150) |
| cockpit shutdown button | Eaton M22-PV (38 mm) | switch panel on the front hoop's right leg, beside the wheel's right grip, facing the driver | T 11.4.4: zone requirement; `fs_cockpit.check` (unobstructed at any wheel angle, in reach) |
| TS on button; RTDS | Eaton M22 family; Moflash AE20M (95 dB at 1 m) | the same panel; the sounder in the dash cowl's left cheek | EV 4.11: listed; EV 4.12.2: the level at 2 m (`fs_systems.rtds_level`) |
| AMS, IMD, TS-off lights | Eaton M22-L pilot lights | on the dash cowl's top, beside the display (AMS, IMD left; TS off right) | EV 5.8.12, 6.3.8, 4.10.10: lines of sight ([the outside](#the-outside-what-is-seen-marked-and-shaped)) |
| ready-to-drive button | APEM IZM 16 mm | the steering wheel | EV 4.11.4: listed |
| TSAL | a printed PETG core in two halves, a 33 mm polycarbonate ring lens, LED strip | one ring lamp round the frame's post under the middle of the main hoop's top, its lens 42.5-52.5 mm under the top's axis | EV 4.10.1; EV 4.10.7: zone requirement and the RPE, height and helmet by numbers; EV 4.10.8: the app's lines per direction ([the TSAL](#the-tsal-and-ev-4108s-reading)) |
| brake light | HELLA 2DA 980 887-411 (24 V), 283 x 25 x 11 | rear top member's centre, z 254-284 | T 6.3.3: zone requirement (centred on the centre line, its ends within 150 mm of it: "approximately on the centreline" places the lamp and does not bound its length); T 6.3.2: lines of sight |
| inertia switch, BSPD, IMD | (above) | LV plate; TSAC | T 11.5, T 11.6.9 (not in the TSAC), EV 6.3: listed |

A rain light is not an FS rule (it is FSAE's); none is fitted.

### The driverless hardware

The car races driverless, so it carries the autonomous system T 14.1.1
asks of a car in autonomous mode (FS Rules 2027, each clause read
plainly). `fs_dv.design` adds it to the systems as the group `Driverless
system` (folder `driverless (AS)`); `fs_dv.report` answers what the
layout settles, the app the rest.

| part | what | where | rule, checked as |
|---|---|---|---|
| camera | Stereolabs ZED 2i (stereo, 120 mm baseline, 110 x 70 deg; 175 x 30 x 43 mm, 166 g, the datasheet's), on a 6061 angle on a tab welded to the front of the hoop plane's left crosspiece | ahead of the hoop, centre y +45, its underside z 1030, its top under the TSAL's lens | T 11.12.3: `contained_in` the surface envelope |
| side ASSIs | printed PETG foot and cap, a 56 mm polycarbonate tube lens 40 tall (blue and yellow LEDs inside), on a 6061 angle hung from a tab on each of the main hoop's top stays | behind the hoop, under the stay (x 1320, shelf z 720, the cap's top 769): on the stay it stood outside the surface envelope (T 11.12.3), further back in the rear wing's main element, and at z 800 the hoop's brace ran across it in side view | T 14.9.1 (three, `fs_dv.report`); T 14.9.2: zone requirement (behind the hoop, z 600 to the hoop's top -160); T 11.10.1: 22.4 cm2 lit each (diameter x height) |
| rear ASSI | the same lamp with a 30 mm lens (16.8 cm2: the surface envelope falls towards the rear, and at 40 its cap stood 15 mm out) on a 4 mm plate on two tabs on the rear top cross, between the harness V's feet | the centreline behind the rear axle, 80 mm ahead of the frame's rear, standing up through an opening in the TS cover (the systems' snapshot asks it of the bodywork), shelf z 381 (the lens 102 mm over the brake light's top): on the rear top itself it stood outside the surface envelope, which ends at that member's height | T 14.9.2: zone requirement (centreline, within 250 mm of the frame's rear, from the brake light +100 up); T 11.10.1 |
| RES vehicle module | the Event Handbook's standard RES, bought; envelope 40 x 120 x 80 and 350 g ESTIMATED (the handbook gives none), a passive 868 MHz whip 90 mm | on the main hoop's left V behind the hoop, z 790-870 (under the roll bar padding on the V, from z 912), the antenna up to z 960 | T 14.3.1: fitted (`fs_dv.report`); T 11.12.3: `contained_in`; T 11.12.4: the antenna inside the envelope, no exemption used |

Every part is on a weld-on tab (`fs_systems.tab`) or a part that is, has
its source, and is in `check_attachment`'s graph; T 14.9.3 (an ASSI seen
from 1.6 m) is not checked yet: the TSAL's rays (`fs_sight`) would answer
it the same way.

No lidar: the nose's tip stands 15 mm behind the front wing's leading edge
with the impact attenuator under it, so in T 8.2.1a's box (the one other
place T 11.12.3 allows a sensor ahead of the front bulkhead) a lidar sits
under the nose with its upper beams on the shell, and on the nose's top it
is outside both regions. The camera also reads the cones' colours, which a
lidar reads only from their stripes' intensity.

**Not built, and why** (their rows say "not checked: ...", none passes):

- **Steering actuator** (T 14.6). The space is there: a motor and gearhead
  of 44 x 135 mm (maxon EC-i 40 with a GP 42 C, about 0.75 kg) parallel to
  the pinion's axis 65 mm ahead of it, its foot on the rack's strip, clashes
  with nothing and stands 51 mm from the driver (a probe in `Car with
  driver`, `interference` both ways). What it would drive is not: the
  pinion shaft runs inside its housing from the lower U-joint to the
  rack, so there is no shaft for a belt's pulley. Beside the upper column
  it meets the display or the driver; beside the intermediate shaft it
  stands 1 mm from the driver's shins. Building it is a change to the
  pinion's housing (a pulley stage under the lower U-joint) in
  `stage_controls`, not a part added beside it.
- **EBS** (T 15). Two air tanks of 60 x 220 mm fit behind the main hoop
  over the accumulator (axes along x at y +-70, z 580, x 1180-1400: no
  clash, 170 mm from the driver, under the main hoop's braces, so inside
  the RPE as T 15.1.2 asks), but the actuator is a change to the brake
  system (a cylinder on the brake pedal, which T 15.3.4 lets stand outside
  the RPE, or a pneumatic-to-hydraulic unit in both circuits), and tanks
  without it would only add mass.
- **ASMS** (T 14.5): it belongs on the master switch panel beside the
  TSMS and LVMS (T 11.2); the panel holds two.

### Dash and driver controls

- **The dash** (`fs_cockpit`: the geometry and its checks; built in
  `fs_systems.dash`). The front hoop is the line the driver looks over: a
  dash standing above it hides the track. It stood 80 mm over the hoop's
  top on the centre line (`cockpit_before_*.png`). Now, behind the hoop's
  top bar, a **CFRP cowl** (1.2 mm, a 3-ply layup: its top, cheeks, rear
  lip and front flange one moulding) whose top is 2.5 mm under the hoop's
  top, its cheeks down to z 470 inside the hoop's legs; under it the
  **AiM display on a machined 6061 angle bracket** (a flange on two tabs
  under the top bar, through the cowl's flange; a web at the display's
  angle, the display on 4 mm spacers), **tilted 22 deg back so its screen
  faces the driver's eye**; on the cowl's top the **AMS and IMD lamps
  (left) and the TS-off lamp (right)**, beside the display so their
  bodies hide none of it, seen from the seat and from outside over the
  cockpit opening (EV 5.8.12, EV 6.3.8: "from inside and outside the
  cockpit"; EV 4.10.10); the ready-to-drive sounder in the cowl's left
  cheek. The **cockpit shutdown button and TS on** are on a 3 mm 6061
  panel on a tab on the hoop's right leg under its knee, facing the
  driver, inboard of the tube and outboard of the cowl: no plate standing
  out beside the frame.
- **The checks** (`fs_cockpit.check`, the generator's side-view lines
  from the eye; `systems.json` `cockpit`; the eye ASSUMED 90 mm ahead of
  the helmet's centre and 8 mm under it): the line over the hoop's top
  sees the track from 2640 mm ahead of the front axle (12.5 deg
  down; the nose is under it); every dash part is under that line
  (6.5 mm at the least: the dash hides nothing the hoop does not);
  every screen corner is seen over the wheel's D plate, grips and knob
  straight ahead (8.6 mm in the wheel's plane at the least) and
  under the cowl's lip; the shutdown button (38 mm, T 11.4.4's >= 24) is
  seen 169 mm from the wheel's axis in its plane, outside the 145 mm
  any part of the wheel sweeps, so no wheel angle hides it, 229 mm
  from the right grip (a forearm's reach); every dash part is 51 mm
  over T 4.2's template (its top z 418.7). T 2.8.6 / T 2.8.8 (the wheel
  within 250 mm of the hoop, its top under the hoop's) are unchanged; the
  cowl's rear lip is 70 mm ahead of the wheel's swept front.
- **The lamps' backs** (`fs_shapes.contact_block`): Eaton's M22 element as
  drawn, a 12 mm black housing with its stepped terminal block, two
  terminal screws and the colour band (green NO, red NC, the LED's
  colour), not a white box.
- **Steering wheel** (`fs_wheel`; [the realism round](#parts-that-look-like-the-real-thing)):
  the D plate and grips, six buttons (ready-to-drive among them), the
  drive-mode rotary, two paddles, its connector and coiled lead.
- **Quick release:** XAP ME0001 (3-point, 7075, dia 64 x 57.7, 115 g),
  bought, drawn as its flange, body, release collar and splined boss, its
  three M6 through the wheel's plate.
- **Accelerator pedal** (it was three bodies in the pedal box): its own
  machined 7075 part on the pedal box's pivot shaft, a stop block on the
  tray; **APPS:** two Variohm Euro-XPD-2832-836-214-911-00 (Hall,
  redundant opposite-slope outputs, T 11.8.5/6) on a welded bracket on the
  tray, one on the pivot's axis, one on a link; two return springs on
  the stop post ahead of the arm (T 11.8.4,
  [cov2](#the-rules-the-cov2-round-added)). **BSE:** two TE XPM10 pressure sensors in a
  machined manifold on the tray, one per circuit (T 11.6.5: the BSPD's
  sensor among them).

### The harness

Swept paths at their real sections (`fs_systems_calc.CABLE`), the masses
by the metre: the HV DC pair (Coroplast 9-2611 16 mm2, 10.2 mm), the
phase cables, the hoses. **The phase cables** are three LAPP OLFLEX HV EV
T6 FHLR2GCB2G 1x4 mm2 single cores a motor (550000000806: OD 5.4, 85
kg/km, 4 x OD fixed, LAPP's data sheet), laid as a trefoil 11.6 mm across;
where they move with the corner a core bends no tighter than 8 x its OD
(43.2 mm: Coroplast's FHLR2GCB2G sheets' factor for unfixed laying, on
LAPP's OD). They replace the "AMK motor cable 3 x 4 mm2, 13 mm"
estimate; the motor's M20 gland closes on the trefoil.

**The LV loom** (`fs_loom.py`) is TWO routes of the car, each a tree
(docs/assemblies/routing.md#branching), joined by a bulkhead connector
in the firewall (`fs_loom.BH_PART`: a Deutsch HD34-24-31PE jam-nut
receptacle through both layers, its HD36-24-31SE plug on the driver's
side; T 4.8.2: a sleeve's inside through a grommet was a line of sight
from the TS side). `LV harness`, the driver's side: from the LV plate
(the VCU's two connectors and the fuse block) up to a junction over the
VCU's plugs, forward along the right of the cockpit to a junction behind
the dash (the AiM's plug; along the bulkhead's upper support to the
APPS), and back to the connector's plug. `LV harness (TS side)`: from the
receptacle's wire end to a junction that sends it aft to the
brake light, up through the TS cover to the master switches (and on up
the hoop to the TSAL) and across the firewall's TS face to the TSAC's LV
connector. A circuit that crosses the firewall is a wire on each side,
to and from the connector (19 of them; the LVMS's two lines on two
size-16 contacts each, 13 A a contact, paralleled in the backshells).
The receptacle's aluminium shell is grounded through its flange and jam
nut, clamped bare on the firewall's aluminium layer (EV 3.1.4,
`fs_hv.GROUND_PATHS`), and EV 4.10.9 traces the lamp's lines through
its pins to where they start (`fs_cov2`).
Its wire list is the car's circuits, a gauge per circuit
(FLRY-B: 0.35 mm2 sensors, 0.5 CAN, status, the shutdown circuit and
the lamps (0.75 until cov2: the plate's legs had no bend left for the
BOTS's and the junction box's lines), 0.75 the display's and the junction
box's supplies, 1.5 the TSAC's 24 V (its fans' 10 A; 2.5 until cov2),
2.5 the LV master switch's run), each its own colour (`fs_loom.COLOUR`,
base/stripe in DIN 72551's letters: red a battery supply, brown a ground
with its supply's stripe, pink a sensor's 5 V, white a sensor's signal,
yellow CAN high and green CAN low as SAE J1939-11 has them, violet the
shutdown circuit, blue a status line, black a lamp's; none orange, T
11.1.6, which the shutdown circuit's were until round 26), in a
DR-25-TW sleeve; the app sizes each branch as the bundle of the wires
through it, holds it to the sleeve's 6 x bend, weighs its copper and
sleeve, and cuts each wire to its path plus the length inside its
connectors (`car.json` `systems.routes`, the route's `wires`; the app's
`export_route_cut_list` in `car_joints`: `scratch/fs_ev/lv_loom_cut_list.csv`
and `lv_loom_ts_cut_list.csv`). Its polyline's
corners are SOFT via points (docs/assemblies/routing.md#soft-via-points,
`fs_loom.SOFT_*`).

**It is held** by P-clips (HellermannTyton ALU series, a millimetre over
each branch's bundle) and the firewall's connector, **where the app finds
them** (`fs_clips.place_routes`, in `car_joints`;
docs/assemblies/routing.md#clip-sites): `route_clip_sites` on the built
frame, the firewall's TS face and the pedal box, once per clip size the
branches take, at 95 % of the loom's 400 mm spacing (a clip placed
solves the run again, and a span chosen at the limit came back a hair
over), and `clip_route` at each support's site -- seated on a panel, or
on a stand-off: a steel post welded to the tube with a cap tapped M5
(blind) under the clip's ear (a loom up to 95 mm off a tube, as the fins
it stood on before), or an aluminium block drilled through a panel, the
clip's ear bolted through it with a nut behind. Each is tried with its
ear either side of the run, at the window's other sites and on the other
bodies at a place before it is given up (a cap may meet what lies beside
it on one side; on the firewall, no M5 reaches through the skins and what
lies behind), and a stretch
still over the spacing gets a clip on itself, the closer search's place
that splits it most evenly. No clip stands on the rear top cross or the
rear upper rails (`fs_systems.NO_CLIP_MEMBERS`: beside the rear anti-roll
bar, under the TS cover), none within 60 mm of a breakout (held there, it
pins where the branches part and each kinks into it) or nearer a
corner's via point than the straight the loom needs to turn it on its
largest bend (58 mm: half a clip's width and 58 x tan(half the turn);
nearer, the clip and the corner kinked it between them).
Each clip, its spacer and its bolt are checked against what lies about
them (the frame, the firewall's two sheets, the pedal box, the TS ducts,
the floor closeout, the seat and the clips placed within 150 mm:
`fs_clips.AROUND`), and
taken back when they meet one: `clip_route` judges a site, not the
spacer's way there, and a stand-off from a tube behind the firewall
crossed both its sheets (docs/assemblies/routing.md#known-limits). Only
a welded stand-off's foot may dip into its own tube, up to 1 mm3 (it
leans with the line: the edge under the weld, as `stage_car_checks`
DESIGNED reads it). What can be told before a clip is placed is told
first, since a placement is a route solve and the car's (4-13 s) and
one taken back is lost: the spacer's way is cast along six rays
(`spacer_way`; one crossing the TS duct refuses the site), and the
bolt's axis through a panel is read off one `ray_cast` from where the
bolt would bear (`bolt_axis`): where the panels it clamps end, a body
within an M5's 50 mm beyond (a frame tube under the pedal box's tray,
the seat behind the firewall) would be taken into the stack, so the
bolt goes in from behind -- its head on the panel's far face, the nut on
the clip's ear -- when the gap holds a screw and a nut, and the site is
refused when it does not. Otherwise a nut and washer behind, else the
nut alone, else the last layer tapped when it is 5 mm or more. Each is
still checked placed, as above; a pair the meshes already prove apart
(their distance past both deflections) is not asked exactly, and each
placement's pairs go to `interference` as one list (`pairs`), the meshes
first and the exact answer for what they leave, not a call a pair
(`fs_clips._overlaps`; a body this car lacks is found once and left out,
`ABSENT`): the clips' step 128 -> 95 s wall, 217 -> 187 s of the app's
CPU (load 11 then, 7 now). `car.json` `build.systems.clips` lists each clip,
its stand-off and fastener, the supports no made part holds (each with
every site tried and why it was refused) and each route's checks after.
**On the coolant shield** (1 mm sheet, the radiator's fan close behind
it: no nut) the mount is an internally threaded weld stud, DIN EN ISO
13918 type IT, M5, AlMg3, 10-40 mm (OBO 4 IM 5 x 7 x L, `fs_clips.STUD`;
`vendor/obo_iso13918_it`), capacitor-discharge welded to the sheet, the
clip's ear screwed into it: the thread holds 1.8 kN, a clip 12 N at 20 g,
and the clip is grounded through the shield beside the phase cables (EV
3.1.4), which an adhesive-bonded stand-off is not. On the firewall's
driver side the clip is bolted through both sheets on a block up to 36 mm
(what an M5 x 50 leaves), its nut on the aluminium. A clip that overlaps
its own loom, where another branch fans out beside it, is taken back too.

A support whose window holds no site is read again once every clip stands
(`settle`): the search's windows hold each breakout at half the spacing
([a known limit](../../docs/assemblies/routing.md#known-limits)), closer
than the loom asks. It is listed `held_by_neighbours` only where the
route's own `clip_spacing` passes at 400 mm, else `unsupported`. The
branch between two breakouts 122 mm apart behind the firewall can hold no
clip (none goes within 60 mm of either); the supports either side of it
take sites that keep the spacing across it (`near_breakouts`).

**Its bends** (`bend_radius`, every branch at 6 x its bundle) do not all
pass: five branches of the cockpit's loom (at the VCUs, the plate, dash
and pedal junctions and the APPS: 24-35 mm against 37-51) and three of the
TS side's (29-36 against 35-70) are taut between ends too close for it,
and each loom keeps under its 5 mm of one body (the seat 3.5 mm, the frame
2.2). `car.json` `build.systems.clips.routes` states them; no rule's row
reads them. What was moved for them: the VCU 14 mm forward on its plate (x 936; the plate's
front edge and its front spacer 4 mm forward with it), its legs turning up off the plugs to the
plate junction over them (they faced the firewall 53 mm away: 25 mm bends
against 41-47); the plate junction inboard and the trunk through it
straight back along the car to the firewall's connector, in line with it, 47 mm ahead of the VCU's plugs (its legs come up either side of the connector's plug and forward into it: over the plugs they turned into the plug's body); the dash
junction 25 mm inboard of the switch panel, the display the trunk's
continuation through it (the pedals' branch leaves it); the firewall
junction 65 mm behind the receptacle's wire end; the
switch junction inboard, under the master switches, so the loom climbs
through the TS cover (a 14 mm grommeted pass, `body_passes`) and comes to
the switches' backs from inboard (from the hoop's side it had to turn
back on itself); the brake light's lead out of its lamp's end, the loom
coming to it level, over the rear diagonal (it was entered from above
beside the last corner, 7 mm); the TSAC's DT06-12SA plug with Deutsch's
90 deg backshell (1011-248-1205, Del City's listing for the 12-way plug),
the loom leaving it upward (straight out, a 54 mm bend needed 54 mm the
rear bay's diagonal did not leave). The trunk forward stays outboard of
the seat's sides (|y| 229, to z 300 from x 280 to 846) and crosses over
them at x 300 (the seat's front), under the TS duct and
inboard of its drop down the front hoop. 

**The front phase cables** leave the TS bay through glands in its front
plate into **a firewalled duct** along the cockpit's sides under the SIS
uppers and down the front hoop's legs to the footwell (x 55): a square
channel of 0.5 mm 5052 (24 mm inside) inside a 1.5 mm FR4 channel, closed
all round, its corners on a 30 mm radius (the trefoil's fixed bend is
21.6), its foot bonded to the front plate and its aluminium grounded
through it (T 4.8.1, T 4.8.7: the TS firewall's two layers
between the cables and the driver; outside the cockpit skin there is no
run: the sidepod is the radiator, its fan and the hoses, the undertray
leaves no gap under the floor). Two P-clips (40 mm) hold it to each SIS
upper. In the footwell **a cover of the same two layers** (124 x 58 x 46
mm, five sides, the side panel the sixth; the duct runs 10 mm into it)
takes the motor lead from the duct's mouth to the side panel's grommeted
opening, the footwell's second post and diagonal through its top and
bottom in grommeted holes, clamped round the post: the lead's first 80 mm
are inside the RPE and were in the open. From the duct's end each motor's
lead is **the car's cable route** ("Phase cables front (motor lead)") to
its gland on the motor, free between them (through the footwell's side
panel in a 40 mm grommeted opening), cut to PHASE_FRONT_LEN (314 mm).
**The gland stands on a 90 deg M16 x 1.5 elbow and leaves forward**
(`fs_systems.GL_ELBOW`): straight out of the rear cover (inboard) it
pointed along its chord to the duct's end and folded (30.8 mm against
43.2 at every cut length from 250). Leaving forward the lead hangs in a
loop ahead of the motor that the lock and the travel open and close; laid
at static through one point outboard of the footwell cover's wall it
bends on ~45 mm. **At the round-24 lock it does not reach**: the lock
that swings the elbow's outlet outboard makes the lead come round it
(its shortest run keeping its bend 315-326 mm there, 229-237 at the other
poses), so at 314 it is 12 mm short and at 334 its slack straight ahead
folds it on 37 mm. Probed this round on the saved car (`route_report`
over the front heave with the rack held at either lock and straight
ahead, a clock angle and a duct direction a few minutes each): the elbow
turned 40 deg down in its port and the duct's last leg pointing a little
further forward and down passes the row (its shortest run 229.5-298 mm,
cut to 305, its tightest bend 46.4 mm, 15 mm off the brake hose), but
the dome then stands in the pushrod at static (97.8 mm3; forward it is
4.5 mm off it), and at 15-30 deg down it comes between 9 mm into the
front brake hose and 6 mm off it (10 asked); turned up, the upper wishbone is in the way; a shorter lead,
the gland pointing inboard (170-219 mm), folds on any slack. **Asked
against the corner's links too, the lead as built passes 6.4 mm into the
pushrod at some pose**, and each of the others asked (some twenty) 6-8 mm
into the pushrod, a wishbone or its tab: the solve over a motion
holds only the run's ends and does not steer the free run round the
links (the row asks the wheel and the other routes). Both are the next
round's: a lead that keeps its bend on a few mm of slack is the app's
(its route solve folds a span whose ends point near its chord however
small the slack), and the path past the pushrod is the corner's.

**Round 26's search** (the app's bow in place of the fold; the lead
unchanged in the car). With the duct's end, its direction, the elbow's turn
and stem and the cut length free, scored first by a model of the corner's
links over five rack positions by three travels, then by the app itself
(`set_route` and `route_report` on the saved car over five studies of the
heave at rack -lock .. +lock, about 6 s a try, some 400 tries):

- **No elbow behind the axis clears the links at half lock.** The gland
  sits 31.5 mm behind the motor's axis and the lock swings it from 33
  ahead of the pushrod to 95 behind it; at half lock (+-19 mm of rack) the
  elbow's outlet and dome pass within 0-2 mm of the pushrod or the upper
  wishbone's front leg at every turn of the elbow (a sweep of the rigid
  gland, 10 deg steps). Forward and up (20-40 deg) leaves 8 mm only with a
  10 mm stem, which an M16 elbow cannot be.
- **The motor a quarter turn round** (it bolts to the web by 4 x M4 on
  dia 80: the gland over the axis) and the lead out of the duct behind the
  front hoop's leg, its elbow aft and 34 deg down: the app's report passes
  at one point (379 mm, the bend 43.2 at its limit, 3.4 mm off the pushrod
  at the worst pose, 10.6 off the coolant tails), and 5-10 mm away in the
  duct's end or 20 mm in the cut length it runs 3-7 mm into the pushrod.
  The duct's last bend cannot be built there either: its axis would run
  through the hoop's leg.
- **A P-clip on the upper wishbone's rear leg** (the clip to the gland a
  span the steering changes by 12 mm, against 100 for the free lead) meets
  the front coolant hose, which crosses over that leg to the hoop.

So the lead is as it was and its row fails. What would settle it: the
front coolant tails and the lead laid together (the tail's clip on the
hoop moved so a clip on the wishbone has room), or a straight gland in a
motor turned a quarter round with a guide on the upright.

**The rear motor leads are the car's routes too** ("Phase cables rear
(motor lead)"). Inside the frame the lead is still a body, from the kit's
rear studs through the enclosure's rear wall and the firewall along the
rear bay's lower rail (its P-clip there), out through the bay's side
between its third diagonal and its third post and aft along the post's
outboard face into **a P-clip on a tab on that face**
(`fs_systems.REAR_LEAD_CLIP`): the tab's normal across the car, so the
clip's ear lies under the lead and its nut 20 mm aft of the post's axis,
clear of the tube (on a tab on the post's aft face the lead left the clip
straight at the gland and folded at any cut from 205). The clip is a
10 mm one whose liner grips the 11.6 mm trefoil, the body clamped in it.
From the clip's far end the route runs free to the gland, cut to
PHASE_REAR_LEN (184 mm: its shortest run ~175 over the travel). Each lead, front and
rear, is checked over the motion by `stage_systems.routes_over_motion` as
the hoses are (`systems.json` `phase_cables_over_motion`).

**EV 4.4.3's interlock along the TS wiring is in the lead's own bundle.**
Each lead outside the frame is a route of five wires: its three LAPP 1x4
cores (`lapp_hv_ev_t6_1x4`, 5.4 mm, its bend 8 x its OD) and the SDC pair
(FLRY-B 0.5) in an expandable braid (`hv_lead_braid`, ESTIMATED: 0.5 mm
wall, a ratio under the cores' own bend), so the app sizes the bundle
(12.1 mm), weighs its copper and cuts each wire to the lead's length.
Laid as a route of its own beside the lead (round 23) the pair crossed it
and left its path. That it opens before the lead or its gland fails (a
DT 2-way bridged at the gland end pulling apart first) is the
connector's and is not modelled; the interlock along a suspension member
is not modelled.

P-clips (HellermannTyton ALU series) on weld-on tabs and spacers hold the
duct to the SIS uppers and the rear runs to the lower rails. EV 4.4.3: the
length of each lead outboard of the frame against the straight line from
where it leaves (`systems.json` `ev_4_4_3`), and where each can reach when
it breaks (below).

### The tractive system outside the TSAC

(`fs_hv.py`.)

- **The connector and the fuse (EV 3.2.2).** TE's HVA280 on the TSAC is
  a 2.8 mm terminal system, 40 A at 85 C, and it sat under a 200 A
  Littelfuse L70QS200. The TS's parts are now rated at or over their
  fuse: the TSAC's connector is an **Amphenol ePower-Lite** 2-pole 5.7 mm
  RADSOK header and plug with HVIL (16 mm2: 100 A), and the main fuse is
  a **Littelfuse L70QS100** (100 A, 700 V DC, 50 kA DC): over the
  endurance map's 73 A, the 167 A of an 80 kW pull is 1.67 x its rating
  for ~4 s, where an aR fuse does not melt (its range starts at ~2 x). The
  walk (`fs_hv.rating_walk`, `systems.json` `hv.rating_walk`): fuse 100,
  AIRs 500, connector 100, cables 175 (Coroflex's 9-2611 16 mm2 curve at
  85 C ambient to its 180 C class), HVD 170, logger 500, busbars 250; the
  branches by their own fuse (the logger's sense, 1 A) or resistor (the
  TSMPs, the discharge, the precharge). The HVA280 under 200 A fails it:
  the negative control. The pack's short circuit (588 V over 140 x 6.5
  mOhm / 3: ~1.9 kA) is under the fuse's 50 kA (EV 3.2.3).
- **The TS junction box** sits over the TSAC's lid, above the TS cover,
  between the harness plane's bolted V legs and the main hoop's braces
  (x 1380-1570, |y| <= 105, z 384-476): 1.5 mm 5052 welded, a 2 mm lid on
  ten M5, on three tabs on the bolted V's front legs through the cover on
  spacers (it comes out with the struts the TSAC is lifted past). In it:
  - **the HVD** (EV 4.8): Amphenol's Excel|Mate **Mini MSD**, the shunt
    version (170 A, 1500 V DC, IP67, a two-stage lever with its HVIL, no
    tools), its receptacle (MINI MSD F 000 F) in the lid, its plug (M 000)
    on top, pulled straight up; in DC+. Its lowest point (the
    receptacle's studs) is 405 mm over the ground (350), the whole device
    46 mm inside the RPE, and from a hemisphere of hand positions 500 mm
    round its lever (a hand 40 mm thick) 36 of 61 reach it past the
    frame's tubes (the main hoop's braces hide the rest); its lift is
    clear. Nothing of the bodywork is over it (it stands on the TS cover's
    level).
    The lid is marked "HVD"; its dummy is Amphenol's dust cap C270006809,
    carried on the push bar ([team equipment](#team-equipment-t-13-ev-71-ev-81)).
  - **the officials' data logger** (EV 4.6; FSG's Data Logger
    Specification: 100 x 100 x 59 mm, ~800 g, an IVT-500 inside, only its
    two Dual Lock strips may hold it, in a TS enclosure): a volume kept
    for it, its mass carried, in DC- between the TSAC's plug and the
    inverters; its TS+ sense from the HVD's inverter-side stud through a
    1 A 1000 V DC fuse (EV 4.6.5).
  - **the discharge circuit** (EV 4.9, EV 6.1.5): an Arcol HS100 4K7 on
    the floor (its heatsink) and a normally closed contactor whose coil
    the SDC holds, on the inverter side of the HVD (it discharges with the
    HVD out), unfused. AMK's DC link is 300 uF for the four channels (PDK
    205481 6.3.1): to 60 V in 3.2 s (5 s); 73.6 W if it sat across 588 V
    for good, against the HS100's 100 W mounted.
  - **the TSMPs' resistors** (EV 4.7.6): two Arcol HS10 15K (10 W
    mounted; 5.8 W each with the TSMPs shorted), on the DC link's side.
  - **the TSAL's red detection board** (EV 4.10.4; the green detection is
    the AMS master's TS area in the TSAC, independent of it).
  The box's busbars and its inside wiring are not modelled. Its LV side
  is a 12-way Deutsch in its right wall on a branch of the loom
  ([cov2](#the-rules-the-cov2-round-added)).
- **The HV DC runs** (four Coroplast 9-2611 16 mm2, every corner on a 35.7
  mm former, below): from the TSAC's plug straight out, round in the window between the rear bay's post and its
  first diagonal and over the lid's edge into glands in the box's floor;
  back down diagonally over the lid to its front left corner, between it
  and the firewall, through the firewall and the enclosure's rear wall to
  the DC terminals. The **BSPD's current sensor** (LEM DHAB S/124, 75 A
  channel: 5 kW is 8.5 A at 588 V) is clipped round DC+ on its long
  straight over the lid (T 11.6.6, outside the TSAC: T 11.6.9); the
  **AMS's** is an Isabellenhuette IVT-S-300 in the
  TSAC's front bay (EV 5.8.3).
- **The probe** (EV 4.5.1, `fs_probe.py`): on the built car, a 6 mm x 100
  mm cylinder pushed along the six sides' normals, an axis every 3 mm, its
  100 mm counted from the box's own faces, at the inverter enclosure, the
  TS junction box and the TS measuring points behind their cover. A row
  each: nothing live met first. Its control is the same rays with the
  cover off, which must meet something live. It found the measuring
  points' backs open behind the master switch panel: each has a silicone
  boot now, from the panel over its nut to round the lead
  (`fs_hv.TSMP_BOOT`). The contacts inside bought connectors and the
  motors' terminals are not modelled, so not probed. **A TS cable through
  an enclosure's wall closes its hole** (`fs_probe.ENCLOSURES` `seals`):
  the rear motor leads leave the inverter enclosure's rear wall in
  grommeted holes 2 mm round them, and with AMK's kit the hole stands
  before its I2 module, which the probe reached through the lead as if
  the lead were not there; its insulation stops the probe as the shell
  does (an insulated cable is no live part, its conductor not probed).
- **The TSMPs** (EV 4.7): the master switch panel now hangs inboard of the
  rear upper rail on two tabs (outboard of the hoop's leg and the rail
  its sockets' collars stood 15-25 mm outside the RPE; a tab on the
  hoop's inboard side would cross the firewall), its foot over the TS
  cover; the two TSMPs red, the GND black (EV 4.7.8) with its lead to the
  panel; a printed PETG hood on a hinge pin over the three (EV 4.7.5);
  two LAPP OLFLEX HV EV T6 1x2.5 leads from the box's front wall over the
  cover to the sockets.
- **Cell temperatures** (EV 5.8.3, 5.8.5): an NTC every third cell, 140
  of 420 (33 %), on each segment's sense flex, pressed on the busbar's
  tab 4 mm from its weld on the cell's negative end (counted, not
  modelled as bodies).
- **Grounding** (EV 3.1, EV 6.3.6, T 11.1.7): 16 mm2 tinned braids (~80 A
  against the 10 A EV 3.1.3 asks) from the junction box, the inverter
  enclosure, the TSAC and the firewall's aluminium to weld-on studs; the
  LV battery's negative to a stud on the left lower rail; the IMD's
  second line (H07V-K 1.5 mm2, 750 V) from the TSAC's LV connector to a
  stud on the main hoop. Each conductor ends in an eye: on a weld-on
  stud tab under an M6 at the frame, riveted at the part. The motors are
  grounded through their screens:
  the motor leads' glands are Lapp's SKINTOP BRUSH (EMC). The CFRP parts
  near TS (the TS cover, the seat, the panels, the undertray) are bonded
  by a brass bush under a tab screw: stated, not modelled. Within 100 mm
  of a TS part the app finds 244 conductive parts (the seat, the side,
  surround and TS cover panels, the floor closeout, the undertray and the
  sidepods among the CFRP ones; the placed clips too, each under its own
  name); every one has a path, and a pair it cannot measure fails the row. The stage asks
  the app for every conductive leaf within 100 mm of a TS leaf and reads
  its ground path (`fs_hv.GROUND_PATHS`; `systems.json`
  `hv.ground_proximity`).
- **The firewall from every TS part (T 4.8.2).** The generator's rays from
  every TS part's bodies and the LV battery, inside the RPE (outside it
  T 4.8.9 asks none), to the driver's body below 100 mm over the
  helmet's bottom, against the main firewall, the TS bay's lid, front
  plate and skirt, the front duct and its footwell cover. The old check
  cast from the TSAC only; casting from all of them found the junction
  box seen over the firewall's top by the helmet's lower back (the
  firewall now rises to z 673, from 627: `fs_controls.firewall` sets it
  from the box), the LV battery's lines under the lid's edge to the driver's
  elbows (the skirt) and the motor lead's first 80 mm in the footwell
  (the cover). The RPE is the convex hull of the frame graph's member
  ends (then `fs_hv.rpe_planes`; now the app's hull,
  [lines of sight and envelopes](#lines-of-sight-and-envelopes)).
- **Where a broken motor lead can reach (EV 4.4.3).** TS wiring outside
  the RPE must not reach the cockpit opening or the driver wherever it
  breaks. **Reading:** a broken lead's free end swings about the hold on
  its side of the break, no further than the lead's length from that hold
  to the next, and not through anything solid (a cable does not pass a
  panel or a tube). So each hold of each lead -- the rear's P-clip where
  it leaves the frame, the front's duct end, and each one's gland on the
  motor, its free length its cut length (both leads are the car's routes)
  -- casts 2000 rays over the sphere out to that length (`ray_cast` on
  the car with its driver, the lead, its glands and its clips ignored),
  the gland's from where the upright carries it at each end of the travel
  and, at the front, with the rack at either lock and straight ahead
  (`stage_systems.gland_poses`, the corner's kinematics: 9 places in
  front, 3 at the rear). A ray fails where the first thing it meets is
  the driver, or where it passes into the cockpit opening's template (T
  4.1.1, swept down to its place: `fs_templates.opening_template`) before
  anything (`stage_systems.ev_4_4_3_reach`; `systems.json`
  `ev_4_4_3_reach`). The rear's 184 mm lead reaches neither. The front's
  314 mm one (round 24's, its loop forward of the motor) met the driver's
  knees with 18 of its gland's 18 000 rays, 290-313 mm out, through the
  side panel's opening round the rocker, the damper and the anti-roll
  bar. Shorter leads that keep off the driver do not work over the lock
  (README "The harness"), so **the footwell's side shields** (T 5.9, above)
  are the guard: a solid 1 mm sheet between the opening and the legs,
  which a cable cannot pass, and the front's rays meet it or something
  outboard of it (the first sheet, z 250-338, let one of the right gland's
  rays past its edge; it reaches 5-10 mm further each way now).
- **The HV DC runs' bends** (`HV DC cables' bends (design)`): the cable
  maker's sheet (Coroflex technical
  information 9-2611 / 16 mm2, index A13 of 2020-04-01, page 2/5) gives
  a minimum bend radius of 3 x the cable's OD laid static and 6 x
  dynamic: 30.6 mm for the 10.2 mm cable, which nothing moves. **Reading:**
  the sheet does not say whether that is the cable's axis or the inside of
  its bend; it is held at the inside, the stricter, so the axis runs on
  35.7 (`fs_hv.DC_BEND_R`). The row (`stage_systems.dc_bends`) reads each
  run's former and the largest radius its corners admit -- on every leg
  the tangents of the corners at its two ends must fit it together, R
  (tan a/2 + tan b/2); a run's end legs have one -- less half the cable.
  The corners (`fs_hv.DC_VIA`) are few and wide so that they do: four a
  run where there were seven to nine, on an 8 mm former, admitting 3.8.
- **Mass** (`car.json`): 242.4 -> 246.7 kg without the driver (the
  junction box with the logger's 0.8 kg, the HVD and the resistors, the
  longer DC runs, the duct, its cover and the skirt, the straps); the CoG
  with the driver 256.2 -> 257.6 mm high, 810.6 -> 816.5 mm aft; the
  front's share 47.4 -> 47.0 % (45-49).

### The rules the cov2 round added

(`fs_cov2.py`,
`fs_joints.py`, `fs_controls.bots` / `return_springs`, the rows in
`fs_rules.py`.)

- **The pedal box had no over-travel.** The bar's travel from each
  circuit's fluid (Tilton's dead stroke, the calipers' take-up, the
  circuit's compliance per bar: ESTIMATED, `fs_controls.circuit_stroke`)
  puts the full travel at T 6.1.10's 2 kN at 11.4 deg over the balance
  range (40/60 to 60/40; with the 3/4 + 7/8 in bores, [the brake
  test](#the-brake-test-in-111)); with a circuit failed the bar cocks to
  its stop (10 deg, ESTIMATED) and the pedal goes at least 14.5 deg at a
  touch. The
  pad met the MC bracket's top (z 245) at ~15 deg and the bar's sleeve the
  bracket at 17.5: a failed circuit had nothing left to brake with (T
  6.1.2) and no travel for a BOTS. Now the pivot is under the pad's face
  (`PIVOT_BEHIND_FACE` 0, was -30), the bracket's top is at 165 (over the
  cylinders' flanges, under the pad's sweep; its braces meet it at 150),
  the reservoirs stand 26 mm outboard of their cylinders on a shelf at 165
  (out of the pad's 70 mm, their feed hoses bent across under it): the
  pedal's stop is the pad on the bracket at 29.7 deg, where either
  circuit alone still makes its 1.5 g pressure (the rear 663 bar against
  26, the front 239 against 39: T 6.1.2).
- **BOTS (T 6.2)**: Eaton's M22-PV (38 mm latching mushroom, pull to
  release: push-pull, T 6.2.3) with an NC M22-K01 in the shutdown circuit,
  on a 3 mm flap over the reservoirs' shelf, facing the pad's back: the
  pad meets it 0.2 deg past the full travel and latches it at 13.5 deg,
  before the least failure travel (14.5); past that the flap's spring
  hinge (3 N m, ESTIMATED designation) gives and the flap folds forward
  over the shelf (34.8 deg of its 43 at the pedal's stop), so nothing is
  crushed. The hinge's fixed leaf is screwed to the shelf by two M4 button
  heads across its width, 9 mm either side of the pedal's line and 5.2 mm
  ahead of the MC bracket's face (`fs_controls.bots_hinge_holes`): along
  the leaf, as they were, the larger bores' flap put the rear screw in the
  bracket's top edge; off the line by more, their nuts meet the
  cylinders' M8 flange nuts under the shelf. Ahead of the pedal, out of the driver's hands (T 6.2.2). Its two
  wires in the loom's new pedal branch (a junction over the pedal box, the
  APPS down from it, the BOTS across over the cylinders, held on the
  footwell's top diagonal).
- **The accelerator's two return springs (T 11.8.4)**: ASR C0300-035-2000-S
  stainless compression springs side by side between a cup on the arm and
  the stop post ahead of it (which carries the full-throttle stop): 1.36
  N/mm, 11 N preload, 0.44 N m each at 0 % against an ESTIMATED 0.15 N m
  of friction; 29 mm long at full throttle over their 13.3 solid.
- **The junction box's LV side**: a Deutsch DT04-12PA in its right wall
  (its 90 deg backshell turned forward) and a branch of the loom from the
  master switches' junction over the TS cover: the HVD's interlock in the
  SDC after the TSMS (EV 4.8.5), the discharge relay's coil on the SDC
  there (EV 4.9.2), the logger's and the red TSAL board's 24 V off the
  LVMS's switched side, the logger's CAN off the TSAC branch's AMS bus, the BSPD current
  sensor's lead from the plate (its pigtail through a floor grommet, not
  modelled). The lamp's red now comes from that board and its green from
  the AMS master in the TSAC (EV 4.10.9: it took a VCU output until now).
  The plate's legs were at their bends' limit: the shutdown circuit's and
  the lamps' wires went to 0.5 mm2 and the TSAC's supply to 1.5 to make
  room for the BOTS's and the BSPD sensor's.
- **The TSAL**: one lamp (EV 4.10.1), since round 26 a ring round the
  post under the main hoop's top ([the TSAL and EV 4.10.8's
  reading](#the-tsal-and-ev-4108s-reading)).
- **Guards**: perforated 1 mm stainless over each radiator fan's outlet
  (10 mm holes, under the fan's screws) and over the TSAC's two fan
  openings (5 mm holes, bonded round them: T 7.3.5's 12 mm and EV 4.5.1's
  6 mm probe).
- **The ready-to-drive sound**: Moflash's AE20M (95 dB at 1 m): 89 dB at 2
  m in free field, 83-89 with the cowl's loss (EV 4.12.2: 80-90; the
  Mallory gave 78.5).
- **The steering wheel's outline (T 2.8.7)**: the grips stood 20 mm proud
  of the plate, a 13.5 mm concave step at each end; four fairings moulded
  with the grips fill them (0 mm).
- **Footwell covers (T 5.9)**: a 1 mm 5052 tunnel over the rack and its
  tie rods' inner ends on the rack's strip, a channel over the lower
  U-joint and the shaft to the front hoop, both on Dzus quarter-turns.
  **The footwell's sides** (round 25, `fs_systems.leg_shields`): the
  front rockers, dampers and the anti-roll bar's journals work in and
  against the side truss beside the driver's shins, and the anti-roll
  bar itself crosses the footwell at z 319, and neither was covered. A 1
  mm 5052 sheet a side, its outer face at |y| 200 (inboard of all the
  truss carries: the bar's journal sleeve reaches in to 202.5, its tab to
  206, the rocker's tab to 209.5), x -100 to 118, z 240 to 343, on two M5
  a side through spacers to tabs welded to the footwell's second post and
  under the bulkhead's upper support (two nuts take it off, T 5.9.2); a 6061 tube (18 x 2) over the
  bar between them, its ends in their holes. The rear trunk of the brake
  lines runs 16 mm higher beside the support (`fs_brakes`), so its clips'
  spacers pass over the sheet's top. They are also EV 4.4.3's guard for
  the front motor leads (below).
- **Padding (T 5.8.1)**: SFI 45.1 foam (19 mm wall) on the main hoop V's
  legs above the head restraint, the stretch within 300 mm of the
  helmet's centre not behind its plate.
- **Lock nuts (T 10.2)**: every critical nut a prevailing-torque lock nut
  (`susp_hardware.lock_nut`): ISO 7042 all-metal from M5 (good past 80 C,
  in the corners where the brakes and motors run hot, and no taller than
  the plain nut's style 2), ISO 7040 nylon insert at M4 (7042 has none);
  the app makes both (`docs/parts/README.md`). The P-clips' M5 are on ISO
  7042 too (one holds a brake line to the pedal box). Where a critical
  screw is threaded into a part (the bearing bolts into the uprights' far
  ears, the disc and caliper bolts, the lap belt brackets into their
  pads, the wheel onto its quick release, the brake tee, the TSAC's
  screws into its inserts and rivnuts) it is safety-wired through a
  drilled head, declared in `fs_critical.LOCKS`; the wire is not modelled
  and not in the BOM. The bodywork's M5 and the LV units' M4 on their
  plate stay plain (not critical, T 10.1.1). (ISO 7040 everywhere first:
  its taller nut lengthened screws into a frame tube, a wishbone and the
  TS bay's lid.)
- **Critical fasteners (T 10)**, read from the screws as placed
  (`fs_critical`, from `check_fasteners {stacks}` on `Car`,
  docs/parts/README.md#what-each-screw-stands-in). A screw is critical
  when a part it joins is of the primary structure, the steering, the
  brakes, the driver's harness or the suspension (T 10.1.1), the impact
  attenuator on its plate (T 3.17.5) or the TSAC and its mounts (EV
  5.5.16), by the joined part's path (`fs_critical.system_of`). Every
  screw is bought with its class (`fs_spec.SCREW_CLASS`: 8.8 for ISO
  4017/4014/4762, 10.9 for the ISO 7380 button heads, the class they are
  stocked in), so its designation carries it (T 10.1.2: identifiable);
  the inch wheel screws are ASME B18.3, alloy steel to ASTM A574 by
  their standard. T 10.1.3 admits no button head, so the TSAC's screws,
  the steering wheel's paddle screws and the BOTS hinge's (in the pedal
  box) are ISO 4762. Rows: T 10.1.2 (steel, M4 or more, 8.8 or more), T
  10.1.3 (the types found), T 10.2.1 (a lock nut, or the declared safety
  wire where tapped), T 10.2.4 measured (`past_nut_mm`: two pitches past
  every lock nut, the app's fit now sizes for it), T 10.2.5 (every rod
  end and spherical bearing has a part of its joint on both sides of
  the ring, or a head or washer wider than its housing's bore) and T
  10.1.5 (no critical screw on the chassis lower than the frame within
  100 mm of it, the chassis level at full jounce and tipped onto each
  side and end about the far wheels, the frame read from its STL along
  its triangles' edges). Each row runs a negative control on an altered
  copy of a real screw that it must fail (a 5.6 class, an ISO 7380 head,
  a tapped joint no declaration covers, a plain nut, one pitch past the
  nut, the far ear taken from a bearing, a screw 200 mm lower).
- **The readings T 10 is checked by** (ours to take: a scrutineer's most
  likely one, conservative where it is genuinely unclear):
  - *"in the primary structure"* (T 10.1.1) is the screws OF the
    structure and of the systems the rule names: a screw that only holds
    a part to a frame tab (the bodywork, the undertray, the seat, the
    radiator, the LV units) is not critical by being on the frame. The
    seat counts for neither (the owner's reading). A screw that joins a
    part of a named system to anything is critical: the paddle screws
    through the steering wheel (steering), every screw into the pedal box
    (its APPS bracket, BSE block, BOTS hinge and the P-clip on it: brakes),
    the brake tee onto the firewall.
  - the brake lines' P-clips elsewhere hold a line, not the hydraulic
    circuit: not critical.
  - *EV 5.5.16* makes every screw within the TSAC and its mounts follow T
    10; the PCB exemption from T 10.1.2 is not used (every screw there is
    8.8 anyway), and T 10.1.3's types and T 10.2's locking hold for all.
  - *"two full threads"* (T 10.2.4) is two pitches past the nut's face,
    beyond the screw's chamfered end (ISO 4753's up to 2 P of incomplete
    thread would otherwise sit in the nut's locking element).
  - *the housing's inner diameter* (T 10.2.5) is the bore the ball sits
    in: a rod end's ball diameter (dk), a spherical plain bearing's
    outside diameter (D).
  - *"attached to the chassis"* and *"adjacent chassis structure"* (T
    10.1.5): a screw whose parts include the frame or a part welded to it,
    against the frame and its welded tabs within 100 mm across the
    ground; a failed suspension tips the chassis about the far wheels
    until its lowest point touches.
  - safety wire through a drilled head is the lock where a critical screw
    is threaded into a part (T 10.2.2's "correctly installed safety
    wiring").
  - *a CCBOM part* (S 3.4.1) is one purchase; a unit assembled from
    several order codes and bought to build one item (an Eaton M22
    operator with its contact blocks) is one part with its codes listed.
- **The cost BOM (S 3.4.1)**: `fs_ev_cost_bom.csv`, the export sorted
  made then bought, by part, and read back: sorted, complete, and no
  bought row more than one purchase (`stage_car_checks.purchases`: a name
  or an order code counting items, "the pair", "two a motor", "(x 3)",
  with those three as its negative controls; a run bought by the metre
  is one purchase). **A model part that holds several purchases is
  written as its purchases** (round 25, `stage_car_checks.ccbom_rows`):
  each its order code and count, the hand kept -- a corner's bearings as
  the 71816 and the 61814, the motors' coolant elbows two a motor, the
  maintenance plug's plug and receptacle, the rear wing's rod ends two
  right-hand SAKAC 6 M and two left-hand SALKAC 6 M, the LV pack's 40
  cells, a set of clips or hose clamps by its mass over one's (as the
  generator weighs it), the leads' cores inside the frame by the metre
  (their mass over the trefoil's kg/m, times three); a split row leaves
  its mass to the BOM's part. The TS measuring points are one socket part placed
  twice and the GND socket its own (another order code), the brake
  pressure sensors one part placed twice. Rows joining order codes into
  one assembled item ("M22-PV + M22-A + M22-K01") are listed apart
  (`combined_order_codes`): whether such a unit is one CCBOM part is the
  team's to define (S 3.4.3).
- **Bolted joints (T 3.16)**: a tongue in a fork at every bolted member
  end ([the bolted joints](#the-bolted-joints)): 30.4 kN at the least
  against T 3.16.1's 30 kN in any direction. The negative control: one M10
  in single shear, 27.8 kN.
- **Harness anchors (T 4.5)**, by hand (`fs_joints.harness_anchors`):
  the shoulder tab carries 19.4 kN at the least (its weld to the bar;
  the two M8 in single shear 35.1, the 4 mm fitting's bearing 29.3; the
  tab's bearing 21.6 and tear-out 23.3 on the welded steel's 180 / 104 MPa,
  as the tab is welded to the bar: on the plain 305 they read 36.6 / 39.4)
  against 13 kN; the lap anchor 23.0 kN (its collar in tension and
  bending at the ultimate; the two M8 under the lap belt's pull, 71 deg
  up: 15.9 kN tension and 7.2 kN shear on the worse one, EN 1993-1-8's
  interaction 0.84; the pad's saddle weld 34.2) against 19.5. T 4.5.2
  passes: two M8 8.8 at each bracket (the shoulder's end fittings on
  their tabs, the lap's eye brackets on their pads).
- **Envelopes**: the LV battery and the rack's housing inside the RPE (T
  11.7.2, T 2.8.9); the brake system and every sensor inside the surface
  envelope (T 6.1.9, T 11.12.3: the RPE and the hull of the main hoop's
  top, the tires' outer edges and the bulkhead's and rear structure's
  tops).
- **T 7.2.3 passed the generator's lines**: the coolant shield, the
  inverter hoses' shrouds and the catch cans' guards
  ([the plain water's cover](#the-plain-waters-cover-t-723)).
- **Mass** (`car.json`): 246.7 -> 247.7 kg without the driver (the
  guards, the covers, the padding, the BOTS, the springs, the junction
  box's connector and branch; the lock nuts' metal); the CoG with the
  driver 816.6, 2.2, 257.6 -> 815.8, 2.1, 257.7 mm; the front's share
  47.0 % (45-49).
- **Still failing on the loom, as on main**: the trunk's bend at its
  corner by the seat's front (37.7 mm against 50.5) and the display's
  leg's 400 mm between supports (446 mm).
### The TSAL and EV 4.10.8's reading

EV 4.10.8 (FS 2026, verbatim): "The entire illuminated surface of the TSAL
must be clearly visible: • Except for angles less than 10° on each side
which are blocked by the main hoop. • From a point 1.60 m vertically from
ground level, within 3 m horizontal radius from the TSAL. • In direct
sunlight."

**The reading** (the owner's decision; `fs_sight.tsal_groups`, the
constants in `stage_systems`): for each horizontal direction (every 1 deg
of azimuth) the whole lit surface (the lens's outer cylinder, every
sample of it that faces the eye) is seen from at least ONE point 1.6 m
over the ground at a horizontal distance up to 3 m in that direction,
outside the car's plan (where nobody stands; eyes every 50 mm). A
direction within 10 deg of the main hoop's plane where only the main hoop
itself (its top bar and legs) is in the way is excused; anything else in
the way (the braces, the plane V, the rear wing, the helmet, the
bodywork) never is. The app answers it: a `line_of_sight` requirement of
`Car with driver` (rule EV 4.10.8), `from` one group of eyes per degree
(a group holds when any of its eyes sees all of `to`; the hoop's body is
the group's `ignore` within 10 deg of its plane), `to` the lens's lit
face, against every body of the car and the driver
([line of sight](../../docs/inspect/README.md#line-of-sight)). The
systems receipt (`sight`) keeps the row's state and value (the hidden
directions) and what hid each.

**The lamp** (round 26; EV 4.10.7: lower than the main hoop's highest point
and no lower than 75 mm under it, it and its mounting inside the RPE, clear
of the helmet): a ring, round the frame's post under the middle of the main
hoop's top (`fs_frame`, "MH top post": 1 in 4130 bar drilled 9.5, 70 mm
long). A 33 mm polycarbonate ring lens 10 mm tall between the flanges of a
PETG core, the LED strip on the core inside it, in two halves bonded round
the post and held by two spiral retaining rings and an M3 set screw
(`fs_systems.TSAL_*`); the lens's top 42.5 mm under the hoop's axis, the
core's foot 71 mm under its highest point. Its lead leaves the foot aft,
over the stays, and the loom comes to it from behind the right leg.

**Why a ring.** Whatever runs down from the top's centre crosses the lines
from a lamp beside it (rounds 20-25: the plane V and the braces' A-frame
hid 63-109 directions wherever the lamp stood), and the SES case puts its
load there. So nothing leaves the top's centre but one short post, inside
the lamp, and everything that carries the load meets at the post's foot,
UNDER the lamp: the plane V down to the harness nodes, a crosspiece out to
each brace's head and two bolted stays back to the rear plane's top corners
(where the braces' A-frame ran). A line from the lens to an eye 1.6 m up
only rises, so below the lens it meets nothing. The main hoop's own braces
(T 3.11) leave its legs 118 mm under the top's axis (133 under its top
surface; T 3.11.3 allows 160), below the bend, and run welded to the rear
upper rail at the harness struts' node (T 3.11.5: the bay's post, diagonal
and rail tie it back to both SIS nodes). The top is 460 mm wide (320
before): with the legs nearer, the corners hid the lens 11-13 deg off the
hoop's plane, outside the 10 deg EV 4.10.8 excuses, and the braces at 200
passed 0.3 mm from the accumulator's lid on its way out (EV 5.3.1).

The SES case (beam study, the rule part): 174 MPa in the post against the
welded 180 (the 5 kN back bends it over its 70 mm; the stays take that
back). The sizing does not choose the post: no stock tube, turned from bar. Without the stays the 5 kN back bent the top to
190-220 MPa even in 30 x 4 (`fs_frame_fem`'s model, then the app). The
frame: 51.0 kg with its tabs (49.2 before): the stays, the post, the
crosspieces, the wider top. It is high up: the car's CoG with the driver
rose 3.0 mm, 0.4 over its 270 mm target, and braking from top speed took
the front wing 0.44 mm nearer the road, so the bulkhead's bottom member
(with the AIP) went up 1 mm and the wing 0.7 (`fs_spec.BULKHEAD_LOW_Z`,
`fs_aero.GROUND_MIN`).

What stood round the old lamp moved with it. The AS camera's bracket hung
from the top bar across the ring's lens and hid 184 directions of the
first build: it stands on the left crosspiece now, its top 3 mm under the
lens. The side ASSIs hang from the stays: the hoop's braces are the RPE's
own edge now, and a lamp outboard of them is outside it (T 3.8.7). The
side shutdown buttons' tabs are on the hoop's legs' inboard side: the V
leans 29 deg, and a square tab met it on a corner.

**EV 4.10.8 passes**: the app's `line_of_sight` row of `Car with driver`
(the reading above, its eyes and its excused hoop unchanged) sees the
whole lit face from every direction. Found first with the reading's lines
against the frame's tubes as capsules, which put the old lamp at 70
directions where the app read 74. The margin is small: a lens 34 mm across
and 1.5 mm higher is hidden by the hoop in the four directions exactly 10
deg off its plane, the first the rule does not excuse.

### Route clearance

Every hose and cable of the car states the clearance the app's solve keeps
from its neighbours (docs/assemblies/routing.md#clearance): 5 mm
(`stage_systems.ROUTE_CLEAR_DEFAULT_MM`), smaller only where a run must
pass close by design, each named with why (`stage_systems.ROUTE_CLEAR_MM`,
`fs_systems.TAIL_CLEAR_MM`). The rigid brake lines are measured, not
steered (their bends are their via points). `systems.json` `route_report`
keeps each clearance row's note (the body and where).

| run | clearance stated | gap built | before (none stated) |
|---|---|---|---|
| radiator to pump, pump to inverter, the motors' runs, return, header lines, overflow | 5 | 5.0-14.6 | not measured |
| inverter to tee (leaves the TS bay's union beside the enclosure's wall) | 2.5 | 2.6 | 3.1 to the enclosure |
| front motor tails (their P-clip holds them 1.8 mm off the radiator) | 2.5 / 3.5 | 2.6 / 4.0 | T 7.2 failing (short) |
| rear motor tails | 5 | 6.3 / 10.9 | |
| hose to the rear motor | 5 | 5.5 | 0.6 off the sidepod's rear port's edge, through a via |
| front phase cables' motor lead (leaves the TS duct's end on the footwell's tube) | 1 | 1.2 | |
| front brake hoses | 5 | 5.6 | |
| rear brake hoses (between the undertray and the lower wishbone) | 4 | 4.9 | lay on the undertray (cut 320 mm) |

What the solve's steering changed in the design: the hose to the rear
motor lost its via point (1120, 340, 110), which held it beside the
port's edge; steered, it passes the port 5.5 mm clear. The rear brake
hoses are cut 305 mm (were 320: the extra length lay on the floor; they
reach over the travel with 4 % to spare). The front tails keep their via
points: without them the solve folds them into the radiator (-9 mm),
a dodge larger than its steer reach. The LV loom states the default 5
mm now. Where the plan had it 1.7 mm into the firewall's FR4, the cause
was the VCU's right plug's leg (the plug faced the firewall 64 mm short of
it and the leg bulged toward it on its way up), not the grommet: the VCU
is 21 mm further forward on the LV plate now (the plate's front edge and
its front spacer with it), and the firewall passes. What is left is at
the front: the trunk, between the seat's side and the front TS duct at
(287, -214, 312), holds 2.0 mm of its 5 (lowering it 7 mm there met the
seat at 0.4) ([the plan](../../docs/plans/route-clearance-solve.md)). The car
stage's routes step, 34 runs stating a clearance among them, takes
13-24 s.

**Routes keep clear of each other** too (the app's `route_clearance`
row: a route is steered clear of the routes solved before it,
docs/assemblies/routing.md#routes-keep-clear-of-each-other). What the
design states:

- **Bundled** (`stage_systems.ROUTE_BUNDLED`): the two 3/4 in hoses at the
  TS bay's wall, pump to inverter and inverter to tee, leave its upper
  and lower unions side by side, 3.6 mm apart where they run together.
  They are one bundle, not a pair to hold 5 mm apart.
- **Solved first** (`stage_systems.ROUTE_PRIORITY`): the brake hoses.
  Each one's run is set by its corner's travel, its length cut to it and
  checked over the motion; a coolant hose round it has length to spare
  and steers.

What is left (2026-12-15), each pair's later route failing its row:

| pair | gap | kept |
|---|---|---|
| header to radiator, beside the hose to the front motor | 3.35 | 5 |
| hose from the front motor, beside the hose to the front motor | 2.55 | 3.5 |
| hose to the rear motor, across the rear brake hose over the travel | -10.5 at one end of the travel (5.3 built) | 10 |

The front pair's 2.55 is the systems stage's `route_report`, taken
before its runs over the motion. Those runs `set_route` the front tails
to their cut length and `TIRE_CLEAR_MM` and are saved so, so the
`systems.lob` a reader opens shows the tails 11-13.5 mm into the
radiator at static, keeping 10 mm, and 23.6 mm apart: neither is the
state the row was measured in (the car's own routes are not changed by
it).

The last is two runs to one moving corner that cross as it travels:
built they pass 5.3 mm apart, but over most of the travel the coolant
hose goes through the brake hose (the motion check in `cooling_hoses`,
`route_gap_mm` at each pose). Neither steers out of it within its reach:
the coolant hose wants a via that holds it above the brake hose's path
at the upright, or the two runs clipped together to the upright as one
bundle that moves with it. Before the brake hoses were solved first the
brake hose took the failing row (T 6.1.8).

### Lines of sight and envelopes

The rules that ask what can be seen, what a line crosses or what lies
inside an envelope are answered by the app on the built car
(`fs_sight.py`; the systems stage adds and checks them in `systems.lob`,
`systems.json` `sight` and `cockpit_rays`). The generator draws nothing
for them: no polygons typed beside a part, no boxes for bodies, no
points sampled off its own descriptors.

- **The envelopes** (T 1.1.16, T 1.1.18): a reference part `Rollover
  envelope (T 1.1.16)` holds a `ConvexHull` of a Derived copy of the
  frame's primary tubes (`fs_sight.primary_members`: every member of the
  frame graph but the free ones), and `Surface envelope (T 1.1.18)` the
  hull of the same tubes and the tires' outer edges (sketch points at
  their tops, fronts and backs). Both are placed in `Car`, where
  `contained_in` reads a reference part's hull as its volume
  ([inside a volume](../../docs/requirements/README.md#inside-a-volume)).
  A `contained_in` requirement per part a rule keeps inside one
  (`fs_sight.CONTAINED`): EV 4.4.1 (every TS part outside the TSAC),
  EV 4.7.1 (the TSMPs), EV 4.8.1 (the HVD), EV 4.10.7 (the TSAL and its
  mounting), T 11.7.2 (the LV battery) and T 2.8.9 (the rack mount) in
  the RPE; T 6.1.9 (the brake system) and T 11.12.3 (the sensors) in the
  surface envelope.
- **EV 4.10.8**: [the TSAL](#the-tsal-and-ev-4108s-reading), a
  `line_of_sight` requirement with one group of eyes per degree.
- **T 4.8.2 and T 7.2.3**: a `line_of_sight` requirement per source,
  `expect: "blocked"`, `from` the part's occurrence, `to` the driver's
  body clipped at 100 mm over the helmet's bottom, `by` the firewalls
  (`fs_sight.FIREWALLS`: the main firewall's two layers and its grommets,
  the TS bay's lid, front plate and skirt, the front duct and its
  footwell cover) and, for the plain water, the covers (`WATER_COVERS`:
  the coolant shields, the inverter hoses' shrouds, the catch cans'
  guards and the footwell's side and slant panels). Read as the
  team reads them:
  - **a firewall's or a cover's own fasteners are firewall or cover**:
    the leaves riding one (`attached_to`, followed through a stack:
    `fs_sight.riding`), picked by occurrence, never by a part's name, and
    the fasteners of what is bolted to it, up to two bolted joints away
    (`BESIDE_HOPS`: the inverter enclosure's rib bolts, the LV plate's
    stand-offs; a bolt that seals a hole in the firewall is the
    firewall's whatever it holds). The seat is neither. **What is screwed
    through the TS bay lid from the cockpit side** (the LV plate's
    spacers and the screws in them, up through the lid's clearance holes
    into the enclosure's rib: `fs_sight.THROUGH_LID`) is the lid's stack
    too: a line through such a hole misses the screw only by its
    clearance and meets the spacer beside it, as `trim_seals` reads a
    water cover's bolts. With AMK's kit, its top reaching the rib, 1 and 3
    lines of 12 million went up the front spacer's screw through that
    clearance.
  - **the firewall's edge is sealed to the main hoop**: its outline runs
    on the hoop's centreline up to its top (`fs_controls.firewall`), so
    the hoop below that top is its edge (`fs_sight.firewall_seals`: the
    hoop clipped at `z_top`).
  - **a run through the firewall is firewall inside its thickness**: each
    run through its holes (the HV DC and phase cables in their grommets)
    and each bulkhead fitting in it (the rear brake tee's leg, the LV
    loom's connector) counted only between the firewall's two faces (`line_of_sight`'s `by` clip,
    [line of sight](../../docs/inspect/README.md#line-of-sight)); its
    section seals the hole. A grommet's bore is the run's size
    (`stage_systems.FW_GROMMET_BORE` 0: the lips seal on it). The TS bay
    lid is cut round the main hoop plane's low V legs, each through a
    split silicone grommet (`fs_systems.lid_grommets`) whose bore is cut
    by the leg's own section (a Pipe of the tube's diameter along its
    axis, subtracted: it seals on the tube; a bore drawn 0.15 mm off it
    as a polygon round its ellipses left the sliver one line passed), and
    those legs are firewall where they pass it.
  - **the tubes the firewall is cut round are firewall where they pass
    it** (T 4.8.5: a pass-through sealed round it; T 4.8.8: the chassis may
    protrude through it): `by` takes the frame's leaf with only those
    members' bodies (`firewall_members`: the members a "<member> hole"
    cut is made round), and each hole's annulus is closed by a split
    silicone grommet bonded round the tube (`Firewall grommets`,
    `stage_controls.build_tube_grommets`).
  - **a cover counts only if permanently rated for 100 C** (T 7.2.3), as
    recorded on its part: the variable `service_max_c` with its basis in
    the comment (`fs_systems.set_service`; 6061-T6 100 C, FR-4 130 C, the
    silicone 200 C, the panels' layup 121 C: `fs_car.PANEL_SERVICE`,
    Hexcel HexPly 8552 faces, the maker's stated service limit, on
    Rohacell 51 IG-F; the sidepods and the cockpit surround are that
    layup too, `fs_car`, and count only with the resin stated, as the
    owner reads T 7.2.3). `cover_ratings_c` in the receipt names each,
    and a part with none covers nothing. The firewall, its sealed edge
    and the runs and fittings in it are covers as well. The clamps on a
    wheel motor's hose are not sources: T 7.2.3 excepts those hoses, and
    their clamps with them (`fs_systems.clamp` lists them,
    `water_sources_less_motor_clamps` in the receipt counts them).
  The sources are every TS part inside the RPE (the
  outboard wheel motors' leads are EV 4.4.3's) and the TSAC's walls and
  lid; the plain water's are the radiators, pumps, header tanks, catch
  cans, the fittings and every hose but the wheel motors'. T 4.8.2's
  sources are sampled at 25 mm (`SIGHT_SPACING_MM`; a stated spacing
  thins a fine tessellation to it,
  [line of sight](../../docs/inspect/README.md#line-of-sight)), T 7.2.3's
  at 50 (`WATER_SPACING_MM`): on the car as built every row of either
  rule had the same verdict at 25 and 50, and the lines of both rules'
  rows together took 67 s at 50 against 219 at 25 (one at a time,
  2026-12-16). T
  4.8.2's stay at 25 because they pass: a coarser sample is what could
  pass a gap a finer one sees (the LV battery's case read 33 failing
  lines at 25, 12 at 50).
- **T 2.3.1**: `ray_cast` from a grid inside the cockpit
  (`fs_bodywork.cockpit_origins`, an origin inside a body dropped) in 96
  directions over the sphere, against what closes the cockpit (the frame,
  the bodywork's panels, floor, undertray and sidepods, the firewall and
  the AIP; every other leaf ignored). A ray that meets none left the car,
  and `fs_bodywork.cockpit_escapes` sorts it: the cockpit opening, an
  opening the panels are cut with round the suspension and steering, or
  a leak (at most 0.1 %, `B.LEAK_MAX`).
- **Plate outlines**: the master cylinders' flange is a `sketch_hull` of
  its ears and body (`stage_systems.build_body`, kind `hull_plate`).
  `fs_shapes.convex_hull` stays for the outlines the generator designs
  before anything is built (the wing endplates' and stays' sizing, the
  team equipment's plates).

**What the app found that the generator's checks did not.** The checks
before cast against the firewall as its outline polygon, the TS bay's
plates as rectangles, the covers and panels as slabs with their outline,
the driver as rods (a trunk of radius 100) and each source as at most
60 points off its descriptor. On the built car (the build of
2026-12-13, studies off):

- **EV 4.10.8**: 278 of 360 directions seen, 82 hidden (0-17, 31-59 and
  325-359 deg), every one by the main hoop (its bend over the lamp, and
  the braces and plane V behind it) -- against 299 and 61 (32-59,
  316-348). From behind the generator saw the lens over the hoop's top
  from its farthest eyes only (2.3-2.6 m), past a cylinder along the
  frame graph's straight members; the real tube's bend stands higher over
  the lamp, and the app samples the whole lit face where the generator
  cast to 96 points. With the lamp behind the bar (2026-12-14, [the
  TSAL](#the-tsal-and-ev-4108s-reading)): 74 hidden; as a ring round the
  post under the bar (round 26): none.
- **T 4.8.2 passes** (before: 3 850 944 rays, 0 missed). On the build of
  2026-12-13, 22 of 23 sources had lines to the driver that crossed no
  firewall: through the clearance beside the TS bay's and the firewall's
  bolts, past the tubes through the firewall's holes, and through the
  holes' gaps. With the readings above (the riding fasteners two bolted
  joints away, the hoop as the firewall's sealed edge, the runs in its
  thickness, the tubes' grommets) and the lid's grommets round the hoop's
  V legs, 14 of 23 passed (2026-12-15, morning): 570 failing lines of
  30.4 million. Most of the rest ran inside a run where it passed the
  firewall, down the LV loom's sleeve and the rear brake line's bore (a
  ray reads a tube's inside as empty). With the brake tee and the LV loom
  through bulkhead fittings instead (the owner's reading: a run's hollow
  inside is no seal), **22 of 25 pass** (2026-12-15, evening): 125
  failing lines of 30.3 million. **All 25 pass** (2026-12-16): the LV
  battery's case (33) and cells (91) saw the driver's left arm from
  inside the TS bay, never crossing the firewall's plane -- the case's
  through the slit between the front plate's edge and the skirt, the
  cells' through the skirt's open band under the SIS diagonal ahead of
  x 805 -- now closed by the skirt's front return, its band's grommet
  and its low piece run forward past the cold plates' hoses in their
  holes ([the TS bay](#inverters-the-amk-kit-under-the-seats-back)).
  **Reading:** the skirt is sealed round what passes through it (T
  4.8.5), so the SIS diagonal and the two hoses are the skirt inside its
  two layers' thickness (`fs_sight.skirt_seals`), as the runs through
  the main firewall are; the hoses' grommets are the opening's allowance,
  not bodies.
  The HV DC cables' one line through the sliver between the lid's
  grommet and the hoop's leg (2026-12-15) no longer fails. The
  firewall's outline was not extended: no line of these crossed its
  plane past its edges.
- **T 7.2.3 passes**: 28 sources, 5 262 025 lines, none to the driver.
  It had failed on the app's lines since they replaced the generator's
  own (114 467 of the same lines on the build before).
  Traced on the radiator, the pump and the inverter's hoses, they came
  through the shield's cut-outs round what passes it, round the sidepod's
  front and through the shrouds ([the plain water's
  cover](#the-plain-waters-cover-t-723)). **Readings** for what closes a
  cut-out (`fs_sight.trim_seals`):
  - the silicone cast in it is cover (rated, `service_max_c` 200), and so
    is what it is cast round, a tab, an ear or a foot of steel or
    aluminium, inside the sheet's 1 mm only; nothing of it outside the
    sheet counts;
  - a spacer and the bolt, washers and nut on it count whole: a line can
    miss them in the sheet only by the bolt's clearance in its hole, and
    meets the stack beside it;
  - a body that stands in two sheets counts in both and between them;
  - a frame tube is never cover (the owner's reading), in a cut-out or
    out of it: the diagonal in the shroud has its own silicone sleeve.
  The seat counts for neither rule.
- **T 2.3.1 passes** (before: 74 400 rays, 13 leaks, 0.018 %; on the
  build of 2026-12-13, 621 of 71 040, 0.87 %): 27 of 71 040 rays leak
  (0.038 %, under `B.LEAK_MAX` 0.1 %). The coolant shields close the
  cockpit's sides between the seat and the radiators
  (`fs_sight.COCKPIT_WALLS`), as the firewall's grommets close its holes.
- **EV 4.10.7 passes** for the lamp, the arm and the tab (on the build of
  2026-12-13 the lamp stood 1.2 mm out of the RPE, the arm 1.6 mm and the
  tab 3.1 mm); since round 26 the lamp is a ring under the bar with no arm
  ([the TSAL](#the-tsal-and-ev-4108s-reading)).
- The other envelope rows pass as before (EV 4.4.1, EV 4.7.1, EV 4.8.1,
  T 11.7.2, T 2.8.9, T 6.1.9, T 11.12.3).

The sight step adds and checks its rows in 72 s (896 s of the app's CPU),
the cockpit's cast in 10, the systems stage in 230 (2026-12-17). The step runs after the runs over the
motion: their study and temporary routes change the car, and a row
checked before them is recorded stale.

### The outside: what is seen, marked and shaped

What the rules ask to be seen of the car, drawn on it or shaped on its
outside (`fs_seen.py`, `fs_markings.py`; `systems.json` `seen` and
`markings`). Each reading is in its row's note or its requirement's
source.

- **Seen** (`line_of_sight` requirements of the car with its driver,
  [line of sight](../../docs/inspect/README.md#line-of-sight)): the brake
  light's whole lens from 3 and 10 m behind, straight and 15 deg to either
  side, from a standing eye and a following driver's (T 6.3.2); the AMS
  and IMD lamps' crowns from the driver's eye and from a marshal's, 1.6 m
  up and 700 mm off either side of the car (EV 5.8.12, EV 6.3.8), the "TS
  off" lamp's from the driver's (EV 4.10.10); the three car numbers from 3
  m, square and 30 deg to either side (T 12.1.2). The head and the helmet
  round the driver's eye are left out, nothing else. By `ray_cast`: 100
  deg to either side from both of the driver's eyes, level and to the
  track 9 m away (T 4.10.1; it needs no mirror), and each wheel in side
  view, where the first thing met must be the wheel (T 2.1.3, its first
  point).
- **The keep-outs on the whole car** (T 2.1.3 b and c): every leaf of
  `Car` but the two suspension assemblies (the wheels, what steers and
  carries them, the links into the rims) against the zones round the
  tires, by the exact `interference`, in boxes added for the check and
  removed after it. It found the catch cans' vent hoses 1.7 cm3 inside the
  zone inboard of the rear tires (c) -- they ran diagonally back over the
  can, and now go inboard first -- and the LVMS's key, whose panel now
  stands on spacers further in.
- **The markings are films on the panels** (`fs_markings.design`: 0.1 mm
  bodies of the letters' own outlines, bonded; the plan's "sketch regions"
  would have shown a place, not a drawing): the car number front and both
  sides (152 mm, strokes of 24, 26 clear of its white ground's edge, T
  12.1.2), the university's name both sides ahead of the main hoop (53 mm,
  37 under the bodywork's top, T 12.3.2), the switch panel's discs, names,
  positions and the W012 triangle (T 11.2.3, T 11.3.2, T 11.3.3, EV
  6.2.3, EV 6.2.4), the TSAC lid's label (EV 5.3.5) and triangle (EV
  5.5.22), the W012 stickers on every other TS enclosure, the front
  cables' ducts and the four motors (EV 4.2.1), and the lamps' letters.
  The ducts' are small (17 mm triangles on a 28 mm face), and the rear
  brake line runs 10 mm over the left one, across its triangle.
  `fs_markings.rows` measures each height on the built film. The number
  (`CAR_NUMBER`), the name (`UNIVERSITY`) and the ESO's telephone are
  placeholders for the team's.
- **The TSMS's lockout** (EV 6.2.2): Master Lock's S2151, a cover's base
  bonded round the switch's barrel; with the key out its cover and a
  padlock close over it. Its outline and what it fits are the maker's and
  a dealer's; its height and mass are estimated.
- **T 2.3.2**: the outline of each piece of bodywork ahead of the front
  hoop, seen from over, under and the front in seven side sections, lies
  on its own convex hull within 0.25 mm. Zero is not asked: the kernel's
  surface where the nose's 40 mm tip round runs through its 45 mm corners
  waves 0.22 mm. Panels that stand along the sections are named, not read.
- **T 8.2.4**: the wings against T 8.2's boxes at every setup, in the aero
  stage: the ride height trimmed 5 mm either way and the driver's 6 mm of
  rise, at either end or both (`fs_aero.setup_poses`). The rear wing moved
  up 9.8 mm and forward 8.4 for it.

Tried once, to see the checks fail (2026-12-17): an endplate 60 mm behind
the brake light (T 6.3.2 fails, 248 lines, naming it), a mirror beside the
cockpit (8 degrees go blind), a fairing beside a front wheel (207 of its
rays meet it first), car numbers built 140 mm high (refused on all three),
and an outline scooped 2 mm (read 0.32 mm hollow; the arc itself 0.0).

### What is checked, and where

- **Clashes**: the car_checks stage's sweep (`car_checks.json` `clash`),
  every systems part among the car's: **0 pairs to resolve** (1151 leaf
  clashes, 12 designed, 1086 touching; 2026-12-15).
- **Sources** (`systems.json` `sources`): 203 rows, 0 failing; the car's
  486, 0 failing.
- **Attachment** (`systems.json` `attachment`): 681 checked, 681 held
  (2026-12-15); the car and driver's `attached` requirement holds 1615 of
  1615 (`car_checks.json` `held`). The
  accelerator pedal turns on an M12 8.8 pivot bolt through the pedal box's
  throttle clevises (`stage_systems.accelerator_pivot`, after the mounting
  round drills the brake pedal's), the steering wheel is held by the quick
  release (three M6 into its hub, its hub clipped on the column's spline).
- **The rules' positions** as `contained_in` requirements against boxes
  the rules allow (`stage_systems.zones`, each box's reading stated in its
  requirement's `source`): all 11 pass.
- **Lines of sight and envelopes** (EV 4.10.8, T 4.8.2, T 7.2.3, T 2.3.1
  and the RPE's and surface envelope's rows), the app's on the built car:
  EV 4.10.8 fails, the others pass
  ([lines of sight and envelopes](#lines-of-sight-and-envelopes)).
- **EV 4.4.3**: no motor lead can reach the driver or the cockpit
  opening wherever it breaks ([the tractive system outside the
  TSAC](#the-tractive-system-outside-the-tsac)); the phase cables outboard
  of the frame run 0-1.4 % longer than the straight line from where they
  leave (stated; EV 4.4.3b, with the interlocks, not checked).
- **The HV DC runs' bends** (`HV DC cables' bends (design)`): pass, none
  under the cable maker's 30.6 mm at the inside of the bend
  ([the tractive system outside the
  TSAC](#the-tractive-system-outside-the-tsac)).
- **The tractive system outside the TSAC** (`systems.json` `hv`, its rows
  in `fs_rules.py`): the rating walk, the discharge, the TSMPs, the HVD's
  height and reach, the grounding and what conductive is within 100 mm
  of TS ([above](#the-tractive-system-outside-the-tsac)); every TS part
  against the RPE and its lines to the driver are the app's
  ([lines of sight and envelopes](#lines-of-sight-and-envelopes)).
- Not checked by geometry: the BSPD's and the APPS' logic (T 11.6, T 11.8),
  the interlocks along the TS wiring and a suspension member (EV 4.4.3b),
  the 200 N pull on each HV cable's mount (EV 4.5.8), the rain (EV 4.5.4,
  IN 9):
  [fs-ts-wiring](../../docs/plans/fs-ts-wiring.md).

### Mass: what the allowance became

| system (car.json `mass.by_system`) | allowance was | modelled | of it bought | CoG z |
|---|---|---|---|---|
| inverters (two units 12.6, enclosure, lid and front plate, coolant pipes) | 7 | 16.1 kg | 12.6 | 133 mm |
| cooling (two radiators, fans, shrouds, pumps, header tanks, catch cans, hoses with water) | 6 | 9.4 kg | 8.2 | 197 |
| LV and shutdown (battery 3.04 kg of cells and its case, VCU, DC-DC, fuses, BSPD and SDC boards, inertia switch, master switches, side buttons, TSAL, brake light, the plate) | 3 | 7.4 kg | 5.4 | 260 |
| dash and controls (display and bracket, switch panel and its seven items, QR, accelerator, APPS, BSE) | (in LV) | 1.8 kg | 1.0 | 423 |
| harness (HV DC, phase, LV, conduit, clips) | 6 | 1.8 kg | 1.7 | 226 |
| their fasteners | | 0.9 kg | 0.9 | 269 |
| **total** | **22** | **37.3 kg** | 29.7 | ~190 |

The allowance was 18 kg light: the inverters alone are 12.6 kg against 7,
and their enclosure, lid and the TS bay's firewall layers another 3.5. The
harness is lighter than allowed (the cable masses are estimates: Coroplast
and AMK publish none). What is left of the allowance is the brake lines and
fluid with the fasteners not modelled (2 kg) and the belts and impact
attenuator (3 kg).

**The car** (the mass round): 241.0 kg modelled, 241.7 kg with the 0.7
kg allowance, against the spec's 205 kg ([Mass round](#mass-round) says
why 241.7 is the target this layout scores best at). **CoG with the
driver: 255.7 mm**; 47.7 % front (45-49 %). **Lap model** (`fs_laptime.py`
on the measured car: its mass, CoG and split read from `car.json`):
acceleration 3.57 -> 3.55 s, autocross 53.83 -> 53.71 s, **381.5 points
over the five dynamic events** against round 4's yardstick (376.6 then;
`laptime.json`'s own scoring, relative to the best modelled time, reads
376.5 because the yardstick moved with the car).

The systems' mass round took the TS bay to 1.5 / 2 / 1 mm sheet (-1.28
kg) and weighed the header tanks and the printed housings as built (-1.41
kg); the LV battery stays 8s5p ([Mass round](#mass-round)).

## Parts that look like the real thing

Rendered close up, the car read as a model, not a car: ~70 parts were
envelopes, and a few were wrong. Each is now drawn from its datasheet
(`scratch/fs_ev/realism_before_*.png` and `realism_*.png`, made by
`closeups.py`, are the same views before and after). The rule a
primitive is judged by: a box or a cylinder stays only where a sketch of
the real part gives the same solid.

- **The tyre** (`corner_wheel`): its section skipped the tread (it ran
  from one shoulder down the inside, across the bead and up the other
  side): two sidewall discs joined at the bead, the cotton reel the
  renders showed. Now the Hoosier's section: a flat 185 mm tread, square
  shoulders (R 13), the sidewall at the 211 mm section width down to the
  bead on the Keizer seats, over the flange curls 1.5 mm clear (0.13 mm
  from both shells by `measure`); a carcass 9.5 mm under the tread and 6
  at the sidewall, so its inertia is where the rubber is (the mass stays
  the catalogue's 3.63 kg by override). Near-black and matt, the shells
  satin; the wheel centre has six 12 mm lightening holes between its
  studs and is anodised.
- **The steering wheel** (`fs_wheel`, built by `stage_controls`): a 5 mm
  CFRP plate cut to a D (flat top and bottom), two suede grips on PA12
  cores round its sides with the finger openings beside them, inside
  the round rim's swept circle (`fs_wheel.check`: 134.5 mm over the
  centre at any angle against the rim's 137.2, so T 2.8.6 / T 2.8.8 and
  the front hoop drawn for them hold). On it (`fs_systems.wheel_parts`,
  bought): six APEM IZM 16 mm buttons -- ready-to-drive (EV 4.11.4; it
  left the switch panel), launch, regen mode, radio, the dash's page and
  acknowledge, traction control --, a Grayhill 56 twelve-position rotary
  for the endurance maps, two CFRP paddles on machined brackets over
  Honeywell V7 switches (right: regen, proportional; left: launch), a
  Deutsch AS 6-way connector and its coiled lead two turns round the
  column to the column bearing. No display or shift lights on the wheel:
  the AiM has both.
- **The dash**: the realism round's 3 mm CFRP panel stood 80 mm over the
  front hoop's top, in the driver's view of the track; it is packaged
  under the hoop's line now ([dash and driver
  controls](#dash-and-driver-controls)).
- **Cooling** (`fs_systems.cooling`, `plumbing`): every hose hollow
  (silicone, 4 mm wall; 3 mm for the 1/4 in lines), drawn on from its
  barb's root and clamped (a worm-drive clamp on each end, 62 a car),
  each end jointed to what its barb is on; no hose ends in the air. The
  ports: the radiator's welded tails (3/4 in out, 1/2 in in, 1/4 in from
  the header tank) through the shroud; the pump (the EBP40's can, head
  and 20 mm spigots: so the pump's two lines are 3/4 in) in a welded
  band bracket; the TS bay's bulkhead unions (3/4 in, jam-nutted, 3 mm
  behind the bay's front plate); a 3/4 to 2 x 3/8 in tee and a 2 x 3/8 to
  1/2 in return Y (the rear motor's return used to stop beside the
  front's); the motors' jackets -- AMK leaves the jacket to the user: it
  is the 1.5 mm annulus between the motor and the sleeve, fed through two
  G 1/8 ports in bosses on the end cap (`corner_mounting`), each with a
  3/8 in tail; the header tank (a hollow 60 x 1.5 tube with 2 mm ends, a
  filler neck and its 0.9 bar cap, outlet and overflow tails) and the
  OBP catch can (hollow, its lid, inlet and breather). The motor's lead
  leaves through an M20 gland in the cap. The front hoses run clipped to
  the shroud's outboard wall, the rear ones on stand-offs by the rear
  bay's rails (the app's clips); from there each tail, a span of the
  hose's one route stating its cut length, is checked over +-30 mm of travel
  and the rack to either lock with the app's route_report over a motion
  study (`stage_systems.routes_over_motion`): `systems.json`
  `cooling_hoses`
  ([the plumbing](#cooling-two-circuits-a-radiator-in-each-sidepod)).
  **What is saved is what was checked**: posing the suspension through
  the studies re-solved each flexible route, and the car was saved with
  the routes where the last pose left them (the front motor's tails into
  the radiator); each route is set back as it stood before the studies
  (`routes_over_motion` `restored`: the length each moved, 0 on the
  last build), and `route_report` runs after them on the saved state. The
  front tails keep 2.55 mm off each other there, the return 2.57 off the
  upper wishbone (both checked to 3.5), and the supply bends on 15.4 mm
  against 33.25: open, as on main.
- **Every coolant hose is the car's hose route** (docs/assemblies/routing.md):
  `hose()` keeps its barbs and clamps, gives each barb a Frame (at its
  root, Z out along it, its stub the barb plus 5 mm, its bore the clamp's
  band), and declares the hose from barb to barb through its via points
  (the shroud's and the rear rail's P-clips, which the app places, are
  stops on it); the app
  solves the smooth run and writes it as a part in the `Routes` folder,
  both hands. The types are the project's (`fs_silicone_*`, the
  generator's sizes with the Samco sheet's inside radii). `T 7.2` reads
  `route_report`: as built, every hose but the header's bends tighter
  than its type allows (the 3/4 in ones 15-33 mm against 77, the 3/8 in
  motor hoses 9-17 against 33): short runs between barbs that face each
  other off-line, which on a real car are moulded hoses or elbows, and
  via points the generator set as polyline corners. The rule reads FAIL
  until those are moulded types or the barbs move.
- **Units on the LV plate** (`unit_bodies`): the VCU200's anodised case,
  ribbed lid and two sealed connectors (the harness's trunks now leave
  from them), the SD-25 DC-DC's case and terminal block, the fuse block
  with its six fuses under a clear cover, the printed BSPD and SDC boxes
  with their lids and connectors, the crash sensor's housing and red
  reset button. **The inverters**: the cold plate and, per AMK's drawing,
  each channel's power module, boards on four posts and the X-braced top
  frame, the connection board and DC link between them. The LV battery's
  40 cells, the master switches (HELLA's flange, key and body with its
  studs), the TSMP sockets, the side shutdown buttons (M22 45 mm
  mushrooms), the TSAL (a ring lens on its core), the brake light (body and
  red lens), the HV plug (its body, latch and cable seals; the HV cables
  leave its back), the APPS and BSE sensors, the brake unions, the
  harness's snap hooks; inside the TSAC the AIRs, fuse, precharge relay
  and resistor, the IMD and AMS boards, the fans and the connectors
  (`fs_accumulator._item_shape`, inside the envelopes the holds and
  clearances were sized on). The steering U-joints are yokes and a cross.

- **Folders**: `Systems (car)` was 408 leaves in one list. It holds one
  sub-assembly per system now (`fs_systems.GROUPS`), each with its parts
  and their fasteners: TS bay and inverters, LV system, Cooling, Shutdown
  circuit and lights, Dash and driver controls, Harness, Driver safety
  IA and jacking, Brake lines; the mass budget's rows read the folder
  (`fs_systems.FOLDER_GROUP`). `Bodywork (car)` (166 leaves) is two:
  the body panels with their tabs, floor and screws, and the undertray,
  nose and sidepods with theirs. The suspension assemblies (262 leaves,
  most of them fasteners) keep their shape: their mates and motion
  studies are the corner stage's, made in one assembly, and a folder per
  corner would have to carry the studies across sub-assemblies.

- **The wings sideways** (`fs_wing_brace`, the aero stage's `lateral`):
  the rear wing stood on two 8 mm CFRP pylons in the car's lengthwise
  plane with nothing across them. Two stays now cross between them (an
  X in rear view, 40 mm apart so they pass): each a 4130 1/2 x 0.035 in
  tube on two SKF SAKAC 6 M rod ends pinned in machined 6061 clevises
  bolted through the pylons (two M6 each), from one pylon's upper inner
  face (z 660) to the other's lower (z 405). With the main element over
  them and the frame's rear top cross under them, the pylons are a braced
  frame. The lateral case: the wing's mass at 2.4 g (1.6 g cornering x
  1.5 for a kerb) plus its endplates' side force at 25 m/s and 15 deg of
  yaw (q x 1.5 plates x S x pi AR / 2 x yaw), a load case of each wing's
  laminate shell study ([laminate shells](#the-wings-and-the-undertrays-studies-are-laminate-shells):
  the inertia over the elements' skins by area, the side force on the
  endplates; in the rear wing's model the stays are steel strips of the
  tube's area fused to the pylons). Requirements: deflection <= 5 mm
  (MARGIN: so the loaded wing stays inside T 8.2's box), FoS >= 2 on the
  laminate's governing index, the sideways mode >= 25 Hz (over wheel
  hop), now a modal study on the same shells (the mode carrying the most
  effective mass sideways; the Rayleigh estimate from the static sway
  beside it). `aero.json` `lateral`: the rear wing 159 N (139 of it
  inertia), 0.69 mm, FoS 14.7, its sideways mode **42.4 Hz** (Rayleigh
  60), the front wing 87 N, 0.48 mm, FoS 17.2, **52.8 Hz** (Rayleigh 46).
  Each stay by hand: 249 N along it with all the force on one, buckling
  at 10.5 kN (42 x).
- **The rear pylons' top** (`fs_aero.rear_wing` `pylon_top`,
  `pylon_knee_z`): each pylon's top edge is a rib inside the main
  element, fused to both skins, from x 1560 to 79 % of the chord; its
  rear edge stands up at x 1700 to z 752 (16 mm under the element's
  underside there) and runs on to the rib's end, so the pylon meets the
  skins ahead of the trailing 15 % (filled in the part, open skin edges
  in the shell study) and still backs the flap brackets under the flaps.
  Straight up at x 1700 its corner met the element 6 mm off the trailing
  edge once T 8.2.4 moved the wing forward, and the laminate's factor
  read 1.97 sideways there, 1.23 and 1.33 under T 8.3.1's 200 N on the
  main element and flap 2; now 14.7, 18.5 and 4.6, the governing point
  the main element's skin at the pylon's front (x 1561). (6 mm flap
  brackets instead held the corner sideways, 5.1, and took the main
  element's 200 N case to 0.75 there; the rear edge stopped at z 700
  left the brackets nothing under the flaps, and flap 2 moved 7.9 mm.)

**The boxes and cylinders that stay, and why** (each is what a sketch of
the part would give): the weld-on tabs, brackets, panels and plates (cut
from sheet); the turned spacers, the P-clips' loops, the stays' and the
jacking bar's tubes, the lap eye brackets' collars; the radiator's
core (a finned block is a block to the outside) and the shroud's walls;
the TS bay enclosure's flange strip and centre rib; the accumulator's
busbars, FR4
liners, separator and covers; the BSE manifold, the accelerator's stop
block and pad, the brake tee (machined blocks); the wing mounts'
welded plates and the firewall's stand-off blocks (fs_car_mount); a
micro-switch's case. The last envelopes are drawn now: the dampers (the
TTX25's head, adjusters, body, collar, seat and bump rubber, and a
Hyperco spring of its own, its seat 45 mm from the rocker's eye where
the pushrod clears it), the master cylinders (Tilton's body, port boss,
two-bolt flange, pushrod and boot), the TSAC's maintenance plugs
(housing, plug, handle) and each segment's AMS slave (board, IC,
transformer, headers and the sense looms), the steering's pinion and
column bearing housings (6061 round their bearings; they were solid
steel). The column hangs from the front hoop's top bar by a 4 mm steel
hanger beside the display (y -98) and a carrier square to the column
round its bearing; the carrier is no wider than T 4.2.1's 50 mm band
where it dips into the cross-section template, its arm out to the
hanger 3 mm over the template's top.

## Brakes, restraint, the impact attenuator and the jacks (round 4)

`fs_brakes.py` and `fs_safety.py` lay these out as `fs_systems` data
(`fs_systems.design()` calls them), so they are built, welded, bolted,
jointed and sourced as the systems are, in `Systems (car)`. The numbers
below are in `systems.json` `round4` (and its `extra_rules`).

### The brake system

- **Two circuits (T 6.1.2)**, the front from a Tilton 76-750 (3/4 in)
  and the rear from a 76-875 (7/8 in), the pedal stage's choice
  ([the brake test](#the-brake-test-in-111)), each through its top -3AN
  outlet (the end port is
  plugged: a fitting there would stand ahead of the bulkhead's rear plane,
  T 3.20.1) into the BSE manifold (its pressure sensor), so the BSE reads
  each circuit. The front circuit tees in the manifold; the rear one in a
  -3AN bulkhead tee on the firewall's TS face, its run's leg through both
  layers to a jam nut on the driver's side (`fs_brakes.rear_tee`; T
  4.8.2: the solid fitting fills the hole, where the line's bore through
  a grommet was a line of sight).
- **Hard lines are the car's rigid routes** (docs/assemblies/routing.md):
  each from its port's Frame (the cylinder's `brake outlet`, the
  manifold's `line ...` frames, the union's and the tee's) through via
  points on the frame, bent by the app on the tube's own minimum radius,
  the library's `brake_tube_4_75_cunifer` (3/16 in Cunifer, 4.75 x 0.7,
  14.25 mm = 3 x OD; the generator bent them on a 6 mm former, less where
  its retry loop shrank it). Each line is its own part in the `Routes`
  folder, bought by the metre, its cut length and bend table the route's
  (`list_routes`); `fs_brakes.corners` is the generator's copy of the
  corners, for the firewall's holes. At 14.25 mm a
  right angle needs 14.25 of straight on each side and each port keeps
  its 7.1 mm stub, so the lines leave the manifold's side ports ~21 mm
  before they turn (the front left one straight up out of the left face
  and back to its union on the footwell's first diagonal), and the rear
  trunk no longer runs free across the cockpit: out of the manifold's
  rear face it runs back over the pedal tray and up beside the footwell's
  first post (clipped to it), runs inboard of the
  upper side rails (the bulkhead's support, then the side impact
  structure's upper tube) over the TS duct, comes down into the main
  hoop's plane between its low V and its cross tube (24 mm off each) and
  straight back onto the tee's leg there, 18 mm ahead of the firewall.
- **Clips**: rubber-lined 3/16 in P-clips (Automec, `Brake line P-clip
  4.75 mm`), at most 450 mm apart along each line (the route's
  `max_unsupported_mm`, `clip_spacing`; the usual 12-18 in of brake-pipe
  practice, an ESTIMATE), **where the app finds them**
  (`fs_clips.place_routes`): `route_clip_sites` on the frame, the pedal
  box and the firewall's TS face finds a line's straights (off its bends),
  and `clip_route` places each clip along its straight -- on a steel
  stand-off welded to the tube, cut to the exact length the site stands
  off (clip_route's dry run measures it on the B-Rep; a clip off its
  straight by the difference fails `clip_off_straight`), its cap tapped
  M5, or on an aluminium block on the pedal box's tray or the firewall,
  bolted through. A stand-off leans with its clip where the straight
  leans off the tube (docs/assemblies/routing.md#clip-sites).
- **Unions**: a -3AN bulkhead union through a 3 mm tab on each
  footwell's first diagonal (since the bulkhead rose it runs down from
  the bulkhead's top corner to the rail's kink: the union at x -330,
  behind the pedal tray, pointing out and down; the side panel opened
  round the union, its tab and the hose) and on each rear bay's first
  diagonal (low, the tab on its inboard side: outboard, the line's first
  bend sat in the main hoop's leg), pointing out of the frame toward its
  corner. Placed with the app's hose solve over the motion: on the
  footwell's first post the end cap's swing to either lock made the
  front hose 170 to 330 mm taut over the poses; at x -250 on the
  diagonal 285-308, a window no cut length fitted (305 did not reach,
  316 bent to 48.5 mm).
- **On the corner: a hard line into the caliper.** The ISR's port is on
  the inboard half's leading end, ~25 mm under the rim's barrel; a -3
  hose turning there bent to 11.3 mm (its minimum is 50.8). So a 3/16 in
  Cunifer line (`Brake line <axle> upright`, a rigid route bent on 14.25
  mm) leaves the port along the end face, turns into the channel between
  the upright and the rim (r ~114: 5.4 mm off the rim, T 2.6.4; ~2.6 off
  the upright), runs inboard along it, steps down to r 85 out of the rim
  and into a -3AN bulkhead union in an ear of the motor's end cap
  (`corner_mounting.EAR_*`, -17.5 deg, the cap's plate carried out to
  r 96 and 6 mm thick there). Its corners are points of the caliper, so
  it rides with the corner. That is how FS cars with the caliper buried
  in a 10 in rim feed it.
- **Flex hoses are the car's hose routes**: Goodridge -3 PTFE braided
  (the library's `brake_hose_3_ptfe`, 2 in minimum radius), from the
  frame union's `hose ...` frame to a Goodridge 45 deg female hose end on
  the cap union's inboard cone, cut to `fs_brakes.HOSE_LEN` (fixed: a
  made-up assembly; front 400 mm, rear 305).
- **Over travel and lock** (`stage_systems.routes_over_motion`, the
  app's route_report over a motion study,
  docs/assemblies/routing.md#over-a-motion): the suspension flexible in the
  car, a study per rack position over +-30 mm of travel, each hose ending
  on its hose end on the cap's union (both the motor's), at its cut
  length: it
  must reach with 2 % to spare over the shortest run keeping 2 in, bend no
  tighter than 2 in and keep 10 mm off the wheel. Front 400 mm against a
  reach of 388 at most, tightest bend 56.5 mm; rear 305 against 293, 60 mm.
  `T 6.1.8` reads both that and the app's `route_report` of the hose
  as built. Each run is one `route_report {studies}` over its axle's
  studies (the suspension in one configuration that leaves the rack free,
  each study holding it), its rows the worst of them, naming the rack,
  the sample and the angle (`worst_at`).
- **The pedal box**: the cylinders, their reservoirs (Tilton 72-577), the
  reservoirs' -4 feed hoses and the balance bar (Tilton 72-250) are each
  their own part now (`Master cylinders` was two cylinders and two
  reservoirs in one row). The cylinders sit 2.50 in apart, the bar's
  clevis centres (Tilton: within 0.1 in; they were 70 mm); the second is
  the first's mirror image, so each one's lower flange bolt is outboard
  (inboard, the second's met the brake pedal's pivot bolt). The reservoirs
  stand on a shelf welded to the MC bracket (they stood on nothing); the
  bar's bearing sleeve is pressed into the pedal's bar bore, each clevis
  pinned to its cylinder's pushrod.

### The brake test (IN 11.1)

IN 11.1.1 asks all four wheels locked in a straight stop, with the TS
switched off (IN 11.1.3: no regenerative torque). `fs_brakes.lock_forces`
predicts it as the `calc` row `IN 11.1.1`, which the `test` row `IN 11.1`
reads, per circuit: the controls' pedal ratio (4.12), each circuit's
master cylinder and its calipers, the balance bar's range
(`fs_controls.BIAS_RANGE`: the push to the front cylinder 0.40-0.60), the
disc's 88.5 mm effective radius, the pads' 0.45, the Hoosier's peak 1.60
(`fs_laptime.MU`) at the loaded radius, and the car's mass, CoG height and
front share with its driver (`car_mass`). Quasi-static and rigid: the
first axle locks where its brake force meets mu of its load under the
deceleration both brake, the second where its own meets mu of its load at
mu g. `car_dynamics` computes it, `car_rules` reports it on `Car with
driver`.

**The parts.** The rear locked first at every setting the bar allowed
(the ideal front share 0.736 against the bar's 0.60, the same caliper and
bore on both circuits). Two real parts move it:

- **ISR 22-048 at the front** (`fs_corner.CALIPER_FRONT`): the 22-049's
  four-piston sibling, 4 x 25 mm (two a side), 0.46 kg; the rear keeps the
  22-049 (one a side). The front circuit's gain doubles (793 against
  396.5 N of brake force per MPa). Its length and pad pitch are
  ESTIMATED (108 mm, 84 mm between the mounting bolts) until ISR's
  drawing is read; it turns 8.6 deg further round the disc than the rear
  so its inlet end stays where the rear's is (`fs_corner.caliper_angle`),
  inside the rim's channel the hard line runs in.
- **The master cylinders**: of every pair of Tilton 76-series bores, those
  whose bar brackets the ideal front share over mu 1.4-1.8 (0.715-0.786 on
  the spec's car), and of those the least pedal force for 1.5 g at the
  ideal whose BOTS still latches before a failed circuit's least travel
  (T 6.2.1, `fs_controls.bots`) with each good circuit still reaching its
  1.5 g pressure on the pedal's stop (T 6.1.2): **76-750 front, 76-875
  rear**, the bar's front share 0.645-0.803, the ideal at 0.525 of its
  range.

The lighter pairs fail T 6.2.1's travel, not the balance: the front
circuit's eight pistons take twice the rear's fluid, so a smaller front
bore is a longer stroke, and the BOTS must latch past the full travel and
before a failed circuit's. 5/8 + 0.700 (343.6 N on the spec's car) latches
at 19.3 deg against 16.2; 0.700 + 0.8125 (445.5 N, under the 450 target)
at 15.21 against 14.95, 0.26 deg short; 3/4 + 7/8 latches at 13.46 against
14.47 (`controls.json` `pedals.bores_passed_over` lists the pairs passed
over). The fluid figures behind the travel (`MC_DEAD`, `CAL_TAKEUP`,
`CIRCUIT_MM3_BAR`, `BAR_COCK_MAX_DEG`) are ESTIMATES: measured on the car,
0.700 + 0.8125 may pass and is the first pair to try.

The car as built (331.3 kg with its driver, CoG 260 mm high, 46.7 % on the
front; the ideal front share 0.737, the bar's 0.645-0.803; the first
column the push to the front cylinder):

| push to the front | locks first | rear locks at | front locks at | all four at |
|---|---|---|---|---|
| 0.400 (the bar's rear end) | rear | 623 N | 836 N | 836 N |
| 0.500 | rear | 656 N | 669 N | 669 N |
| 0.507 (all four together) | rear | 659 N | 660 N | 660 N |
| 0.600 (the bar's front end) | front | 812 N | 532 N | 812 N |

The bar now brackets the ideal: the rear locks first toward its rear end,
the front toward its front end, and both together at 0.507 of its range,
where all four lock at 660 N. Under T 6.1.10's 2 kN at every setting the
row passes at 660 N; its negative control is the bar's rear end, where the
rear locks first: the row must report the front's 836 N there, not the
rear's.

**The pedal force for 1.5 g** at the ideal balance is 513.9 N on the
spec's car (280 kg with the driver, the bores' design case) and 618 N
on the car as built, against the 450 N target (`pedal_force_target_met`
false in `controls.json`): the least the BOTS allows with real bores. T
6.1.2's one circuit on the stop reaches 663 bar in the rear circuit
against its 26 (the front failed) and 239 bar in the front against its 39
(the rear failed): the 76-750's smaller bore makes the front the tighter
of the two.

**The bar as set: the fronts lock first at every speed** (round 20,
`fs_brakes.set_balance`, the design row `dyn brake_front_leads_pct`).
The ideal above is a standstill's on rigid tires. At speed the downforce
(the CFD's ClA at its front share) adds load to both axles and the
deceleration rises with it (1.55 g at rest, 1.93 g at 33.3 m/s), and the
tires' friction falls with load (`fs_dynamics.MU_SENS`): on the nominal
tire the ideal front share falls from 0.697 at rest to 0.686 at top
speed, and on a rigid tire (no load sensitivity) it rises to 0.746 there.
The bar was at the standstill's 0.733, which the rigid reading passes at
speed. It is now set 0.015 over the most front-heavy ideal over the speeds
(0, 10, ..., 33.3 m/s) and the sensitivities (0, 0.06, 0.12, 0.2): **0.761
of the braking to the front**, 0.540 of the bar's range (0.502 before).
The fronts' share over the ideal is then 6.4-7.5 % on the nominal tire
from standstill to top speed, and 1.5 / 4.5 / 6.4 / 8.8 % at the
sensitivities' worst speed; the lines read 49.7-62.3 bar front and
31.2-39.0 rear over the speeds. The pedal force for 1.5 g at the set bar
is 627 N; IN 11.1's all four lock at 749 N there, against T 6.1.10's 2 kN.
What the bar cannot see: the downforce's shift with pitch (the CFD is at
the static ride height), and regeneration, which IN 11.1.3 turns off for
the test and the car's model does not split. The track simulator reads
the balance as `ideal_front_share`; the bar as set is `set_front_share`
in `car_dynamics.json` `brake_lock`. Rear anti-lift under braking is 6.0
% (`fs_hardpoints` `ACHIEVED.rear.detail.anti_lift_brake_pct`), front
anti-dive 18.6 % (its target 20): the pitch the rear springs allow is
the front wing's clearance row's (below).

Writing the test found the corner's sizing wrong by two:
`fs_corner.brake_check` divided the clamp by both of the opposed caliper's
pistons, where each pad is pushed by the one on its side. Fixed
(`piston_area_a_side`).

### The driver's harness (T 4.5, T 5)

A six-point FHR harness to FIA 8853/2016 (Schroth Profi II-6 FHR: 3 in
lap, 2 in shoulder straps, allowed with a frontal head restraint, T 5.2.1;
part number to confirm), one part (one purchase), 1.5 kg by estimate.

- **Reclined seat (50 deg, T 5.1.4)**: the lap belts at 71.2 deg in side
  view from the eye they pivot on (T 5.4.5: 60-80), the crotch straps at the lap anchors with the
  driver sitting on them (T 5.6.1's second setup; reclined, so they carry
  tilt-lock adjusters, T 5.2.1).
- **Lap and crotch anchors** (T 4.5.2: two M8 8.8 at each bracket): a
  machined 4130 eye bracket (a 56 x 18 x 6 flange, a 22 mm collar and the
  eye's ring in one; the ring pivots the hook in side view, T 5.4.3) on a
  4130 pad welded on the seat cross at |y| 233, between the seat's side
  (229) and the lower rail (248), its saddle coped round the tube's top
  half; two M8 8.8 socket heads either side of the eye along x (20 mm off
  it, 10 mm of thread in the pad), the ring standing in the lap belt's
  vertical plane where the eye bolt's stood. The snap hook hangs
  through the eye along the belt's pull (its bottom bar in the eye's bore,
  its top edges on it: the clip joint), the lap belt and the crotch strap
  sewn round its top bar through its slot, as wide as the belt. The
  crotch strap is sewn to the belt's underside 20 mm up and runs down
  inside the seat's side to the pan and on it to the groin (it was a plate on edge from the hook that
  dipped through the pan, 3230 mm^3 in the seat that the clash sweep's
  driver exemption passed: "Driver" matched the harness's names). 19.5 kN a side together (T 4.5.4) is the frame's case at the lap
  node (`fs_frame_beam`). The seat is notched at each rear corner for the
  anchor and its belts (T 5.4.2: through the seat at the bottom of its
  sides; T 5.3.3: the notch rolled or grommeted).
- **Shoulder anchors**: the seat's back is 21 mm in front of the bar, so
  a 5 mm 4130 tab is welded on the bar's top at y +-100, the
  strap's end fitting (a 4 mm steel plate) on it with two M8 8.8 along
  the strap, 22 mm apart, their middle 32 mm over the bar's axis (T
  4.5.2; T 4.5.5: steel over 1.6 mm, no test): 200 mm apart (T 5.5.4),
  the strap -11.1 deg from the shoulder (T 5.5.5: +10 to -20). The
  harness struts' nodes on the bar stand 30 mm outboard of the tabs (y
  +-130, `fs_frame.HARNESS_STRUT_Y`): on them, the struts' bolted forks
  stood in the tabs and the strap's end fittings (81 and 129 mm3 in the
  clash sweep); there they clear both by 9 mm, and the anchor's pull
  reaches the strut through 30 mm of the bar, in bending: T 4.5.3's 2 x
  13 kN reads 280 MPa there against the welded 300 (1.07; 1.83 with the
  struts under the anchors). A slot in the seat's back
  for each. The
  strap is looped through the fitting's slot round its end bar and lies
  flat on the fitting (edge-on: the bolts are horizontal), turning
  through 90 deg to lie flat over the shoulder.
- **The driver is held**: the camlock lies on the driver's trunk and a
  clamp joint (the belts worn tight, T 5.2.3) joins them, so
  `check_attachment` credits the driver through the harness, its eye
  brackets, pads and tabs to the frame. The driver is no part of the car
  (nothing bought or made), so `Car` is the product (its `sourced`
  requirement covers every row) and `Car with driver` places `Car` and
  `Driver`: the `attached` requirement, the mass with the driver and the
  renders read it.

### The impact attenuator and the AIP (T 3.17, T 3.19)

`fs_safety.ia_aip`, its rows in `systems.json` `round4` (T 3.17.1-3,
T 3.17.5, T 3.17.7, T 3.19.1) and `aero.json` `extra_rules` (T 3.19.4).

- **The standard IA, no test**: FSAE's Type 12 (SAE drawing FSAE-IA-12,
  Impaxx 700 foam, 0.70 kg): a frustum 14 x 12 in (355.6 x 304.8) at its
  base, 10 in (254) deep, 8 x 4 in at its front (its sides at 16.7 and
  21.8 deg). Centred on the AIP (z 125-440); 200 mm ahead of it its
  section is 236 x 145, the required 100 x 200 x 200 volume's top at z
  332.5 (T 3.17.2: <= 350); no wider or higher than the AIP (370 x 315). T 3.17.7's
  conditions: a 1.5 mm steel AIP welded round its whole perimeter to a
  steel bulkhead (as built), a bulkhead 395 x 340 outside (<= 400 x 350:
  no diagonal asked; it has one), nothing non-crushable in front view of
  the AIP (T 3.19.4, below). It replaces round 4's tested honeycomb block.
- **Its attachment (T 3.17.5, T 3.2.8)**: the rule allows four M8 8.8
  critical bolts (T 10), or an adhesive that carries 60 kN in any
  direction; for the standard IA T 3.17.7 asks an adhesive of 24 MPa shear,
  and T 3.2.8 halves every nominal adhesive value. 3M DP460's 31 MPa
  halved is 15.5: under 24, so it is **bolted**: eight M8 x 65 8.8 ISO
  4017 (`fs_safety.IA_HOLES`, the drawing's 12.0 x 9.8 in pattern, corners
  and mid-sides), each through a 9 mm hole counterbored 26 mm into the
  foam to a flat seat 50 mm from the AIP, an ISO 7093 washer under the head
  and a nut on the AIP's back. Single shear at the AIP 140.5 kN, tension
  210.8 kN (8 x As 36.6 mm^2). A bond would need 60 kN / 15.5 MPa = 3870
  mm^2 at the least (the base is 108 400 mm^2): what limits it is the
  foam's own tensile strength, which SAE's sheet does not give.
- **The AIP**: 1.5 mm steel (T 3.17.3's baseline) welded round its
  perimeter on the bulkhead's front face, out to the tubes' centrelines and
  not past their outsides, eight 9 mm holes for the IA's bolts.
- **T 3.19.4**: the AIP's bottom edge is over the front wing in front
  view. The front bulkhead's bottom member is at z 125
  (`fs_spec.BULKHEAD_LOW_Z`), not on the floor: the continuous main
  element's top is 106.3, so the AIP (to the tubes' centrelines, z
  125-440) clears it by 18.7 mm (the aero stage asks 10), and the flaps
  stay outboard of it (|y| >= 226 against the AIP's 185). Nothing
  non-crushable is in front view of the AIP, no physical test is asked;
  the third method holds (95 kN + the wing mounts' 19.3 kN fuse = 114.3
  kN <= 120). The IA rose with the bulkhead (centred on the AIP): the
  required volume's top is at 332.5 (T 3.17.2: <= 350). The nose comes
  down round the IA's base (its rear station from z 125, 3 mm off the
  foam, `fs_bodywork.nose_rear_z0`), over the main element, which runs
  under it.

### The jacks and the push bar (T 13.1, T 13.2)

The car carries the pickup points only (`fs_safety.jack_and_tow`): the
front jack lifts under the footwell's floor cross at the lower rail's
kink (x -100; the bulkhead's bottom tube, raised over the front wing, is
out of reach of a jack slid in under the wing), the rear one under a
300 mm 25.4 x 1.65 4130 bar on two stubs welded to the rear bottom tube,
33 mm over the diffuser's top; both points carry T 13.2.4's orange
triangles. The push bar pins through a 6 mm 4130 eye welded on each rear
upright, rearward at z 175-225. The jacks and the push bar themselves are
the team's equipment, in their own project
([below](#team-equipment-t-13-ev-71-ev-81)).

### Team equipment (T 13, EV 7.1, EV 8.1)

`fs_equipment.py` and `stage_equipment.py` (receipt
`scratch/fs_ev/equipment.json`, project `equipment.lob`).
The push bar, the two jacks, the TSAC hand cart and the charger, each a
sub-assembly of `Team equipment`, never in the car's project or its mass.
They are designed from the car's numbers: the eyes and the jacking points
from `fs_safety` on the frame graph, the mass and CoG from `car.json`, the
wings' plan from `aero.json`, the TSAC from `accumulator.json`. The car's
pickups, its tires and the TSAC are references (`in_bom` false). The stage
opens `aero.lob` read only (never saved) and measures the jacks as they
are slid in, and the push bar, against the wings and the undertray.

- **Push bar** (T 13.1; 11.3 kg): E355 30 x 2 tube bent on a 60 mm
  former, red. Each arm ends in a fork round the car's eye and a 12 mm
  ball lock pin (KIPP K0790 family) through the eye's 12.5 mm hole (pin to
  eye 0.25 mm, `measure`). The arms run back under the rear wing at the
  eyes' height (172 mm under it, 92 mm over the diffuser) and rise behind
  it to a 900 mm handle at 950 mm: two people side by side, standing
  erect. A 3 mm board between the posts carries the HV glove case (Peli
  1400, latches without tools, two pairs of Salisbury E011R/10 Class 0
  gloves inside), a Fluke 117 (CAT III 600 V) with TL175 leads in a
  strapped cradle, the HVD's dummy (Amphenol C270006809, the Mini MSD
  receptacle's dust cap) latched on a printed copy of the receptacle's
  mouth (EV 4.8.3), and the placard with the university's name (a
  placeholder; the letters are a decal). T 13.1.4: two people's 1 kN along
  the pinned bar bends each arm by its offset from the pin-handle line,
  274 mm: 119 MPa, 3.0 on E355's yield (0.32 g on the car with driver).
- **Jacks** (T 13.2; 12.7 kg with the two removable handles). Every wheel
  is driven, so both ends come up: the lift at the pickups is the droop
  (`fs_hardpoints.DROOP_MM`, 30) + the tire's growth to its free radius
  (8.6) + 75 + a margin: 124.6 mm, the wheels 86 mm off the ground (the
  tires' references hang at full droop; the app reads their bottom at 86.0).
  Each is a lever jack whose saddle (200 mm across, lips either side of the
  tube) rides level on an M10 pin at the arm's end, and a prop holds the
  lifted arm; the handle comes out (T 13.2.3). The front one slides in
  under the front wing on two PA6 rollers at its pivot (x -872: the arm
  8.0 mm under the wing, the rollers 4.8, the handle 13.2) and reaches
  back under the footwell's rising floor to the floor cross at the lower
  rail's kink (x -100: the bulkhead's raised bottom tube is out of a
  jack's reach under the continuous wing), lifts through 9.7 deg; its
  arm is 70 x 25 (762 mm of lever: at 30 wide it read FoS 0.9 on S355);
  its prop is pinned through the arm and stands on a 240 mm foot.
  The rear one stands behind the diffuser's trailing edge on a base whose
  skids run forward under the diffuser; its 70 x 14 arm lies along the
  diffuser's 12 deg (4.7 mm over it, the saddle's cheeks 3.5) and lifts
  through 36.5 deg; its prop hinges on the base and bears on the arm.
  Lifted, with the driver in (322 kg): the CoG is 98 mm inside the two
  saddles and 130 mm inside the jacks' ground contacts, a 14 deg tip angle
  (808 N sideways at the CoG to tip it); every jack part's app box is
  inside the car's plan (the frame graph's hull, the wings' boxes, the
  nose, the undertray), the worst corner 1.6 mm inside the rear wing's
  trailing edge. The arms: 170 and 129 MPa at the pivot (2.09 and 2.75 on
  S355), the props 4.3 and 4.1 kN.
- **TSAC hand cart** (EV 8.1; 35.7 kg, 85.1 with the TSAC): a 30 x 2
  welded frame and a 3 mm deck on four Blickle 260 mm pneumatic castors
  (L-P 261R swivel, B-P 261R fixed: EV 8.1.10). The TSAC (a stand-in:
  `accumulator.json`'s container and its four brackets, 49.4 kg) is bolted
  through the deck and the frame at the car's bolt pattern (EV 8.1.8),
  inside the cart's plan (EV 8.1.9). The dead-man brake (EV 8.1.3): a
  compression spring presses rubber shoes on the fixed wheels' tread; a
  lever on the handle lifts them through a cable only while it is
  squeezed; 240 N against the 183 N that stops the loaded cart from
  walking pace in 0.5 m (EV 8.1.4, hand check). The firewall (EV 8.1.7):
  the cart's width (650 mm, its castor plates), 1.5 mm aluminium to 1.3 m,
  UL94 V-0 polycarbonate from 1.3 m to 1.47 m (>= 300 mm over the 1.0 m
  handle and the TSAC's 523 mm top), the EV 5.3.5 label on it under 1.3 m
  (EV 8.1.11). Footprint 980 x 650 against 1200 x 800 (EV 8.1.12).
- **Charger** (EV 7.1; 25.4 kg): a TC Charger HK-LF-540-12 (6.6 kW, 0-720
  V / 0-12 A, CAN: set to 588 V and 11 A, 3.7 A a cell) and a steel control
  box on a welded stand. On its door: a 45 mm push-type emergency stop
  (Eaton M22-PVT45P-MPI), red IMD and AMS lights, a green TS OFF light,
  TS+ / TS- 4 mm shrouded sockets on an orange field, and a label under
  each and for the lead (EV 7.1.8); the charging lead orange (EV 7.1.4).

`check_sources` passes on every item (bought 49, made 27, unsourced 0);
`check_attachment` holds every part to its item's frame or stand but the
two jack handles (loose tools); every tube a screw passes is drilled for
it (`fs_equipment._drill_tubes`, a screw crossing two tubes where they
meet drills both), so `fit_fastener` fits 51 of the 52 joints and the
clash sweep finds nothing to resolve. The 52nd is the front jack's pivot,
placed as stated: rollers, lever and handle stack to 241 mm of grip, past
any M12 ISO 4014 makes (120), and a pivot that long is a threaded rod and
two nuts, which the app has no standard part for. Not modelled: the charger box's inside (the charging SDC, the
TSMP resistors, the IMD's line to the charger's case: EV 7.1.7, 7.2), the
mains cable, the brake's cable run, the letters of the names. Not checked
(`verified` false in the source): the Peli 1400's and the Fluke's
envelopes and masses, the B-P 261R, the KIPP pin, the Rittal box's order
number, the polycarbonate grade, the brake lever and spring; the castors'
and the charger's envelopes are estimated. The car's own items T 13.2.4
(orange triangles) and the drivers' equipment (T 13.3, T 13.4) are not
here.

## The frame

`stage_frame.py` (receipt `scratch/fs_ev/frame.json`). 51.01 kg with the
accumulator's tabs (app `mass_properties`, 4130 at 7850 kg/m^3; 49.21
before round 26's main hoop top): 43.14 of tube, 7.40 of [bolted
joints](#the-bolted-joints) (forks 3.33, tongues 3.66, washers 0.41) and
0.48 of tabs; torsional stiffness 3153 N m/deg (the app's beam study);
every rule case and every design case passes (the SES main hoop case the
closest: 174 MPa in the top's post, a factor of 1.03 on the welded 180;
then the accumulator's 40 g at 1.05 and the shoulder belts' T 4.5.3 at
1.08, 277 MPa in the shoulder harness bar, since the harness
struts' nodes stand 30 mm outboard of the belts' anchors and the bar
carries the pull to them in bending; 1.83 with the struts under the
anchors).

### The analysis is the app's beam study

`fs_frame_beam.py`, on the frame as built (its Copes say which members
meet) and on its structural members alone:

| study | held | cases | judged at |
|---|---|---|---|
| torsion | the rear pickups, pinned (rigid tabs) | 1000 N m through the front pickups, vertical | >= 2500 N m/deg |
| car braking 1.5 g, cornering 1.6 g, bump 3 g, traction 1 g (`car_loads`, [below](#the-frame-under-the-cars-loads)) | three supports (3-2-1) that carry under 150 N | what each suspension mate puts on the frame; the sprung car's inertia balancing them | 4130's 435 MPa over 1.5 |
| rule cases, structural members only | the hoops' feet, the rear bay's lower corners | T 4.5.3 shoulder 2 x 13 kN at +10 and -20 deg, T 5.5.2 2 x 7 kN at both, T 4.5.4 2 x 19.5 kN, T 5.7.3 890 N, SES main hoop 5 / 6 / -9 kN, EV 5.5.8 40 / 40 / 20 g at the accumulator's mounts | T 3.2.4 welded: 300 MPa (ultimate) for T 4.5.3 / 4.5.4, 180 (yield) for the rest; SES top <= 25 mm |

- **Which strength where.** T 3.2.4 takes the lower of its own values and
  the material's, so 4130's 435 MPa never raises a rule allowable: the rule
  cases use the welded 180 / 300 MPa (a beam's peak is at its end, a
  weld). T 4.5.3 and T 4.5.4 ask the anchorages to support their loads, so
  the welded ultimate; T 5.5.2 names the welded yield for 7 kN on the same
  structure. The design cases are no rule's: 4130's own yield with a factor
  of 1.5. 4130 is an alloyed steel by T 3.2.2, so the SES carries T 3.4.3's
  tests.
- **T 3.2.5**: a tube under 1.2 mm or 6695 mm^4 counts for no structural
  rule, so the rule cases run on a part without the free members.
- **The car's inertia**: the driver (60 % at the lap anchors, 40 % at the
  shoulder anchors), the accumulator (at its mounts, a rigid bolt group
  about its centre of mass), the frame's own tubes (gravity) and the rest
  at frame nodes weighted so the sprung car's CoG (the car's less the
  corners at their wheel centres) is the one the tire forces assume. The
  sprung car then balances each case at its own g (the three supports
  carry under 5 N).
- **The accumulator's 40 g** goes in where each bolt's tab stands on its
  tube, with the moment of what offset is left, not at the node beside it.
- **Buckling**: the app's `buckling_ratio` a member (Euler, pinned-pinned
  over the longest run between joints) times the factor asked, read from
  the results by the rows. The bent members' (the two hoops) is not judged:
  the app says so and the row lists them (`not_judged`).

| case | largest combined stress | where | factor |
|---|---|---|---|
| T 4.5.3 shoulder 2 x 13 kN at +10 deg | 277 MPa | the shoulder harness bar | 1.08 on 300 |
| T 5.5.2 2 x 7 kN at +10 deg | 149 MPa | the shoulder harness bar | 1.21 on 180 |
| T 4.5.4 lap + anti-sub 2 x 19.5 kN | 126 MPa | SIS diagonal | 2.38 on 300 |
| T 5.7.3 head restraint 890 N | 74 MPa | main hoop plane V | 2.44 |
| SES main hoop | 174 MPa | the post under the top (MH top post) | 1.03 |
| EV 5.5.8 40 g longitudinal / lateral / 20 g vertical | 172 / 171 / 144 MPa | MH base, rear bay's floor cross 2 | 1.05 / 1.05 / 1.25 |

### The frame under the car's loads

Since round 26 no load of the suspension on the frame is worked out in
Python (`corner_loads`, which resolved each tire's force through the links
by hand, and `on_tabs`, which moved each pickup's force onto a tube, are
gone). `stage_car_loads.py` (`fs_frame_loads.py`) opens the car
`car_joints` saved, and in a copy of its own:

1. places the `Frame` part, fixed, in `susp_front` and `susp_rear`, welds
   every tab to it (`add_mate {joint: weld, all}`, 57 welds) and puts
   the rockers on Frames of it copied from the chassis stand-ins;
2. adds the configuration `load path on the frame`: the skeleton's
   fastenings, the wishbones' kinematic revolutes, the anti-roll bar and
   the relations off, so the links hang on their rod ends alone;
3. solves a **reaction case** per axle and design case: each tire's force
   at its contact patch and the corner's own weight and inertia (the
   bodies fastened to the upright, weighed by the app: 14.1 kg a front corner, 13.9 a rear) on the
   upright, the dampers and the rack held;
4. gives the frame's beam study a load case of that name and reads what
   every mate of the `Frame` carries into it, front then rear
   (`load_cases_from_reactions {join}`), beside the driver, the
   accumulator and the rest of the sprung car.

The rack is held at its strip's two bolts, inboard of each lower rail: as
one hold at its middle its load went into whichever tube passes there (the
footwell's floor diagonal, 220 MPa in cornering against 136). The anti-roll
bar's arms turn free, so in roll its share stays on the dampers, an upper
bound at their eyes.

**The car is the one weighed**: the tires' forces come from `car_mass`'s
mass, centre of gravity and front share with the driver, not from the
spec's 280 kg (205 + 75). The supports' own reactions say whether the
masses and the tires' forces are one balanced instant: over 150 N in sum
fails the row.

| case | by hand, 280 kg (round 25) | through the mates, 280 kg | through the mates, as weighed | the frame as sized now |
|---|---|---|---|---|
| braking 1.5 g | 239 MPa | 232 | 279 | 282 (1.55) |
| cornering 1.6 g | 131 | 136 | 176 | 113 (3.84) |
| bump 3 g | 269 | 284 | **354 (FoS 1.23)** | 272 (1.60) |
| traction 1 g | not asked | 198 | 199 | 198 (2.20) |

The first three columns are the frame of round 25. The mates' loads agree
with the hand's to within a few percent of stress (they land on the tab's
weld and not on the nearest tube); the car's real 344 kg is what moved the
result, and it broke the bump's 1.5: the upper bulkhead supports and the
rear upper rails went to 25.4 x 2.4 for it.

Each design case is a row of the rules report (`Frame design braking 1.5
g`, `... cornering 1.6 g`, `... bump 3 g`, `... traction 1 g`: FoS >= 1.5
on 4130's yield and Euler >= 1.5), so a frame that stops holding its
suspension's loads shows there.

**The joints' own loads** come from the suspension stage's reaction cases
(`stage_suspension.joint_reactions`, configuration `load path`): the
corner's cases at the tire (the corner's inertia left on, an upper bound),
a `mate_reaction` requirement a joint that its force stays under its
bolt's double shear and its ears' bearing, each over 1.5
(`susp_hardware.joint_allowable`).

**Still by hand**: the accumulator's 40 g shared among its four bolts
(`fs_frame_beam.bolt_group`, `fs_accumulator.mount_loads`), a least-norm
share the app's `spread` load computes as well.

### Sizing

Every member starts at its role's T 3.2.1 minimum (`fs_spec.TUBE`): 30 x 2
hoops, 25.4 x 2.4 shoulder bar, 25.4 x 1.65 impact, bracing and harness
attachment, 25.4 x 1.2 bulkhead support and the members a rule case loads
("structural"), 16 x 1 the free members (pickup posts, floor crosses and
diagonals). Two are the spec's and on no ladder, the app's stock table
having neither: the post under the main hoop's top (1 in bar drilled 9.5)
and the floor cross under the accumulator's rear bolts (25.4 x 3.05, 1 x
0.120 in). `stage_car_loads.py --size`, on the project `car_loads` saved,
sets every other member back to its minimum and asks the app's
`size_members` (docs/simulation/README.md#sizing-the-members) for the
lightest sizes off the ladders (`fs_frame_beam.LADDERS`, `LADDERS_OF`)
that hold every case, a left / right pair as one group, the torsion at
2500 N m/deg; then it writes `fs_frame_sizes.json`. The loads it reads are
the frame's as last built, so a build after it reads them again on the
frame it makes.

The file carries a key of the frame it was sized on
(`fs_frame_beam.sizing_key`: the members with their nodes, roles and
minimums, the pickups' loads and the ladders). A frame with another key
prints it and fails the design row `Frame sizes (design)`, whether the
studies ran or not: before, only the studies' own rows could show a stale
file, and those are off by default.

Nine members are above their minimum: the MH base (30 x 2) for EV 5.5.8's
40 g; the upper bulkhead supports and the rear upper rails (25.4 x 2.4)
and the rear bay's posts 2 (25.4 x 1.2) for the 3 g bump; the footwell's
posts 2 (25.4 x 1.2) for braking. The accumulator's rear bolts stand 232
mm off the centreline (236 before): at 236 their brackets' ends rose 2.3
mm into the rear top cross's fork on the way out (EV 5.3.1). Four mm
further from the bay's post the 40 g lateral read 181 MPa in a 2.6 mm
floor cross against the welded 180; the 3.05 mm one reads 171, and with it
the rear lower rails, the knees and the rear diagonal, 2.4-2.6 mm to help
the cross, went back to their minimums: 1.0 kg less. The MH base's
axis is 2.3 mm over the other floor tubes' (`fs_frame.MH_BASE_OD`), so
that its underside is flush with theirs: the floor closeout and the
undertray pass under all of them. The main hoop's legs, capped through
their feet, stop at the far side of what ends there (an end a little short
of the node, as the raised base's, counts that much less:
`chassis_frame._cap_length`), so they stop flush too; the firewall V's
feet stay at the floor's level, under the base's axis, so the floor
diagonals that leave them stay under the accumulator, and the
accumulator's front tabs stand on the base's top.

### The bolted joints

`fs_lugs.py`. A member that unbolts ends in a 4130 **tongue** slotted into
the tube and welded there; it stands between the two cheeks of a 4130
**fork** welded to the node, the bolts across both in double shear: two M8
8.8 (T 3.16.3), at the main hoop's braces one M10 on the tube's centreline
(T 3.16.4). 18 ends; the rear top's V's meet its cross in welds, so the
three come off as one piece. The joints are three parts (forks, tongues,
washers; 7.49 kg), their bolts and nuts are the car's, and the clash
sweep, the attachment and the mass carry them.

- **Four kinds** (`KINDS`): two M8 one over the other across the member,
  the plates 25 mm each side of the tube, the cheeks 1/8 in sheet (4 mm
  until the weight round: 1/8 in holds 30.7 kN where 3 mm held 29.1, the
  fork's section at the node); the same with 4 mm cheeks at the rear top
  V's rear end, where 1/8 in held 29.8 kN; two M8 **in line** along the
  member at the harness strut's rear end (`INLINE`), on the tube's axis,
  the plates 13 mm under it and 26 over, 20 mm apart under ISO 8738
  washers (15 mm across, 2 mm thick: T 3.16.3's backing; ISO 7093-1's 24
  mm would overlap, ISO 7089's 16 mm is 1.6 thick), a 16 mm tongue and 6
  mm cheeks (31.1 kN; the bolts carry the
  cheeks' couple over a longer arm) stepping down to 12 mm in the tube's
  slots; one M10 at the braces. The forks are not pocketed: the room
  between their welds and the washers takes a pocket 8 mm tall only on
  the bottom brace's (14 g over the car), and a lighter M10 fork does not
  hold (1/8 in cheeks: 25.6 kN).

- **Open one way.** The fork has no wall on the member's way out: a spigot
  in a sleeve at both ends, the joint credited by hand before, cannot be
  put in between two fixed nodes at all. The harness struts and the
  harness plane's V lift up, then the rear bay's top, and a brace goes
  outboard in the braces' plane.
- **Where each stands** is `fs_lugs.layout`'s: as near its node as its
  plates, bolts and washers clear the other tubes and joints (32 to 72
  mm), its tube cut no further than its middle (the app knows a member's
  body by its wall over the middle 30-70 % of its path, `MemberBodies`),
  and a fork that stays 1.5 mm out of the column the accumulator sweeps
  on its way out (`in_lift`, EV 5.3.1's line).
- **What it carries** (T 3.16.1, 30 kN in any direction, by hand): 30.4 kN
  at the least, the tube's net section at its slots (the in-line joints
  31.1, the cheeks' couple). Read: the 30 kN acts
  at the attachment and reaches the node's weld as a force. Were the bolts'
  distance from the node a free cantilever's arm, that weld would carry
  8.8 to 37 kN (`weld_with_arm`): no row judges that, nor the host tube's
  wall.
- **The way out** (EV 5.3.1, `stage_frame.lift_check`): the accumulator
  leaves along a line 4 deg rearward of plumb, past the forks that stay.
  Its rear bolts are on the rear bay's floor cross 2 at y 232 (they were at
  the post, y 292), for brackets short enough to pass them, and the rear
  floor's diagonal starts there with a knee to the post.
- **Through the firewall.** The joints at the main hoop's end of the
  harness struts, the harness plane's V and the rear top's front V stand
  in the firewall's plane, 20 mm behind the hoop. The firewall's hole is
  round the whole joint there (fork, tongue, bolts with their washers and
  nuts; where a rail's hole runs into it, the rail too), and a split
  silicone grommet fills it less each piece as it stands, with a lip on
  the TS side (`fs_lugs.joint_section`, `stage_controls.firewall_crossings`):
  the plates, the washers and each bolt's hex head, shank and nut as the
  car places them (`fs_lugs.hardware_tools`: a fastener turned onto its
  axis by the shortest rotation of its +z, as `fit_fastener` places it),
  so the seal meets the hexes' flats. (Round each piece's section,
  extruded through the slab, it stood off the heads where the bolts cross
  the firewall aslant, and lines of sight passed there: T 4.8.2.) The
  grommet comes out before the bolts; the tongue, going up its way out,
  leaves the slab before it meets the hole's top. T 4.8.2's and T 7.2.3's
  lines count the joint's pieces and the rail as the firewall
  (`fs_sight.firewall_joints`). Standing the tongue and the bolts behind
  the firewall instead made the forks that stay 17 mm longer, into the
  accumulator's way up (EV 5.3.1).
- **What stands beside them** is cut round them as round a tube
  (`fs_systems.joint_bodies` in `_sheet_cutouts`: the coolant shield and
  the catch can's guard), the TS cover is opened round them
  (`fs_lugs.obstacles`), the master switch panel's front lower corner
  is notched round the rear top's front joint, and a suspension tab
  beside a fork is cut round it (`fs_suspension.fork_cut`).
- **The rear anti-roll bar moved behind the rear plane** (round 20). The
  bar (10 mm, `fs_dynamics.SETUP`) ran along y under the first 80 mm of
  the rear top V's rear member, its top 19 mm under the V's axis, and the
  V's fork, tongue and washers stood in it (587, 696 and 48 mm3 a side:
  the clash sweep's six pairs to resolve). The in-line kind that cleared
  the harness strut's rear fork has no station there (on a 187 mm member
  its tube's cut must stop at 93 mm, `MIDDLE`, its first bolt clears the
  rear top only from 53 mm, and from 53 mm its fork stands in the
  accumulator's way out), and a relief round the bar meets the tongue and
  the bolts. So the bar moved, not the joint: the rear drop link runs 155
  mm aft from the rocker (`fs_hardpoints.AXLE["rear"]["arb_drop"]`, 90
  before), so the bar crosses the car at x 1744, behind the rear plane,
  its bearings' tabs on the rear uprights (39 mm off the tube). Lower
  under the V it met the rear bay's diagonal 5 rising to the node (2 mm
  at 12 mm lower, the fork still within reach at 8); forward, over the
  accumulator's footprint (to x 1677.6), it would stand in its way out
  (EV 5.3.1). The link stays level and the arm square to it, so the
  twist per degree of roll is the same (7.18 against 7.18) and
  `fs_dynamics.SETUP` stands: every ride, roll and damping row passes as
  before. The frame clears the bar by 7.8 mm (`part_clearance_mm`, the
  rear diagonal), the drop link 31.8. The brake light's bolts, which
  hang from the rear top there, moved 12 mm lower (its tab's holes 38 mm
  under the tube: at 26 their heads stood 2.5 mm3 in the bar).

### What changed, and why

- **The front bulkhead is raised over the front wing** (T 3.19.4, the
  front wing's main element continuous under the AIP in front view: [the
  IA and the AIP](#the-impact-attenuator-and-the-aip-t-317-t-319)). Its
  bottom member sits at z 125 (`fs_spec.BULKHEAD_LOW_Z`), its top at 440;
  the lower rails stay on the floor from the main hoop to the footwell's
  first post (x -100, the front upper wishbone's front pivot's station,
  where the first floor cross is) and rise from there to the bulkhead as
  the lower front rails, 8.6 deg: the usual FS layout. Kinked at a post's
  node and a floor cross, the kink is a truss node, and every pickup,
  floor cross and post behind it stayed where it was. The upper bulkhead
  support is kinked at the same post: behind it it runs where it ran to
  a bulkhead on the floor (the front rocker, the damper and the ARB are
  packaged round it); ahead of it it rises to the raised bulkhead's top
  corner (T 3.14.1: within 50 mm of its top). Straight, from the raised
  top corner to the front hoop, it ran through the rocker and its bolts
  (the car's clash sweep). The first bay's diagonal runs down from the
  bulkhead's top corner to the rail's kink: from the raised bottom corner
  up it crossed the front ARB's bar (z 313 at x -200), which crosses that
  bay; the ARB's journal housing hangs 49 mm under the upper support's
  front tube (`fs_frame.REACH`). The pedal box rides 60 mm higher with
  the footwell's floor (fs_spec.PEDAL_FLOOR_RISE_MM, the ball of the foot
  with it) and 4.7 mm further back (Percy's hip, and so everything behind
  it, where it was). The T 4.2 template runs as two sweeps, the second
  ahead of the kink 25 mm higher (T 4.2.1 lets it move up and down: the
  path check). The frame: 38.79 kg (-0.24: the upper support's front part
  is a 1.2 mm support tube where the straight one was sized up to 1.65 for
  the rocker).
- **The main hoop's top**: the SES load goes from the top's centre down one
  short post, inside the TSAL's ring, to the node where the plane V, two
  crosspieces to the braces' heads and two bolted stays meet ([the TSAL
  and EV 4.10.8's reading](#the-tsal-and-ev-4108s-reading)); until round 26
  the braces' heads and the V's apex met at the top itself, 106 MPa there
  against 174 in the post now, both on the welded 180. The V's feet are
  where the harness bar meets the hoop: the 6 kN across goes down legs
  that stand steep, and the belts' pull does not drag the top forward. The
  main hoop is 30 x 2.
- **The harness**: the bar as low as T 5.5.5 allows with margin (the belt
  15 deg down to its top), its struts back to the post that also carries
  the accumulator's rear mounts (0.88 of a strut's force along x), and a
  cross member tying the hoop's SIS nodes, which the bar's diagonals push
  apart (336 MPa in the hoop's legs without it). The struts are bolted
  for the lift-out (EV 5.3.1, checked).
- **The rear impact structure** (T 3.15.5): an M of four legs, 1.20 m of
  tube, for the three rungs' 1.44 m. Read in rear view with the section
  square to each member, every 100 x 200 IA position from 30 to 350 mm
  holds a full section with 3 mm to spare a side (the rungs had 1.4). An
  X (1.00 m) passes by 0.3 mm, a tube's tolerance; a 1.5 mm steel plate
  is 1.6 kg and an alternative structure (T 3.4.2).
- **The side impact structure's diagonal** is a V from the lap anchor up
  to both hoops' SIS nodes: one member a side fewer than a post with a
  diagonal either side, and the lap belts' pull puts both legs in tension.
- **The accumulator's mounts** (EV 5.5.8): four nodes the floor is
  triangulated for (`fs_frame.tsac_mount_nodes`): the firewall V's feet on
  the MH base with a diagonal each back to the first floor cross, and the
  rear bay's floor cross 2 at y 232, with a knee to the post and a
  diagonal to the rear corner.
- **The accumulator's box** grew to 480 x 431 x 200 (Power and the cells),
  which moved the rear plane 32 mm back to x 1716.
- **Pickup tabs** sit on rails, posts and panels, never on a floor
  diagonal (a light floor tube carried the front LCA's front pivot and
  bent at 2.3 times its allowable under braking).

### What holds the frame above 30 kg

The bolted joints are 7.5 kg. Of the tube (38.7 kg when this was
counted, 41.3 now): 48 members at the impact row's
25.4 x 1.65 are 23.4 kg (the lower rails, SIS, bulkhead, both hoops'
bracing, the accumulator's side and rear structure and the harness's
members), the hoops and the shoulder bar 5.9, the bulkhead support 3.5,
the rule-loaded "structural" members 3.7 (the firewall V, the MH base and
plane cross, the rear floor for the accumulator's mounts), the free
members 2.3; 0.9 kg is above the members' minimums. A 30 kg frame would
have to drop a quarter of the impact-row tube the rules ask for in this
layout: the rear bay's length (the accumulator box, 480 mm, sets it), the
footwell's (the pedals moved 94 mm forward with the recline) and the
harness and accumulator mounts' structure are where it is.

### The frame rules as rows

`fs_frame.frame_rule_rows`, in the frame stage's rules:

- **T 3.2.2, the steel: a `doc` row.** The frame stays 4130 (25CrMo4):
  its 0.8-1.1 % chromium is over the 0.6 % T 3.2.2 allows any other
  element, so it is an alloyed steel and the SES carries T 3.4.3's
  equivalency: the tubes' receipts and mill certificates, the welding
  procedure and filler (ER70S-2), the heat treatment (none after
  welding, normalized as supplied) and tensile tests of welded coupons
  (strength and elongation at break), with copies at mechanical
  inspection (IN 5.2.1). Kept over an unalloyed tube of the same sizes
  because the rule cases' allowables are the same for both (T 3.2.4) but
  the frame's own design cases (torsion, the suspension's loads, the
  jacking) are sized on 4130's 435 MPa: an E355 tube would cut those
  margins by a fifth for a saving in paperwork only.
- **T 3.2.6**: no primary member but the two hoops is bent, and no two
  collinear members of one size meet at a node nothing else joins (one
  member made of two tubes): nothing needs the support tube
  (`fs_frame.multi_piece`).
- **T 3.8.6**: a 4.5 mm Hole through the near wall of each hoop's left
  leg, on its forward face at z 190, between the foot and the first node
  (135 mm off it either side; `fs_frame.inspection_holes`, cut in
  `stage_frame.build_frame`). The main hoop's outboard face there is
  behind the coolant shield's last wall and its rear face behind the
  firewall, so the forward face is the one left clear.
- **T 4.2.3**: the Driver's legs and feet (`fs_templates.driver_legs`,
  the same capsules `fs_car.build_driver` builds) against the primary
  members, in side view station by station (each capsule's silhouette
  between the structure's bottom and top there) and in front view (its
  section inside the outline of the members between the feet and the
  hips). Between the two hoops the side view's top is the line joining
  the hoops' tops: the knees are under the front hoop's braces and the
  thighs pass 31 mm over the side impact structure's upper tube just aft
  of the front hoop, inside the cockpit's opening, which a scrutineer
  reads as inside the structure that both hoops rise over. Ahead of the
  front hoop the top is the members themselves, and the negative control
  -- a foot raised to 20 mm over the footwell's top -- fails by 20 mm.
- **T 4.4.1**: no chassis member lies alongside the driver in the neck's
  band (the shoulders' top to the helmet's bottom, z 593-623, within 100
  mm of the neck fore and aft, outboard of 150 mm): nothing for the
  shoulders to pass under.

- **T 3.8.7**: `fs_sight.hoop_items`, on the car as joined
  (`car_checks`): every part with a joint on the main hoop or its braces.
  Read: one that is joined to another member of the frame too is braced by
  it (the firewall's stand-offs, the coolant shields' tabs, the pump's); one
  that is not, and what hangs from it, stays inside the RPE's hull
  (`check_containment`). The brake light, outside it, is the control. The
  side shutdown buttons stood 40 mm outside it on tabs on the hoop's legs:
  they are on the V in the hoop's plane now, 50 mm further in. A weld-on
  part of several tabs counts as one item, tied by what is bolted over
  them all.

### Centre of mass

Seat back 50 deg (it was 35): the one lever that lowers both the driver
and the main hoop, which already sits at the helmet line's design
clearance (T 4.3.1, 55 mm), so lowering it alone gains 5 mm of hoop and
0.1 mm of CoG. Against 35 deg the driver's centre of mass is 40 mm lower
(Winter's segments on Percy), the helmet 86 mm and with it the main hoop
(top 1116), the steering wheel 36 mm (raised 50 mm against the shoulder so
its rim clears the thighs by 13 mm, as at 35 deg) and with it the front
hoop's top (T 2.8.8). The pedals moved forward with the shoulders'
rearward travel (94 mm), so the main hoop, the accumulator and the rear
pickups stay where they were and the front share rises (~47 %). The
generator's estimate on the car stage's last rows: CoG z 268.5 mm with the
driver (289.1), of which the driver 11.7 mm and the frame (lower and 4.6
kg lighter) 8.0 mm; at 45 deg it would be ~274. The car stage measures it.

## Power and the cells

`fs_laptime.py` (generator model, not the app; the build's `lap_model`
stage runs it whenever what it reads of the car moves, or by hand
`tools/nix-run "python3 generators/fs_ev/fs_laptime.py"`, ~40 s; writes
`scratch/fs_ev/laptime.json`). A point mass on a curvature track: grip
with downforce on a friction circle, 4WD traction per axle with load
transfer, the AMK motors' 21 Nm through 12.43:1, the pack as an OCV curve
plus series resistance, the TSAC outlet held to the power map and to the
AMS current limit, each cell one lumped thermal mass. The car: 214.9 kg +
75 kg driver, CoG 289 mm, ClA 1.76 m^2 and CdA 1.22 m^2 with 34 % on the
front axle (the CFD's, `cfd/aero_cfd.json`; until 2026-12 ClA 2.41 from
the wings' hand estimate and CdA 1.09 assumed), mu 1.6 (1.47 in endurance), drive
efficiency 0.87 each way. Tracks: 75 m acceleration, the skidpad circle
(R 8.5 m), a 1004 m FSG-style lap (straights <= 80 m, 12-15 m slaloms,
a 9 m hairpin) for autocross and 22 laps of endurance with a 3 min driver
change. Every assumption is a named constant in the file.

**What decides it is EV 5.8.10, not EV 2.2.1.** The AMS must open the
shutdown circuit when a cell current exceeds the datasheet's for 500 ms.
The P45B's datasheet gives 45 A continuous discharge, no pulse rating, and
9 A continuous charge, so the as-built 140s3p may draw 135 A out and 27 A
in, whatever the power map says: 64 kW at full charge, 52 kW at 20 %
(at 13 mOhm DC a cell, the P45B's 8 mOhm AC x ~1.6-2, as the P50B's sheet
shows), and 14 kW of regen. 80 kW needs 56 A a cell at full charge.

| pack (140s, 6 MJ a section) | accel | skidpad | autocross lap | endurance at its best map, forced air | cells / mass |
|---|---|---|---|---|---|
| A: P45B 3p, 5 x 28s (as built) | 3.63 s (64 kW, 42.8 A) | 4.47 s | 54.0 s | 35 kW: 1293 s, 5.2 kWh, 50.9 C, 12 % left; **no map finishes without cooling** | 420 |
| B: P45B 4p, 7 x 20s | 3.54 s | 4.47 s | 53.5 s | 50 kW: 1261 s, 6.3 kWh, 51.2 C; 30 kW finishes uncooled (49.7 C) | 560, +12.8 kg |
| **C: P50B 3p, 6 x 23-24s** | **3.50 s (80 kW, 56 A)** | 4.47 s | **53.3 s** | **35 kW, regen-first: 1321 s, 3.0 kWh scored (5.0 out, 2.3 regen), 50.3 C, 56 % left** | 420, +1.4 kg |
| D: P50B 4p, 8 x 17-18s | 3.54 s | 4.47 s | 53.5 s | 50 kW: 1295 s, 3.3 kWh, 49.6 C; 30 kW finishes uncooled | 560, +13.4 kg |

Points over the five dynamic events (D 9.1.1, D 9.4; the winner assumed
4 % quicker than the best modelled time and 15 % better in EF, which moves
every row together): A 349, B 377, **C 380**, D 381 with forced air;
without cooling A and C do not finish endurance (156 / 166), B 341, D 364.

Per cell, the chosen pack (C): acceleration 56 A peak, 47 A RMS over the
3.5 s, +1.4 K; autocross 57 A peak (the AMS limit less 5 %), 33 A RMS;
endurance at 35 kW 24 A peak, 16 A RMS, 50 C from a 30 C start with forced
air (72 C adiabatic). Energy is not the constraint: C ends endurance with
56 % of its charge; A at 35 kW ends at 12 % and at 50 kW runs flat. Heat
is: I^2 R at 13 mOhm for 22 minutes, in a 70 g cell (66 J/K adiabatic
gives +0.15 K/s at 16 A).

**Decision.**
- **Cell: Molicel P50B** (product data sheet v1.1, `scratch/fs_ev/vendor/molicel_p50b/`):
  the same 21.55 x 70.15 can and 70-71 g, 60 A continuous discharge, 25 A
  charge, 12.8 mOhm DC. **Still 140s3p, 420 cells**, 7.56 kWh, but its
  21 Wh (EV 5.1.2) caps a 3p section at 26s, so **six sections** (2 x 24s
  + 4 x 23s, 5.44 MJ and 5.1 kg each) instead of five of 28s. It makes
  80 kW legal under EV 5.8.10 and triples the regen (40 kW). It gains 31
  points over A for 1.4 kg; B and D gain the same or 1 point more for
  13 kg and a third more cells, so they are the fallback, not the choice.
- **Power map** (`fs_spec.POWER_MAP`): 77.5 kW for acceleration,
  skidpad and autocross ([the margin under EV 2.2.1's
  80](#the-power-maps-margin)); **35 kW in endurance with regen-first braking** (the
  motors take the braking up to the AMS's charge current, the driver
  brakes earlier at ~0.7 g); a cell-temperature derate from 50 C to 0 at
  58 C, so a hot pack slows the car instead of the AMS's 60 C opening the
  shutdown circuit. 40 kW scores 4 points more in the model and lands on
  the 52 C design limit; the margin is worth more.
- **Cooling is part of the decision**: forced air through the container
  at >= 0.10 W/K a cell (h ~35 W/m^2 K over 60 % of the can). The present
  22.5 mm pitch leaves ~1 mm between cans, which carries no air: the
  accumulator stage needs ~25 mm pitch, or an end-plate heat path, and
  ducts and fans. The frame reserves the box for it
  (`fs_spec.ACCUMULATOR_SIZE_MM`, 480 x 431 x 200 mm, 60 longer and 31
  wider than the 22.5 mm pack's): two sections abreast and three along,
  the air running fore and aft in 3.45 mm lanes between the cells'
  columns (25.0 mm across, 22.5 along). [The accumulator](#the-accumulator)
  is built in it: its cooling gives 0.185 W/K a cell, and the air warmed
  along the pack makes the derate bite in the last five laps (3.3 s).
- If a cooling test misses 0.10 W/K, D (P50B 4p, eight sections) is the
  answer: it finishes uncooled at 30 kW.

Sensitivity (A at 35 kW, regen-first): mu 1.5-1.7 moves endurance
-34/+37 s and the cell temperature 0.5 K; the DC resistance 9-16 mOhm
moves it -6/+4 K with forced air; CdA x 1.3 costs 0.29 kWh. The thermal
numbers are the uncertain ones: measure a cell's DC resistance and the
container's conductance before the container is built.

### The power map's margin

EV 2.2.1's 80 kW is judged on the officials' logger (EV 4.6: an
Isabellenhuette IVT-500 in the DC- lead) after a 500 ms moving average
(D 10.4.1), and one violation loses the run (D 10.4.2). The car limits
its power on its own sensor, the TSAC's IVT-S-300 (EV 5.8.3), so the map
stands under 80 by what the two can disagree and what the limiter
overshoots, each at its worst and added (`fs_spec.POWER_MARGIN`):

| what | allowance |
|---|---|
| either sensor's power: current 0.4 % of reading (IVT-S datasheet), voltage 0.5 % (the series' figure as a distributor lists it) | 0.9 % each, 1.8 % apart |
| the inverters' power loop: its 500 ms average over its setpoint | 1.0 % (a DESIGN LIMIT, to measure on the first test day from the car's own logged 500 ms average) |
| total | 2.8 % of 80 kW = 2.24 kW: the map's peak **77.5 kW** |

What the car's sensor sees and the logger does not (the fuse's, the AIRs'
and the connectors' drop between the pack and the outlet) makes the car
over-read its own power, the safe way. `ev_2_2()`'s row reports the peak
and the margin.

The lap model at 77.5 instead of 80 (`fs_laptime.P_MAP`, the current
car: 256.3 kg + driver, the CFD's aero), pack C: acceleration 3.606 ->
3.628 s, autocross 56.19 -> 56.47 s, skidpad 4.687 -> 4.696 s, the cells' acceleration peak 56.0 ->
53.7 A; the endurance map (35 kW) is untouched. Every pack loses about
the same, so the points, scored against the model's own best, move by
less than 0.5 (C 375.5 with forced air). The table above is the cell
round's, on the car of that day.

## The accumulator

`fs_accumulator.py` and `stage_accumulator.py` (receipt
`scratch/fs_ev/accumulator.json`), the cooling `fs_acc_thermal.py`
(`accumulator_thermal.json`, no app). The pack is [the one decided
above](#power-and-the-cells): Molicel P50B, 140s3p, six sections of
24, 24, 23, 23, 23 and 23 groups, inside the box the frame reserves
(fs_spec `ACCUMULATOR_BOX`, 480 x 431 x 200 mm).

### Layout

Six compartments, three along the car and two abreast, each holding one
segment: the cells upright in two layers of 8 columns across by 5 rows
along, 80 places for 72 or 69 cells. The spare places are air dams (holder
blanks) at the downstream end of the second layer, so every section is
the same bank to the air. The pitch is 25.0 mm across (a 3.45 mm lane
between 21.55 mm cans) and 22.5 mm along the lane: the only arrangement of
2 x 3 sections that fits the box's 431 mm with room for lanes (three
abreast leaves a 21.9 mm pitch, no lane; 6 x 6 places a section needs
405 mm of length against 357). The two 24s sections sit at the front,
where the air is coolest.

- **Container**: 5052-class aluminium, welded. The floor and the
  central wall 8ga (3.264 mm), the outer walls and the partition 6ga
  (4.115), the four cross walls 4 mm, over EV 5.5.5's 3.2 and 2.3 because
  the slotted walls need it for a factor of safety of 1.5 (Structure,
  below); the lid 2.5 mm. The internal
  walls reach the lid (EV 5.5.11). Nomex liners on every compartment wall
  and FR4 under each segment (EV 5.5.7). Aluminium is 8.0 kg of sheet
  against 16.5 kg of steel as strong (the walls' thickness scaled by the
  welded yields, 89.6 against 180 MPa: `material_choice`).
- The container stops 0.5 mm short of the box's rear face: the frame
  reserves exactly T 3.15.3's 25 mm to the rear impact structure, which
  the app's exact clearance read as 24.985 on the built tubes (the frame
  placed its rear plane from its own unrounded accumulator end, 0.015 mm
  short of `fs_spec.ACCUMULATOR_BOX`'s; it reads the box now). It reads
  25.5.
- **Front bay** (97 mm): the two AIRs (TE EV200), the main fuse
  (Littelfuse L70QS200), the precharge relay (TE LEV100) and resistor
  (Arcol HS50) in a 2 mm FR4 box (EV 5.5.17: solid insulation between them
  and the cells, so the partition may be slotted for the air), the IMD
  (Bender IR155-3204) and our AMS master board beside it, the HV header
  (TE HVA280), the LV receptacle (Deutsch DT04-12PA) and the voltage
  indicator on the left wall (EV 5.4.2, 5.5.19), and four fans (Sanyo
  Denki 9HV0924P1G001, two stacked at each of two places) under the lid.
  Each is its own part with its source (`fs_accumulator.electrical_items`;
  until round 4 they were one part of several vendors' envelopes, no BOM
  row's one purchase), held on its own: the floor items on screws through
  their feet (a board's PCB and its M4 spacers) into closed-end rivnuts
  in the floor (`fs_accumulator.RIVNUT`: a 3.26 mm floor is thinner than
  an M4's or M5's 1 d of thread, the barrel under it carries the rest), the
  top fan of a stack on M4 through the lid and the lower one to it,
  flange to flange, the connectors on screws from inside
  through the wall, the indicator by its panel nut. Part numbers marked
  `_verified: False` in their sources are to confirm with the vendor.
- **Maintenance plugs**: seven (Amphenol SurLok Plus pairs), one part
  placed at each section's downstream end and one at the pack end, so
  both poles of every segment open (EV 5.4.7); each clipped on its
  segment's cover, the pack end's on the partition.
- **Sections** (EV 5.3.4, app expression requirements): 100.8 V, 5.44
  MJ and 6.82 kg for the largest (24s: its segment, its liners and both
  cross walls), against 120 V, 6 MJ and 12 kg. Two negative controls fail
  as they must: a 29s section (121.8 V) and a 27s3p one (6.12 MJ).

### Cooling

The air enters through two openings in the bay's lid, is pushed down
through the bay, through slots in the partition, the two cross walls and
the rear wall, along the lanes past 15 rows of cells, and out of the back
of the box toward the rear impact structure: nothing points at the driver
(EV 5.5.19). The slots are one per interior lane and layer, 12 x 47 mm over
the cans' bare length, 22 % of each wall (EV 5.5.18's 25 %); the lid's two
88 mm openings are 6 % of it.

**The bank, not the fans, sets the flow.** The cell bank's pressure drop
(Jakob's in-line correlation and the lane as a channel with an expansion
at every row agree within 2 %) is 94 % of the system's: 1385 Pa at
57.5 L/s. Four San Ace 92 9HV0924P1G001 (24 V, 92 x 92 x 38, 1100 Pa
shut-off, 250 g, 60 W each; catalogue curve in `vendor/sanace_92hv38/`)
arranged three ways, endurance at 35 kW with the derate off and on
(`fan_options`):

| fans (four San Ace 9HV) | flow | drop | conductance | hottest cell, derate off / on | laps derated | derate cost |
|---|---|---|---|---|---|---|
| 2 side by side | 44.0 L/s | 842 Pa | 0.143 W/K | 56.5 / 52.6 C | 7 | 9.5 s |
| 4 side by side | 47.6 L/s | 957 Pa | 0.154 W/K | 55.6 / 52.4 C | 7 | 7.5 s |
| **2 stacks of 2** | **57.5 L/s** | **1385 Pa** | **0.185 W/K** | **53.4 / 51.7 C** | **5** | **3.3 s** |
| 1 stack of 2 (a stack lost) | 47.1 L/s | 1028 Pa | 0.153 W/K | 55.7 / 52.4 C | 7 | 7.7 s |

Stacked in pairs, the same four fans move 21 % more air than side by
side, because the bank wants pressure, not flow; a second pair side by side
adds 8 %. That is the arrangement: two stacks under the lid, 0.25 kg and 60
W a fan (the LV system carries 240 W through endurance, 88 Wh).

**Conductance**: 0.185 W/K a cell by the lane taken as a channel
(Gnielinski, Re 4400), 0.372 W/K by Zukauskas' in-line bank (Re_max
13 800), each with the cell's sleeve in series. The design value is the
lower: the cans 0.95 mm apart along the lane shade each other's fore and
aft faces, which Zukauskas' banks (pitches of 1.25 D and more) do not. It
is 1.85 times the lap model's 0.10.

**The last rows.** The lap model holds every cell at 30 C air. Here the
air passes the rows in turn and leaves 43.8 C at the end of endurance:
the first row ends at 44.2 C and the last at 53.4 C with the derate
off, where the lap model's one cell ends at 50.3 C (this model gives
50.4 C with the rows switched off and 0.10 W/K, on the car's newer
mass). So **the derate
bites**: the hottest cell crosses 50 C on lap 18 of 22 and the map
takes 35 kW down to 80 % by the last lap; endurance is 3.3 s slower and, the energy saved scoring in efficiency, 0.9 points over the
two events (laptime.json's scoring). The hottest cell stays 51.7 C with the
derate, 53.4 C without it: under EV 5.8.4's 60 C either way. A 35 C day: 52.5 C, 10 laps derated.

What would make it bite less, and why not: four more fans in two more
stacks have no room in the 101 mm bay; widening the lanes needs a wider
box (16 columns fill 400 of the box's 415 mm inside). The endurance
map, with the rows and the derate governing (`map_sweep_with_derate`):
30 kW 202.0 points over endurance and efficiency, 35 kW 204.7, 40 kW
205.5, 45 kW 205.7. Flat past 35 kW, because the derate takes back what
the map gives: the map stays at 35 kW (POWER_MAP), a point under the
best, with the coolest pack and the most charge left. The uncertain numbers are the bank's pressure
drop and the conductance, both correlations past their data at this
tight a pitch: a cooling test of one compartment measures them before the
container is built.

### Mounts

Four M8 8.8 bolts at the four nodes the frame's floor is triangulated for
(`fs_frame.tsac_mount_nodes`): the firewall V's feet on the MH base and
the rear mount post's floor-cross nodes. The old eight tabs on the lower
rails' sides went: they sat in the floor's plane where the posts,
diagonals and floor diagonals converge on the nodes, and the car found 19
clashes there.

- **The frame's tab** is a 12 mm steel plate (10 until round 4) lying on the tube's top at
  the node (weld gap 0.1), reaching past the tube to the bolt; its nut
  hangs beside the tube. On the top it is above every floor tube (their
  tops at z 67.7), so nothing converging on the node in the floor's plane
  meets it. Front: the bolt 36.5 mm behind the MH base's axis and 17 mm
  inboard of the V's foot, the tab cut back over the tube to clear the
  V's leg; rear: the bolt 25.7 mm ahead of the floor cross's axis and
  27.7 mm inboard of the node (the nut's washer clear of the cross), the
  tab 1.5 mm off the mount post.
- **The container's bracket** is an 8 mm plate welded edge-on to a
  2.5 mm doubler on the wall, two 6 x 60 mm gussets (EV 5.5.9), lying on
  the tab (Structure, below, says why each is that size). Every doubler
  runs down to the floor's edge; at the front, where the frame's tab runs
  in under the plate, it is notched over the tab's width (corners R 4). A bent L
  bracket's 7.5 mm inside radius left the front bolt's washer no flat:
  the front plates stop 1 mm behind the firewall's TS face (checked
  against `fs_controls.firewall`), so the box lifts up and rearward past it.
- **Clearances** (the generator's screen, then the app's exact
  interference): every mount solid 1.0 mm or more from every frame tube
  but the tab's 0.1 mm weld gap over its own tube (and, at the left rear,
  over the start of the rear floor diagonal at the same node); the
  mounts, tabs and shell against the four frame groups: no clash. The
  frame stage's lift-out (EV 5.3.1) passes, and its shell fails past the
  harness struts welded, as it must.
- **Loads** (EV 5.5.8 as a rigid bolt group, the pack's corrected mass at
  its CoG): up to 4.9 kN fore-aft and 6.3 kN lateral a bolt, 3.8 kN
  vertical. The tabs by hand, as a cantilever off the tube at 180 MPa
  welded: 95-98 MPa (FoS 1.83-1.90); the bolts' shear FoS 2.8-3.6; the
  bracket's bearing 1.56-2.03 on its own 6061 as welded (103 MPa x 1.5;
  round 3 read it on 5052's 89.6).
  The frame's own EV 5.5.8 case (fs_frame_beam.tsac_tab_loads) shares
  51 kg (the pack's 49.9, rounded up; `stage_accumulator` fails a pack
  heavier) among the bolts where `fs_accumulator.mounts` puts them, each
  bolt's force at its node with the moment of its offset (round 3 carried
  46 kg on bolts 26.7 mm inboard on the cross's axis).

### Structure (EV 5.5.8)

Six static assembly studies on the GPU (floor, walls, lid, brackets,
gussets, bonded; 368 k tets at 5 mm, 31-92 s each): the container's own
mass by gravity at the case's acceleration, each segment's and the bay's
mass as a force on the wall it bears on. The support is each bracket's
underside, fixed where it is clamped to the frame's tab: an assembly study
takes no pin support, and a fixed bore put a rigid clamp's singularity on
every bolt hole (the preloaded M8, ~16 kN, against at most 3.8 kN of lift
keeps the joint closed; the bolt's bearing is checked by hand, 76-99 MPa,
FoS 1.56-2.03). Judged as the first round was: the structural stress 1 t
from the peak's re-entrant weld corner (the peak itself is one node on a
singular corner; a peak on a thin wall's face is read from 0.5 mm inside
it), on 5052's welded 89.6 MPa. Round 4 set a design target of 1.5 on
every case, the frame's tabs and the bracket's bearing (round 3: 1.09):

| case | governing place | structural stress | FoS welded |
|---|---|---|---|
| +x 40 g | the front doubler's notch | 50.3 MPa | 1.78 |
| -x 40 g | the same | 52.1 MPa | 1.72 |
| +y / -y 40 g | a cross wall's slot corner | 45.1 / 48.5 MPa | 1.99 / 1.85 |
| -z / +z 20 g | a rear doubler on the floor | 26.7 MPa | 3.36 |

What moved it: the outer walls and the partition 6ga (the rear wall and
the partition bent at the central wall, 78-82 MPa at 8ga), the cross walls
4 mm (with the rest at 6ga the -x case moved to cross wall 2, 62.7 MPa),
the front doublers down to the floor round a notch over the tab (their
bottom stopped 2.8 mm over the floor's weld, and that strip was the
lateral cases' hot spot, 76 MPa), the notch's corners rounded (square,
59.8 MPa; their radius then kept outside the tab's width, where it
clipped the tab's edge), the frame's tabs 12 mm: 0.81 kg of sheet and 0.08 of tab.

Earlier designs that failed: 5 mm plate brackets (the plate bent beside
the bolt and the gussets' tips punched the 2.5 mm wall: 170-206 MPa), then
2.5 mm slotted walls (123-130 MPa at the slots' corners). The first mesh
of the slotted walls was refused at ~12 M tets: slots beside the side
walls left 1 mm webs, which Netgen refines to 1 mm; the half lanes there
take their air sideways instead.

The frame's tabs by hand (`tab_stress`: a cantilever off the tube's top,
the bolt's vertical force at its lever from the weld toe): 95-98 MPa
against T 3.2.4's 180 welded, FoS 1.83-1.90; the bolts' shear FoS 2.8
(rear) and 3.6 (front). The cells' mounting stress (EV 5.5.14): 0.059 MPa
compression and 0.019 shear against 1.0 and 0.05.

### Mass

**49.85 kg** corrected (the cells at the datasheet's 71 g, PC-V0 holders,
FR4, Nomex and the bay items' masses over the app's volumes; the app's own
sum is 47.9), CoG (1460.8, -1.9, 157.0), 84.3 mm over the box's floor:

| what | kg |
|---|---|
| cells (420 x 71 g) | 29.82 |
| holders, busbars, separators, covers, sense boards | 6.92 |
| container (floor, walls, lid; 8ga, 6ga, 4 mm and 2.5) | 8.87 |
| liners | 0.47 |
| the bay's items: fans 1.0, AIRs 0.86, fuse, precharge relay and resistor 0.32, IMD and AMS board 0.2, connectors and indicator 0.32 | 2.70 |
| AIR box, maintenance plugs | 0.72 |
| brackets and gussets | 0.35 |
| the frame's four tabs (the frame's mass) | (0.48) |

The structure added 1.04 kg (the thicker walls and doublers); the split
took 1.12 kg out, round 3's envelopes' estimate of the TSAC's internal
HV leads, busbars and AMS harness, which no part models now: the car's
allowance carries it (`fs_car.NOT_MODELLED`, 0.7 kg, a mass item spread
over the segments). The frame's
EV 5.5.8 case carries 51 kg (`fs_frame_beam.TSAC_KG`); the lap model
weighs the car as built.

## The corners

`stage_corner.py` (receipt `scratch/fs_ev/corner.json`), modules
`fs_corner.py`, `corner_wheel.py`, `corner_upright.py`,
`corner_assembly.py`.

### The bought parts from their vendors' CAD

Vendor files live in `scratch/fs_ev/vendor/<vendor_part>/`, each with its
`SOURCES.txt` (file <- URL); they are untrusted data, read as text or
imported by the app, never executed, and never in the repo. The build needs
no network: where a vendor file is not in scratch the part is drawn from
its datasheet envelope and the stage's receipt says so.

| part | vendor CAD (public, no account) | in the car |
|---|---|---|
| damper, Öhlins TTX25 MkII FSAE (GTTX25) | ohlins.com/motorsports/track/ttx25-mkii "CAD Models" (TTX25_stp.zip: 200 and 267 mm, extended and compressed) | **imported** (`vendor_step.py`; drawn at its dimensions when the file is not in scratch): the file's 47 open surface shells split into the body's (less the preload collar and the eye's bearing and pin) and the shaft's, each placed on its eye with the reservoir where the rocker search turned it (`fs_suspension._ohlins_frame`), the preload collar where `fs_dynamics.SETUP` puts it (36 mm from the frame eye, on the 34-81 mm thread) |
| rim shells, Keizer KA-08-07-8 / KA-08-08-9 | keizerwheels.com CAD zips | **imported** (`corner_wheel.build_rim`) |
| tire, Hoosier 43075 | none published | drawn from Hoosier's catalogue section (its own part now) |
| caliper, ISR 22-049 (rear) and 22-048 (front) | none (isrbrakes.se is down; HPS gives a datasheet on request only) | drawn; their lengths and widths stay ESTIMATED (80 x 46, the 22-048 108 long on an 84 mm bolt pitch): nothing public gives them. HPS adds the mounting holes' depth, 27.4 mm |
| motor, AMK DD5-14-10-POW-18600-B5 | amk-motion.com FSE R25 documentation: step-file_motor_a2370dd_dd5.zip | the envelope taken from it by the systems round (`fs_corner.MOTOR`; [the corner in motion](#the-corner-in-motion)) |
| inverter, AMK KW26-S5-FSE-4Q | amk-motion.com FSE R25: step-file_inverter_47541_4q_r25.zip (63 MB; the app reads it in 55 s as 208 bodies) | **imported** (`vendor_step.amk_2wd_step`; drawn from the datasheet when the file is not in scratch): the file is the 4WD kit, two uses of the 2WD kit (product 47540: the 339 x 180 x 20 cold plate and two inverters on one face, 112.2 over it), the second turned over under the plate; the 2WD kit alone, once per side, its electronics as their boxes in the file ([inverters](#inverters-the-amk-kit-under-the-seats-back)) |
| BSPD current sensor, LEM DHAB S/124 | lem.com 3d_drawing 90.B6.99.118.0 (STEP + IGES) | drawn (its mass corrected) |

Öhlins' model: eye to eye 199.63 extended in the file (200 by the
drawing), **182 at ride height** in the car; the eyes' bores dia 8 on dia
15.98 bearings, the GE 8 E the joints put there; the shaft 8 mm; the body
tube dia 33.9 under the 36.2 thread; the **reservoir** beside the body,
its axis 45 mm off the damper's; the spring seat's face 26.0 mm from the
shaft eye. The mass stays Öhlins' 394 g without the spring (353 + 41, by
override: the file is surfaces). The spherical bearings and pins in
Öhlins' eyes are left out of the import (the joints' own GE 8 E and bolts
are them; the overlap with Öhlins' 15.97 / 15.98 bores is a DESIGNED pair
in `stage_car_checks`), and the frame tab's clevis is opened to the eye's 12.7
mm lug plus 1 mm.

**The layout is cleared on it** (`fs_hardpoints.DAMPER_ENV`, its shells'
extents): the head (r 25), the body (r 19.6), the collar and the spring
(r 27.7, the spring's 53.5 OD inside it) from the thread's start to the
seat, the seat (r 23) and the shaft's last 22 mm with the spring riding
on them, the reservoir (r 15, 45 off the axis). The rocker search turns
the reservoir about the damper's axis (20 deg steps, `choose_res`) and
pitches the damper, holds every pair at full droop, ride height and full
bump (the pushrod against the spring, the reservoir against the legs and
the frame), and the frame eye's bolt is square to the reservoir (Öhlins'
frame). The damper stands at **182 mm** at ride height, not the 171.5 of
the droop's 30 mm: a Hyperco FS spring (4.4 in free) carrying a corner
(~690-800 N at the damper) is ~99 mm long, and the thread puts the collar
no higher than 34 mm from the frame eye, so the spring needs at least
178.6. Its stroke is ended at 30.75 mm of jounce (`fs_hardpoints.
BUMP_STOP_MM`) by a packer on the shaft under the bump rubber (its own
143 would let the wheel rise 46 mm, through the motor's rear end; at 30 x
0.85 the packer met the body at 29.6 mm, inside the +-30 the corner is
checked over: [mate ranges](#mate-ranges); at 32.5 the wheel rose 31.9
and the upper wishbone came 1.6 mm off the motor, at 31 1.95): droop to full extension is
~21 mm, the travel 53 (T 2.5.1: 50, 25 of it jounce). The spring is the
app's `Spring` between the collar on the body and the seat on the shaft
(`add_spring`: its coil follows its ends, so the seat no longer runs into
a rigid stand-in of it in bump; [springs](../../docs/assemblies/README.md#springs)),
rate, free length, wire and coils from Hyperco's table
(`fs_dynamics.SPRING`); it takes no joint: `check_attachment` holds it by
the parts its ends are on. The search's least over the
travel, at full bump: front 0.8 mm (the rim round the pushrod's screw by
the frame), 2.0 the pushrod by the rocker's damper arm; rear 3.0 and 3.7,
the same two pairs ([mate ranges](#mate-ranges)); the
app's contact and clearance requirements and the car's clash sweep are
the check.

**The estimated envelopes against their datasheets** (each source in
`systems.json` `design.sources`, the files in `vendor/`): confirmed --
the Stäubli SLB4-F/N-X socket, the TE XPM10, the Davies Craig EBP40's 570
g, the Plascore block's 4.5 pcf; corrected in the source (mass and
designation in the model, the outline NOT yet redrawn) -- the Arcol HS100
(88 x 47.5 x 24.1, 115 g, was 72 x 48 x 27, 62 g), the HS10s (4 g each),
the discharge relay (Gigavac's GV200 is normally open: the PNC113,
81.3 x 37 x 54, 135 g), the LEM DHAB S/124 (52.75 x 48.2 x 24, a 22.5 mm
aperture, 82 g; LEM publishes its STEP), the TS glands (the M12 is an MS-M,
the BRUSH starts at M16), the sense fuse (the SPXV is 10 x 85, 1500 V; the
10 x 38 is the SPF); redrawn to their datasheets -- the MEAN WELL
SD-25B-12 (99 x 97 x 36, was 78 x 51 x 28) and the Blue Sea 5045 (4
circuits, 92.5 x 43.8 x 32.5, was 80 x 100 x 41) on the LV plate, laid
out again round them (the BSPD and SDC boards and the inertia switch
moved; the loom's stop on the fuse block follows its top), the HELLA
battery isolator (its round dia 57 housing, `fs_systems.ISOLATOR`), the
HELLA brake light (283 x 25 x 11 on a 3 mm bracket behind its two screws
on 265; its lens between the end caps, ~203 x 19 assumed lit, 38.6 cm2
for T 11.10.1); still drawn as they were, with the datasheet's numbers in
the source -- the discharge relay and resistor (inside the junction box
beside the HVD's receptacle and its studs: a layout of the box's floor),
the BSPD sensor (LEM's 52.75 x 48.2 x 24 with a 22.5 aperture: it grows
9 mm a side toward DC- out beside it) and the Setrab's end tanks (~32.5,
drawn 26; no 154 mm core in the series: either the core shortens 13 mm,
which the cooling's margin has to take, or the radiator stands 13 mm
taller in the sidepod). Not public: the Sensata inertia switch's outline,
the ISR caliper's body.

**The motor against AMK's data** (the systems round took the STEP's
envelope: [the corner in motion](#the-corner-in-motion)): AMK's dimensional drawing (PDK 205481 2022/15 p. 19)
gives the housing dia 95.9, **110 mm long behind a 5 mm flange**, a dia
55 j6 spigot 3 deep, the spline 17.7 proud of the flange face, 4 x M4 on
dia 80 and 4 x 10 slots on dia 88 at the front, and at the back the M12
encoder connector's box reaching 65 mm from the axis (the housing's
radius is 48) with the power cable leaving 40 mm below the axis; the
model's motor was a plain dia 95.9 x 102 cylinder. AMK's STEP of
the R25 motor (`vendor/amk_fse_r25/`) is 166.3 long over everything: the stator housing dia 95.9 x 115 (13 mm
more than the model's), the rear cover with the M12 connector and the M16
cable gland 24.8 behind it, inside the housing's diameter (the R25 has no
box standing out, unlike the 2022 drawing), and the splined shaft 26.5
proud of the front.

### The wheel is the bought one

`scratch/fs_ev/wheels.md` has the sources and the choice;
`fs_spec.TIRE_BOUGHT` / `RIM_BOUGHT` hold the numbers, and the envelope
every stage reads (`TIRE_OD_MM`, `TIRE_WIDTH_MM`, `RIM_WIDTH_MM`) is set
from them.

- **Tire: Hoosier 43075, 16.0 x 7.5-10, R20** (LC0 for a cold event): a
  slick's section revolved, OD 411.5, a flat 185 mm tread, square
  shoulders, 211 wide on our rim, its bead on the shells' seats and over
  their flange curls (0.13 mm off each shell); the carcass 9.5 mm under
  the tread and 6 at the sidewall (typical walls, not Hoosier's), weighed
  by the catalogue's 3.63 kg with a mass override on its body. The wheel centre stays at the hardpoints'
  197.2 mm; the Hoosier's loaded radius is ~199.75 by an estimate, and
  the 2.5 mm is the pushrods' ride-height adjustment (their LH/RH rod
  ends), not new hardpoints.
- **Rim: Keizer 10 in 12-bolt spun shells**, outer 10x1.25 and inner 10x6
  brake-clearance half, imported from **Keizer's own STEP**
  (`scratch/fs_ev/vendor/keizer/step`, from the CAD zips on
  keizerwheels.com/product/10-fsae-12-bolt-shell/; `corner_wheel.build_rim`),
  turned 15 deg about the axis so their 12 holes (at 15 + 30 k deg in
  Keizer's file, 0.281 in on the 6.750 in PCD) line up with our centre's
  and the rim bolts: 1.310 + 0.512 kg as modelled (Keizer: 1.31 + 0.51).
  Where the STEPs are not in scratch the halves are revolved from the
  sections traced off them (`INNER_RZ` / `OUTER_RZ`, 0.3 % over the STEP's
  volumes) with the holes drilled, and the stage's receipt says which
  (`suspension.json` `rim_from`).
- **Two parts, two BOM rows**: `tire` (Hoosier, 3.63 kg by its catalogue
  override) and `rim` (both Keizer halves, one purchase), each sourced with
  its vendor, part number, catalogue mass and URL (`fs_car_mount.SOURCES`).
  The tire is placed by a fastened mate of its `bead` frame on the rim's
  `bead seats` frame and held by a **press** joint on the seats
  (`corner_mounting.mount_axle`): its bead radius is 126.75, on the seats'
  126.63-126.72 taper (0.05 mm off them at worst, what a joint accepts).
- **Our centre**, 7075-T6, 0.56 kg: a 0.25 in clamp ring between the
  shells' mounting flanges, a tube out through the outer half's bore, and
  the face that bolts to the hub's flange (six M8 on 96 mm, a 60 mm
  spigot, six 12 mm lightening holes between the studs). One `tire`, one
  `rim` and one `wheelcentre` part, each placed at all four corners (a
  body of revolution needs no mirror). Tire, rim and centre: 6.0 kg a
  corner as modelled (the class estimate was 6.2).

### The brake inside the rim

The shells' mounting flanges come down to r 79.4 at the joint, 57 mm
outboard of the wheel's centre plane, and the inner half's cone runs back
inboard from there: at r 114 it is at u 45, not 57. So the brake moves
inboard, and `fs_corner.brake_layout` places it from three constraints:

| constraint | sets |
|---|---|
| the disc's bell passes under the caliper's outboard half and over the upright's end wall (the ring gear's seat + 1 mm), 2 mm clear of each | the smallest disc: **204 mm** (was 190), r_eff 88.5 mm, 76 bar for the 1.5 g stop (38 until 2026-12-14, with both pistons' area on one pad: [the brake test](#the-brake-test-in-111)) |
| the caliper (ISR 22-049, 46 mm wide by estimate) 5.5 mm from the inner shell's section (T 2.6.4's 5 and 0.5 for facets) | its outboard face at u 39 |
| the stage-1 gear wall (r 80.5) is wider than the caliper's inner radius (73), so the caliper sits wholly outboard of it, 2 mm clear | the whole stack (motor, bearings, planetary, end wall) **29 mm inboard** |

A bigger disc puts the caliper's top further into the shell's cone and the
stack further in; the smallest that passes the bell is the choice. The disc
is now at u 16 (it was 63), on a 2.5 mm bell (Ti-6Al-4V since the mass round, riveted to the steel
ring) back over the end wall
to the hub's disc flange. Checked by requirements, not by eye: the rim
clears the caliper by 5.79 mm (T 2.6.4, against the modelled shells), the
caliper clears the wheel's centre by 18.2, the disc runs 2.0 clear of the
upright and 1.5 of the caliper's halves. wheels.md's "~37 mm" was the flat
flange alone; the cone and the gear wall make it 47 at the disc.

What moving the stack cost: the motor's inboard end is 29 mm further in,
and at lock it swung into the tie rod and the pushrod's lower rod end
(python sweeps; the app's clearance requirements read the pushrod's
clash). Two hardpoints moved, every other kinematic number unchanged
(fs_hardpoints.json): **the front steering arm 15 mm further back**
(`tro_dx` 70 -> 85: the tie rod passes ~7 mm behind the motor at lock)
and **the pushrods' lower mounts 40 mm further inboard on the LCAs**
(`PRL_IN` 95 -> 135; the rockers re-derived for the same 0.85 motion
ratio, every frame pickup still 15-40 mm off its tube). The steering arm's
move cost bump steer (0.034 -> 0.048 deg over +-30 mm) only because the
rack's ends were held to the frame's pickup envelope (y >= 185), as if they
were frame pickups; they are on the rack, whose housing is clamped to the
footwell's floor. Freed (`RACK_END_Y_MIN` 150; fs_frame no longer posts or
tabs them, but its link check still keeps the tie rods off the tubes),
stage B puts them at y 164: **bump steer 0.002 deg, Ackermann 50 %**.

### The uprights

The topology studies are not re-run (25 min on the GPU for a domain whose
load paths did not change); the machined uprights are rebuilt on the new
layout (the caliper's lug now starts over the stage-1 wall, the end wall
1 mm over the ring's seat so the bell passes) and each is checked by its
static study on the GPU (`corner.json` `upright*.machined.static`):

| upright | mass | least factor of safety (7075-T6 yield, the app's) |
|---|---|---|
| front | 1.81 kg | 3.40 (cornering; braking 4.40) |
| rear | 1.86 kg (was 2.05) | 3.65 (cornering; was 7.5) |

The rear's toe-link arm and ears thin to the front's. Thinner was tried and
refused by its study: arms 16 / spines 11 put 308 MPa at the upper ball
joint's outer ear in traction (1.49), arms 14 with a 3 mm web 257 MPa at
the web's edge in cornering (1.79); the target is >= 2.

### The corner in motion

`corner_motion.py` holds each corner (wheel, upright, motor, end cap,
caliper, disc) off everything that moves relative to its upright. Front:
the rack from stop to stop at full rebound, ride height and full bump
(`lock_*` studies). Rear: over travel and roll. Per side, two
`motion_clearance` requirements of the suspension over the axle's studies
([nearest approach over a motion](../../docs/assemblies/README.md#nearest-approach-over-a-motion)):
the wheel to 5 mm (T 2.6.4, T 2.8.3), the rest of the corner to 2 mm, the
upright excepted against the links and the joints' outer rings it meets
at the ball joints. The app drops the pairs that never move relative to
each other (123 for a wheel, 300 for the rest) and measures 12-51 a side;
the eight requirements stand for the 534 per-pair requirements the box
screen in Python made, with the same least gaps (7.36 mm a wheel, 2.19 the
rest).

**The motor's rear end is an obstacle of the search.** The motor is
AMK's own envelope (`fs_corner.MOTOR`, from the R25 STEP: the housing
95.9 x 115 in the sleeve, the rear cover 89.9 x 20 and its adapter plate
standing 24.8 out of the housing on the axis), its end cap a ring round
the rear cover (its boss on the housing's rear shoulder, the coolant ports
on two lobes at r 54, the brake union's ear), and the lead leaves from the
motor's own M16 gland in the rear cover's face. `fs_hardpoints.
motor_clearance` holds every link off it over the travel (full droop to
the packer) and the lock from stop to stop: the end cap's plate (its rim
bevelled), the sleeve's end, the rear cover, the adapter plate, the ports'
lobes, bosses and fittings, the ear and the union, the gland and the
lead's first 25 mm, each a point cloud on its surface moving with the
upright (`_motor_local`), against the tie rod (stage B, with its outer
point's fore-aft offset free, held inside r 95 of the axis where the
machined upright's clevis builds), the wishbones' legs (stage A, the
upright turned by the lock's angle) and the pushrod (stage C; at the rear
its mount 10 mm further in on the lower wishbone, `prl_in` 145); the
rocker group (`rocker_corner_clearance`) off the motor, a proxy of the
upright, the rim and the tire over the heave. The rim and the tire are
held 6 mm (T 2.6.4's 5 and 1), the model of the rim credited the 6 mm it
reads under the app's.

| corner in motion (the app, `corner.json`) | least | bound |
|---|---|---|
| a wheel to anything (T 2.6.4) | 7.4 mm: the front rim and the lower wishbone at full bump and lock | 5 |
| the rear motor and the damper's spring | 3.8 mm over the travel on the right, 5.7 on the left (the spring's helix is one hand on both sides: its last turn ends nearer the motor on the right) | 2 |
| the front motor and end cap and the upper wishbone | 2.1 mm at full bump, the rack 12 mm off centre | 2 |
| the front motor and end cap and the tie rod | 2.8 mm at full rebound and lock | 2 |
| every other pair | passes | 2 |

**The end cap's rim and the sleeve's end** (the followers round): the cap
seats on the last millimetre of the sleeve's end face (`corner_mounting.
CAP_RO`, r 50 against the sleeve's 51.5), its rim bevelled 2 mm, and the
sleeve's outer edge is chamfered 1.5 x 6 mm (`corner_upright.MACH
"sleeve_end_chamfer"`): the tie rod at full rebound and lock went from
1.5 to 2.8 mm and the upper wishbone's front leg, its front pivot slid 4
mm forward along its axis (4.5 now, below), keeps 2.1.

**The search's model against the app's**: the search read the front leg
and the cap ~1 mm over the app and the rear spring 6.8 mm over it (the
spring's coils and the rear cover's rim as built; 3.6 while the app's
coil ran half a wire past each seat); the rocker search holds the spring
that much further off the motor (`fs_hardpoints.SPRING_MODEL_OVER`).
With the coil drawn between its seats the right rear read 0.35 mm, so the
rear damper stands 42 mm along the rocker's axis (`C.doff`, no kinematic
number changes) and is pitched up (`C.pitch`, 16.7 deg since the rear
rocker's damper arm left its plates, [mate ranges](#mate-ranges)), the
arm's length solved for the same motion ratio.

The coolant ports moved to 20 / 160 deg (they were at 70 / 110, either
side of the top, where the front upper wishbone's front leg swept their
bosses and fittings at full bump and lock: a port swept round the ring
showed 0-30 and 150-180 deg clear at both axles). The ring's own
fastening is open: three screws into lugs on the sleeve's end met the
lower wishbone and the tie rod's end at full rebound and lock.
In the car, `car_wheels_over_motion` does the same against the wings,
bodywork, frame and systems: each suspension flexible in `Car`, one heave
study per rack position (both stops and straight ahead) holding the rack
by `holds`, and two `motion_clearance` requirements of `Car` over those
studies (exact), checked and removed. 85-112 s where the Python's
configuration per rack, box screen and `leave_at` + `interference` loop
took 289-434 s. Its least gaps are lower than the Python's (a wheel 6.58
mm against 7.35, the rest 16.55 against 19.95, both the rear's against
the undertray and the phase cable): the Python measured each pair only at
the sample its boxes came nearest (5 and 8), the app at every sample that
can hold the minimum (8 and 3). No part rides on the corner from outside
the suspension: what the motor carries is placed in the suspension
(`stage_systems.place_on_motors`).

### Mate ranges

The suspension stage asks the app where each moving mate's parts first
touch (`mate_range`, [finding a mate's range](../../docs/assemblies/README.md#finding-a-mates-range);
`stage_suspension.mate_ranges`, receipt `suspension.json`
`axles.<axle>.mate_ranges`): the wishbones and rockers under `heave`
(both sides moving, the rack held) and the rack under the base
configuration. Each range is written into its mate as its limits, pulled in 0.02 deg / 0.1 mm (`RANGE_MARGIN_*`: inside the `travel`
study's own 0.2 mm inset from the packer, which a 0.25 deg margin
stopped short of it); the rack keeps its stop at the lock + 1 mm (T
2.8.3) and a rack that touches before it is refused. The heave (+-30 mm,
`lca` +-4.31 deg front, -5.28 .. +5.32 rear) and travel studies then run
inside those limits: a range that ends inside what they drive refuses the
stage, at either axle.

Each range is one `mate_range` call: 7.6-12.5 s (the car's 13 ranges
145.6 s of wall time and 946 s of app CPU over both axles, 2026-12-16,
the stage at load 8-10; ~40 s each before `mate_range` asked a seat
once).

| mate (front) | range | ends at | written |
|---|---|---|---|
| `lca_L` / `lca_R` | -5.37 .. +4.37 deg | droop: the rocker on `chassis_front` (past the damper's full extension at -21 mm); bump: the damper's packer (30.75 mm) | -5.35 .. +4.35 |
| `uca_L` / `uca_R` | -7.76 .. +6.34 deg | the same two | -7.74 .. +6.32 |
| `rocker_L` / `rocker_R` | -17.81 .. +21.71 deg | the same two | -17.79 .. +21.69 |
| `rack` | +-38.82 mm | the rack on `chassis_front` | +-36.07 (its stop; lock 35.07) |

| mate (rear) | range | ends at | written |
|---|---|---|---|
| `lca_L` / `lca_R` | -7.74 .. +5.36 deg | droop: the pushrod's rod end at its 10 deg of swivel (past the damper's full extension); bump: the damper's packer | -7.73 .. +5.34 |
| `uca_L` / `uca_R` | -12.37 .. +8.65 deg | the same two | -12.35 .. +8.63 |
| `rocker_L` / `rocker_R` | -18.19 .. +26.22 deg | the same two | -18.17 .. +26.21 |

(the right side's are the left's mirrored). What the search found first,
and what changed for it:

- **The rack** met its own housing at +-25.75 mm (the rack end's clevis
  into the housing's end), inside the 36.07 mm stop: the housing ends
  short of the rack's ends by the travel to the stop and 2 mm
  (`fs_hardpoints.rack_housing_half`, the clamps of its mount with it).
  The lock, the ratio and the turning circle are unchanged.
- **The damper's spring**, a rigid solid in the car, met the shaft's seat
  from the first degree of bump: it is the app's `Spring` now ([the
  damper](#the-corners)).
- **The upper front pivot's bolt head** met the outrigger's round end
  (r 11 round the damper eye) 2.2 mm deep between ride height and full
  bump: the rocker search checked the pivot tabs at three poses only and
  modelled the outrigger as a rod of r 9. `pivot_tab_clearance` now
  sweeps the travel every 3 mm with the outrigger's end as built. A slide
  of that pivot clear of it (21 mm forward) took the upper wishbone's
  front leg to 0.43 mm off the motor, and at 7 the damper eye bolt's hex
  (head or nut, either way round) met the pivot bolt's head at +1.8 deg.
  So the eye's screw is tapped into the outrigger's boss and plate, its
  end 1 mm inside the plate, nothing proud of the outrigger (its head on
  the side plate's inner face; safety-wired, `fs_critical.LOCKS`); the
  outrigger's end is r 8.5 round the tapped M8 (a 4.5 mm ligament: its
  tear-out in the 5 mm 7075 is ~15 kN against the damper's few), and the
  pivot slides 4.5 mm forward (was 4 on main; at 4.5 with r 9 the end met
  the bolt head at +1.3 deg). The packer ends the stroke at 30.75 mm (the
  wheel 30.2 at the lock study's bump, the heave's 30 inside it): at 32.5
  the leg came 1.6 mm off the motor, at 31 1.95, at 30.75 2.1.
- **The pushrod's bolt at the rocker** (M8, its nut inboard) met the
  frame's tube beside the front rocker from +0.12 deg of bump, a hex head
  there from +1.28: the frame passes 1.75 mm off the rocker's inboard
  plate at full bump, so its screw (and the rear's) is an ISO 10642 countersunk
  screw, 10.9, sunk flush in that plate (a 90 deg countersink, the arm's
  end round it widened to r 11.6), its ISO 7040 nut on the other.
  **Reading: T 10.1.3 lists
  hex bolts and socket head cap screws only, and T 10.1.6 allows another
  type in the steering and suspension where its equivalence is shown.**
  The countersunk screw is a socket drive screw of class 10.9 marked on
  its head; the joint carries the pushrod's load in double shear on the
  shank, as the ISO 4762 M8 it replaces would, and its 90 deg seat in the
  plate carries only the preload. A scrutineer shown that would most
  likely accept it (`fs_critical.EQUIVALENT`, which admits the type in
  those two systems only; T 10.1.3's row reports it and a negative
  control fails it anywhere else).
- **The packer** met the damper's body at 29.6 mm of bump (30 x 0.85 at a
  motion ratio of 0.86 there): it ends the stroke at 30.75 mm now.

**The rear rocker's damper arm stands outside its plates.** The damper arm
is square to the damper and the pushrod arm square to the pushrod, so the
angle between the arms is the angle between the pushrod and the damper.
The rocker turns 24 deg into bump and swings the damper arm (84 mm, for
the motion ratio) toward the pushrod: in one plane with it, it clears
only where the two stand at least 96 deg apart. The rear's pushrod stands
steeply and its damper lies forward along the frame, 74 deg apart, and no
yaw, pitch, offset, pushrod point or push arm got it there without
failing something else worse: while the arm was a limb of the rocker's
two plates the pushrod met it from +3.08 deg of `lca` (18 mm of bump
against the travel's 30). So the damper's eye leaves that plane from the
arm's root (`fs_hardpoints.AXLE["rear"]["damper_arm"]` "outside"): the
plates carry the pushrod's and the drop link's arms only, and the damper
arm is a third 5 mm plate welded to the outside of the side plate on the
damper's side, from a hub round the rocker's bearing to the eye, the
outrigger the other side of the eye as before. The pushrod, whose line
moves no more than 1.7 mm off the rocker's plane over the arm's reach,
passes beside it: 3.7 mm at full bump (`fs_hardpoints._plate_clear`, the
arm's inner face 13 mm off the plane). The damper does not move along the
axis for it (`doff` -42.1: it stood beside the rocker already).

The pushrod arm's end is now what reaches furthest inboard, and met two
things the old range stopped short of: the pushrod screw's hex head the
frame at +3.48 deg, so the rear's is the front's countersunk screw (its
reading below), and the plate's rim round it (r 11.6) the rear bay's
upper rail at +3.32. A search round the stored rocker with the arms as
built (the rim in the search's rods now) moved the pushrod's point on it
(-3.3, 5.7, 3.2) mm, the damper's yaw to -21.1 and its pitch to 16.7 deg,
and solved the arm (84.75 to 83.92 mm) for the same motion ratio: the
rocker's pivot (-1.6, 0.7, 1.6) mm, the damper's frame eye (-5.5, 12.4,
30.9) and the ARB's bearing (2.7, 2.3, 0.5) from where they were. Nothing
in the search's model touches any more (`envelope_violation_mm` 22.5 to
0). The motion ratio (0.850), the wishbones and every K&C target are
unchanged; the rear ARB's twist goes from 7.14 to 7.18 deg per degree of
roll and the damper's used stroke from 51.04 to 51.02 mm.

### The right-hand corners are mirrored occurrences

`corner_assembly.right_corner`: each left corner part placed again with
`add_occurrence {mirror_of: {occurrence, plane: "XZ"}}` and fastened where
it stands to the right stand-in upright's `spin` frame (`add_mate
{derive: pose}`): the receipt's `right.hold` shows none moved when the mates
solved. The Derived + mirror Pattern copies and their mirrored Frames are
gone; the BOM lists each corner part as a left / right pair.

### Four corners free: the couplings are the studies'

Each suspension couples its two lower wishbones by two relations, `heave`
(lca_R = -lca_L) and `roll` (lca_R = +lca_L), and each study's
configuration suppresses the one it does not drive (`heave`, `roll`, the
steer and lock ones). With both live (the base configuration) the
assembly asks both at once, which only the rest pose meets: a car posed
at any travel settled between them, with a relation error per axle
(the front posed at +2 / -1.5 deg: "relation 'roll': not satisfied: mate
67's rotation is -0.6667 deg where this relation wants 0.6667"). The suspension stage adds a third configuration, `corners
free` (both relations suppressed, nothing held), and makes it the
assembly's active one (`stage_suspension`, receipt `axles.<axle>.
active_configuration`), so the saved suspensions and the car that places
them move each corner on its own wishbone; a study still names the
coupling it needs. Nothing it measures moved: `suspension.json` before and
after differs only in the studies' ids (one configuration more takes an
id). A display pose of the car at four travels (`set_display_pose`, the
lower wishbones at +2, -1.5, +1, -2.5 deg and the rack at +10 mm) answers
no relation error on either axle, where the base answered one each, and
`set_mate` on the car's suspensions lands the same four travels (the front
left at 1.9985 deg, the rest exact) with no errored mate.

### What turns with a wheel

A wheel is five parts that share the axle's frame, its Z along the axle:
the bought rim (`rim_<c>`) and tyre (`tire_<c>`), the made wheel centre
(`wheelcentre_<c>`), the hub (`hub_<c>`) and the brake disc (`disc_<c>`),
for each corner `c` of FL, FR, RL, RR; the wheel bolts and nuts ride them
and a display spin turns them too
([display poses](../../docs/assemblies/README.md#display-poses)). The
car's own placement of them is a list, not a sub-assembly: the hub and
disc are corner parts fastened to the upright's `spin` frame
(`corner_assembly`), the rim, centre and tyre the suspension's, and a
wheel assembly between them would move every mate, clearance and mass row
that names them. `car_assemble` writes the list (`car.json` `wheel_spin`):
per corner each part's path from `Car` (`[susp_front, id]`, names beside
the ids), its axis (`z`) and `forward_sign`, the sign of the angle that
turns it rolling forward (the car runs to -x, so a wheel's spin vector
points to -y: -1 on the left, whose axles' Z point to +y, +1 on the
right). A mirrored leaf (the right hub and disc) carries its reflection
in its geometry, not its placement, so its sign is its placement's like
the rest of its corner's. The stage checks the list with one display pose
turning all twenty by 30 deg rolling forward: the app refuses a leaf named
twice or riding another named one, and it answered no refusal.

## The suspension's joints

`fs_suspension.py` builds the parts, `susp_hardware.py` says what each
joint is; receipt `scratch/fs_ev/suspension.json` (`axles.<axle>.joints`,
`tabs`, `sizing`).

| joint | bought part | on | in |
|---|---|---|---|
| wishbones' inboard pivots | GE 12 E, bolt along the pivot axis | a double-shear tab (two 4 mm ears; a box bracket where the tube lies beyond one ear along the bolt) | an 18 mm housing (the legs' width) welded to the wishbone's legs, the tab's bosses as spacers |
| ball joints | GE 12 E, the bolt along the kingpin into a 21 mm steel wire thread insert in the inner ear and the arm below it | the machined upright's clevis (1 mm bosses) | the wishbone's welded outer housing; the legs' ends flattened to the housing's 7 mm |
| tie rod / toe link | SAKAC 8 M (RH) at the upright, SALKAC 8 M (LH) inboard | the upright's clevis; the rack's end clevis (front), a frame tab (rear) | threaded inserts in the tube |
| pushrod | SAKAC 8 M at the LCA's clevis, SALKAC 8 M at the rocker | a clevis welded across the LCA's legs, square to the pushrod; the rocker's plates | inserts |
| rocker | two 6001 in its hub on a 12.9 M12 socket-head pin | a single-shear pivot mount on the tube's side of the rocker (12 mm face, boxed to the tube), the pin tapped into it; 3.9 kN at 14 mm is 323 MPa of bending, 3.3 on its yield | the rocker (two 5 mm plates, a hub; an outrigger plate for the damper's eye) |
| damper eyes | GE 8 E in each eye | a tab, its bolt square to the reservoir's direction (Öhlins' frame), which the rocker search turns about the damper's axis to its clearest; at the rocker a clevis of its side plate and an outrigger plate, the damper standing beside the rocker along its axis (`doff`, fs_hardpoints.json), its ISO 4017 screw tapped into the clevis's far side, safety-wired (the front's into the outrigger, the rear's into the damper plate outside the side plate: [mate ranges](#mate-ranges)) | the damper's eyes |
| ARB drop link | SAKAC 6 M at the rocker (its bolt square to the link, through bosses proud of both plates), SALKAC 6 M at the arm | the rocker; a clevis on the ARB's arm | inserts |
| ARB journal | 61802 | a plate housing on its tab | a sleeve on the solid bar's end (the bar's diameter `fs_dynamics.SETUP`'s) |

- **The tabs' details** (the round after the routing round): a box
  bracket's or the rocker mount's hollow stops a tab's thickness (4 mm)
  off the tube it is coped to (`Builder.keep_off`: it opened a sliver of
  a window into the cope on the rear rocker's and the rear upper
  wishbone's front tabs); a box bracket's bolt hole is drilled only
  through the far ear, the gap and the tapped near boss and ear, stopping
  1.5 mm from the cope (`thread_engagement_mm` ~21 mm of M12 at the rear
  upper wishbone's front pickup, whose bolt's line passes 6.7 mm off the
  rear bay's post: drilled through, the hole came out 0.7 mm from it);
  the rocker mount's pin hole is through its 12 mm face only; a clevis's
  web tapers with the ears' necks, and the leg notches meet at the ears'
  inner faces instead of overlapping by 0.5 mm (which left 0.1 mm2
  slivers at the front lower wishbone's rear tab). A tab within 100 mm of
  a bolted frame joint's node is cut round that joint's fork (its cheeks
  and bars, `fs_suspension.fork_cut`, `fs_lugs.fork_tools`) as it is round
  the tubes, and welded to it: the rear rocker's mount stood 86 mm3 in
  the rear top cross's fork at the node they share. The rocker mount's
  cut comes before its pin's thread is tapped (cut after, the block lost
  its thread and the pin stood 417 mm3 in it).
- **The damper stands beside the rocker.** With both of the bell-crank's
  arms square to their links the pushrod and the damper lie in one plane
  and cross 60-80 mm below the rocker, whatever the pushrod point, the
  damper's yaw or pitch (round 1 hid it as a "designed" overlap). Bending
  the arms off square either crosses the pushrod with the damper's arm or
  needs a 4x longer arm for the motion ratio. So the rocker search
  (`fs_hardpoints.stage_c`, `DOFF_GRID`) moves the damper's two eyes along
  the rocker's axis -- which changes no kinematic number -- and holds the
  pushrod 3 mm off the spring, the body and the outrigger over the travel
  (fs_hardpoints.json `C`: `doff`, `yaw`, `pitch`), motion ratio 0.850.
  The eye's clevis is the rocker's side plate (the rear's: the damper
  plate welded outside it) and an outrigger plate on a rib along the
  damper's arm. The search
  also keeps every moving part off the wishbones' legs and their pivots'
  tabs (a 22 mm envelope round each pivot; the pushrod 8 mm more off the
  upper legs, for its swing as the wheel steers), keeps the neck of the
  rocker's pivot mount to its tube 40 deg clear of every arm (the arms
  turn ~20 deg each way), and puts the ARB's bearing where its tube is
  inboard of the arm. The rocker turns on a pin from one side only
  (a second ear's path to the frame crossed the rocker's sweep wherever
  the tube lay beyond it), the drop link's joint's room over +-25 deg cut
  out of the mount's face, and the outrigger starts past halfway out the
  damper's arm, outside the mount's reach.
- **The pivot bolts miss the posts.** A wishbone's pivot bolt, its head and
  its nut (11 mm round its line, 40 mm either side) pass the tube its tab
  is welded to, or that tube lies beyond them along the bolt (a box
  bracket): the frame's post placement (`fs_frame._bolt_line_violation`)
  and the pickups' slides (`fs_hardpoints._bolt_line_clear`) both hold it.
  A post 25 mm along the rear upper front pivot's bolt and 9 mm off its
  line took the bolt and its nut through it.
- **The tabs clear the legs.** A wishbone's leg leaves its inboard
  housing at an angle to the pivot, so it moves along the bolt as it
  leaves: each inboard tab's ears stand clear of where the leg is at the
  ear's radius (its bosses spanning the difference as spacers), and the
  leg's room over +-8 deg of its swing is cut out of the ears. At the
  outboard end the leg is flattened to the housing's 7 mm, so it passes
  between the upright's clevis ears.
- **The bearing is the joint.** Each spherical bearing and rod end is the
  app's ISO 12240 part: two pieces and a `Swivel` ball mate whose cone is
  the catalogue's tilt. The ball is fastened to the part that holds the pin,
  the outer ring (or the rod end) to the part that carries it, so the swivel
  is the kinematic joint (the bare ball mates are gone). Where a part turns
  about one axis (a wishbone, the rocker, the ARB) its revolute stays the
  studies' driver and the bearings ride on it. A rod end whose bolt is not
  square to its link gets its tilt in the swivel (`set_mate
  {ball_rotation}`); every static tilt is in the receipt and inside its
  cone, and both axles' studies solve every sample.
- **Bolts**: ISO 4017 with ISO 4032 nuts, each length and the ISO 7089
  washers under its nut chosen together (`susp_hardware.bolt_stack`) for
  1-3 threads past the nut (the table steps 5 mm; before, up to 6
  threads stood out; the receipt's `joints_thread_past_nut_mm`); at the upright's ball joints (no room for a nut:
  the arm and the web are under the inner ear) the bolt goes 21 mm into a
  steel wire thread insert, 1.75 d, the bolt's full strength in 7075; in a
  box bracket it is tapped into the 10 mm near ear. Every bolt is an
  order of magnitude over its load: the worst frame joint is the front LCA's
  front pivot, 5.2 kN in braking (`stage_suspension.joint_reactions`, the
  app's mate reactions): an M12 8.8 in double shear at 23 MPa of
  256, the 4 mm ears in bearing at 54 MPa of 435. The sizes are the
  bearings' bores (the uprights' clevises were drilled for GE 12 E).
- **Every joint holds together by a requirement**: a `contact` requirement
  (expect `touching`) on each pair a joint is made of -- the ball on its
  bolt, the bolt through its clevis or tab, the outer ring in its housing,
  the rod end on its link, each tab on its frame tube -- so a gap anywhere
  fails a check. 214 in the suspension stage (106 front, 108 rear) and 24
  at the machined uprights in the corner stage (the bolts in their clevises,
  the balls on their bosses), **all passing**.
- **The tabs**: one part each, welded to the tube `fs_frame` routes the
  pickup to (16-40 mm off its surface): each ear's neck runs to the
  nearest point of the member's own polyline (bends and all) where the
  ear's middle plane passes through the tube; the neck tapers to 0.6 of
  the tube's radius and ends only as deep into the tube as the chord
  there (`_neck_end`), so the member, cut out at its bend radius, takes
  the whole end corner to corner: every ear ends ON the tube in a clean
  saddle (an end wider than the tube left horns beside it, one run to
  the tube's axis met a node's other tubes in hooks and loose flecks).
  A tube the tab is not welded to is cleared by 3 mm. An ear whose plane misses the tube (it lies along the bolt, past
  one ear but short of the other: the front LCA's rear pivot on the
  front hoop, the rear LCA's front pivot on the floor cross) is joined
  to the other by a web across the gap, saddled on the tube: a U-bracket
  (`tab_web` in the receipt). A neck is turned off the wishbone leg's
  room (+-8 deg), which severed the front LCA's rear ear and left hooks
  of plate on its eye; the leg's room is one convex cut per side over
  the whole swing (a cylinder every few degrees left an M-shaped bite),
  and the gap is wide enough that the leg crosses an ear's plane only
  past its eye. Each tab BODY is measured against the frame's
  tubes near the axle (the `chassis_*` part, the frame's own members
  from `fs_frame.design()`) and the stage refuses one off it
  (`tab_bodies_on_tubes`, which also refuses a body in more than one
  solid; a per-part contact requirement passed a tab
  touching by one ear while the other stood 9 mm off, 16 mm at the rear
  LCA, 4 mm at the front damper). The car hides `chassis_*`; the tabs
  then touch the real frame. `mount_views.py` renders each tab
  (`scratch/fs_ev/<prefix>_<corner>_<joint>.png`), and with `--sheet`
  every left tab alone from along its bolt both ways on one sheet.
- **The threads' hands are not checked.** A rod end's shank in a tapped
  insert should engage a thread of its hand and clash with the other; over
  RPC no rod end's thread is ever relieved (`friction-suspension.md` 13),
  so the inserts are bored at the major diameter: the shank touches its
  insert, and the LH/RH choice is in the designations and the BOM.
- **Kinematics from the app, as requirements**: camber at ride height and
  its gain, bump steer (the toe's max and min over T 2.5.1's +-30 mm),
  the motion ratio (the slope of the damper's length against the wheel
  centre's height) are `motion_value` requirements on the heave study,
  re-read at every check. T 2.5.1's jounce and travel are motion values
  on each axle's `travel` study (the wheel from the TTX25's 200 mm to its
  143 mm; two readings of the damper's length prove the study is its
  stroke). What the app
  cannot construct from the links (the roll centre and its migration, the
  anti numbers, Ackermann, KPI, caster, scrub, trail) stays a variable the
  stage writes, held by an `expression` requirement.

| motion value | front | rear | target |
|---|---|---|---|
| camber at ride height | -1.00 deg | -1.00 deg | -1.0 +- 0.05 |
| camber gain | -0.048 deg/mm | -0.052 deg/mm | -0.048 / -0.050 +- 0.004 deg/mm |
| bump steer, toe min .. max | -0.003 .. +0.003 deg | -0.002 .. +0.002 deg | +-0.03 deg |
| motion ratio | 0.850 | 0.850 | 0.85 +- 0.02 |
| travel, jounce (T 2.5.1): over the `travel` study, damper full extension (199.8) to its packer (156.7) | 50.5 / +29.5 mm | 50.7 / +29.6 mm | >= 50 / >= 25 |

### The roll centres

| roll centre | front | rear | target |
|---|---|---|---|
| height at ride height | 35.2 mm | 50.3 mm | 35 / 50 +- 4 |
| lateral migration, per degree of roll | **-16.2 mm** | -13.4 mm | +- 15 |
| height's slope in heave (over the road) | **-1.09** | -1.11 | -1 +- 0.08 / 0.12 |

(the app's motion studies, `suspension.json`; the search's own numbers
agree to 0.1 mm.)

**The two migration targets were one.** In roll one wheel rises and the
other falls by h = half-track x tan 1 deg (10.7 mm at the front); each
wheel's line to its instant centre turns as it would in heave, so the two
lines meet off the centreline by

    lat = (1 + heave slope) x h x half-track / RC height

(`fs_hardpoints.kin_metrics` reproduces it to 0.1 mm). A roll centre that
holds its height over the road in heave (slope 0) runs across the car by
185 mm per degree at 35 mm; the heave target is the body's (-1), its
tolerance the migration's through the line above
(`fs_hardpoints._heave_tol`: 0.08 front, 0.12 rear).

**Holding the RC in the body takes a short upper arm against a long lower
one**; the lower pivots cannot come inboard (the feet at the front, y 185;
the accumulator at the rear, y 235), so the upper ones go out. Stage A
bounds each pivot by what a tab on the side panel reaches
(`reach_violation`: the panel's tube + 38 mm, from the panel lines in the
frame snapshot; past the posts' zone, the member closing the panel), and
lets each pivot axis yaw in plan (`PLAN_SLOPE_MAX`).

- **Front: no solution holds both the migration and the motor.** The upper
  pivots at `uca_dx` -40 / 155 (the rear one on a tab on the front hoop's
  leg). With the motor's rear end, the rim and the tire held off the legs
  over the lock and the travel (`motor_clearance`, stage A) the migration
  is -16.2 mm per degree against 15; without the motor it was -13.1, and
  that geometry put the upper wishbone's front leg 0.6 mm INTO the end
  cap's rim at full bump mid-lock (the corner stage's packaging row) and
  the rear leg 3.2 mm from the rim (T 2.6.4 wants 5). The plan's levers,
  in order: the reservoir's angle and the damper's pitch (the rocker's:
  they do not touch the legs); the tie rod's outer point (free now in
  stage B, inside r 95: it clears the motor and the lower leg); jounce
  ended at 28 by the bump rubber (T 2.5.1's 50 mm of travel is then 49.2:
  the damper stands at 182 for the spring, which leaves 21 mm of droop);
  lock under 25 deg (at 23 the cap still meets the leg: it is at full bump
  and 8 deg of steer, not at lock). So the car carries the -16.2: a
  migration 1.2 mm per degree over, every other front target held, the
  legs clear. What would close it is the end cap's rim (a smaller rim at
  the sleeve's end, a chamfer on the sleeve: built in the followers round,
  "The corner in motion", ~1 mm more for the leg) with stage A searched
  again, which has not been run, or a shorter motor.
- **Rear**: the rear bay's plane widened from 240 to 290
  (`fs_frame.REAR_HALF`) and the rear upper pivot at `uca_dx` 95, inside
  the posts' zone (at 120 it stood 56 mm ahead of the rear plane, past
  the zone, where no tab reaches out past the panel: -31 mm per degree
  was the best). The upper axis reaches y ~320.

The frame followed: the posts settle round the new pivots (every pivot's
tab now reaches its tube with an ear: `fs_frame._ear_plane_miss`, held in
`settle_posts` and in the search's slides, `fs_hardpoints._ear_meets`;
the rear lower wishbone's front pivot sat between the two ears' planes of
a post and its floor cross and the suspension stage refused it), the rail
kink's post stands 35 mm ahead of the foremost front pickup (at its x the
lower wishbone's front leg ran through it), and a post stays over the
container's rear for the accumulator's rear mounts and the harness struts
(with the rear upper pivot off its post they moved to mid-bay and EV
5.5.8's 40 g lateral case bent the rear lower rail at 262 MPa).

A pickup's slide also holds its wishbone's inboard housing (the GE 12 E's
ring and its wall, 18 mm long on the pivot axis) 1 mm off every tube, what
the tab's ears keep from it (`fs_hardpoints.housing_clearance`): the
stand-off reads the pivot's point only. A search of the front wishbones
with the end cap as built held the migration (-13.4 mm per degree) but
put the upper rear housing 0.4 mm into the front hoop, and no slide held
it off the hoop without its tab's front ear running into the damper's
frame tab (-12 mm: 66 mm3; -9: the hoop), so it was not kept. The stored
front geometry's upper rear housing is 0.87 mm off the hoop (the app's
measure, the search's own reading too), under that 1 mm, and stage_slide
run on it now finds no slide for that pivot and says so rather than
keeping one quietly. The upper front pivot's tab reads -3.1 mm against
the rocker group in the search's own rods over the travel, which nothing
on the parts has confirmed or ruled out (the car's clash sweep is at
static).

**The rear impact structure is an N** (T 3.15.5): the M of four legs
held every IA position at 240 but at no apex at 280-300; posts a third
of the half-width out (97 mm), a diagonal from each post's foot up to the
plane's top corner, one across the centre bay: every position held with
7.75 mm a side to spare (`fs_frame.rear_plane`, `check_rear_ia`). (From
the lower corner up to the post's top, the plan's first form, the outer
diagonal crossed the rear lower wishbone's rear pivot's bolt line at y
235.) A rung across each outer bay, 25 mm under that pivot, is its tab's
tube. The frame: 41.4 kg (40.8 before), torsion 3282 N m per degree; the
beam study's sizing put the rear lower rails and
the MH base at 2.4 mm for EV 5.5.8's 40 g lateral case at the wider bay,
and the front upper wishbone's front pivot's post at 25.4 x 1.2
(`fs_frame_sizes.json`). (The sizes are keyed by the members' names, and
a post's name is its index along the panel: a post added ahead of another
renames it, and the size goes with the name, not the post. Re-size after
the posts move.)

## Dynamics

`fs_dynamics.py` (no app) sets the springs, the anti-roll bars and the
dampers' clicks against targets, and checks them on the car as measured;
the `car_dynamics` stage runs `check()` and writes
`scratch/fs_ev/dynamics.json`, a rules row per target (`dyn ...` in the
rules report) and each achieved value held to its target
(`fs_dynamics.TARGETS`) as a row in its receipt (`requirement_rows`:
the value, its bound, unit and rule), which `car_rules` reports into
`car.lob` as a `reported` requirement the app judges against the bound,
declaring the car with its driver and the four roll-centre and anti
variables it read. `python3 fs_dynamics.py
--solve` chooses the setup from the catalogues; `SETUP` is the committed
choice the suspension stage builds from (it reads no receipt), and a row
fails when the solve would choose another.

**Inputs**: the car's mass, CoG and roll inertia with the driver
(`car_mass`' receipt), the corners' mass and 35 % of the suspension's as unsprung
(`fs_tilt`), the suspension stage's motion ratios, roll centres, roll
camber and bar twist (the app's motion studies, suspension.json), the
CFD's ClA and front share (cfd/aero_cfd.json), the tire's 114 N/mm
(Hoosier); each falls back to the design's own numbers where a receipt
is missing, and the receipt says which it used.

**The model**: each corner's sprung mass on its wheel rate (the spring
through the motion ratio squared) in series with the tire; each axle's
springs, bar (G J / L times its twist per degree of roll, squared) and
tires in series in roll; the load transfer an axle in three parts
(elastic, geometric through its roll centre, unsprung at the wheel
centre); the tire's friction and cornering coefficient falling linearly
with load, anchored at `fs_laptime.MU` at the static corner load (an
ASSUMPTION: the TTC's data is members-only; the slope is swept, 6-20 %
per static load); a linear bicycle at 0.5 g with the roll camber's thrust
for the balance, and each axle's capacity after the transfer for the
limit. The dampers are Öhlins' C12/R12 dyno plots, digitised
(`vendor/ohlins_ttx25_fsae/damper_curves.json`, +-8 N or 3 %), the
low-speed bleed and the high-speed valve as two paths in parallel
(`damper_force`): each setting's force at the knee (0.05 m/s) and its
slope from 0.10 to 0.25 m/s against the target damping at the wheel over
the motion ratio squared. Which half of the plots is rebound is not
labelled: the stiffer (upper) is read as rebound (ASSUMPTION).

**The catalogues**: Hyperco's Formula SAE line (4.4 in free, 1.45 in ID,
the 36 mm springs the TTX25 FSAE takes; 150-450 lbf/in; OD and solid
height from the retailers' tables, the wire estimated from the rate:
`vendor/hyperco/`); Öhlins' 18077 series is 120-130 mm free, longer than
the body's thread can take at this damper's length. Solid 4130 bars 6-12.7
mm with journal sleeves in the 61802s, five drop-link holes an arm (30 /
39 / 48 / 60 / 72 mm from the bar's axis: the two inboard ones drilled
through the arm's 12 mm rod, no eye (an eye's ears there stood against
the front chassis by the bar's journal); a hole past 72 put the arm's eye
into the front chassis at 3.8 deg of the wishbone's droop). The adjusters in clicks from closed (low speed, 0-25) and
turns from open (high speed, 0-4.3).

**The setup** (`SETUP`, what `--solve` chooses on the car as built):

| | front | rear |
|---|---|---|
| spring | Hyperco 18FS350 (61.3 N/mm, 350 lbf/in) | Hyperco 18FS300 (52.5 N/mm, 300 lbf/in) |
| preload collar, from the frame eye | 36.0 mm (1.8 mm of thread to spare) | 41.0 mm (7.1) |
| spring installed / at full bump / solid | 100.3 / 74.2 / 48.5 mm | 95.2 / 69.1 / 46.2 |
| bar (solid 4130), its arm's hole | 9.5 mm, 60 mm hole | 9.5 mm, 48 mm hole |
| low-speed compression / rebound (clicks from closed) | 4 / 4 | 4 / 4 |
| high-speed compression / rebound (turns from open) | 4.0 / 4.0 | 4.3 / 4.0 |

The rear's 18FS400 and 6 mm bar left its low-speed damping at 0.76
rebound and 0.49 compression: on that spring the Öhlins' clicks step
the ratio ~0.1 a click around the band and none lands in it. The solve
now prices each spring by how near its dampers can come to their targets
(`_damping_cost`) and the roll's damping ratio of the bars with them;
the 18FS300 holds both bands. The rear arm's link went to its 48 mm
hole (the solve keeps `SETUP`'s holes): in the middle one no bar held the
roll's damping ratio, the balance at the limit and the front's share of
the transfer at once on these springs (each pair in the catalogue failed
one more row). The softer rear pitches the car more under braking, so
the front wing went up 1.2 mm for its clearance (below).

**Achieved** (`dynamics.json`, the car at 345.8 kg with the driver, CoG
z 270.4, 45.7 % front; the motion ratios, roll centres and bar twists the
app's):

| target | achieved | target | |
|---|---|---|---|
| ride frequency | 3.61 Hz front, 3.06 rear | 3.5 / 3.25 +- 0.2 | pass |
| front jounce, 1.5 g braking at top speed with its downforce | 14.4 mm | <= 25 | pass |
| front wing's clearance in that case | 10.3 mm (static 44.8; the CFD's ClA 1.61 at 51.3 % front, round 20, the wing 0.7 mm lower) | >= 10 | pass |
| roll gradient at the suspension | 0.51 deg/g | 0.50 +- 0.05 | pass |
| load transfer distribution, front | 49.9 % | 50.1 +- 1.5 | pass |
| its span over the arms' holes (round 23: five a bar) | 45.5 - 56.4 % | reaches 46 and 54 | pass |
| low-speed damping, rebound / compression | 0.88 / 0.57 front, 0.84 / 0.54 rear | 0.85 / 0.55 +- 0.05 | pass |
| high-speed damping, past the knee | 0.31-0.40 | 0.35 +- 0.05 | pass |
| wheel hop's damping (15 Hz) | 0.29 / 0.34 | >= 0.25 | pass |
| roll damping at the low-speed setting | 0.899 | 0.6-0.9 | pass, at its band's end |
| understeer gradient at 0.5 g, 10 / 20 / 30 m/s | +0.008 / +0.013 / +0.020 deg/g | 0 to +1 | pass |
| the limit: front first by | 2.1 / 2.3 / 2.8 % at 10 / 20 / 30 m/s | 0-3 % | pass |
| the spring 3 mm clear of solid at full bump; the collar on the thread; the bars' shear at 1.5 deg of roll | 25.5 / 22.6 mm; 1.8 / 7.1 mm; 153 / 134 MPa | | pass |

Roll stiffness at the suspension 716 N m/deg front (springs 585, bar
131) and 604 rear (469, 135). The bars went from 10 to 9.5 mm in round 26:
on the car 1.7 kg heavier and 3 mm higher the solve wants them there.

**The hairpin** (round 24, `stage_car_dynamics.turning_circle`, the
design row `dyn turning_circle_mm`). D 6.1.3's hairpins are 9 m outside
diameter, read here at the car's outermost point: the car turning at
walking pace about a point on the rear axle's line, the front axle at the
mean of its wheels' angles at the rack's stop. Until round 24 the stop
was 25 deg inner / 21.6 outer (a mean of 23.3): the outer front tire swept
9.16 m and the front wing's outer endplate 9.75 m. The wing's widest
point is its endplate's front corner (x -898, 642 out: the bounding box's
corner is a real point), so 9 m needs a mean of 26.13 deg; at 23.3 the
wing could have been no wider than 205 mm a side.

The lock is what the corner clears inside the rim, and **each wheel is
held by other parts**: the outer (toe-in) by the tie rod against the
motor's rear cover in droop (3.15 mm at 21.6 against the 3 the hardpoints
keep, `MOTOR_GAP`), the inner (toe-out) by the lower wishbone's rear leg
against the rim in bump (4.8 at 25, 0.7 at 28). Searched in
`fs_hardpoints`' model of the corner (`motor_clearance`, the rim and the
tire with it), what each lever gives:

| lever | what it did |
|---|---|
| stage B alone at 26 / 27 / 28 deg | tie rod 2.0 / 1.2 / 0.4 mm, leg 3.5 / 2.1 / 0.7 |
| the ball joints free (stage A, the frame held) | ~1.5 mm: mean 25.9 at 28 |
| the tie rod's outer point lower, under the motor | it crosses the lower wishbone's rear leg before it clears the cover |
| Ackermann down to 10-25 % (the outer turned further) | the outer meets the cover, the sleeve and (the pushrod) the brake union at 25-26 deg |
| the arm's end inboard of the rim's lip | the Ackermann it makes wants the rack 100 mm forward, which swings the tie rod onto the cover |
| front steer (the arm ahead of the axle) | not taken: the motor's inboard end swings forward on the toe-out wheel, the one Ackermann turns furthest, and the front lead's gland leaves forward there |
| **the lower wishbone's rear pivot slid forward along its own axis** | the leg less swept where it passes the rim: 2.6 mm at 29.5 deg 31 mm forward (8.2 at 76 mm; no kinematic number moves) |
| **Ackermann 70 %** (`TARGETS`, was 50) | the inner, which now has the room, turns further for the same outer, and the arm's end moves in from the kingpin, where the tie rod passes the cover further off it |
| **the rack 10 mm ahead of the steering arm's end and 5 mm lower** (B's sixth parameter: the inner point's fore-aft place) | the bump steer and the Ackermann held, the tie rod clear of the cover, the rack's end 43 mm ahead of the slid pivot (20 mm behind the steering arm's end, the rack's end bolt's nut stood on the pivot's bearing at 1.9 mm of the rack's travel) |

The pivot could not go further forward: a post of its own beside it
stood between the leg and the tie rod's sweep over the lock (the 25.4 mm
post the frame's sizing gave it met the leg in droop, the tie rod at the
lock), a tab reaching outboard to the side panel lies along the leg, a
post more in the footwell's bay (re-triangulated so a diagonal came within
a tab's reach) put that diagonal through the front lead's duct and its
cover, and the rack's end, at its stop, ran into the pivot's bracket.

**Built**: the inner lock **29.5 deg, the outer 23.0, a mean of 26.25**
(`fs_hardpoints.STEER_LOCK_DEG`; the rack's travel to it 37.7 mm, was
36.1). The lower wishbone's rear pivot slid 31 mm forward (`slides` LIR
-25, x 146 -> 115), still on the front hoop: 53 mm off it, on a box
bracket whose base reaches back along the bolt to the hoop
(`fs_frame.REACH`, `BOX_BRACKETS`; the pivot's bolt threaded into the
bracket's near ear and safety-wired, `fs_critical.LOCKS`, T 10.2.1); the frame is otherwise as it was (no
post moved), its sizes re-run (the same members, 0.07 kg lighter in
their centrelines). The frame's links are checked with the tie rod at
both stops and both ends of the travel (`fs_frame._tie_rod_sweep`), and
`fs_frame.settle_posts` adds a post a panel where it added one in all.
The rack's centre at x 72.6, z 122.8 (was 85, 127.7): 10 mm ahead of the
steering arm's end, 43 mm ahead of the slid pivot (20 mm behind the
arm's end, the rack's end bolt's nut stood on the pivot's bearing at 1.9
mm of the rack's travel: the suspension stage's `mate_range`); the tie
rod's outer point 82.6 mm behind the wheel centre and 47.0 under it. In
the search's model the tie rod 2.9 mm off the motor's rear cover at the
outer lock in droop, the leg 2.6 off the rim at the inner in bump (the
rim credited as before; `LEG_RIM_GAP`), every other link 3.7 or more;
bump steer 0.004 deg, Ackermann 69.5 %; KPI, scrub, caster and trail
unmoved (the ball joints did not move). With the rack behind the arm's
end the tie rod rose to the damper's reservoir at full bump (the
suspension stage's `mate_range`): the rocker search now holds the tie rod
as it holds the wishbones' legs (`WISHBONE_LEGS`, and `choose_res` over
the travel, not at rest alone); with the rack ahead the reservoir stays
at 240 deg, 10.6 mm off it. Stage B holds the leg's rim gap and the rack's end off the
pivot's bracket too. The outer front tire sweeps **8.32 m**, the wing's
endplate **8.98 m**.

**The front wing's clearance under braking** is held by the wing's
height, not the springs: it wanted the front's wheel rate ~62 N/mm (a
spring of ~86 N/mm at 0.85), past Hyperco's FS line (78.8), and the longer
36 mm springs do not fit the body's thread at this damper's length; the
18FS400 that would hold it puts the front's ride at 3.82 Hz. The wing
stands at `fs_aero.GROUND_MIN` 54.3 (round 26; 53.6 before): its lowest
point is 44.8 mm at static and 10.3 mm over the road at 1.5 g from top
speed, 10.4 under the AIP, which went up 1 mm with the bulkhead's bottom
member for it (T 3.19.4's 10; higher alone, the wing came inside it).
(The braking
case reads the front wing's own lowest point,
`ground_clearance.front_wing_lowest_mm`.)

**What fails, and why** (a failing row, the target unmoved):
- **The bars' span** (round 23: passes): bars as small as the gradient
  and the distribution want (the springs carry ~585 / 469 N m/deg of the
  axles' roll stiffness, the bars ~200 / 170) moved the distribution only
  48.9-53.0 % over the three holes of +-12 mm. The bar's rate goes as the
  square of 60 over the hole, so the span is the arm's: two more holes
  inboard on the arm's rod, 39 and 30 (4x the middle's rate), take it to
  44.9-57.0 %. Outboard the arm could not grow: a hole at 86 put its eye
  into the front chassis at 3.8 deg of droop (the suspension stage's
  range check refused it).

**Readers**: `fs_tilt` takes its spring rates and bars from `SETUP`
(`fs_dynamics.bar_roll_stiffness`); `fs_laptime` scales its MU in the
lateral limit and the friction ellipse by `dynamics.json`'s `lat_grip`
(the four tires' capacity after the transfer over the point mass's: 0.94
at 5 m/s, 0.92 at 20, 0.88 at 35), and its sensitivity table has the
distribution +-2 %; `laptime.json` `lat_grip` gives skidpad, autocross and
endurance with it and without.

### The followers round in the car (2026-12-08)

The dynamics round moved the corners, the rockers, the dampers and the
rear plane (290 wide, an N-truss) and left 78 pairs in the car's clash
sweep, each a follower still at its old place; this round re-laid or
re-anchored them by position, each on its member (`fs_systems.member`
"@x") or derived from what it follows:

- **The front rocker and the upper front pivot's tab**: the rocker search
  held the moving parts 22 mm off each pivot, not off its tab: the damper
  eye's bolt, its outrigger and the rocker's damper arm stood in the
  tab's ear. Stage C now holds each pivot's tab as built (its ears, each
  ear's plate to its tube, the bolt with its head and nut:
  `fs_hardpoints.pivot_tab_rods`) off every moving part with the eye's
  bolt over the travel; the front rocker re-searched (its pushrod point
  at (57, 270, 335)), the upper front pivot slid forward along its axis
  (no kinematic number moves; 4 mm then, 4.5 now: [mate
  ranges](#mate-ranges)) and the tab notched round the bolt, the
  outrigger and the arm (`fs_suspension.eye_bolt_notch`). The front
  ARB's bearing sits 40 mm inboard of its arm (it stood 4 mm into the
  bulkhead's upper support at 20).
- **The motor's rear end**: the end cap on the sleeve's last millimetre,
  the sleeve's edge chamfered ("The corner in motion"); the rear damper
  10 mm further inboard along the rocker's axis and pitched 3 deg
  further, its frame tab notched round its head.
- **The coolant hoses**: 90 deg elbows on all four motors (the straight
  front fittings turned each hose back on itself); at the front the supply
  takes the rear port and the return the front one over it; at the rear
  the hoses' last clips are on the bay's lower rail (the supply) and
  on the harness strut ahead of its rear joint (the return, over the
  rocker, its tail clipped again on the rear upper rail), not at fixed
  points on the bay's first
  diagonal, which now stands at the first post.
- **The brakes**: the rear unions on the bay's first post behind the
  firewall (on the diagonal they stood ahead of it and the hard lines
  crossed the firewall's panel), the rear hose cut to 248 mm, the front
  to 396.5.
- **The harness and the TS**: the front duct ends ahead of the footwell's
  third diagonal and the motor lead leaves it outboard through vias behind
  the pushrod; the footwell cover stands behind the moved post, strapped
  to it; the rear phase cable crosses the bay between its third post and
  the next diagonal; the IMD's and the firewall's ground studs, the TSAC's
  strap and the firewall's stand-offs off the bay's first diagonal and the
  catch can's guard; the LV loom over the harness plane's V to the
  junction box, no clips on the rear upper rails (the TS cover lies on
  them) and no fin into another tube (`fs_loom._fin_meets_tube`).
- **The rest**: the push bar's board as wide as its tabs (T 13.1.6, EV
  4.8.3 pass again); the rear jacking bar's stubs at |y| 150, outboard of
  the outer diagonals' feet (the "centre diagonal" the sweep named was the
  outer pair's, the two blobs' mean at y 0); the rear wing stays' lower
  clevises at z 415, over the pylons' frame clevises; the suspension's
  tabs cut round bolted tubes too.

The car: **254.5 kg** (255.2 with the allowance), **329.5 with the driver,
CoG z 260.8, 46.7 % front**; the tilt's front lifts at 63.8 deg. The rules
report: 137 of 141 pass (135 + T 13.1.6 and EV 4.8.3), EV 4.10.8 fails as
before, three are not checkable. **The clash sweep has nothing to
resolve** (`car.json` `clash.to_resolve` 0; 81 designed overlaps, 1019
touching pairs). Of the extra rows, the corner in motion passes again;
failing: two dynamics rows (above), T 6.1.8's front brake hose (it
bends on 50.2 mm against 50.8 at 396.5 mm, the length it needs to reach
with 2 % to spare), T 7.2 (the coolant tails, "Cooling") and the front
motor leads over the motion (265 mm against a reach of 259; a fold of
31 mm against 43 at a pose, its vias close for its bend). Renders of the
changed areas: `renders/fol-round/`.

### The final verification round (2026-12-08)

A clean build (`build.py --studies --recompute --force all`, then the
stages the round's edits made stale again, every study solved again):

- **The front brake hoses pass T 6.1.8**: the frame union turned to 53
  deg below level and a little aft (`fs_brakes.front_unions`), the hose
  keeps 53.7 mm over the travel and the lock against 50.8 at 396.5 mm,
  reaching with 3.8 % to spare; the footwell's side panel opened 2 mm
  wider round its poses (the app's solve lies up to 1.5 mm off the
  generator's own).
- **The rear motor tails pass**: the supply free from its clip to the
  elbow under the brake hose (one point, 56 mm under it), cut to 258 mm:
  35.0 mm over the travel, 5 % to spare; the return free, cut to 375 mm:
  36.7 mm (taut through its three points it bent on 27.9 as built).
- **Still failing, and why** ([the plan](../../docs/plans/fs-dynamics.md)):
  the front tails (the steering swings their fittings 60 mm along their
  400 mm chord to the shroud's clips: the supply bends on 19.8 mm, the
  return on 15.7, against 33; as built 15.3 / 19.3, the return 1.6 mm
  off the sidepod), the front motor lead (30.8 mm against 43: its gland
  points along its chord) and the rear phase cable's own check (its
  temporary route passes TSAC segment 4 on the other side between two
  samples; 47.7 mm, it bends gently enough). The front hoses still twist
  round each other between the shroud and the motor
  (`renders/final/fin_brake_front_hose.png`).
- The car: **254.5 kg** (255.2 with the allowance), 329.5 with the
  driver, CoG z 260.9, 46.7 % front; tilt 63.8 deg. Rules: 137 of 141
  pass, EV 4.10.8 fails, three not checkable. Extra rows: 57 pass, the
  two dynamics rows, T 7.2 and the phase cables' fail, T 2.8.4 and T
  6.1.13 not checked. The suspension's requirements 323 of 325 (the
  front roll centre's two). Clash sweep: nothing to resolve. Renders:
  `renders/final/`.

## What the app cannot do, and what the generator does instead

- **Beam studies**: one support set a study, one material, no member
  subset, so the frame's analysis is five studies on two parts (the rule
  cases on a second part of the structural members alone); the result's
  `axial_n` is unsigned, so `fs_frame_beam` reads a member's compression
  from its end nodes' motion, and no study buckles a member, so Euler's
  load is checked beside it ([The frame](#the-frame)).
- **Aero forces**: no CFD in the app, and none is built into it: the car
  is exported (`export_visual`) and solved in OpenFOAM
  ([Aero (CFD)](#aero-cfd)); the wings' hand estimate stays as the
  cross-check.
- **Thin skins**: a Shell of a filleted loft does not build; the nose's
  and sidepods' skins are the outer solid less an inner one
  (`scratch/fs_ev/friction-bodywork.md`).
- **Motion-derived requirements**: camber, bump steer, the motion ratio and
  the travel are `motion_value` requirements; a roll centre is a point the
  app cannot construct from the links, so it (with the anti numbers,
  Ackermann and the static geometry) stays a variable the suspension stage
  writes and an `expression` requirement holds.
- **Thread hands**: a rod end's thread is never relieved over RPC, so the
  links' inserts are bored at the major diameter and the LH/RH pairs are
  not checked ([The suspension's joints](#the-suspensions-joints)).
- **Motors and hub bearings**: no motors in the standard parts; the hub's
  bearings are envelopes from their datasheets.
- **Studies driven from a parent assembly**: the film is the suspension's
  own study; `scratch/fs_ev/friction-car.md` has the details.
- **`contained_in` and overlapping bodies**: a part whose bodies overlap
  (an M22 button's ring with its stem through it) read as wholly outside
  its zone (73 mm) though each body alone is inside; `fs_shapes.m22`'s
  bodies touch and never overlap.
- **A sideways mode**: a modal study of the rear wing at the 10 mm mesh
  wants ~9.3 GB for its direct eigensolve, over the instance's 8; the
  lateral mode is Rayleigh's from the static stiffness.
- **Swept hoses**: a `Curve3D` through three collinear points, or doubling
  back within its bend radius, fails ("incomplete", "sweep failed");
  `fs_systems.hose` adds straight leads off each barb and prunes collinear
  points, and `stage_systems` retries a failed pipe at a tighter bend.

## Rule readings for the frame-rules round

Decided by the owner, recorded here for the round that applies them:

- A run's hollow inside (the LV loom's sleeve, the brake line's bore) is
  not a sealed firewall pass-through: each is sealed with a bulkhead
  part (the -3AN bulkhead union, the LV bulkhead connector).
- Frame tubes are not a T 7.2.3 cover.
- T 4.8: the main hoop below the firewall's top is its sealed edge where
  the firewall panel seals to it; a run counts only within the
  firewall's thickness; the fasteners that count as firewall are the
  firewall's own (not "two bolted joints away"); the sidepods and the
  cockpit surround count as rated covers only with a stated resin system
  rated to 100 C or more (a design choice to name); coolant shields
  count if rated to 100 C or more.
- The catch can's fill is the full 20 to 100 C expansion.

Taken in the round that applied them (2026-12-15), as a scrutineer would
most likely hold them:

- **A bulkhead fitting is firewall within the firewall's thickness**: the
  rear brake tee's leg and the LV connector's receptacle fill their holes
  (each body clipped to the firewall's two faces, `fs_sight.
  firewall_seals`), as a run in a grommet was before. Each hole is its
  fitting's size (a real hole's clearance is under the jam nut and the
  fitting's face, seated on the faces), and the tee's leg is solid: its 2
  mm fluid passage, closed by the flare's line at one end and the tee's
  cross passage at the other, is no opening through the firewall.
- **The clamps on a wheel motor's hose are that hose's**, excepted with it
  by T 7.2.3 (the set's other clamps are sources: `fs_systems.clamp`
  lists the motors' clamp bodies, `fs_sight` leaves them out).
- **T 4.2.3's side view between the hoops** is bounded above by the line
  joining the hoops' tops: the thighs aft of the front hoop are inside
  the cockpit that both hoops rise over ([the frame rules as
  rows](#the-frame-rules-as-rows)).
- **T 4.8.8**: the brake tee's leg and the trunk's flare nut stand on
  the driver's side of the firewall, conductive; they take a heat-shrink
  boot over the leg, its jam nut and the flare nut (not modelled; the
  row stays unchecked).
- **The steel** is kept 4130 with T 3.4.3's documentation (T 3.2.2's
  `doc` row), not changed to an unalloyed tube.

## Open design questions

- **Mass**: the modelled car is 241.0 kg; with the allowance for what is
  not modelled 241.7 kg against the spec's 205, which this layout cannot
  reach without losing points ([Mass round](#mass-round)). The frame is
  9.5 kg over its 30 kg target ([what holds it there](#what-holds-the-frame-above-30-kg)),
  and the corners are 15.5 kg each. CoG with driver 255.7 mm against 270.
- **Vendor CAD**: the dampers and the rim shells are the vendors' STEPs;
  the real damper does not fit the rocker layout (the pushrod through its
  spring, [the bought parts from their vendors' CAD](#the-bought-parts-from-their-vendors-cad));
  the motor's and the inverter's public STEPs are not used yet; round 4's
  own part numbers marked `_verified: False`
  (the harness, the AIRs, the fuse, the precharge parts, the connectors,
  the plugs, the brake hoses and unions) are to confirm.
- **The brakes' pedal force** ([the brake test](#the-brake-test-in-111)):
  the balance bar now brackets the ideal (ISR 22-048 front calipers,
  Tilton 76-750 / 76-875), but 1.5 g takes 618 N on the pedal of the car
  as built against the 450 N target: the lighter bores leave the BOTS
  latching after a failed circuit's least travel (T 6.2.1). The fluid
  figures behind that travel are estimates; measured, 0.700 + 0.8125 (445
  N on the spec's car, ~535 on the built one) may pass. Below that the
  levers are a longer pedal ratio than 4.1 or the car's mass. The 22-048's
  length and pad pitch are estimates until ISR's drawing is read.
- **The accumulator's cooling** rests on two correlations past their
  data (the bank's pressure drop and the cells' conductance at a 1.04 D
  pitch along the lane): a cooling test of one compartment measures both
  ([The accumulator](#cooling)). The endurance map is flat between 35 and
  45 kW once the derate governs (204.7-205.7 points): 35 kW keeps its
  margin.
