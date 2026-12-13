# Splitting the FS EV car stage

## The problem

The `car` stage (`generators/fs_ev/stage_car.py`) is one subprocess that
builds the whole car in a new project, assembles it, fastens it, measures
it, checks it and renders it, and saves `car.lob` and `car.json` at the
end. The pipeline reuses a stage only when every Python module it imported
is unchanged ([staged pipelines](../scripting/sdk.md#staged-pipelines)),
and the car stage imports nearly every module of the generator. So any
edit to the car -- a bracket in `fs_car_mount.py`, a target in
`fs_dynamics.py`, a hose in `fs_systems.py` -- reruns all of it, and each
car work item pays the whole stage per iteration (`equipment` and
`systems` follow it).

Where one run goes (764 s: a forced car run with its memos cleared, on a
shared machine, timed per step and per RPC; `app` is the RPCs in the step,
the rest Python):

| step | wall s | app s | what it is |
|---|---|---|---|
| frame, accumulator, controls, driver | 60 | 58 | rebuilt from the stages' build functions |
| aero | 65 | 63 | the wings' fused bodies and fillets, rebuilt |
| bodywork | 38 | 25 | the undertray, nose, sidepods, panels, rebuilt |
| systems | 61 | 40 | every systems part built and fastened (`fit_fastener` x386) |
| car assembly, motors, weld tabs | 6 | 6 | the top assemblies and the systems' weld-on tabs |
| mounting (fs_car_mount) | 155 | 148 | tabs, rivnuts, joints, sources, drawings |
| routes, pivot, cockpit joints | 83 | 83 | brake lines and hoses, the joints the routes carry |
| mass, CoG, inertia | 22 | 21 | `mass_properties` per part (441) |
| dynamics | 34 | 1 | `fs_dynamics.check`, Python |
| clash sweep | 37 | 37 | `interference` on the car |
| wheels at lock x travel | 89 | 86 | motion studies and interference per corner |
| check_fasteners | 16 | 16 | 615 screws |
| BOM, held, renders, film | 38 | 38 | memoized on the documents' hashes |

The Python under the parts' steps is mostly the layouts the earlier stages
already computed: `fs_frame.design`'s post settling (`settle_posts`, a
600-trial search), `fs_systems.design` and `fs_bodywork.design`, rerun
because the car stage imports them.

A third of the stage is rebuilding what earlier stages already built
(the frame, accumulator, controls and aero stages each save it in their
own `.lob`), a third is fastening it together, and the rest is checks and
numbers that read the car and change nothing in its geometry. None of the
three needs to rerun for an edit to another.

## The shape of the fix

Split `car` into a chain of sub-stages, each a script under
`generators/fs_ev/` that opens the previous sub-stage's saved project,
adds its part of the car and saves its own. Each imports only the modules
its step needs, so the module trace scopes an edit to the sub-stages that
read it, and `rebuilt, unchanged` (the project's input hash equal after a
rebuild) stops the chain where an edit changed nothing downstream.

1. **`car_parts`** -- the parts, in the order they change least to most:
   frame, accumulator, controls, aero, bodywork, driver, then the systems'
   parts (`fs_car.build_*`, `stage_systems.build_systems`). Saves
   `cache/car_parts.lob`.
2. **`car_assemble`** -- `Car` and `Car with driver`, the motors' parts,
   the systems' weld-on tabs (`stage_car.build` from "car assembly" to the
   premount checkpoint, which it replaces). Saves
   `cache/car_premount.lob`.
3. **`car_mount`** -- `fs_car_mount.mount_car`. Saves `cache/car_mount.lob`.
4. **`car_joints`** -- the routes, the accelerator's pivot, the cockpit and
   systems joints, the driver's harness joints, the tab folders. Saves
   `car.lob`: the car as built, what `systems` and `equipment` open.
5. **`car_mass`** -- mass, CoG, inertia, splits, tilt, ground clearance
   (reads `car.lob`, saves nothing).
6. **`car_dynamics`** -- `fs_dynamics.check` on `car_mass`'s receipt, its
   `dyn_*` variables and requirements. No geometry: it needs no rebuilt car,
   only `car_mass`'s numbers.
7. **`car_checks`** -- clash, wheels at lock x travel, BOM,
   `check_fasteners`, attached and sourced. Each already memoized on the
   documents' input hashes (`st.memo`), so it costs nothing when the car
   did not change.
8. **`car_present`** -- renders and the film, memoized likewise.
9. **`car`** -- no app: merges the sub-stages' receipts into `car.json`
   in the shape it has now, so `rules_report`, `fs_dynamics.inputs`,
   `equipment`, `systems` and `fs_ev.json` read it unchanged, and
   `build_failures` still fails it.

What crosses a sub-stage boundary today as Python state must cross it
through the project or the receipt instead:

- `built` and `D_sys` (stage_systems' part table and layout): `D_sys` is
  data (`fs_systems`, recomputed where it is needed); `built` goes into
  `car_parts`' receipt as names and ids, or is re-read with `list_parts`.
- `top` / `top_d` (the top occurrences' ids): re-read by name with
  `list_occurrences`.
- `st_cfg` (the controls' configuration the driver is placed from):
  recomputed from `fs_controls`, or carried in the receipt.
- `fs_fit.LOG` (the fit_fastener summary in the receipt): each sub-stage
  that fits reports its own rows and the merge sums them.
- the dynamics' and the mounting's requirements are added in the sub-stage
  that knows their values; `car_checks` adds none, so it can stay
  read-only and save nothing.

`car_dynamics` writes variables and requirements into the car: it either
saves its own `car_dynamics.lob` that `systems` and `equipment` do not need,
or its requirements move to the receipt alone (they are evaluated in
Python today; the app's `check_requirements` adds nothing it computes).
The plan takes the receipt: a saved project per number would make the
merge read three `.lob`s for one car.

### Not rebuilding what a stage already built

`car_parts` rebuilds the frame, the wings and the bodywork (~165 s) that
`frame.lob`, `aero.lob` and `controls.lob` already hold, because a project
cannot take parts from another. An `import_parts {path, parts}` RPC that
copies part documents (their features, baked geometry, materials, mass
overrides and sources) from a saved project into the open one, refusing a
name it already has and naming what the file holds, would make that step
seconds: the copies regenerate only when their features do. It is an app
feature in its own right (a library of parts across projects) and goes
through its own plan; the split does not wait for it.

## Files

- `generators/fs_ev/stage_car.py` split into `stage_car_parts.py`,
  `stage_car_assemble.py`, `stage_car_mount.py`, `stage_car_joints.py`,
  `stage_car_mass.py`, `stage_car_dynamics.py`, `stage_car_checks.py`,
  `stage_car_present.py`, and `stage_car.py` keeping the merge and
  `build_failures`.
- `generators/fs_ev/build.py` -- the sub-stages in `build_pipeline`, their
  `after=` edges (`car_dynamics` after `car_mass` only; `car_checks` and
  `car_present` after `car_joints`), `equipment` and `systems` after `car`.
- `generators/fs_ev/fs_car.py` -- the build functions return what the next
  sub-stage needs as JSON rather than Python objects.
- `generators/fs_ev/README.md` -- the stage list, what each costs, which
  edit reruns which.

## Verification

- A clean forced build before and after the split, the receipts compared
  field by field: `build_failures` empty, clash `to_resolve`, every
  `check_fasteners` finding, the `fit_fastener` counts, the rules
  report's totals (128 pass, 9 unchecked, 1 fail; extra rules 57 pass, 4
  fail), mass and CoG to the gram and the tenth of a millimetre, and the
  `rebuilt, unchanged` the pipeline reports when the saved car's input
  hash is the one before.
- `build.py --dry-run` after editing each of `fs_dynamics.py`,
  `fs_car_mount.py`, `fs_systems.py`, `fs_aero.py` names only the
  sub-stages that read it, and the run's wall time for each is reported in
  the generator's README.
- An edit that changes nothing in the geometry (a comment in
  `fs_car_mount.py`) reruns `car_mount`, which reports `rebuilt, unchanged`,
  and nothing after it runs.
