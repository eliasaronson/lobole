# The FS car takes its parts by import

## The problem

The Formula Student EV's `car_parts` stage
(generators/fs_ev/stage_car_parts.py) rebuilds the frame, the wings and the
cockpit's parts that `frame.lob`, `aero.lob` and `controls.lob` already
hold: about 100 s of a car build (frame ~30 s, aero wings ~60 s, controls
~6 s) every time the car's parts rebuild. `import_parts`
([importing parts](../modeling/README.md#importing-parts)) copies them in
read, not built.

## The shape of the fix

`build_frame`, `build_aero` and `build_controls` in
`generators/fs_ev/fs_car.py` call `import_parts` on their stage's project
(`Frame`; `Front wing`, `Rear wing`; the `CONTROLS_MATERIALS` parts)
instead of the build functions, then go on as now (materials, laid-up
mass, the sub-assemblies). The bodywork, built from the frame's graph in
the car only, stays built.

Measured on copies of the three projects re-saved by a current build, the
imports take 0.16 s, 0.05 s and 0.03 s, none rebuilt. Two things make that
hold in the pipeline:

- the stage's project is saved after its off-frame builds have landed
  (`background_jobs` empty): a project saved while the wings' blends were
  still building off the frame held no baked geometry for them, and
  importing them built them again (~60 s);
- baked geometry written before a `kGeometryFormat` bump is not read, so
  an import from a stale stage project builds its parts; the stage that
  wrote it reruns first.

## Files

- `generators/fs_ev/fs_car.py` (`build_frame`, `build_aero`,
  `build_controls`), and the stages' saves (wait for the builds).

## Verification

- The car built with imported parts has the same input hash for each
  imported part as in its stage's project, and the same `car.json` (mass,
  CoG, clash, check_fasteners, rules) as built by the stages' functions.
- `car_parts` timed before and after.
