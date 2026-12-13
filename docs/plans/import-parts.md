# Importing parts from another project

## The problem

A project cannot take parts from another. The Formula Student EV's
`car_parts` stage (generators/fs_ev/stage_car_parts.py) therefore rebuilds
the frame, the wings and the bodywork that `frame.lob`, `aero.lob` and
`controls.lob` already hold: about 160 s of a car build (frame ~30 s,
aero ~65 s, bodywork ~38 s, controls ~6 s, measured 2026-12-13), every
time the car's parts rebuild. Beyond the generator, it is the missing piece
of a library of parts used across projects: a bracket drawn once, taken
into every assembly that needs it.

## The shape of the fix

An `import_parts {path, parts}` RPC in `src/remote/RemoteModeling.cpp` (a
row in its `MethodDoc` table, `NotInBatch`: it reads a file) that copies
part documents from a saved project into the open one:

- every feature, its parameters and expressions, the baked geometry, the
  materials and appearances, the mass overrides, the sources (bought or
  made) and the part's drawings' views of it;
- the copies keep their stable ids where they do not collide and are
  renumbered where they do, every reference inside the copied parts
  (sketch ids, feature references, toponaming refs) moved with them;
- regenerating only when a copied feature's inputs change, so an import
  costs the read and the copy, not the build.

It refuses before it changes anything: a path that is not a project, a part
name the file does not hold (naming what it holds), a name the open project
already has, a part whose features reference a part not in the list
(naming it). Its typed result names each part copied, its new id and its
body count.

The car would then take `Frame` from frame.lob, the wings from aero.lob and
the cockpit's parts from controls.lob instead of calling their build
functions; the bodywork, built from the frame's graph in the car only,
stays built.

## Files

- `src/remote/RemoteModeling.cpp` and the document layer it calls
  (`src/core/io/` for reading a project's parts without opening it);
- `tests/`: a unit test of the copy (ids, references, mass overrides,
  sources) and an RPC smoke with every refusal, `refused_calls_smoke`'s row;
- `docs/modeling/README.md` (importing parts), the RPC `describe` row;
- `generators/fs_ev/fs_car.py` (`build_frame`, `build_aero`,
  `build_controls` import instead of build).

## Verification

- The car built with imported parts has the same project input hash for
  the imported parts, and the same `car.json` (mass, CoG, clash,
  check_fasteners, rules) as built by the stages' functions.
- `car_parts` measured before and after; each refusal returns without a
  change to the open document (`refused_calls_smoke`).
