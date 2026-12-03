# Ergonomics the Formula Student car ran into

The FS EV generator (generators/fs_ev/, notes in scratch/fs_ev/friction-*.md)
worked round seven pieces of friction. Each is removed by the smallest change
that keeps "Refuse, don't substitute" and "Defaults", with a test that fails
without it.

## 1. Naming bought parts

`add_fastener`, `fit_fastener`, `add_bearing`, `fit_bearing`,
`add_spherical_bearing`, `add_rod_end`, `fit_rod_end`, `add_retaining_ring`
and `fit_retaining_ring` place occurrences named by their designation; the
suspension's 250 are all "ISO 4017 M8x35", so every later reference went
through ids kept in a receipt. Each takes an optional `name` for the
occurrence it places (a swivel's ball becomes "<name> inner ring", a
fastener's nut and washers "<name> nut" / "<name> washer"). The BOM row stays
the part's designation, which is what a purchase order needs. A `name` that
is not a non-empty string is refused before anything is placed.
Files: src/remote/RemoteAssembly.cpp (rows and handlers). Test:
tests/standard_names_smoke.py-style case in an existing assembly test
(test_remote or a python smoke), names read back from `list_occurrences`.

## 2. Cylinder at a world position

Already supported: an explicit `Frame` (`{type: Frame, kind: explicit,
origin, z_axis, x_axis?}`) is a world placement, and a Cylinder stands `on`
it (`{feature_id}`), its axis the frame's Z; one batch with `$ref` does both.
The primitive's refusal already points at a Frame; the docs and the
add_feature row say how, with the keys. No code.

## 3. The solve undoes a transform on a swivel

`set_occurrence_transform` writes the pose, then solves; a mate's free DOF
(the ball's rotation, a revolute's turn) is stored on the mate, so the solve
puts the occurrence back. Before solving, each mate on the moved occurrence
absorbs the new pose into the DOFs its type leaves free (ball rotation;
revolute/cylindrical/planar turn; slider/cylindrical offset; planar dx, dy),
each held to its limit, as a gizmo drag does. A DOF an expression or the
active configuration drives is left alone. Files: src/remote/RemoteAssembly.cpp,
src/ui/MateActions.{h,cpp} (the absorb, beside DeriveMateFromPlacement).
Test: a rod end's ball turned about its bore with the housing fastened stays
turned after the solve (C++ test through the action layer).

## 4. A facing filter that follows a curved panel

`min_radius` (measure, requirement and sweep share partmeasure::MinRadius)
filters by ONE direction; a body panel wrapping a cockpit faces a different
way at each place, so the generator wrote a requirement per panel. Add
`away_from` {point_mm} or {origin_mm, direction} (a point or an axis) with
`within_deg`: a sample counts when its outward normal is within that angle of
the way from the point (or, perpendicular, from the axis) to it. Exactly one
of `facing` / `away_from`. The requirement key is new, so it is a format
change: vNEXT, a golden `vNEXT-min-radius-away-from` with its expect file,
the format.md Pending row, corpus.json and baseline rows. Files:
src/core/MeasureRadius.{h,cpp}, src/core/PartMeasures.cpp,
src/core/Requirements.cpp, src/remote/RemoteInspection.cpp (row). Test:
a box with a rounded outside and a sharp inside reads the rounding with
`away_from` its centre and 0 without.

## 5. Beam study results

- Signed axial force: the solver already has `EndForces::axialSigned`
  (tension positive); `MemberPeak` gains the most tensile and most
  compressive values, emitted as `axial_max_n` / `axial_min_n` beside
  `axial_n`. RPC only (beam results are not saved).
- Results for a subset: `study_results {members: [names]}` answers those
  members only (each a body or Pipe name; an unknown one refused naming
  them).
- More than one support: several supports are already allowed in one study;
  what is not is a different support set per load case. That changes the
  file (a case on a support) and the solve (one factorisation per support
  set): written up as a proposal in docs/simulation/README.md's Not done, not
  built here.
Files: src/core/fem/FemBeam.{h,cpp}, src/remote/RemoteBeam.cpp,
src/remote/RemoteSimulation.cpp. Test: tests/test_fem_beam.cpp (pulled and
pushed tube signs), tests/beam_study_smoke.py (members filter).

## 6. SnapHook on a leaning panel

`toward` and `at_mm` must meet the face's plane to 1e-6, so on a face that
is not square to the world nothing typed (or copied from the refusal, which
prints 4 figures) passes. Accept a `toward` within 0.5 degree of the plane
and an `at_mm` within 0.01 mm of it and use their projection onto the plane;
anything further is still refused, and the refusal prints full precision.
Files: src/core/features/SnapHookFeature.cpp. Test: tests/test_snaphook*.cpp
(a hook on a 30-degree face with a 3-decimal `toward`).

## 7. Sheet gauges over 5 mm

The metric column stops at 5 mm, so a 10 mm laser-cut tab or an 8 mm bracket
could not be a sheet part. Every material's metric column gains 6, 8, 10 and
12 mm plate. Files: src/core/SheetMetal.cpp, docs/sheetmetal/README.md.
Test: tests/test_sheetmetal.cpp.

## Verification

Each item's test fails before its change. Then tools/test-fast.sh on the
branch rebased onto main; the GUI suite only if UI code moved.
