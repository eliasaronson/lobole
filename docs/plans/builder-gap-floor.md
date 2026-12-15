# The builder gap floor: measured, then drawn

The action matrix fails 32 rows of two classes (the plan of the last matrix
round, `git show 78b5ac6c4:docs/plans/matrix-mirror-circular.md`):

- **H (16)**: `edge.chamfer`, `edge.fillet`, `face.shell` build and warn
  that the result's tolerances close a gap of 0.1 mm or more
  (`Measure::ToleranceGrowth`).
- **I (16)**: `face.shell`, `face.offset_*`, `face.delete`, `edge.fillet`
  build clean, and `check_geometry` finds a tolerance under
  `Measure::kBuilderGapFloorMm` (1e-3 mm) reaching a face or edge it does
  not bound. Shell, Offset Face and Delete Face do not run the watch at
  all; Fillet, Chamfer and Draft run it at 1e-3 mm.

Whether each result is usable or defective is measured, not assumed.

## The measurement

`scratch/floor/probe.py` (not committed) rebuilds each case in a fresh
document, applies the action and measures the result:

- the loose watch and the deep self-interference check;
- per vertex and edge past the watch floor: its tolerance, the gap it
  really closes (`ShapeAnalysis_Edge`, `Measure::RealGapMm`'s reading) and
  the distance to the nearest face and edge it does not bound;
  `BOPAlgo_ArgumentAnalyzer`'s pairs;
- downstream: a tilted box through the place, subtracted and intersected
  (both valid, the two volumes summing to the body's); a STEP export and
  re-import (valid, same volume); a further fillet of the nearest sharp
  edge; an STL (closed, its volume against the body's and against the
  body's before the action).

The same probe runs over the matrix's passing results of the same actions
whose tolerance passes 1e-2 mm, the tail of the distribution, to find
where usable and defective separate.

## The decision

(filled from the measurement)

## Files

- `src/core/Measure.{h,cpp}`: the floor and its comment.
- `src/core/features/ShellFeature.cpp`, `src/core/DirectEdit.cpp`: the
  loose watch on their results.
- `src/core/features/FilletFeature.cpp`: the gap a blend leaves.
- `tests/test_*.cpp`, `tests/fixtures/occ/`: one test per decided case.
- `docs/modeling/README.md`, `docs/inspect/README.md`: the numbers.

## Verified by

The matrix's six actions before and after, the kernel corpus, the tests
above, `LOBOLE_MALLOC_PERTURB=1 tools/test-fast.sh`.
