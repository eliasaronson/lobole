# Requirements on motion values, edge radii and containment

Three numbers a Formula Student car is held to that the app cannot state as
requirements today, so a generator computes them and writes variables that
go stale the moment a pickup moves in the app
(scratch/fs_ev/friction-suspension.md item 1, friction-controls-aero.md).

## 1. `motion_value`: a reading over a motion study

One concept: a geometric **reading** taken at every sample of a motion
study, as a function of the driver or of a second reading (`against`), and
one number **taken** from that curve.

- Readings (`reading`, `against`), each `{quantity, ...}`:
  - `angle` {a, b, about?} deg: the angle between two directions; with
    `about`, the signed angle from b to a seen along `about` (camber about
    the car's X, toe about Z), unwrapped over the samples.
  - `distance` {a, b, along?} mm: between two points; with `along`, the
    signed component of a - b (a damper's length, a pickup's height).
  - `position` {a, along} mm: a point's coordinate along a direction (the
    wheel centre's height: wheel travel).
  - `mate` {mate} deg or mm: a top-level mate's DOF value at the sample.
- A point is `{occurrence, point_mm}` (part coordinates, as a motion
  study's `trace` takes it) or `{occurrence, anchor}` (a mate anchor:
  frame, face, snap edges; its origin). A direction is `[x, y, z]` in the
  assembly frame (fixed), `{occurrence, direction}` (part coordinates) or
  `{occurrence, anchor}` (its Z). Anchors are resolved through
  `ConnectorLocalFrame`, so a face moved in its part moves the reading.
- `take`: `at` (the reading where `against` is `at`, interpolated), `slope`
  (d reading / d against at `at`: camber gain deg/mm, motion ratio mm/mm),
  `min`, `max`, `span` (max - min: bump steer). `at`/`slope` need `at` and
  an `against` that is monotonic over the samples; `at` outside the sampled
  range is unresolved, never extrapolated.
- Sampling is the clearance-over-a-study path: run or reuse the study, an
  unsolved sample makes the measure unresolved, only top-level placements
  are followed (no flexible inner poses).
- Not covered: roll centre and other constructed points (instant centres
  of two links); a reading inside a flexible placement.

Code: `src/core/MotionValue.{h,cpp}` (parse + refusals, the series from a
`motion::Result`, the take); an RPC `motion_value` in RemoteMotion.cpp
(reads the study's current result, returns the curve and the number); the
requirement kind in Requirements.cpp / RemoteRequirements.cpp (runs the
study first, then calls the RPC).

## 2. `min_radius`: the sharpest convex turn of a part's surface

T 2.4.1 (R >= 3 mm on forward-facing edges). A B-Rep edge that is rounded
is a FACE; a sharp one is an edge between two faces meeting at an angle.
So the measure is the smallest convex radius of curvature over a part's
bodies (or `bodies`), where a sharp convex edge reads 0 and concave
curvature (an inside corner) is not counted, optionally only where the
outward normal is within `within_deg` of `facing`.

- Faces: principal curvatures sampled on a UV grid inside the face
  (exact on analytic faces: cylinder, sphere, torus, cone at a sample).
- Edges: `BRepOffset_Analyse` classes each edge; a convex non-tangent edge
  is radius 0 at its sampled points, its normal the two faces' mean.
- Answer: radius_mm, at_mm, normal, the face or edge's element name,
  `sharp`. An RPC `min_radius` (RemoteInspection.cpp, part tab or `part`),
  `partmeasure::MinRadius` shared with the requirement and a design sweep.

## 3. `contained_in`: a occurrence inside an allowed volume

T 8.2's aero box. `{a, b}`: top-level occurrences; reading is the worst
protrusion of a's material outside b's, mm (0 inside), bounded `at_most`.
Computed as the cut a - b (non-destructive, `cad::BuildNonDestructive`);
its volume is `outside_volume_mm3`, and the protrusion the largest distance
from b of the cut's vertices, edge and face samples (exact where the
farthest point is a vertex). An RPC `check_containment` beside
`check_seal`. Not over a motion study.

## Format

Three measure kinds: a `vNEXT` bump, golden `vNEXT-motion-radius-
containment-requirements`, a row in format.md's pending table.

## Verification

- `tests/test_motion_value.cpp`: a rocker/link assembly built in the test;
  an angle's slope against a position matches the analytic value; moving
  a pickup (a part edit) changes it and a bound that held fails; a span; an
  unsolved sample unresolved; refusals (unknown quantity, `at` outside the
  range, a non-monotonic against).
- `tests/test_min_radius.cpp`: a box with a 2 mm fillet on one edge fails
  `at_least 3`, a 4 mm fillet passes, the sharp edges read 0 unless
  `facing` excludes them; a hole (concave) is not counted.
- `tests/test_containment.cpp`: a box inside a box reads 0; one poking out
  by 7 mm reads 7 and fails `at_most 0`.
- Requirement round-trips through the golden; describe rows; the RPC units
  gate.
