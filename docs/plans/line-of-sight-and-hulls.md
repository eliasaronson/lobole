# Line of sight and convex hulls

## The problem

The app answers no question about a straight line through an assembly, and
makes no convex hull. Both are on the roadmap ("ray casting and line of
sight" under queries across an assembly, "a convex hull feature" under what
modelling a vehicle asked for), and the FS EV generator has written both in
numpy, against shapes it draws for itself:

| generator | question | what it casts against |
|---|---|---|
| `stage_systems.tsal_scene` / `tsal_visibility` | EV 4.10.8: is the lamp's whole lit surface seen from an eye 1.6 m up, in every direction ([the reading](../../generators/fs_ev/README.md#the-tsal-and-ev-4108s-reading)) | frame tubes as cylinders, a sphere for the helmet, the wing's sections, and every other body of the car as its BOX |
| `fs_hv.firewall_rays`, `fs_controls.firewall_rays`, `fs_cov2.water_rays` | T 4.8.2, T 7.2.3: does every line from a TS part (or plain water) to the driver cross a firewall | the firewalls as hand-listed polygons and boxes; sources as points sampled off body descriptors, mirrored by hand |
| `fs_bodywork.cockpit_rays` | T 2.3.1: does a ray from inside the cockpit leave the car anywhere but the opening | panels as slabs with their openings, tubes as cylinders |
| `fs_hv.rpe_planes`, `fs_cov2.hull_planes`, `surface_envelope` | T 1.1.16, T 1.1.18: the rollover envelope and what lies outside it | a hull of the frame graph's nodes, every triple of points tried |
| `fs_shapes.convex_hull`, `fs_aero.convex_hull` | a plate's outline round a set of points | Andrew's chain, twice |

Three things are wrong with that, beyond the 600 lines:

- **The scene is not the model.** A body's box stands in for the body, so
  the TSAL row is conservative by an unknown amount (299 of 360
  directions pass, and nothing says how many of the rest a box caused). The
  firewall the rays hit is a polygon typed beside the part, not the part:
  a hole cut in the real plate is not in the check.
- **Each check carries its own list of what exists.** A part added to the
  car is in no ray set until someone adds it by name.
- **The envelope is not a body.** The RPE exists only as planes in Python,
  so `contained_in` cannot be asked of it and nobody can look at it.

## The shape of the fix

Two additions to the app, independent of each other, and the generator
moved onto them.

### Rays against the placed bodies

A straight line is tested against what a clash is tested against: the
tessellation `collide::Mesh` keeps per shape (`src/core/MeshCollide.h`,
[mesh mode](../inspect/README.md#mesh-mode)), which is cached, shared with
the motion clash and the route clearance, already holds the B-Rep face of
every triangle, and is read-only once built, so rays run in parallel. A
mesh body answers through `mesh::Bvh::Ray`, which exists. The casts run on
the CPU: a measure must answer in `--headless`, which has no renderer, and
the path tracer runs only on hardware that has ray tracing.

- `collide::Mesh::Segment(p, q)`: the first triangle the segment crosses
  (parameter, point, face), or any one (`AnyHit`) for a yes/no.
- `sight::Scene` (new, `src/core/MeasureSight.{h,cpp}`): the visible leaves
  of `assembly::Flatten`, each with its world placement and box, under one
  tree of boxes, so a ray visits only the leaves it passes. Mirrored leaves
  come handed from `Flatten` and need nothing. Reference bodies are left
  out unless named.
- **The deflection is not hidden.** A hit on triangles is within the
  mesh's deflection of the surface. A segment that passes a body nearer
  than that deflection without crossing it, or crosses within it of a
  silhouette, is a GRAZE: it is settled on the B-Rep
  (`IntCurvesFace_ShapeIntersector` on the faces the triangles name, on
  private copies as
  [the exact refinement](../inspect/README.md#exact-refinement-on-private-copies)
  does) and the answer says how many were (`refined`).

Two RPCs on an assembly tab, rows in `RemoteInspection.cpp`:

**`ray_cast {origin_mm, direction | to_mm, max_mm?, all?, ignore?}`**, or
`rays: [...]` of them, or `origins_mm` with `directions: {sphere: n}` (n
directions evenly over the sphere). Each ray answers its first hit:
`occurrence` (its path), `body`, `element` (the face's name), `point_mm`,
`distance_mm`; with `all`, every crossing in order; `hit: false` for one
that leaves the model. This is the primitive, and what `cockpit_rays`
needs: the rays that escape, with where they were going.

**`line_of_sight {from, to, expect, by?, ignore?, spacing_mm?}`** asks the
question a rule asks, between two REGIONS:

- A region is `{points_mm: [...]}`, `{occurrence}` (every body of it, a
  sub-assembly path taking everything under it), `{occurrence, bodies}`,
  or `{occurrence, faces: [{feature_id, element}]}`, with an optional
  `clip {origin_mm, normal}` keeping the samples on one side of a plane
  ("the driver below 100 mm over the helmet's bottom"). A list of regions
  is their union.
- A region of geometry is sampled on its surface: the tessellation's
  vertices and points inside each triangle at `spacing_mm`, which
  defaults from the region's own box (a lens and a driver get the same
  order of samples). A face sample counts for a point only where the face
  FACES it (its normal toward the point), and the line ends a deflection
  short of it, so the target's own body can hide it (a lamp's cap over its
  lens) without every line ending inside the surface it ends on.
- `expect: "clear"`: nothing may stand on a line. `expect: "blocked"`:
  every line must cross one of `by` (occurrences, bodies): a shield.
  Crossing something else does not count.
- `from` may be `groups: [{name?, points_mm, ignore?}]`: a group holds
  when ANY of its points holds against the whole of `to`. That is "seen
  from at least one eye in this direction", and a group's own `ignore` is
  "the main hoop alone is excused here".
- The answer: `lines`, `failing`, `refined`, `spacing_mm`, `samples`,
  `deflection_mm`; per from-point or group `holds`, the fraction of `to`
  it sees, and `blocked_by` (occurrence, body, how many lines); the worst
  failing lines with both ends, capped, for drawing; `sampled: true`,
  since a finer spacing can only find more.

Every parameter is read and every reference resolved before the first
cast; a region that resolves to no surface is refused naming it.

**A requirement kind, `line_of_sight`** (assembly): the same keys, measured
through the RPC in process like every other kind. Its value is the count
that fails (lines, or groups when `from` has groups), bounded `at_most 0`
when no bound is given; `detail` is the RPC's answer. References are
stable ids (occurrence id chains, `{feature_id, element}`), so a renamed
part keeps its rule and a deleted one leaves it unresolved. With
`motion_study` it is the worst sample, as a clearance's is.

**In the viewport** the last answer's failing lines are drawn from end to
end, red where blocked, with the blocker highlighted (`SceneOverlays`); a
screenshot shows why a row fails.

### A convex hull

**`ConvexHull`**, a feature (`src/core/features/ConvexHullFeature.{h,cpp}`,
a row in `kFeatureTypes`): the hull of `sources`, each a body of the part
(a Derived copy and a reference body included), a sketch's points, or a
Frame's origin. It makes one solid body, or with `reference: true` a
reference body: an envelope.

- The hull is computed on points (`src/core/mesh/Hull.{h,cpp}`, a
  quickhull in doubles with no OpenCASCADE in it): a planar-faced body
  gives its vertices, which is exact; a curved one its tessellation at
  `deflection_mm`, which defaults from the sources' box and makes a hull
  INSIDE the true one by at most that, the conservative side for a
  keep-in. Coplanar triangles are merged into one planar face each, and
  the faces sewn into a solid.
- Fewer than four points not in a plane is refused, naming what the
  sources gave. With no source the GUI tool takes the selected bodies and
  refuses visibly with none (the `defaults/*` suite).
- Faces are named `<id>/h<k>` in the order of their normals; a hull's
  faces move when its sources do, so a reference to one is as stable as
  the hull's shape and no more, which the docs say.
- Format: vNEXT (the feature), golden `vNEXT-convex-hull`.

**As a keep-in envelope.** A hull is a body, so
[`contained_in`](../requirements/README.md#inside-a-volume) takes it as its
volume `b` with no change: the RPE is the hull of a Derived copy of the
frame's primary tubes, in a part of its own, placed in the car. That part
must not weigh, clash or be bought; the reference part of
[skeleton modelling, stage 3](skeleton-modelling.md#stage-3-reference-parts-and-reference-imports)
is that, and until it lands the envelope sits in the rules assembly beside
the car, as the aero stage's boxes do. `Measure::Containment` gains one
path: against a body the hull feature made, the reach of `a` is the
largest plane excess over `a`'s vertices and edge and face samples, with
no boolean, which is what makes "every TS part inside the RPE" one cheap
row per part.

**In a sketch**, `sketch_hull {sketch, points | entities}` adds the hull of
points as a closed chain of lines (`SketchOps`): the plate round a set of
holes, which the two Python `convex_hull` copies draw.

### The generator

Each Python check is replaced by requirements on the built car and then
deleted, after one run that prints both answers side by side:

- TSAL: `line_of_sight` with the lens's faces as `to` and one group of
  eyes per degree as `from`; the eye grid, the car's plan and the 10 deg
  excuse stay in `stage_systems.py`, because they are the rule's reading,
  not geometry. The boxes go: the count that fails is then the car's.
- Firewall and water: `expect: "blocked"`, `from` the TS parts'
  occurrences (found by the tag the stage already has), `to` the driver
  clipped at the rule's plane, `by` the firewall parts.
- Cockpit: `ray_cast` from the grid of origins over the sphere; the stage
  sorts the escapes by where they left.
- RPE and surface envelope: `ConvexHull` parts and `contained_in` rows.

## Files

- `src/core/MeshCollide.{h,cpp}`: `Segment`, `AnyHit`.
- `src/core/MeasureSight.{h,cpp}` (new): the scene, regions, sampling,
  groups, the graze refinement.
- `src/core/mesh/Hull.{h,cpp}` (new), `src/core/features/ConvexHullFeature.{h,cpp}`
  (new), `src/core/io/SerializeFeatures.cpp`, `src/core/MeasureContainment.cpp`.
- `src/ui/SketchOps.cpp` and `src/remote/RemoteModeling.cpp`: `sketch_hull`.
- `src/remote/RemoteInspection.cpp` (`ray_cast`, `line_of_sight` and their
  `MethodDoc` rows), `src/remote/RemoteModeling.cpp` (the feature),
  `src/core/Requirements.{h,cpp}` and `src/remote/RemoteRequirements.cpp`
  (the kind).
- `src/ui/SceneOverlays.*`, `src/ui/CreateActions.*`: the drawn lines, the
  hull tool.
- `generators/fs_ev/`: `stage_systems.py`, `fs_hv.py`, `fs_controls.py`,
  `fs_cov2.py`, `fs_bodywork.py`, `fs_shapes.py`, `fs_aero.py`.
- Docs: `docs/inspect/README.md` (a "Line of sight" section, and the item
  out of "what it does not do yet"), `docs/requirements/README.md` (the
  kind's row), `docs/modeling/README.md` (the feature's row and section),
  `docs/roadmap.md` (both items removed), `docs/versioning/format.md`
  (*Pending changes*), the generator's README.

## Stages

| # | what | agent-days |
|---|---|---|
| 1 | `Segment` on `collide::Mesh`, `sight::Scene`, `ray_cast` | 2 |
| 2 | `line_of_sight`: regions, sampling, facing, `expect`, groups, grazes settled on the B-Rep | 3 |
| 3 | The requirement kind (and over a motion study), the lines drawn in the viewport | 2 |
| 4 | `ConvexHull`, `sketch_hull`, the containment path against a hull | 3 |
| 5 | The generator on them, both answers printed once, the Python removed | 2.5 |

1-3 and 4 are file-disjoint and can run as two worktrees.

## Verification

- `tests/test_sight.cpp`, through `line_of_sight` itself, not the
  intersection formula: a lamp behind a post is hidden from the eyes in
  the post's shadow and seen from the rest, the shadow's edges at the
  angles the post's width and distance give; a plate with a hole between
  two points blocks every line but those through the hole, and a shield
  check of it fails with exactly those; a mirrored occurrence blocks
  where its mirror image stands; a body inside a sub-assembly is named by
  its path; a line passing a cylinder by less than the deflection is
  refined and answers as the cylinder does, on both sides of tangent.
- A cost check (CPU time): a TSAL-sized query, 20 000 points against 100
  samples over an assembly of a few hundred occurrences, under a stated
  budget.
- `tests/test_hull.cpp`: a cube's eight corners plus points inside give
  six faces and the cube's volume; a sphere's hull is inside the sphere
  by no more than the deflection; degenerate sets refused; the hull of two
  boxes holds both (`contained_in` reads 0) and a box moved 1 mm out reads
  1 mm. Golden `vNEXT-convex-hull`, the kernel cases' ladder on the new
  feature, and `defaults/*` for the tool.
- `tests/sight_smoke.py`: `ray_cast` and `line_of_sight` refusals (an
  unknown occurrence, an empty region, both `direction` and `to_mm`), the
  requirement going stale on an edit and failing when a blocker is moved
  into the line; `rpc_units_gate` and `refused_calls_smoke` pass with the
  new rows.
- The generator's cross-check run: the app's TSAL, firewall, water,
  cockpit and RPE answers beside the Python's, every difference explained
  by a box or a typed polygon that the body is not.
