# Modeling

How a part is built: an ordered list of features that regenerates the part's
solid bodies from scratch, deterministically, on every edit. Sketching (the 2D
profiles features consume), sheet metal and tube frames are their own areas;
this page covers the feature model, regeneration, and the general solid
features.

Topic pages:

- [toponaming.md](toponaming.md) — how a face or edge keeps its name across
  regenerations, which is what every face/edge reference relies on.
- [holes-and-threads.md](holes-and-threads.md) — the Hole feature and what it
  records (fit, tapping), the Thread (cosmetic or modelled), the metric and
  unified thread tables, and thread engagement.
- [worm-gears.md](worm-gears.md) — the Worm and the hobbed WormWheel, cut
  from cylindrical blanks: sizes, how the wheel's envelope is computed, the
  phase a pair meshes at, and self-locking.
- [cam-profiles.md](cam-profiles.md) — the CamProfile feature: a disc cam
  (the mechanism) cut from a follower motion as the follower's exact
  envelope, undercut refused, and the cam relation that reads it.
- [derived.md](derived.md) — the Derived feature: another part's bodies copied
  into this one as a snapshot.
- [templates.md](templates.md) — feature templates: a composite saved once as
  data, with named parameters, and placed as one `Template` feature that
  expands into its features in its own namespace.

## The model

- A **`Document`** (`src/core/Document.{h,cpp}`) holds the parameters
  (variables), the ordered feature list, and the bodies the last regeneration
  produced. Tolerances, studies and CAM setups also live on the document, but
  outside the regeneration chain.
- A **`Feature`** (`src/core/Feature.h`, concrete types in
  `src/core/features/`) has a stable id (`GetId()`), never an index, and
  `Execute(RegenContext&)` which reads and modifies the bodies built so far.
  `RegenContext` exposes only the features *before* the executing one, so a
  reference can only point backwards.
- A **`Body`** (`Feature.h`) is a `CADShape` plus transient data stamped each
  regeneration: `createdBy` (the id of the feature that created it — the
  whole-body identity booleans, patterns, ribs and CAM use), `elementMap`
  (face/edge names, [toponaming.md](toponaming.md)), `material`,
  `appearance`, `reference` (a ghost from a Derived feature), thread regions
  and bend records.
- References between features are stable ids: `sketch_id`, `source_id`,
  `body_id` (a `createdBy`), `ElementRef {feature_id, element}` for a face or
  edge. Every feature reports what it names through `VisitFeatureRefs`, and
  `Document::FirstConsumerIndex` uses that to find a feature's first consumer.
- Every numeric field a person would want to drive is an expression twin
  (`distance` + `distance_expr`). `VisitExprs` evaluates them against the
  parameter table before execution, so the evaluated value is part of the
  feature's JSON and therefore of the cache key. An expression that fails to
  evaluate is a feature error, not a silent fall-back to the literal.
- The kernel is OpenCASCADE behind `CADShape` (`src/cad/CADKernel.{h,cpp}`).
  `CADShape::Volume` and `ComputeMassProps` are cached by TShape identity,
  because every mutating RPC digests every body's volume before and after, and
  an unchanged body — a large Derived snapshot especially — must not be
  re-measured each time. The cache holds the TShape's own, forward figures
  and carries them through a rigid placement; a shape reversed in place reads
  the volume negated, which is what an inside-out solid encloses
  ([the integrator](../inspect/README.md#the-face-by-face-integrator)).

## Regeneration

`Document::Regenerate()` (`src/core/Document.cpp`):

1. Evaluates parameters, then every feature's expressions.
2. Computes a **chain hash** per feature: `h_i = H(h_{i-1}, FeatureToJson(f_i),
   effective suppression)`, seeded with the sheet-metal rules when the part has
   them. The serialized feature is exactly the state that determines its
   output, and chaining makes any upstream change invalidate everything after
   it. Stripped from the hash because they do not change geometry: sketch
   reference images, `appearance`, `face_appearance`, `material` (all are
   re-stamped onto bodies by a post-pass keyed on `createdBy`). An Import hashes its file's content
   instead of its path, so a save that moves the file into the project is not
   a changed part. A sketch standing on a face, a datum plane, another sketch
   or a frame leaves its `plane` out too: Execute works it out and writes it
   back, so it is an output, and keyed on it the hash carried the plane of
   whichever history last ran the sketch.
3. **Regeneration cache.** One entry per feature evaluation, keyed on its
   chain hash: the body list after it, and a `Clone()` of the feature taken
   right after it executed. Each feature is a lookup, so a hit is a hit
   wherever the entry came from — the current history, or one an undo, a
   redo, a value set back or a removal undone returns to. The chain cannot
   re-converge once it diverges, so a run is hits up to the edit and then
   all hits (a state seen before: nothing executes) or all misses (the tail
   executes); editing the last feature re-runs one feature.
   **A hit restores what Execute left on the feature**, because the object
   may last have executed in another history: `Feature::CopyDerivedState`
   (pure virtual, like `Clone`) copies the cut tool a Pattern reads, a
   datum's frame, a sketch's resolved plane and solved entities, a thread's
   overlay, the error and warning. Nearly every feature implements it as
   `RestoreExecuted<Self>`, a whole-object copy keeping only what the hash
   leaves out, so a member added later cannot be forgotten
   (`test_conventions.cpp`); Import and Template copy by hand. A feature's
   `DerivedFor()` names the evaluation its object holds, so a hit on the
   object's own evaluation skips the copy. The cache is bounded at
   `max(256, 3 × features)` entries, least recently used first, never an
   entry of the current chain: on the OM615 cylinder head (389 features) a
   full alternative history is about 130 MB resident. A route's part keeps
   `5 × features`: the runs its route remembers and the current one
   (docs/assemblies/routing.md#a-pose-seen-before).
   `LastRegenStats()` reports `{executed, cached}`; `ClearRegenCache()`
   empties it. `TipChainHash()` is the last feature's hash; baked geometry
   and the Derived stale check key on it (baked geometry is described in the
   versioning area). **Selective dependency keys** (`Feature::RegenDependency`)
   allow independent body-free datums (`Frame` other than `FromElement`,
   `DatumAxis` and `DatumPlane` other than `FromFit`, and `Curve3D` as
   `DatumFree`), `NewBody` `Pipe` (`PipeNewBody`), and `Cope` (`CopeTarget`)
   features to cache by their own evaluated JSON, effective suppression, and
   declared inputs (`VisitFeatureRefs` and target/tool body keys) in
   `m_selectiveCache`, so an upstream edit skips re-executing unrelated
   downstream branches (`tests/test_tube.cpp`). Body-bound datums and general
   solid features keep the `FullChain` key. `Document::RegeneratePreservingUnchanged()`
   keeps `Version()` and `SaveStamp()` intact when regeneration changes no
   bodies, datums, chain hash, or diagnostics, nor what any configuration
   that is not active evaluates its expressions to
   ([editing a project variable](../variables/README.md#editing-a-project-variable)).
   `tests/test_tube.cpp` compares a selective regeneration with a cold
   rebuild body for body after each kind of upstream edit. A baked open has no evaluations
   to return to, so the
   first edit and the first set back after it each rebuild. A sketch whose
   solve moves its entities is solved until they hold still and then keyed
   on where they ended (`Feature::RecordsWhatItIsKeyedOn`), which is what a
   save writes, so the next regeneration hits and a saved part opens on its
   bodies ([baked geometry](../versioning/README.md#baked-geometry)). The worm wheel also
   keeps its last few results by their exact inputs
   ([worm-gears.md](worm-gears.md#how-the-teeth-are-cut)).
4. **Continue past failure.** A feature that fails records its error, adds
   nothing, and regeneration continues; downstream features see the bodies as
   they were and fail on their own if they needed the missing output. A
   failure after an earlier failure is tagged (`after_earlier_failure` in the
   RPC `regen` block) so a client can point at the first red feature.
   `Regenerate()` returns false if any feature errored.
5. **Suppression.** A feature's `suppressed` flag (serialized) or suppression by the
   active configuration (`EffectiveSuppressed`) skips execution and keeps the
   parameters. A feature referencing a suppressed feature's output fails with
   its normal missing-reference error — the same rule as deletion.
6. **Rollback bar.** `Document::Rollback()` (persisted, -1 = end) executes
   features `[0, rollback)` only; the rest keep their parameters and hold no
   errors. A second, unpersisted marker, `ViewRollback()`, is set by sketch
   edit to the sketch's first consumer so the solid built from the sketch is
   not in front of it while editing; regeneration stops at the earlier of the
   two. Moving the persisted bar is an undo step (`SetRollbackCommand`).

`Document::BulkEdit` defers regeneration while a loader adds many features, so
a load is one regeneration rather than one per feature.

A mutating RPC reports what it broke in its own response (`regen`), not only in
a later `get_state` (`tests/regen_honesty_smoke.py`).

## Features

The authoritative list, with every field, is `kFeatureTypes` in
`src/core/io/SerializeFeatures.cpp`, served as the RPC `describe`
`feature_types` rows; each row's typed `contract` is what `add_feature`
holds a spec to ([typed feature specs](../scripting/rpc.md#typed-feature-specs)). General solid features:

| type | what it does |
|---|---|
| `Box`, `Sphere`, `Cylinder` | a tool, not a stored type: `add_feature` expands one into a Sketch and an Extrude or Revolve ([Primitives](#primitives)) |
| `Import` | STEP/IGES/STL/OBJ/PLY/glTF/BREP bodies; centred on their bbox unless `keep_origin`, stood up by `up_axis` ([interchange](../interchange/README.md#up-axis)) |
| `Sketch` | 2D profile on a base plane, a `DatumPlane`, another `Sketch`'s plane or a `Frame` (`planeRef`), or a body face (`face_ref`); see the sketching area |
| `Extrude` | see [Extrude](#extrude) |
| `Revolve` | profile about an `AxisRef` (`x`, `y`, `z` through the world origin, `sketch_line`, `datum_axis`, `custom {origin, direction}`); `angle_deg`, `symmetric`, `reversed`. The axis must lie in the sketch plane and the profile must not cross it; a joint within 1e-4 mm of it is ON it, so an arc may end on the axis |
| `DatumPlane` | `offset` from a plane, `angle` about an axis, or `through_points` (each a point or a Frame, [datums on datums](#datums-on-datums)); sketches that reference it move with it |
| `DatumAxis` | two points (each a point or a Frame), a sketch line, or a global axis |
| `Frame` | a named datum frame that mates anchor to (assemblies area): explicit, from elements, offset from another, or `through` points ([datums on datums](#datums-on-datums)) |
| `Boolean` | `union`, `subtract` or `intersect` of two bodies by `createdBy`; both operands consumed into one result whose `createdBy` is the Boolean's own id, so booleans chain: the next names this one as its target. The result must pass BRepCheck and [the boolean check](#a-boolean-is-checked-before-it-is-kept) |
| `ConvexHull` | 3D convex hull solid (or `reference: true` envelope) over `sources` (bodies incl. `Derived`/reference, `Sketch` points, `Frame` origins); `deflection_mm` (defaulting from sources' box) tessellates curved B-Rep faces inside the true hull ([how, worked through per class of shape](#hull-recipes)); a point within 1e-8 of the points' diagonal of the hull is taken as on it, and 1e-7, then 1e-6, where the faces fold or the solid fails its check at the one before (nodes a hair off a ruling, as a thread's crest makes); faces named `<id>/h<k>` (`src/core/mesh/Hull.{h,cpp}`, `src/core/features/ConvexHullFeature.{h,cpp}`, `sketch_hull` for 2D closed loops in a sketch, whose hull of entities holds their whole curves: a circle's or ellipse's tangent polygon, an arc's tangent chain, a spline's knot-refined control polygon) |
| `Pattern` | `mirror` (about a base or datum plane), `linear`, `circular` of a source; see [Patterns](#patterns) |
| `Fillet`, `Chamfer` | edges by `ElementRef`; blend faces named from the spine edge. Chamfers that meet three or more at a corner are built in stages (two at a vertex, then one more at a time), so the corner is mitred where the bevels' planes meet; OpenCASCADE's single build cuts it off flat with a triangle of its own. [A convex and a concave edge that meet](#a-chamfer-where-a-convex-and-a-concave-edge-meet) are built in stages too |
| `Shell` | hollows a body, `open_faces` by `ElementRef` |
| `Draft` | tapers `faces` about a neutral plane |
| `Split` | a body by a face, a datum or an offset base plane |
| `Refine` | merges coplanar faces and boolean seams |
| `Rib` | see [Rib](#rib) |
| `Hole`, `HolePattern`, `Thread` | see [holes-and-threads.md](holes-and-threads.md) |
| `Worm`, `WormWheel` | see [worm-gears.md](worm-gears.md) |
| `CamProfile` | see [cam-profiles.md](cam-profiles.md) |
| `Curve3D`, `Sweep`, `Loft`, `Pipe` | see [3D curves, sweep, loft and pipe](#3d-curves-sweep-loft-and-pipe) |
| `Derived` | see [derived.md](derived.md) |
| `Template` | an instance of a feature template; see [templates.md](templates.md) |
| `Fastener` | a generated standard part; only in a part of its own, placed in an assembly (the parts area) |
| `DeleteFace`, `OffsetFace`, `MoveFace`, `ReplaceFace` | change a body's faces where they are; see [Direct edit](#direct-edit) |
| `Opening` | written by an assembly's openings, never by hand: the cuts where something passes through the part; see [openings](../assemblies/routing.md#the-opening-feature) |

Sheet-metal features (`BaseFlange`, `EdgeFlange`, `Hem`, `Jog`, `Fold`,
`Unfold`, `Refold`, `FlatPattern`, `CornerRelief`, `NormalCut`) and `Cope` are
documented in the sheet-metal and tube areas.

Body modes: extrude, revolve, sweep, loft and pipe take `mode:
new_body|add|cut`, applied by `ApplyBodyMode` (`src/core/BodyMode.{h,cpp}`),
which propagates element names through the boolean. `add` fuses into the last
body its bounding box overlaps, and every other body the new solid actually
touches joins that one — a neck strung between two turned pieces makes one
body of them, where it used to overlap the second as a separate solid and the
part weighed the overlap twice. A body that only shares a bounding box with it
stays separate, and so does one that already touched the target before the add:
two overlapping bodies were made separate on purpose (a cavity drawn inside a
shell, to be subtracted from it), and growing one does not merge them. `add` never fuses into a reference (ghost) body, and `cut`
passes through one. A cut runs its boolean only on the bodies its
conservative box reaches; one out of reach keeps its shape and its names, as
one the boolean found untouched does (a 5 mm hole in one of thirty liners
cut all thirty: 0.8 s a hole, now 0.02 s). A cut warns when it
removes no material, and when it consumes EVERY body: a part left with
nothing is a tool the wrong way round or a boolean the kernel could not do,
and without the warning the first sign is "no bodies" from `mass_properties`
with no feature named. Every add and cut result is checked before it is kept
([below](#a-boolean-is-checked-before-it-is-kept)); a refused one leaves every
body as it was.

### Primitives

A Box, Cylinder or Sphere is a one-call tool that stores what a person
would have drawn: a Sketch on what it is placed on, constrained and
dimensioned, and an Extrude (a Sphere: a Revolve) of it. A solid placed at
a world coordinate follows nothing (a boss at z = 24.7 stays there when the
plate becomes 30), reads as a number instead of an intent, and is a second
dialect a person has to rebuild to edit; this one is ordinary history on
what it stands on. It is for a solid a sketch
would make identically (a plain spacer, a pin, a plate); a part with a real
shape is modelled on its faces and planes from sketches, and a primitive
standing in for one is not a finished part
([designing a real thing](design-realism.md)).

- **It names what it is `on`**, and there is no other placement: a planar
  face `{feature_id, element}`, `{feature_id}` of a `DatumPlane`, a `Sketch`
  (its plane) or a `Frame` (its XY plane, X as u: a mate connector), or
  `"Top"`/`"Front"`/`"Right"`. The sketch attaches the way any sketch does
  (`face_ref`, `planeRef`, or a baked base plane), so it resolves the
  reference's exact frame at every regeneration and moves with it. A face's
  frame is the sketch-on-face frame: origin at its centroid, normal outward,
  u from `CADShape::FacePlane`. A curved face is refused, pointing at a
  Frame of it.
- **A cylinder at a world point along any axis** stands on a Frame placed
  there: `{type: Frame, kind: explicit, origin: [x, y, z], z_axis: [x, y,
  z], x_axis?}`, then `{type: Cylinder, on: {feature_id: <the frame>},
  diameter, height}`, its axis the frame's Z from the origin (`reversed`
  the other way); one `batch` with `{"$ref": 1}` (the Frame's call) as the feature id does both
  in one undo step. Its side is an analytic cylinder a Thread engages, which
  a Pipe's bore is not. The Frame's origin takes expressions like any
  other, so the cylinder moves with a variable.
- **The sketch is exactly determined (DOF 0).** Box: a rectangle
  (`AddRectangle`, or `AddRectangleCentered` when `centered`, the default),
  a `distance_x`/`distance_y` from the sketch origin to its centre or low
  corner (`offset` [u, v]), and its width (u) and depth (v); the extrude's
  distance is the height, along the normal (`reversed` the other way).
  Cylinder: a circle with a diameter and the two offsets. Sphere: a half disc
  over the u axis, its arc's ends on the straight side and its centre ON that
  side (point-on-line, not midpoint, which would be redundant), revolved 360°
  about that side, so the centre lies on the plane. Every dimension takes an
  expression (`width_expr`, `offset_expr` [u, v], ...).
- **Defaults derive from the reference**: half the face's smaller span on a
  face (`CADShape::FaceExtent` samples its outline in the face frame), a
  quarter of the part's largest dimension on a plane or a frame. On a plane
  in an empty part there is nothing to measure, so the RPC refuses and asks
  for the sizes; the GUI passes the viewport's reach.
- **One undo step.** `add_feature` adds the sketch, then the solid, and
  collapses both into one command (`primitive::Add`,
  `src/core/Primitives.{h,cpp}`). It returns `id`/`index` of the solid
  (the body's `created_by`) and `ids` [solid, sketch]. A request may pin
  both with `ids` [solid, sketch], which is how a component builder keeps
  their identity across rebuilds (`python/lobole/components.py`).
- **Edited through what it stored.** `modify_feature` on the sketch with a
  dimension's `value` changed re-solves the sketch before committing it, so
  the geometry follows the number (a literal dimension is not re-solved at
  regeneration, only an expression-driven one), and refuses a value the
  sketch cannot take or that would flip it
  ([sketching](../sketching/README.md#refusals)); a size given as an
  expression follows `set_variable`; the height is the extrude's
  `distance`.
- **Refused, naming what is accepted**: a missing or unknown `on`, the old
  `position`/`center`/`direction`, an unknown field, a size given as both
  diameter and radius, a size that is not positive, a feature that is not a
  plane. `modify_feature` refuses `type: Box|Cylinder|Sphere`; a primitive
  is changed through its sketch's dimensions or its extrude.
- **On a world plane over a face, the lint says so.** A primitive placed
  on Top/Front/Right at an offset, or on a datum plane, where a planar face
  of the part already lies is a `check_literals` placement finding naming
  that face ([../variables/README.md](../variables/README.md#literals-that-should-be-expressions)).
- **A lost reference is the sketch's error**, never the world plane: a
  deleted or suppressed datum, sketch or frame ("the plane this sketch is on
  ... is gone"), a face that no longer resolves. A feature whose sketch
  failed (Extrude, Revolve, Loft, Rib, Hole, Normal Cut, Jog, Fold, Base Flange,
  Sweep's profile) fails too, rather than building from the sketch's last
  plane ([../sketching/README.md](../sketching/README.md)).

The stored `BoxFeature`, `CylinderFeature` and `SphereFeature`
(`src/core/Feature.h`) remain for two readers only: older documents that carry
one (they load, regenerate and save as they were; their faces keep the
names `<id>/face<i>`, and the feature editor still edits one), and core
tests that want a one-line solid. Nothing an agent or a person reaches
creates one: not `add_feature`, `modify_feature`, the SDK, the MCP surface
or the GUI. The saved form did not change, so this is not a format version.

### Datums on datums

A datum stands on another datum's point, so an axis from one hardpoint to
another follows either of them. The expression language has no vectors and
no inverse trig ([the expression
language](../variables/README.md#the-expression-language)), so "Z from
pickup A toward pickup B" is a datum, not an expression.

- **A point** where a datum takes one -- a `Curve3D`'s points, a
  `DatumAxis`'s two (`two_points`), a `DatumPlane`'s three
  (`through_points`) -- is `[x, y, z]` (each coordinate a number or an
  expression, `points_expr`) or `{frame: id}`: the origin of a Frame of the
  same part, earlier in its history. Execute writes the Frame's origin into
  the point, so `get_state` and the editor show where it resolved; a point
  on a Frame takes no expression of its own. Over the RPC `{frame}` may be
  the Frame's name, stored as its id; a name no Frame of the part has, or
  two have, is refused listing them. A Frame an earlier Template instance
  publishes is one too, by id, name or `{instance, name}` ([published
  frames](templates.md#published-frames)), as it is an offset Frame's
  `parent_id`.
- **A `Frame` of kind `through`** stands on three points: `origin`,
  `toward` (Z aims from origin at it) and, optionally, `beside` (X points
  to its side of the XZ plane: its offset from the origin, square to Z).
  Without `beside`, X is `frame::Build`'s fixed perpendicular. Each point is
  a point as above; typed ones write `origin_expr`, `toward_expr`,
  `beside_expr`.
- **What stands on it follows.** A sketch on a through Frame (`planeRef`), a
  mate to it, a pipe along a curve through Frames: a variable that moves one
  of the Frames regenerates them, since the chain carries the Frame's
  evaluation.
- **Refused, naming the points**: points that coincide (within 1e-6 mm), a
  through Frame's or a plane's three on one line, a point on a feature that
  is no Frame, is suppressed, or comes after the datum. `add_feature`,
  `modify_feature` and the editor's accept refuse with the document
  unchanged (`WhyRefusedOn`); the same checks fail regeneration when a
  variable later makes the points degenerate, and the call that did it
  names the datum in its `regen`.
- **A reference like any other.** `VisitFeatureRefs` names each point's
  Frame, so the dependency graph, the rollback a sketch edit takes and the
  templates (`frame` is an id key) see it. Deleting a Frame a datum stands
  on leaves the datum failing with "not an earlier Frame", listing the
  Frames before it, in the delete's own `regen`.
- **In the editor**, each point has an "at" combo, Coordinates or an
  earlier Frame; a Frame's Type combo has "Through points", which seeds
  the two points from where the frame is (its origin, and one along its Z by
  the scene's datum size); "X toward a point" adds `beside`. A Curve3D's point row has an `@` button
  that puts it on a Frame.

Code: `DatumPoint`, `frame::PointOnFrame` and `frame::WhyDegenerate` in
`src/core/features/FrameFeature.{h,cpp}`; the points' JSON in
`SerializeFeatures.cpp` (`DatumPointJson`, `ReadDatumPoint`); the RPC's
name lookup is `ResolveDatumPointFrames` (`RemoteModeling.cpp`). Tests:
`tests/test_datum_points.cpp`, `tests/frame_smoke.py`; golden
`v272-frame-through`.

### Frames and datums by name

Every key of a feature spec that takes a Frame or a datum plane by id takes
the name the user sees too, over `add_feature` and `modify_feature` (and so
in a `batch`, the SDK and the MCP tools):

| feature | key | names |
|---|---|---|
| Frame (offset) | `parent_id` | a Frame, or `{instance, name}` |
| Sketch | `plane_ref` | a Frame or a DatumPlane |
| CamProfile | `frame` | a Frame, or `{instance, name}` |
| DatumPlane, Pattern (mirror) | `parent_id` | a DatumPlane |
| Split | `datum_id` | a DatumPlane |
| ReplaceFace | `target.datum_id` | a DatumPlane |

A datum point's `{frame}` and a HolePattern's `anchor.frame` already did,
as a mate's, a route's and the `frame` query's do; a mass item's
`at.frame` goes through the same lookup. A Frame a Template instance
publishes is found by its id, by a name no other anchor has, or as
`{instance, name}` ([published frames](templates.md#published-frames)).

The name is turned into the id AT THE CALL, so the feature stores the id
and renaming the Frame breaks nothing. A name nothing has, or that names
the wrong kind (a Frame where a mirror wants a plane), is refused listing
what the key accepts, by id and name; a name two anchors share is refused
naming their ids ([a name names one
thing](../scripting/rpc.md#a-name-names-one-thing)). Each refusal leaves
the document unchanged. A number is left to the feature, which refuses one
that is no earlier Frame or plane when it builds.

Code: `ResolveAnchorNames` and `ResolveDatumPointFrames`
(`src/remote/RemoteModeling.cpp`) over `datumframe::Find`. Test:
`tests/frame_smoke.py` (a parent, a sketch's plane and a mirror's plane by
name, a rename that keeps the reference, the refusals).

### Frames in the editor

The Frame tool's window has a pick row for each reference its kind takes,
through the shared [pick slots](../ui/tool-sessions.md#pick-slots): armed,
the next click in the viewport fills it.

- **Explicit**: `Origin from` and `Z from`. The origin takes a planar
  face's centre, a round face's or a circular edge's centre on its axis, a
  straight edge's END nearest the click (its vertex), or a Frame's origin;
  Z takes the face's normal or axis, the edge's direction or the Frame's Z
  (and X, laid square to it). An explicit Frame is numbers, so the pick
  writes numbers and drops the origin's expressions.
- **From element(s)**: `Elements`, a multi slot: a face or circular edge,
  or several circular ones for a bolt circle; a click again removes one.
- **Offset**: `Parent from`: a Frame, by a click on its triad or its row in
  the tree (a published one's row too), refused saying why when it is not
  an earlier Frame or its instance publishes nothing now.
- **Through points**: `Origin from` and `Toward from`: a Frame puts the
  point on it (it follows the Frame), a face or edge writes the point's
  coordinates.

The numbers and combos below the rows still edit the same fields. A new
Frame opens with its origin armed, so the first click places it; choosing
another Type arms that kind's first row. A Frame picked before the tool
makes it an offset Frame on that one, a face or edge picked before it a
Frame from those elements (select-first). A Frame's own triad is never a
pick of its own rows. Code: the `Frame*` slots in `src/ui/FeatureEditor.cpp`
(`PlaceOfPick`), `CreateFrame` (`src/ui/CreateActions.cpp`). Test: GUI
`frames/a_click_fills_the_frame_editor`.

### Extrude

`ExtrudeFeature` (`src/core/features/ExtrudeFeature.{h,cpp}`,
`src/core/sketch/SketchProfile.cpp`):

- **Profiles.** Every closed loop of the sketch is classified by containment
  depth: even depth is an outer, odd depth a hole of its immediate container,
  and an island inside a hole is an outer again. Each outer with its holes is
  one prism; the prisms are assembled into one result. Loops that partially
  overlap are refused ("profile loops overlap", naming the two loops by an
  entity of each and how many of one's outline points fall inside the
  other). Nesting is decided on the loops' outlines with every arc cut into
  chords within a micrometre of it, so a hole drawn half a millimetre inside
  a large arc is a hole. `regions` restricts the
  extrude to picked regions (each named by the sorted entity ids of its outer
  loop); a region that no longer matches a loop is an error.
- **End conditions** (`end_mode`): `blind` (`distance`), `symmetric` (centred
  on the plane: half of `distance` each way; the tool window's *End* combo,
  and there is no separate `symmetric` key), `two_sided` (`distance` forward, `distance2` back),
  `up_to_face` (`end_target`, a **planar** face by `ElementRef`, followed
  across upstream edits), `through_all` (cut only; past every body's extent),
  `through_all_both` (cut only; past every body's extent both ways from the
  plane, so a body grown on either side of it is cut through: what a
  [pushed](../assemblies/README.md#pushing-a-cut-into-the-parts) `both_sides`
  assembly cut becomes).
  Every variant builds one prism of the computed length, translated back along
  the normal, so element names are the same as a blind extrude's. A positive
  `distance` runs along the sketch plane's normal; for a feature on the far
  side of a part, face the plane the other way (the SDK's
  `Plane.yz(x, flip=True)`, [axes](../scripting/sdk.md#the-principal-planes))
  rather than passing a negative distance.
- **Thin** (`thin: {thickness, side: out|in|both}`): every loop becomes a wall
  ring (OCC `MakeOffset`), composing with any end condition.
- **Twist** (`twist_deg`, `herringbone`): the profile turns about the sketch
  normal as it goes ([twisted extrudes](#twisted-extrudes)).
- **Taper** (`taper_deg`): the walls lean in or out as it goes
  ([tapered extrudes](#tapered-extrudes)).
- **Bodies** (`bodies`, cut only): the bodies it cuts, every other left
  whole ([a cut limited to bodies](#a-cut-limited-to-bodies)).
- A cut or add extrude keeps the prism it swept (`ToolShape()`), which is what
  lets a pattern repeat it; a Hole keeps its drilled tool the same way, so a
  bolt circle is one Hole and a pattern.
- A cut that removes nothing, or an add that adds nothing, leaves the body as
  it was, with a warning: the boolean would still imprint the tool's outline
  where the two touch, splitting a face and renaming it. A cut is judged by
  its faces as well as its volume: one that leaves a face inside the
  material that was there removed something, however little (a groove
  0.001 mm deep along a 60 mm block is 2e-7 of its volume), and is kept.
- **A tool starts on its plane, and a face typed at the same height is on it
  too.** The model is double
  ([../conventions.md](../conventions.md#the-model-is-double)), so a face
  built at z = 24.7 sits at the double nearest 24.7, where a sketch
  plane typed at 24.7 is, and OpenCASCADE cuts and fuses an exactly coplanar
  face cleanly. While primitives were placed in float the face sat at
  24.70000076: a pocket cut from the plane kept a sealed skin over itself and
  an add left two solids, and a cut or add then started a hair behind its
  plane whenever a face lay within float rounding of it. Nothing model-side
  is float any more, and that mitigation is gone with it
  (`test_model_precision.cpp` cuts and adds at 126 awkward heights,
  `test_hole.cpp` drills at six). An STL is float by its format: a plane typed
  at the decimal height of one of its faces is off it by that rounding, so
  sketch on the face, which takes its exact frame.

### A cut limited to bodies

A cut cuts every body it passes through. `bodies` (the ids of the features
that created them, as a section's or a Boolean's) limits it to those, and
the rest are left whole: a slot through a bracket and the plate behind it
in one part, meant only for the bracket. Only a cut takes it; one on a new
body or an add is refused, and so is an id that names no body before the
cut, and an empty list (it names nothing to cut; leave `bodies` out for
every body). A pattern or mirror of a limited cut is refused: its copies would
cut every body. In the tool window it is the Bodies row, shown while the
mode is Cut: click the bodies in the viewport (a second click removes
one). Bodies selected before the tool are the cut's when it is switched to
Cut, and leaving Cut drops them.

### Twisted extrudes

`twist_deg` (+ `twist_expr`, live like `distance_expr`) turns the profile
about the extrude direction over the extrude's length: a helical gear, a
twisted vase, a spiral flute. The axis is the sketch normal through the
**sketch origin**, so a gear is drawn about its sketch's origin. A positive
twist is right-handed about the direction of travel, which makes it a
right-handed helix whichever way the extrude runs.

- **The sweep is one screw motion.** Each wire of the profile is swept along
  a helix about the axis with the axis as the pipe's constant binormal
  (`ScrewSweepFace`, `src/core/HelicalSweep.{h,cpp}`; the builder is
  `BuildTwistedPrismNamed` in `SketchProfile.cpp`). With a constant binormal
  the trihedron turns about the axis exactly as the helix point does,
  whatever the helix radius, so every point of the profile follows a helix
  of the same lead and the side faces are helicoids: one per sketch edge,
  named as a prism's (`<id>/g<entity>`, `cap0`, `cap1`). The holes of a
  profile are swept the same way and cut from the outer. The surfaces are
  the pipe's B-spline approximation, within its 1e-4 mm tolerance: a twisted
  rectangle's volume is the prism's to a few parts in a million.
- **Herringbone** (`herringbone: true`) climbs the first half at the plain
  twist's rate and turns back over the second, so the helix angle does not
  change when it is switched on: the apex is turned by half of `twist_deg`
  and both ends are the profile. The upper half is the lower mirrored in the
  mid-plane — a mirror reverses the twist and meets the lower half on an
  exactly coincident face — and the two are fused with OCC's full glue. Its
  upper side faces are named `<id>/g<entity>@h2`.
- **Symmetric** centres the solid on the sketch plane and turns it back by
  half the twist, so the section on the sketch plane is the sketch (for a
  herringbone, the apex is there).
- **Refused:** a twist with `two_sided`, `up_to_face`, `through_all` or
  `through_all_both`, and a thin twist. `WhyIncomplete` names what is
  accepted, so the tool window shows it in red and disables Accept and
  `add_feature` refuses it; a file
  that carries one fails the feature with the same words. A twist of 0 is a
  plain prism, and `herringbone` is ignored there.
- **In the GUI:** the Extrude window's *Twist (deg)* field (Blind and
  Symmetric) and, once there is a twist, a *Herringbone* checkbox; the
  preview carries a twist arc ([viewport
  handles](../ui/viewport-handles.md#preview-handles)).
- **Measuring two meshing helical gears is slow.** Exact distance between two
  conjugate helicoidal flanks took about 28 s for a sun and planet against
  about 12 s for the same pair as lofts through turned sections: the flanks
  nearly touch along a line, which is the hard case for OCC's
  surface-to-surface extrema.

### Tapered extrudes

`taper_deg` (+ `taper_expr`) leans every wall of a blind extrude IN by that
angle from the extrude direction over its length (negative leans out), about
the sketch plane: the section on the plane is the sketch, and the far end is
the profile offset by `distance · tan(taper)`. A boss whose underside prints
at 45°, a cam lobe printed standing, a draft for a moulded or cast pocket.

- **Built by drafting the straight prism.** `ExtrudeFeature::TaperPrism`
  runs `BRepOffsetAPI_DraftAngle` on each side face of the prism
  `BuildPrismNamed` swept, about the neutral plane of the sketch with the
  extrude direction as the pull: a line's wall becomes an inclined plane,
  an arc's a cone. A profile of several regions is a compound, drafted
  solid by solid. A hole's walls lean the other way round from the
  outer's, so the material narrows (or widens) everywhere alike.
- **Names are a straight extrude's.** Each wall's name moves to the face
  the draft made of it (`ModifiedShape`), the caps keep `cap0` and `cap1`,
  and the edges are named again from their faces: a fillet, a sketch on a
  wall or a face reference survives turning a taper on, changing it, or
  changing the length (`test_printed_features.cpp`,
  "a taper keeps every wall's name across an edit").
- **Refused past the angle at which the profile closes up**, naming it: the
  walls move in by `L tan(taper)` at the far end, so the profile is gone
  when that reaches its inradius (the largest circle inside its material,
  found on its tessellated boundary by a grid and a pattern search), or,
  leaning out, a hole's inradius. A 20 mm square over 10 mm is refused at
  45° and over: "the taper must be under 45 degrees", with the largest
  taper that builds ([a taper](#a-taper)). A profile with a feature smaller
  than that — a cam lobe whose nose circle is narrower than the taper's
  offset — can still fail in the kernel before it, and is searched below.
- **Refused with** `two_sided`, `symmetric`, `up_to_face`, `through_all` or
  `through_all_both`, thin, or a twist (`WhyIncomplete`, so the tool window
  shows it and
  `add_feature` refuses it), and at ±90° and past.
- **In the GUI:** the Extrude window's *Taper (deg)* field, on a blind solid
  extrude.

### Patterns

`PatternFeature` (`src/core/features/PatternFeature.{h,cpp}`) references its
source by feature id. `count`, `spacing` and `angle_deg` are expressions.
`angle_deg` is the angle BETWEEN neighbouring copies, not the sweep: a full
ring of n is 360/n, and 360 puts every copy on the seed (the cut "removed no
material"). A pattern makes at most 10 000 copies, its angle is within ±360,
and a linear one reaches no further than the model space (below).

- A **body source** of a linear or circular pattern: every instance (seed
  plus copies) is fused and split back into connected solids, so touching
  instances merge and disjoint ones become separate bodies. The seed is
  consumed. A mirror keeps it ([mirror](#mirror)).
- A **cut, add or Hole source** — an Extrude, a Revolve (which a Sphere placed
  on a body is), a Box or Cylinder in add or cut mode, a Hole — leaves no
  body of its own, so the pattern
  repeats the source's tool (`Feature::ToolShape`) and subtracts or fuses each
  transformed copy. In the GUI the pick for this is the cut's tree row with the
  Source slot armed; a body pick resolves to the body's `createdBy`, which is
  the plate, not the cut. A copy that misses the body builds and warns, as
  an Extrude cut that misses does ("cut removed no material"): a step past
  the body, or one along a through cut's own axis, whose copy stays in its
  own hole.
- `angle_deg` is the STEP between instances (six round a circle is 60). A
  step that puts every copy on the seed — a whole number of turns, or a
  linear `spacing` of 0 — is refused: it builds nothing while reading as a
  pattern that worked. A missing source (no body and no tool) is reported
  first, so a pattern opened on a source that failed names the source.
- Every instance carries the source's element names with an instance suffix
  (`4/g7` becomes `4/g7#2`, a mirror's `#m`), so a face of the third copy is as
  referenceable as one of the first.
- **A pattern that cannot build is refused, not committed.** `add_feature`
  and `modify_feature` try a Pattern -- linear, circular or a mirror -- on a
  copy of the part as they do a Draft
  ([one whose own Execute fails](#direct-edit), item 3): a fuse the kernel
  loses ("add LOST material from body 'Coil'"), a reflection of a coil across
  its own crossing, is the call's refusal with the document unchanged. The
  trial costs no second build: the part adopts the copy's evaluation, so the
  commit runs nothing (`tests/test_pattern.cpp`, "A Pattern is tried on a
  copy"); the action matrix's heaviest patterns, 1-11 s each on a loaded
  machine, timed within noise of the untried commit.

### Mirror

A `Pattern` of kind `mirror` reflects bodies about a plane (`base_plane`
or a plane feature, `parent_id`) and KEEPS what it reflects. It takes one
source (`source_id`), several (`sources` [feature ids]) or every body the
part has so far (`all_bodies`: true) -- one of the three; a seed that is a
mesh, a hole pattern, the mirror itself or a feature with no body here is
refused naming it. A cut or Hole source still mirrors its tool, as above.

- **The seed stays the seed's.** Its body keeps its `created_by`, its name
  and its element names, so every reference to its faces -- a joint, a
  sketch, a fastener's seat -- still resolves after a mirror is added.
- **The reflection is the mirror's**, named `<seed body> #m`, its faces
  the seed's with `#m` (`4/g7#m`), and `Body::mirrorOf` records the seed.
  It is a body of its own unless it touches its seed: then the two fuse
  into ONE body, the seed's, which weighs both shares
  (`Body::massShares` 2); the seed's faces the fusion cuts are renamed as
  a Boolean renames what it modifies (`;M<mirror>`), and the rest keep
  their names. Reflections of different seeds are never fused
  with each other, so a seed that crosses the plane and one beside it
  stay two bodies.
- **It weighs what its seed weighs.** The copy's mass override and
  material are read from its seed at every regeneration, through
  `mirrorOf`, unless the mirror has its own: a seed's `mass_g` of 750 g is
  750 g on each hand, and setting it on a mirrored seed is a cache hit
  that moves both ([mass overrides](../inspect/README.md#mass-overrides)).
  The geometry cache keeps `mirror_of` and `mass_shares`
  (`kGeometryFormat` 10).
- **A ghost reflects as a ghost.** A reference body
  ([ghosts](derived.md#reference-bodies-ghosts)) named as a source -- a
  Derived reference copy, a reference envelope -- keeps its flag on its
  reflection and on the two fused, so it is drawn on and never weighed;
  `all_bodies` takes the part's matter only. A linear or circular pattern
  of a ghost makes ghosts the same way.

The SDK's `Part.mirror(sources=None, plane="yz", all_bodies=False)` builds
one. `tests/test_pattern.cpp`: several seeds and `all_bodies` each kept
and named, a `mass_g` kept on both hands and following an edit, a fused
pair weighing both shares, a ghost's reflection a ghost and left out of
`all_bodies`, the refusals and the round trip; golden
`v288-pattern-mirror-sources`.

### Rib

`RibFeature` (`src/core/features/RibFeature.{h,cpp}`) grows a wall from an
**open** sketch profile toward a body: the profile is offset by `thickness/2`
each side into a closed slab, prismed along the sketch normal (`flip` for the
other way) far enough to pass through, cut against the target body, and the
component touching the profile plane is fused in. That component is exactly
the material between the profile and the body wall, so it conforms to curved
walls. A profile that never reaches the body is an error. The target is
`body_id` (a `createdBy`), or the nearest overlapping body when 0.

### Thread

`ThreadFeature` is an annotation on a cylindrical face, with pitch and
diameters from the ISO metric and unified (UNC/UNF) tables in
`src/core/ThreadStandards.{h,cpp}`. Cosmetic by default, it changes no
geometry; `modeled` cuts the real helical groove, right- or left-handed, and
a cut that fails keeps the body. Details, and how threads engage in
interference checks: [holes-and-threads.md](holes-and-threads.md#thread).

### 3D curves, sweep, loft and pipe

- **`Curve3D`** (`CurveFeature`, `src/core/features/CurveFeature.{h,cpp}`) is
  a free curve that is neither a sketch entity nor a body. Like a datum it
  contributes no body; `Execute` caches an OCC edge and a polyline, and a
  degenerate definition is an error. Kinds (`Curve3DKindName` is the one
  spelling): `fit_spline` (`GeomAPI_Interpolate` through `points`, `closed`
  for periodic), `control_poly` (clamped B-spline over `points` as poles,
  `degree`), `helix` (`origin`, `axis`, `radius`, `pitch`, `turns`,
  `left_handed`, `start_deg` measured from `HelixReference(axis)`), and
  `bent_path` (the corners of a tube's centreline and one bend `radius`, built
  line-arc-line with exact circular arcs; a straight too short for its two
  arcs or a corner that doubles back is refused, and refused where it is
  ADDED: `add_feature` asks `WhyIncomplete`, so nothing is committed for a
  pipe to be swept along). A bent path reports its
  `Bends()` — angle, radius, straight before, roll — and its cut `Length()`.
  RPCs: `curve_points` (the polyline actually built, with arc length) and
  `tube_schedule` (cut list and bend schedule per tube member).
- **`Sweep`** (`SweepFeature`) skins a closed profile sketch along `path_id`,
  a sketch (an open chain of lines, arcs and splines) or a `Curve3D`
  (`ResolveSweepPathWire`), with `BRepOffsetAPI_MakePipeShell`; a sharp
  corner of the path is mitred (`BRepBuilderAPI_RightCorner`: the pieces
  meet on the corner's bisecting plane), for a Loft along a path and a Pipe
  too. A rounded corner is a path with an arc in it (or a `bent_path`).
  `frame`: `corrected_frenet` (default; it does not flip where the
  curvature vanishes, but on a helix it turns the section about the path),
  `frenet` (on a helix, carries the section unturned), `fixed` (OCC's
  default law, which is corrected Frenet). An optional `guide_id` reorients the section
  along a second curve (`BRepFill_NoContact`). A profile with inner loops
  (a ring, a duct's wall) sweeps each loop the same way and cuts it from
  the outer sweep, so the ring stays a ring along the path as an Extrude
  keeps it; a loop that does not sweep or cut refuses the feature, naming
  which (`tests/test_sweep.cpp`).
  Along a helix (more than one turn, no guide) a profile whose turns would
  meet is refused, naming the pitch and how far the profile reaches along
  the axis: the sweep built such a body without complaint and BRepCheck
  passed it. Each place on the path carries the profile by the sweep's own
  trihedron law (`GeomFill_Frenet` / `GeomFill_CorrectedFrenet`), its points
  taken to (distance from the axis, height less pitch × angle / 2π); the
  turns meet where that shadow and the one a turn on, raised a pitch,
  overlap at one radius. So a flat profile wide across the axis (an auger's
  flight) passes however far it reaches out, where a bounding radius
  against the pitch would refuse it. The corrected Frenet frame turned a
  section 93° over three turns of radius 10 and pitch 5, which stands a
  flat profile on edge: the refusal then says how far, and that `frenet`
  carries the profile unturned. A circle is unchanged by the turn.
- **`Loft`** skins `sketch_ids` (two or more sections, in order) with
  `BRepOffsetAPI_ThruSections`. With `path_id` the sections are instead swept
  along that spine by `MakePipeShell` with several sections, and an optional
  `guide_id` scales them to keep contact with the guide
  (`BRepFill_ContactOnBorder`) — `ThruSections` has no guide support. A
  section whose sketch failed fails the loft, naming it ("loft section 'S'
  failed: …"), rather than lofting what the sketch left behind, and a
  section with an inner loop is refused ("has 1 inner loop"): a loft takes
  each section's outer loop only, and lofting those alone would fill the
  rings.
- **`Pipe`** is a circle of `outer_diameter` (hollow when `wall_thickness` >
  0) swept along a path. A path that bends tighter than the tube's radius is
  refused, and so is one that comes back within the tube's diameter of
  itself further along (more than half a turn of the tightest bend, pi r,
  away along the path), naming the two places: the turns of a helix whose
  pitch is under the diameter, where the error also names the helix's
  pitch. `MakePipeShell` swept that tube without complaint and BRepCheck
  passed it; it was a solid that crosses itself, which only
  `check_geometry {deep: true}` saw (`tests/test_pipe.cpp`).
  A hollow Pipe sweeps its outside and its bore down the same spine and
  puts the solid together from their faces -- the outside's walls, the
  bore's turned inward, and the two end caps made rings
  (`TubeFromSweeps`, `PipeFeature.cpp`) -- instead of cutting the bore
  out by a boolean, which was most of a route part's regeneration. The
  faces come in the order that boolean gave them, so every face and edge
  index and every name made from one (`<id>/face62`, a clip's joint, a
  measurement) is the one it was; `test_pipe.cpp` holds it face by face
  and edge by edge against the boolean, along a hermite run, a bent path,
  a straight, a short run and a helix (the volumes agree to the bit but on
  the helix, a few ULP). Only sweeps that are not that shape (a closed
  path has no caps) are still cut (`PipeBoreBooleans`).

### A sweep that crosses itself is refused

A Sweep along any path but a helix (the helix has its own check, above), and
a Loft along a path, a helix included, are refused when the body would cross
itself, because `MakePipeShell` builds such a body without complaint and
BRepCheck passes it. Only `check_geometry {deep: true}` sees the crossing.
`sweepcheck::CrossesItself` (`src/core/SweepCrossing.{h,cpp}`) runs before
the build and answers in two stages.

- **The path alone.** The sections' reach is how far the profile's
  boundary lies from the point where it stands on the path. Suppose the path
  bends no tighter than that reach and never comes back within twice it,
  further along than half a turn of a bend that tight (the Pipe's test,
  `sweepcheck::PathSelfApproach`, which the Pipe now shares). Then every
  section lies in its own disc, square to the path, and no two discs meet.
  The path is sampled a quarter of the reach apart, and the reach is
  enlarged by half a step so a gap between samples cannot let a crossing
  through. Most sweeps are answered here, in well under a millisecond on a
  line or an arc and a few milliseconds on a spline.
- **The sweep's own sections.** Otherwise, and always at a sharp corner or
  with a guide, `MakePipeShell::Simulate` places the sweep's sections a
  third of the reach apart along the path (at most 801 of them), carried by
  the sweep's own law, so the frame, the guide and a loft's interpolation
  are the kernel's. Their boundaries are sampled at matching points: 96
  round a curved section and each straight edge in four. Three things are
  then asked:
  - **A fold.** A point of a section moves back against the way the path
    goes, meaning the path bends tighter than the section reaches toward the
    bend's centre.
  - **A point inside the body.** A point of one section lies inside the
    body that a stretch two or more bands away sweeps: between the two
    neighbouring sections' planes, and inside the section interpolated
    there. This catches two flat strips coiled into each other, whose faces
    share their planes and whose sides never cross.
  - **Crossing sides.** Two non-neighbouring triangles of the side mesh
    cross.

  A mitred corner is modelled as built. Each section near it is cut back to
  the plane that bisects the corner, and the mitre goes in between, so a
  frame's corner passes and a leg shorter than the profile is wide does not.

A flat profile wide across a gentle bend passes, which a bounding radius
would refuse. So do a clock spring's strips that clear their neighbours and
a profile that reaches nearly to the centre of a bend. The refusals give
numbers:

- "sweep runs into itself: 11.78 mm along its 15.71 mm path, at (...), the
  path bends on a 5 mm radius and the profile reaches 5.5 mm toward the
  bend's centre, so the inside of the bend folds back through itself"
- "loft runs into itself: at (...) the body swept 0 mm along its 189.1 mm
  path passes through the body swept 64.78 mm along it"

The agreement test (`tests/test_sweep.cpp`, "The self-crossing check agrees
with the deep check") builds 24 cases without the check and holds each
verdict to the deep check of the result: 24 of 24 agree. The cases are
folds round an arc, hairpins, a looping spline, three clock springs, two
mitred paths, and circles lofted along a helix.

The check costs nothing measurable on a line, and a few milliseconds when
the path alone answers on a spline. When the sections are sampled, the
cost on a spline path is mostly `Simulate`, about 0.5 ms a section: 100-150
ms for a three-turn clock spring or a loft along a three-turn helix, against
15-80 ms to build it. A sweep along a helix, a modelled thread's and a
worm's included, is not asked.

All four share `SweepSectionsAlongSpine` (`SweepFeature.h`). A path or guide
that gives no spine is reported by `SweepPathError`: when the path feature is
itself broken (a bent path edited into one that cannot be bent) the consumer
names it and defers to its error, instead of claiming the path is the wrong
kind of thing.

## Direct edit

A body changes by features added on top of it, and an imported STEP solid
arrives as `Import` with every face `<import>/face<i>` and no history
behind it: a hole in the wrong place, a cosmetic round in the way, a wall
too thin. Four features change a body's faces where they are: `DeleteFace`,
`OffsetFace`, `MoveFace` and `ReplaceFace`. Each is an ordinary history
feature (edited, suppressed, rolled back and undone like any other), takes
faces by `ElementRef` on ONE body named by its `createdBy` (as Shell does),
and changes that body in place. One file pair each under
`src/core/features/`; what they share is `src/core/DirectEdit.{h,cpp}`
(`directedit::`), not under `features/`, where every header is a feature's
(the `VisitFeatureRefs` convention scans them).

What every one holds to:

1. **It names through its builder's history** (`topo::NamesThroughHistory`
   with `keepWholeFaces` false: [toponaming](toponaming.md#how-each-operation-names-its-output)). A
   face it moves, extends, trims or stands in for is `<name>;M<id>`; a face
   it leaves alone keeps its name exactly. Builders report faces they merely
   rebuilt (a boolean of two bodies sharing every untouched face reports
   each one modified), so `directedit::RestoreUntouched` gives a face its
   name back when it is the input's face unchanged (surface kind, area and
   centroid to 1e-9).
2. **It refuses what it cannot do, naming the face**
   (`directedit::CheckResult`): `Measure::InvalidReasons` empty, the solid
   count the input's, every face asked for gone (Delete) or carrying
   `;M<id>`, the volume moving the way the operation says, and the tight
   bbox growing by no more than the operation allows. Builders run in
   `occsig::RunCatchingOccSignals` (`directedit::Guarded`). A refusal is the
   feature's error and reads "planar face `7/face12`, 120 mm²", the body left
   as it was.
3. **`add_feature` and `modify_feature` refuse one whose own Execute fails**
   (`trial::TryOnACopy`, `src/core/FeatureTrial.cpp`): the edit is
   built first on `Document::CopyWithGeometry` of the part (its bodies
   reused, so only the edit and what follows it runs), and its error, when
   it is its own and not after an earlier failure, is the call's: "DeleteFace
   refused: … The document is unchanged". Built on a copy, the refusal
   changes nothing, the revision included, inside a `batch` or out of one
   ([a refused call changes nothing](../scripting/rpc.md#a-refused-call-changes-nothing)).
   An upstream edit that later breaks a stored one is a broken feature,
   named in that edit's `regen`. Either way the edit is built once: a
   refusal by the copy's own regeneration alone, and an edit that builds is
   not built again when the call commits it, the part taking the copy's
   evaluation into its regen cache (`Document::AdoptEvaluations`: the chain
   hashes are the same whichever document computed them).
   `direct_edit_step_smoke` holds both.
4. **A face gone upstream is an error, never skipped**
   (`topo::UnresolvedReason`). The tree's context menu has **Pick faces…**
   (Pick face… on a Replace), which opens the editor with the face slot
   armed: the dead ref goes with its "x", its successor is picked in the
   viewport.
5. **An imported face's index is checked against what was picked.** A face
   ref whose name `topo::DecodeElementName` calls positional AND whose seed
   is an `Import` stores the face's `fingerprint` {surface, area_mm2,
   centroid_mm} (`directedit::FaceFingerprint`), taken the first time the
   edit sees the face. A changed file read again renumbers its faces; when
   the face under the name is no longer the fingerprint's (to 1e-6
   relative), the edit fails: "face `7/face12` is no longer the face that
   was picked (was a plane of 120 mm² at …, now …); re-pick it". A pick in
   the editor drops the old print. Recording a print changes what the
   edit is keyed on in the regen cache, which re-keys it
   ([architecture](../architecture.md#the-document-model-and-regeneration))
   rather than building it again at the next regeneration. A primitive's
   `<id>/face<i>` is
   positional too, but a box keeps its numbering whatever its size, and
   names that say why a face exists are resized by upstream edits on
   purpose, so neither is fingerprinted.
6. **Faces belong to one body.** Refs on two are refused. Bodies that share
   a `createdBy` (a multi-body import's `<id>/b<k>/…`, a split's pieces) are
   told apart by the name: the edit acts on the body that holds its first
   face (`directedit::BodyHolding`).

### Delete Face

`DeleteFace {body_id, faces[]}` removes the faces and heals the gap by
extending the faces around it (`BRepAlgoAPI_Defeaturing`, history on,
single-threaded, on a `BRepBuilderAPI_Copy`): a hole's bore and floor fill,
a boss levels, a fillet or chamfer face gives back the sharp edge.
Defeaturing reports a feature it could not remove as a WARNING
(`BOPAlgo_AlertUnableToRemoveTheFeature`) and returns success with the
feature still there, so any warning refuses, its shape mapped back to names
(`topo::FaceNamesIn`): "Delete Face could not heal around `7/face12`: the
faces around them do not meet when extended (parallel or tangent)". A set
that takes every face of the body is refused before the builder runs, and so
is one beside a freeform face (Measure's kind `other`: a modelled thread's
flank, a spline), which healing would have to extend: Defeaturing's
edge-face intersections on a thread ran for more than fifteen minutes on one
face. Offset and Replace Face refuse the same way
(`directedit::FreeformNeighbour`); pick the freeform faces with it, or edit
the feature that made them. The check reads each neighbour once and only its
surface's type: describing every neighbour in full across every shared edge
held the main thread a minute on a refined STL's 916-face Delete Face (the
facets carry no p-curves, so each description projected every edge of a
many-sided neighbour), before the heal began. Nothing else before or after
the builder walks the faces per face: `RestoreUntouched` indexes them once.

Every direct-edit builder (Defeaturing, the offset builder, MakerVolume,
and Move Face's booleans and those that join Replace Face's cells to the
body, through `topo::BooleanNamed`'s progress range) also
runs under a deadline, `directedit::BuilderBudgetS` (30 s and 1.5 s a
face), through a `Message_ProgressIndicator` whose `UserBreak` turns true
once it has passed: past it the edit is refused ("gave up after 30 s …").
The builders check it only at their progress points, so a call can run
past the budget before it stops. It is a backstop against a frozen app, far
past any edit that builds, not a timer whose answer could depend on the
machine's load. Move Face separates the feature it moves with booleans of the
body and the body less its faces, two solids whose every face but the moved
ones coincide; on random design 33's chamfered, drilled body the kernel's
edge-face intersections spent 68 s on one bore before they answered, and
the deadline now refuses it at 30.

**Off the frame.** Delete Face is a heavy feature: past an estimate of a
quarter of a second (15 ms a face deleted, 17 faces) it builds as a
`feature` job while the frame keeps drawing, its RPC answering when it
lands, and a cancel rolls the edit back or leaves the feature not built
([heavy features](../ui/long-operations.md#heavy-features)). Over the RPC
such an edit is tried on a copy as a light one is, but in that job, before
anything is committed, so its refusal moves nothing either; inside a
`batch` it is committed and built, and one whose build fails is refused
when it lands, the batch rolled back.

The bbox may grow by no more than the deleted faces' own extent. Defeaturing
trims the host face's own surface, so a pocket in an imported face whose
edges lie 5e-5 mm off its plane fills and the host stays that plane
(`test_direct_edit`).

The editor's **Add the feature** (`###add_feature`) and the RPC
`grow_faces {faces}` grow picks to the faces of the one feature they belong
to (`directedit::FeatureFaces`): across edges to every face reachable
without stepping onto a host, a face whose inner loop (a hole in it) the
edge lies on. A through bore stays itself, a blind hole's bore takes its
floor, a boss's side takes the boss; a set no inner loop bounds (a fillet
runs on into the body) is refused, saying why, and the picks stay as they
were. `grow_faces` also answers `host_normal`, the largest planar face the
feature sits in.

All 100 bores of SolidCraft's `plate_100_holes.step` delete in one feature,
nearly all of it Defeaturing, on one thread: 17 s of CPU on a P-core of the
development machine, 33 s on an E-core, 57 s on a low-power E-core, and
93 s there with Ubuntu 24.04's OpenCASCADE 7.6. The test allows 180 s of
CPU, which holds on the slowest core and, unlike the wall clock, does not
grow with what else the machine is running; the edit's own budget is 30 s
and 1.5 s a face, 180 s for these 100.

### Offset Face

`OffsetFace {body_id, faces[], distance_mm (+_expr)}` moves each face along
its own normal, positive outward (adding material); its neighbours follow
along their own surfaces, so a drafted wall stays drafted and a cylinder
changes radius. Each face is put onto its own surface offset by the distance
-- a plane moved, a cylinder of another radius (`Geom_OffsetSurface`, its
canonical surface where it has one) -- by Replace Face's cells
(`directedit::ReplaceOnto`, [below](#replace-face)), one face at a time,
its neighbours extended or trimmed to meet it; a face a later step trims
again keeps one `;M<id>`. They are built from the face's neighbourhood, so
an offset costs about the same on a 291-face import as on a block.

A set whose faces meet one another tangentially (a top, its round and the
wall below) goes to `BRepOffset_MakeOffset` instead (skin mode, intersection
joins, zero offset on the shape, `SetOffsetOnFace` per face): one face at a
time, a moved face no longer meets its unmoved tangent neighbour at all. It
is named through an adapter that reads the face the builder GENERATES from a
picked one as that face modified; a shell that comes back unclosed is made
a solid again. It takes a guard like Shell's for the unpatched apt OCCT (up to five
draws on a copy when a result fails the checks, under one deadline), but
none after a fault: a builder that long-jumped out of its frames is not run
again on that heap. The builder is not used elsewhere because elsewhere it
was the problem: it refused planar walls it should move (an imported
battery holder with cradles cut across it: no error, no shape), faulted in
`BRepOffset_Inter2d` and ran its 3D intersections past any budget on the
action matrix's fuzz designs, where the cells answer in a fraction of a
second.

Checks: outward never removes volume, inward never adds; a face moved
through Replace Face's cells changes the volume by between a third and
three times its area times the distance (cells that kept only part of the
volume between the face and its target, or filled a dent beside it, pass
every other check); the bbox grows by at most the distance; an inward offset through the body is refused
("offsetting `4/cap1` by -20 mm consumes the body: it is 20 mm thick
there", measured along the inward normal from the face's inside point,
`directedit::ThicknessUnder`). A face with a tangent neighbour that is not
picked is refused naming it ("… would tear it from cylindrical face `…`,
which meets it tangentially (a fillet?): offset both together"): left to
itself the builder offsets the whole tangent chain, faces nobody picked. A
fillet is tangent to both faces it joins, so a top face, its round and the
wall below go together.

Default: a tenth of the smaller of the face's inset (list_elements'
`inset_mm`, `Measure::FaceInsetAt`) and the body's thinnest extent, rounded
down to 1, 2 or 5 × 10ⁿ, outward (`ui::SizeFromFace` beside
`SizeFromBody`), derived again from the first face picked into an empty
tool. The window has **Flip**; an arrow on the first face drags the
distance (`HandleParam::Offset`, `src/ui/PreviewHandles.cpp`).

### Move Face

`MoveFace {body_id, faces[], translate_mm [x,y,z] (+_expr each),
rotate_deg (+_expr), axis (AxisRef)}` moves a set of faces forming one
feature (a hole, boss, pocket, slot) rigidly, rotated about the axis first,
then translated; the body closes behind it and opens where it lands. Built
from Delete Face and named booleans: `H` = the body `B` with the faces
deleted; the feature's material `cut = H − B` (a hole's) and `add = B − H`
(a boss's), through `topo::BooleanNamed`; the result `(H − T(cut)) ∪
T(add)`, `T` the move as a location on the shape, so its faces keep their
index order and names. The chain runs under the edit's one tag, so its
repeated `;M<id>` steps collapse to one (`directedit::CollapseSteps`), and a
moved wall the booleans left whole is given its `;M<id>`: each moved wall is
`<original>;M<id>`, and a thread on a moved bore or a mate on a moved boss
follows it.

Checks: the volume unchanged to 1e-9; a moved hole that leaves the body is
refused naming the faces it crosses and by how much ("moving `9/p3/bore` 27
mm along X takes it 4 mm past `2/g1`"); a moved boss that sinks into the body
likewise; one that floats off it changes the solid count. A face that does
not lift out (a box's end face) fails Delete Face's heal and is refused
pointing to Offset Face; a slide within the feature's own surfaces (a bore
along its axis) changes nothing and is refused saying so.

Default: in the host face's plane (`directedit::HostNormal`, the largest
planar face the picked ones meet), along the body's largest extent in that
plane, a tenth of it, rounded as Offset's is (`ui::DefaultFaceMove`); no
rotation. Three arrows at the picked faces' centroid drag X, Y and Z
(`HandleParam::MoveX/Y/Z`), the preview-handle drag the extrude's arrow
uses. The occurrence gizmo (`GizmoInput.cpp`) is an assembly's and drives
occurrences, not features, so it does not drive this.

### Replace Face

`ReplaceFace {body_id, face, target}` puts a face onto another surface, its
neighbours extended or trimmed along their own surfaces to meet it.
`target` is `{kind: "plane", base_plane | datum_id}`, `{kind: "sketch",
sketch_id}` (the sketch's plane) or `{kind: "face", face}` (any body's face:
its whole surface); an unknown `kind` is refused naming the three. A
parallel planar target onto a planar face is Offset Face by the signed
distance (refused when the face already lies on it). Otherwise
`directedit::ReplaceOnto` builds the change, not the body. It hands
`BOPAlgo_MakerVolume`:

- the replaced face;
- its neighbours extended past the target (`BRepLib::ExtendFace`, across
  only the UV sides the edges they share with the replaced face lie on:
  grown every way, a cradle's end wall ran on through the bottom of the
  part). A plane is grown four times as far as the target lies from the
  face's boundary and no further: grown by the body's diagonal, a chamfer
  beside the face sliced the volume between the face and its target into
  pieces. A curved neighbour is grown by the body's bbox diagonal: a
  sphere's dent grown only that far closes nothing near its poles;
- the target surface bounded to twice that size: a plane as a square
  centred on the body, a cylinder, cone or sphere all the way round, any
  other surface `ExtendFace`d.

Nothing else of the body goes in, so what it costs depends on the face's
neighbourhood and not on the body: built from every face of the body, an
Offset Face on the SO-101 wrist bracket's 291 faces took 25 s, and the
target, as large as the body, ran on through every other wall that crosses
its plane and cut it into cells, so the edit was refused for "separate
pieces" it never made. The volume between the old face and the new one is
the cells that hold pieces of both, read by the pieces' outward normals in
the cell against the face's own in the body: a cell whose face pieces face
the way the face does (it lies on the inner side) and whose target pieces
face back is material to take away, its mirror material to add, and a cell
that holds both and is neither (the rest of a revolved body's inside,
closed by a target that runs all the way round) is left out. No point is
classified, which an imported face's tolerance would blur, and the point
on a piece is the kernel's own (`BOPTools_AlgoTools3D::PointInFace`): a
parameter box misses a shelled box's thin rim. The body is fused with the one set
and cut by the other (`topo::BooleanNamed`, under the edit's one deadline).
A neighbour and the strip the fuse adds to it lie on one surface; they are
merged back into one face across the replaced face's old edges only, and
where a target crossed the face (a tilt) the half the fuse added and the
half the cut uncovered are merged across the line it crossed on
(`ShapeUpgrade_UnifySameDomain` through the boolean's refine hook, every
edge and vertex of a face with no such edge kept, so two coplanar faces an
import carries side by side stay two, and a face moved flush with a plateau
beside it stays its own face). A merge the kernel returns invalid is
dropped and the strips stay, untidy and not wrong (a ball knob's bore).

The new face is `<replaced>;M<id>`, each neighbour `<name>;M<id>`, and the
edge where a neighbour meets the new face `<name>;G<id>`, as a builder's
history names an edge a face generates.
Checks: every untouched face keeps its name (one the change cuts is refused
naming it); the target is there (a target the extended neighbours do not
reach is refused naming them: a floor raised past the top of the wall
beside it); the bbox grows by at most the diagonal. The volume may go either
way, or not move at all (a tilt about the face's middle). The target slot
(`###slot` `ReplaceFaceTarget`) takes a face in the viewport, or a datum
plane's or a sketch's row in the tree; there is no numeric default.

## Snap hook

A **SnapHook** (`SnapHookFeature`, `src/core/features/SnapHookFeature.{h,cpp}`)
is a cantilever snap hook fused onto a flat face of a body: a beam standing
on the face at `at_mm`, a nose at its end pointing `toward`. The hook bends
AWAY from `toward`, by the nose's depth, as the nose rides over a catch. It
is the first feature that knows a part of the model is meant to bend.

```
{"type": "SnapHook", "face": {feature_id, element}, "toward": [x, y, z],
 "at_mm"?: [x, y, z], "length_mm"? | "catch_thickness_mm"?,
 "thickness_mm"? , "undercut_mm"?, "tip_thickness_mm"?, "width_mm"?,
 "lip_mm"?, "root_radius_mm"?, "insertion_deg"?, "retention_deg"?,
 "design_factor"?, "friction"?}          (every size with _expr)
```

### What it derives

A size is a value, or left out to be derived from what the hook acts on. A
size that cannot be derived is refused, naming what to give
(`SnapHookFeature::MakePlan`, which the RPC and the tool both go through).

| size | when left out |
|---|---|
| `at_mm` | the face's centroid |
| `length_mm` (root to catch) | `catch_thickness_mm`, what the hook passes through, plus the print's gap a side at that size; with neither, refused |
| `thickness_mm`, `undercut_mm` | give ONE: the other is what puts the root at the permissible strain. A derived thickness is rounded DOWN to whole wall lines (`line_width_mm`), or whole layers (`layer_height_mm`) when the thickness lies up the print direction, since a printed beam is a whole number of either. With neither, refused |
| `tip_thickness_mm` | the root's (a straight beam); less tapers the back, the nose's side staying straight |
| `width_mm` | half the length |
| `lip_mm` (the nose's length past the catch) | twice the undercut |
| `root_radius_mm` | half the thickness |
| `insertion_deg` (the ramp, from the beam's axis) | 30 |
| `retention_deg` (the catch face) | 90, which holds for good; less lets go under a pull |
| `design_factor` | 1 over a strain the profile measured, 2 over a data sheet's |
| `friction` | 0.3, said to be assumed |

A hook with its length, thickness and undercut all given builds on any
part. Anything derived from the strain or the gap needs the part's print
process, and is refused naming `set_print_process` without one.

### The permissible strain

It is the print's, and it goes by how the hook lies to the part's print
direction (`flex_plane` in the report):

- `in_layer`: the hook's width is up the print direction, so its thickness
  is wall lines. The profile's `snap_strain_in_layer_pct`.
- `across_layers`: its thickness is up the print direction, so it is
  layers. The profile's `snap_strain_across_layers_pct`.
- `upright`: the beam stands up the print direction and its root's bending
  stress pulls the layers apart. No coupon measures that as a limit.

Where the profile states the number ([the snap
coupon](../tolerances/README.md#the-snap-coupon)), that is the limit as it
is (`limit_from: profile`). Otherwise it is the material's
`yield_strain_pct` over 2 (`limit_from: material`), and `limit_source`
says it was not measured on a print. A material with neither (TPU) is
refused. The material is the print process's, not the body's: a body's
material is stamped after regeneration and is not an input of it.

The hook is rebuilt when any of it changes: the print process, the print
direction, and the profile's line, layer and snap strains, which
`printfit::Fingerprint` leaves out and `Document` adds to this feature's
hash alone.

### The root strain

`snaphook::RootStrain`, percent, for a nose bent `y` at `L` from the root
of a beam `t` thick with a fillet `r`:

```
nominal = 1.5 t y / (L² · taper)
root    = Kt · 1.5 t y (L − r) / ((L − r/2)³ · taper),   Kt = 1 + 0.13 (t/r)^0.9
```

- **The concentration is measured, not quoted.** `Kt` is fitted to static
  studies of filleted cantilevers on this solver, at `r/t` from 1/8 to 2
  and beams 5 and 10 thicknesses long: 1.83, 1.48, 1.26, 1.13 and 1.07,
  over the bending strain where the fillet meets the beam. The fit is
  within 4 % of all ten.
- **The fillet stiffens the beam.** The same studies' deflections are those
  of a beam about half a radius shorter than drawn, hence `L − r/2`.
- **`taper`** is `snaphook::TaperFactor`: how much further a tapered beam's
  tip moves than a straight one's, `3 ∫ (1−s)² / (1−as)³`, in closed form.
- **It is an upper bound.** It leaves out what the root's own give and
  shear add to the deflection, which a study includes: a study of the hook
  reads the same or up to a quarter less, more on a short beam. On the
  hook `tests/snap_hook_smoke.py` builds it is 1.10 times the study's.

A hook whose sizes are all given and whose root is over the limit still
builds, with a warning that names both numbers.

### The report

`add_feature` and `modify_feature` answer with `report`, and `get_state`
carries it on the feature: every size as built and which were `derived`;
`nominal_strain_pct`, `concentration`, `root_strain_pct`; with a print,
`flex_plane`, `limit_pct`, `limit_from`, `limit_source`, `design_factor`,
`permissible_strain_pct` and `within_limit`; `deflection_force_n` (the
force across the beam at the undercut, at the material's initial modulus,
so an upper bound near yield), `insertion_force_n` and `removal_force_n`
along it, `W = P (μ + tan α) / (1 − μ tan α)` on the ramp and the catch
face (null where the catch locks), with `friction` and `friction_from`;
`tip_slope_deg`, `elastica_deflection_mm` and `linear_overstates_pct`: what
the load linear theory gives for the undercut really does to the tip, from
the elastica of the same beam (`snaphook::LargeDeflection`, checked against
Bisshopp and Drucker's table), which says how far the hook is from where
the formula holds.

### Its faces

`<id>/root_fillet_front` (the nose's side, the one the bend stretches),
`/root_fillet_back`, `/catch`, `/land` (the nose's flat), `/ramp`, `/tip`,
`/flank_front`, `/flank_back`, `/flank_left`, `/flank_right`: named by what
they are, so a study or a generator finds the root by name and an edit of
the hook keeps them ([toponaming](toponaming.md)).

### Refusals

A curved face; `at_mm` more than 0.01 mm off the face's plane; `toward`
more than half a degree out of it (within those, each is taken onto the
plane, so a face square to no world axis takes values typed to a few
figures, and the refusal prints the plane in full); no length
and no catch; neither thickness nor undercut; a derived size without a
print process, or with a profile that states no line width or layer; a
material with no yield strain; a tip thicker than the root; an undercut
not under the tip's thickness; a lip under the undercut, or shorter than
its ramp and catch face need; a ramp at 90° or a catch face over it; a
design factor under 1; a root whose footprint with its fillets leaves the
face; an unknown key. Each is refused before the feature is added
(`WhyRefusedOn`), so the document is unchanged.

Tests: `tests/test_snap_hook.cpp` (the arithmetic; the body, its volume and
its names; what each default follows; every refusal; the round trip),
`tests/snap_hook_smoke.py` (the RPC, and the feature against a study of
the hook it built), the GUI suite's `snap_hook/*` and `defaults/snap_hook`,
golden `v238-snap-hook`.

### The tool

*Snap hook* on the model toolbar (`###tb_snap_hook`, `part.snap_hook`)
takes the selected flat face, or waits for one to be picked
(`PickSlot::SnapHookFace`). The hook stands at the face's middle with its
nose along the face; a ring round its root turns the nose
([viewport handles](../ui/viewport-handles.md)), and *At the face's middle*
unticked gives the point its fields. Each size left at 0 shows what it was
derived to, and under them the window says what the report says: the root
strain against what is allowed, whether that limit is the print profile's
or a data sheet's that no print confirmed, how the hook lies to the print
direction, the push in and the pull out, and the tip's slope
(`DrawSnapHookRows`, `src/ui/FeatureEditor.cpp`).

`check_print`'s [flex](../tolerances/README.md#flex) item reads a hook as
a member that bends, and fails one whose root's bending stress pulls its
layers apart.

The exact contact checks read its nose through another part as what the
hook bends out of the way of, not a clash
([a snap hook's nose](../inspect/README.md#a-snap-hooks-nose)).

Not built: a catch given as a face of the mating part (a part's feature
cannot name another part's face).

## Cradle

A **Cradle** cuts a holder shaped to a scan out of a block: the block less
the scan grown by a clearance and swept along the direction the object is
lowered in, so it lifts in and out (`src/core/features/CradleFeature.{h,cpp}`,
the pocket in `src/core/mesh/Field.{h,cpp}`). Where a 2.5-D part will do --
a stand, an outline-shaped pocket, a rim -- the scan's outline drawn into a
sketch and offset by the clearance is the parametric route
([a section into a sketch](../sketching/README.md#a-section-into-a-sketch));
to redraw the made part itself, its section traced as the lines and arcs it
is made of ([tracing a section](../sketching/README.md#tracing-a-section)),
with the relations and round sizes the scan supports accepted onto it
([relations the scan supports](../sketching/README.md#relations-the-scan-supports)).

`Cradle {target_id, tool_id, clearance_mm?, direction?, sweep?,
resolution_mm?}`:

- `target_id` is the block (a B-Rep or a closed mesh body), `tool_id` the
  scan: a mesh body, open or closed, or a B-Rep, tessellated at a thousandth
  of its own diagonal or half a cell, whichever is finer.
- `clearance_mm` is the gap a side between the scan and the pocket wall.
  Unset, it is the part's print process's **gap** a side
  ([printed parts](../tolerances/README.md#printed-parts)): what keeps two
  surfaces from closing on each other once printed (PETG 0.3, PLA 0.25).
  With neither it is refused, naming `set_print_process` and
  `clearance_mm`: a literal would be wrong for any real printer.
- `direction` is the way the object moves INTO the cradle, `[0, 0, -1]`
  (world down) unless set; any non-zero vector.
- `sweep: false` keeps the undercuts, for a snap-in grip.
- `resolution_mm` is the grid's cell, half the clearance unless set.

The block becomes a **mesh body** (the same body: its producer, name and
material; its one element `<cradle id>/mesh`); the scan stays. The reply's
`report` gives `clearance_mm` and `clearance_from`, `resolution_mm`, the
`deviation_mm` that implies (half the cell's diagonal, plus a B-Rep scan's
tessellation), the cells and the result's triangles.

**How the pocket is built.** In a distance field, and only the last step
is a mesh boolean (manifold):

1. a grid whose z points against `direction` covers the block the scan can
   reach: the scan's box grown by the clearance and two cells, and with the
   sweep on up through the block's top, cut to the block's box and two
   cells past it, so the caps the level set closes the pocket with lie
   outside the block;
2. at each node, the distance to the scan by `MeshBvh` within a band (the
   clearance and two cells), its sign from the generalised winding number,
   which an open scan (no bottom) still answers. On a closed scan the sign
   carries down a column between two nodes both past the band, which cannot
   have crossed the surface; an open one asks at every node;
3. the sweep is a running minimum up each column, f_swept(p) = min over
   t >= 0 of f(p + t·dir), exact at the nodes because the grid is aligned
   with `direction`;
4. manifold's `LevelSet` contours `clearance - f`, trilinearly sampled, on
   one thread (slabs of it in parallel measured slower, below);
5. manifold subtracts the pocket from the block, which must be closed.

Why a field: the clearance is an iso-level and the sweep a running
minimum, both trivial there, where on a mesh an offset is a Minkowski sum
that on non-convex input "scales with the product of face counts"
(manifold's own source). A field also takes an open or dirty scan, which a
mesh boolean refuses (manifold: `NotManifold`); the subtraction, which must
be exact and watertight, is the one step left to manifold.

The field runs under `parallel::For`; manifold itself is built serial. A
Cradle is a heavy feature
([long operations](../ui/long-operations.md#heavy-features)): it builds as
a `feature` job, reports its progress, and is cancelled from the field's
rows, the level set's samples and between the steps.

### What a cradle costs

Measured on the figure fixture (`tests/test_mesh_cradle.cpp`, hidden
cases `[mesh-cost-cradle-field]` and `[mesh-cost-cradle-feature]`), on the
development machine:

| piece | measured | law (`CradleFeature.cpp`) |
|---|---|---|
| the field (distance, sign, sweep) | 0.68 s wall for 7.5M nodes on 22 threads | 2 µs of CPU a node, shared by the workers |
| `LevelSet`, one thread | 4.6 s at 7.5M nodes, 26 s at 30M | 0.9 µs a node |
| the scan's tree, the subtraction | 1.5 s for a 0.3 mm pocket's 785k triangles | 2.4 µs a triangle of scan, block and pocket (two a cell of the scan's surface) |

The field is cheap because the sign carries down a column on a closed
scan; the level set is nearly all of it. Running the level set in slabs on
every core was measured and dropped: six slabs took 6.1 s against one's
4.5 s at 7.5M nodes, 3.3 s of it the union of the seams.

**The budget** a Cradle is refused past is the patient wait an import is
held to, `interchange::kPatientImportSeconds` (60 s), and 2 GB for the
level set's voxels, which manifold pads to a power of two on each axis
(`mesh::PocketBytes` counts them exactly). On a 100 mm scan the memory
binds first: the figure's stand at PLA's 0.25 mm clearance asks for a
0.125 mm cell, is coarsened to 0.185 mm (30M cells, a deviation of
0.16 mm), and builds in 31 s at 300k triangles and 33 s at 2M, the process
peaking at 2.1 GB. Past the budget:

- a stated `resolution_mm` is refused, naming the coarsest cell that fits;
- the default cell is coarsened in 5% steps until it fits, and refused once
  that would be coarser than the clearance;
- a scan whose triangles alone are past it is refused naming the count to
  decimate to (MeshLab's Quadric Edge Collapse Decimation, Blender's
  Decimate modifier); a smaller block also shrinks the grid.

The cost check (`[slow]`) holds a 300k-triangle stand at its default
resolution to the law's own estimate in CPU time, and fails against a 5 µs
spin planted in the level set's samples.

### After a cradle

Once a body is a mesh, a B-Rep feature on it is refused, naming the feature
that made it one (`Body::meshSince`, read by `MeshBodyRefusal`): "Fillet
needs a B-Rep, and body 'Blank' is a mesh (… triangles) since Cradle
'Holder': move this before it". So a holder is finished in that order: the
B-Rep work first (fillets, chamfers, bosses), then the cradle, then any
[mesh boolean](#mesh-booleans) for screw holes and slots.

### Mesh booleans

A `Boolean` with a mesh operand runs on triangles through manifold
(`BooleanFeature::ExecuteMesh`): both operands must be closed. An open one
is refused naming its boundary loops and the longest, and pointing at
MeshLab, Blender or the scanning app to close it, or at a Cradle, which
takes an open scan. A B-Rep operand is tessellated at a thousandth of its
diagonal, which the reply's `report` states (`target_deflection_mm`,
`tool_deflection_mm`). The result is a new mesh body, as a B-Rep boolean
makes a new body.

How the cradle is checked: `tests/test_mesh_cradle.cpp` on a sphere of
radius 20 in a block, by what it is for -- the pocket wall at r + c within
the reported deviation, the swept opening 2(r + c) wide above the equator
and the unswept one closing over it, the result `Closed()`, and the sphere
lowered in along -Z clashing with nothing only when swept -- and on the
cut figure, an open scan that cradles where a mesh Boolean refuses it by
name; the clearance from the print process and its refusal without one,
each bad input refused naming what is accepted, the budget's refusal
naming the resolution that fits, a mesh Boolean putting a B-Rep screw hole
into a cradle; the goldens `v211-cradle` and `v211-mesh-boolean`;
`refused_calls_smoke.py` (a refused Cradle changes nothing); the GUI tests
`cradle/a_block_cut_to_a_ball_off_the_frame` (the toolbar's defaults, one
undo step, built as a job, undone) and `defaults/cradle`.

### Swept volumes

A `SweptVolume` is the other feature built from a level set: the space an
assembly's moving parts pass through over its motion studies, as one mesh
body of the part, with a clearance, a derived resolution, the same memory
bound and a stated deviation. It is a reference body by default; with
`reference: false` it is matter a [mesh boolean](#mesh-booleans) can cut
with. What it reads, the frame it lands in and when the motion is taken:
[swept volumes](../assemblies/README.md#swept-volumes).

## Fitting a primitive to a mesh

`fit_primitive {feature_id, point_mm, kind?, tolerance_mm?, clip_sigma?,
side?, radius_mm?, axis?, axis_tolerance_deg?, within?, part?}`
(`src/core/MeshFit.{h,cpp}`, the region in `src/core/mesh/Grow.cpp`, the
fit in `src/core/mesh/Fit.cpp`) fits a plane, cylinder, cone, sphere or
[torus](#a-torus) to the triangles round a point on the bodies feature `feature_id` made: a
scan's mesh body, or a B-Rep's tessellation (a thousandth of its
diagonal). It changes nothing; it is what the [datums](#datums-on-a-scan)
below refit, and what the Fit tool previews.

1. The point picks the nearest triangle of the nearest body; a point
   farther than a fiftieth of the bodies' diagonal from every triangle is
   refused as a mistake in the coordinates.
2. **The tolerance** a vertex may stand off the surface is the scan's own
   noise unless `tolerance_mm` is given (`mesh::ScanTolerance`): over the
   mesh, how far the far corner of the triangle across each edge stands
   off a triangle's plane, at the median, times 3 × 1.4826 (a robust three
   sigma), leaving out creases (an edge turning past a pentagon's 72°: a
   feature, not noise) and edges flat to four quanta of the file's
   precision (a CAD export's flats, which would put its curved facets'
   bend below the median), never less than those four quanta. On a scan
   with ±0.05 mm of noise that is about 0.18 mm; on a clean CAD export it
   is the facets' own bend.
3. **The region stops at the edge** (`mesh::GrowFrom`). Where a face
   rounds into its neighbour, the first degrees of the round lie within
   the tolerance of the face and face its way, and all of them stand to
   one side of it: a region grown by distance alone leans the fit toward
   them. So:
   - a disk of rings round the seed, grown until a curved kind's
     curvature stands above the noise (the disk's best plane misses a
     vertex by three tolerances), is fitted robustly;
   - **the normal band** is the scan's own: the disk's triangles' median
     tilt from that fit, times 3 × 1.4826, never less than the tilt the
     tolerance gives a triangle of the mesh's median edge
     (atan(tolerance / edge)). A triangle so thin that the file's
     precision cannot fix its normal that closely is allowed what the
     precision gives its least height;
   - the region grows across edges, taking a triangle when every corner
     lies within the tolerance of the surface, its normal is inside the
     band, and it faces the seed's side. It is **regrown from the seed**
     under each new fit, each regrowth capped at three times the
     triangles of the one before, so a model that is wrong early is
     refitted before it can take a neighbour, until two regrowths in a
     row stop short of their cap;
   - **the rim is peeled**: the region's outer ring of triangles is
     removed, ring by ring, while that ring's median tilt from the fit is
     more than twice the region's own (and more than what the file's
     precision tilts a triangle of the median edge, so a clean export's
     flats are not peeled for leaning by nothing), never below half the
     region's area; then it is fitted again. The band is not changed by
     this: it is after the growth.
4. **The fit is robust** (`mesh::FitRobust`, RANSAC): hypotheses are drawn
   from the region's triangles, each its centre and unit normal -- a plane
   from three, a sphere from two normal lines' closest approach, a
   cylinder from two normals (their cross product is the axis), a cone
   from three tangent planes (their meeting point is the apex), a torus as
   [below](#a-torus) -- and
   scored by the vertices within the tolerance; a tie goes to the one the
   triangles' normals agree with (a box's face beats the diagonal plane
   through the same four corners). Only a surface through the seed
   triangle's centre is taken. The best is refitted by least squares over
   its inliers until they stop changing. The samples come from splitmix64
   seeded with the points' own bits, so the same triangles give the same
   surface to the bit on every regeneration and every platform.
5. **The used points are the surface's** (the clip): vertices of the
   region past `clip_sigma` sigma of the residuals are left out and the
   fit made by least squares over the rest (`mesh::FitLeastSquares`),
   until the set stops changing (at most 20 rounds). The sigma is the
   robust one over every vertex of the region (1.4826 × the median
   absolute residual), not the RMS of what the last cut kept: that one
   shrinks with every cut, and a one-sigma clip would eat the region.
   `clip_sigma` is `3` by default and takes `1`, `2`, `3` or `"all"` (no
   clip: the robust fit as it is); anything else is refused, naming
   them. `mesh::FitTriangles` runs the robust fit and this on a set of
   triangles given rather than grown.
6. A curved kind whose region is flat to the tolerance is refused, naming
   the plane: the radius it gave would be the noise's.
7. **What one surface does not explain is said**
   ([two surfaces](#two-surfaces)): a plane or cylinder region that is two
   surfaces is refused naming both, and a plane along the crown of a round
   naming the round.

`kind` is `plane | cylinder | cone | sphere | torus | auto`; any other is
refused, naming them. `auto` grows each and keeps the one covering the
most area, or a simpler one (plane, sphere, cylinder, cone, torus, in that
order) covering at least 95% as much (`meshfit::kAutoShare`) -- a cone
fits a cylinder's triangles as well as the cylinder does, with a half
angle of nearly nothing, and a torus a sphere's with a core of nothing, so
the torus is taken only where nothing simpler covers nearly as much -- and
the reply's `tried` lists each with its area or why it failed.

**The reply**: a plane's `origin_mm`, `normal` (the way the triangles
face) and `extent_mm` (the used points' spans along their two principal
directions, the longer first); a cylinder's `origin_mm` on the axis,
`axis` (its largest component positive: a cylinder's axis has no sense of
its own, and a refit must not flip it), `radius_mm`, `length_mm` and
`arc_deg` (the used points' span along and about the axis); a cone's
`apex_mm`, `axis` (from the apex into the cone) and `half_angle_deg`; a
sphere's `centre_mm`, `radius_mm` and `arc_deg` (the cap the used points
span, seen from the centre); a torus's `centre_mm`, `axis` (largest
component positive, as a cylinder's), `major_radius_mm` (its core
circle's), `minor_radius_mm` (the tube's) and `concave` (the triangles
face the core circle: a round at a boss's foot, not a ring). A cylinder and a sphere also carry
`diameter_min_mm` and `diameter_max_mm`: the fitted size moved to the
lowest and the highest radial residual of the used points, the sizes a
caliper could read. Then two populations: `rms_mm` and `max_mm` over every
vertex of the region, and `sigma_mm` (RMS), `form_mm` (peak to peak) and
`used` (count) over the points the clip kept, with `clip_sigma` -- both,
because a sigma taken over what a cut kept is smaller than the noise.
`warnings` says when a cylinder or sphere covers under 60° of arc
(`meshfit::kPartialArcDeg`): a partial arc is where a radius is least
certain. And `tolerance_mm`, `triangles`, `area_mm2`, `body`,
`seed_distance_mm`, and with hints `seeds_tried`.

### A torus

A round turned about an axis is a torus: a fillet round a boss's foot, the
corner where a round along an edge turns round a rounded corner, a ring.
Every normal of a torus meets its core circle a tube's radius in, and its
axis. So its hypotheses are not drawn from minimal samples
(`mesh::FitRobust`, `TorusHypotheses` in `src/core/mesh/Fit.cpp`):

- **one per tube radius**, on a log scale (steps of 12%) from the
  tolerance to twice the points' span, either sign -- a convex tube and a
  concave round: the region's oriented samples moved along their normals by
  it lie on the core circle when it is right, and a plane and a circle
  through the moved points (twice more through those within three times
  their median distance of it) give the axis, the centre and the core's
  radius; the tube's is then the points' median distance from that circle;
- **the axis the normal lines meet** (`TorusFromNormals`): least squares
  over every normal line, a line's moment eliminated, and the circle the
  points make in the half-plane through it;
- **the osculating fan**, for the first disk a region grows from, too small
  for its third order: the curvatures and their directions, read from how
  the normals turn across it (on a circle a normal's lean is exactly its
  distance along over the radius, where a parabola through the heights
  reads an arc's curvature high), fix a torus up to the tilt of its axis in
  the plane of the normal and the tube's direction; eleven tilts, 15° apart,
  either curvature taken as the tube's;
- **the fit the region was regrown under** (`FitRobust`'s `also`): on a
  fine scan a facet's normal is too noisy for the first two once the region
  is wider than the fan's disk.

Each is scored as the other kinds' are, the six best refined by least
squares over the points they keep and scored again, and the best refined
on its seven numbers (centre, axis, the two radii) as every kind's is.
`concave` is which way the seed's triangle faces the fit.

**The rim of a round.** A round is narrow, so the faces it is tangent to
are a large share of what it first grows over: their first millimetre lies
within the tolerance of it and inside the normal band of a noisy scan, and
the fit leans to them (a 3 mm round between two faces read 3.4 after one
peel). A torus's rim is peeled again under each fit made without the last
rim, until no ring leans, and a ring is peeled also while its triangles
*lag* behind the normal as it turns round the tube away from the region's
middle, on average, by more than an eighth of the region's own tilt: a
tangent face's strip keeps its normal where the round's goes on turning,
where noise lags as often one way as the other.

**Hints**: `side` (`outside` a ring, `inside` a concave round) and `axis`
apply; `radius_mm` is refused (a torus has two radii). A torus region is
not split as [two surfaces](#two-surfaces) are, but it is what two
cylinders side by side are judged against: where the two halves' axes lean
apart by more than a degree (`mesh::kBentDeg`; a step's agree to a tenth),
a torus over the region -- started also from the core those two axes are
tangents of -- is the one smooth surface, and a bent tube read as two
cylinders is not refused as two. A plane on the crown of a round names
whichever round auto would take there: a cylinder, a sphere or a torus.

How it is checked (`tests/test_mesh_fit_scan.cpp`, tilted off the axes, ±0.05
mm of noise along the normal): a scanned ring of core 20 and tube 5 at a
0.5 mm grid: 19.9999 and 4.9996, its axis 0.001° and its centre 0.0004 mm
off, convex, the whole ring grown; `auto` takes it. A concave round of 3
mm at the foot of an R8 boss on a plate (core 11): 10.996 and 2.993, axis
0.01° and centre 0.006 mm off, `concave`, 92% of the round's area and none
of the faces either side past the noise; `auto` takes it, the plate a
plane and the boss its R8 cylinder; a plane asked of the round is refused
naming the torus at the scan's tolerance and at 0.6 mm, never "two
planes". The stepped bore under `auto` at 0.6 mm is still refused as two
cylinders, and the post's side is its cylinder with the torus tried.

### Two surfaces

A tolerance wide enough to take a step, a lip or two faces a few tenths
apart grows one region over both, and one fit over them is neither: a
bore stepping from R4.68 to R5.18 fits R4.93 to 0.25 mm, inside a
0.6 mm tolerance. So the region is judged (`mesh::SplitTwo`,
`src/core/mesh/Split.{h,cpp}`, run by `GrowFrom`; `GrowOptions::judge`,
which `align_import`'s floor turns off):

- **When**: a plane or cylinder whose `rms_mm` over the region is past a
  third of the scan's own noise tolerance (`mesh::kSplitAbove`; that
  tolerance is about six sigma of a vertex's noise, so this is twice the
  noise's sigma) -- the scan's, not a `tolerance_mm` given wider, which
  is what lets the region take both. A region the noise explains costs
  nothing more.
- **The split**: up to 4,096 of the region's vertices are put in two by
  distance to two surfaces of the kind, from several starts (the
  residual's sign, and the region cut across at its quartiles: along the
  axis, or along both of a plane's principal directions), each refitted
  and the points reassigned to the nearer until nothing moves; the start
  with the least squared distance is kept, and each surface refitted over
  its own points within three robust sigma (a shoulder's vertices belong
  to neither).
- **Kept only if** each holds at least 15% of the vertices
  (`kSplitShare`), they stand more than four times the larger one's
  robust sigma apart (`kSplitApart`; the median distance of each's points
  from the other), and one smooth surface does not explain the region
  within 1.5 times as well (`kSplitSmooth`): for planes a quadric of the
  height over the fitted plane, for cylinders a radius varying evenly
  along the axis (a line in the distance along it). A crowned plate and a
  taper pass the first two and fail the third.
- **Then refused, naming both**, the sentence a `from_fit` datum fails
  with too: "two cylinders here: R4.68 mm and R5.18 mm, stepping at 12.4
  mm along the axis [0.2326, 0.9315, -0.2796] from [-3.996, 5.999, 2.506];
  click one, or give radius_mm" (the step where the fewest points of
  either stand on the wrong side of a cut along the axis, measured from
  the region's end, on the axis the two agree on -- the one fit across
  both leans 0.85° on that bore; "side by side" when no such cut exists),
  or "two planes here: 0.30 mm apart and 0.002 deg to each other, through
  [..] and [..]; click one, or give within (a box round the one you
  mean)" (`axis` for two planes more than a degree apart).
- **A hint that meets one of them alone** (`side`, `radius_mm`, `axis`)
  says which was meant: that one's triangles are fitted (`FitTriangles`),
  and the fit is its. `within` needs no split: it keeps the region to one.
- **Under `auto`** a kind refused as two surfaces stops auto taking a
  more general kind over the same triangles (a cone fits a stepped bore
  as well as anything does).

**A plane on a crown.** A plane whose normals turn more than 10° across
its region (`kCrownSpreadDeg`, read from the quadric through its
vertices, so a scan's noisy facets do not count), or that covers under
15% of its own bounding rectangle (`kCrownCover`) while its rms is past
the noise as above, is a strip along the top of a round, the width the
tolerance lets a plane reach across it. It is refused naming what fits
there, grown from the same seed: "the plane fitted here is a strip along
the crown of a round: its normals turn 22.7 deg across it (a flat's stay
within 10); a cylinder fits there: R12 mm, axis [..] through [..] -- fit
kind cylinder" (or a sphere, or neither, with why). Under `auto` the plane
candidate fails with that and the round is taken. The second test needs
the bow as well because a washer's face is a flat ring that covers less
than that of its square.

How it is checked (`tests/test_mesh_fit_scan.cpp`, the fixtures tilted
off the axes): a bore of R4.68 for 12.4 mm and R5.18 after, ±0.05 mm of
noise, the step joined by the row of triangles across it: at the scan's
own tolerance a click fits the cylinder clicked (R4.68); at 0.6 mm it is
refused naming both, the radii within 0.01 mm and the step within 0.2 mm
of the generated ones (apart 13 times their scatter, the even radius 4.5
times the two cylinders' rms), and `radius_mm [5, 5.4]` fits R5.18; a 40
x 30 plate with a 0.3 mm step: refused, 0.297 mm apart, each plane
through its own part (apart 7.8 times, the quadric 2.7); a bore tapering
0.4 mm over 25 and a plate crowned 0.4 mm over 40 (its normals turning
4.6°) are examined and not split -- both pass the share and the
apartness (4.5 and 8 times their scatter) and fail only the smooth
surface, which explains them better than the two do (0.64 and 0.69 of
their rms); a plane
asked of the post's side is refused naming its R12 cylinder, its top
still a plane. `tests/test_datum_from_fit.cpp`: a from_fit DatumAxis on
the stepped bore fails with the sentence. `refused_calls_smoke.py`: a
stepped shaft's two cylinders (as a cylinder and under auto), the 0.3 mm
step on its top and a plane on its side, each refused changing nothing.

### Hints

Near a rim the nearest surface to a point is often the wrong one: the
outside of a cup for its inside, a plating thickness away. All optional:

- `side`: `inside` (a bore, a socket: the triangles face the axis or the
  centre) or `outside` (a boss, a ball), for a curved kind;
- `radius_mm: [min, max]`, for a cylinder or a sphere;
- `axis: [x, y, z]` with `axis_tolerance_deg` (both or neither, the
  tolerance above 0 and at most 90): a plane's normal, a cylinder's or a
  cone's axis, either sense;
- `within: {min_mm, max_mm}`: a box the region stays in (every corner of
  every triangle, the disk's too); the point must be inside it.

A hypothesis outside a hint is not drawn (`FitRobust`'s `admit`); the
least squares that refines the best is not held to it, so a fit that ends
outside one comes back as the surface has it and is refused saying which
("the cylinder fitted here has radius 12 mm, outside radius_mm [20, 30]").
With any hint, the triangles within the pick's own reach (a fiftieth of
the diagonal) of the point are tried as seeds, nearest first, one a
surface -- a triangle turned less than a crease from one already tried, or
in a region already grown, is the same surface -- at most eight
(`meshfit::kMostSeeds`); the reply's `seeds_tried` says how many. Under
`auto`, only the kinds every hint applies to are tried; a hint the given
kind cannot take (`side` on a plane, `radius_mm` on a plane or a cone,
`axis` on a sphere) is refused before anything is read. A datum stores its
hints and `clip_sigma` in its `fit`, so a refit is steered and clipped the
same way.

**How well it fits** (`tests/test_mesh_fit_scan.cpp`; every fixture
tilted off the axes and every number checked against its generator's):

- a turned post scanned at 60k triangles with ±0.05 mm of noise along the
  normal and a 1.5 mm lump on its side: the cylinder's radius 12.002
  against 12, its axis 0.001° and 0.005 mm off the generated one; the
  cone's half angle 33.690° against 33.690°, its apex 0.002 mm off; the
  top all but a few of its own triangles (the smallest round the pole
  lean past the band) and nothing of the cone; a noisy sphere's radius
  39.9999 against 40. Least squares over the side with the lump in it puts
  the axis 0.059 mm off; the robust fit 0.008 mm. Clipped at 3, 2 and 1
  sigma the cylinder keeps 99%, 98% and 73% of its vertices, the radius
  within 0.002 mm each time;
- **the edge**: a block with 0.5 mm rounds on every edge, ±0.05 mm of
  noise, its face clicked 2 mm from an edge: the plane 0.0006° and
  0.002 mm off the generated face; the growth by distance alone, on the
  same mesh and click, 0.006° and 0.007 mm;
- **structured outliers**: the post's side given 30% of the base beside
  it: radius 12.002, axis 0.006 mm off; 140° of a cylinder's arc: radius
  12.001, `arc_deg` 140.1; 12° of an R150 bore: radius 150.04 and the
  partial-arc warning;
- **hints** (`tests/test_datum_from_fit.cpp`): a cup clicked on its rim
  between walls 1.2 mm apart fits the 13.8 mm bore with `side: inside` and
  the 15 mm outside with `outside` (to 0.0002 mm), a radius or axis it
  cannot meet refused naming it.

**What it costs** (one thread): a region is linear in its triangles, the
fits capped at 65,536 points and the hypotheses scored on 4,096. A noisy
sphere grown whole takes 12 ms at 10k triangles, 0.24 s at 300k and 1.3 s
at 2M (hidden `[fit-cost]`); against the growth by distance alone that
came before the band, the peel and the clip, measured in the same run
(`[slow]`, CPU time, held to twice): 1.2 times at 300k and at 2M. Where
the [split](#two-surfaces) runs, a stepped bore of 240k triangles grown
over both its cylinders and refused: 1.3 times. A scanned ring grown
whole as a torus takes 0.11 s at 10k triangles, 0.37 s at 160k and 1.0 s
at 1M, and `auto` there (every kind grown) 0.27, 1.0 and 3.0 s. The
noise tolerance is a stride through at most 200,000 edges, under 20 ms at
any size. A datum refits this on every regeneration that reaches it.

### Datums on a scan

A scan has no faces to sketch on, mate to or measure from, so it takes part
through datums fitted to it. A `DatumPlane` or `DatumAxis` of `kind:
"from_fit"` stores `fit {body_id, point_mm, kind, tolerance_mm?,
clip_sigma?, side?, radius_mm?, axis?, axis_tolerance_deg?, within?}` --
the feature whose body it fits, the seed point, the kind, and the
tolerance, the clip and the [hints](#hints) where they were given (only
those are written) -- and refits on every regeneration, so the datum follows a
re-scan: replace the import's file with a new scan standing in the same
place (aligned the same way) and the datum moves onto it.

- A DatumPlane fits a `plane`: its origin is the seed projected onto it,
  its normal the way the triangles face, its in-plane X the world's X laid
  into it (the world's Y when the normal is near X).
- A DatumAxis fits a `cylinder` (origin the axis point nearest the seed,
  sense with its largest component positive), a `cone` (origin the
  apex, from the apex into the cone) or a `torus` (origin its centre,
  sense as a cylinder's).
- The kind is stored, never `auto`, so a re-scan cannot turn a datum into
  another kind; a kind the datum does not fit is refused on load, naming
  the ones it does, and so is a hint its kind cannot take or a
  `clip_sigma` other than 1, 2, 3 or `"all"`. A sphere makes no datum (it has no plane or axis);
  `fit_primitive` reports it.
- The seed is a world point. A scan moved after its datums were fitted
  (a new `align_import`) leaves the seed where it was; one now off the
  surface fails the datum with the distance, never a fit somewhere else.
  So a re-scan read standing anywhere is laid back by a best fit onto the
  scan it replaces (kept as a second import) or onto the model made from it
  ([laying a scan onto a body](../interchange/README.md#laying-a-scan-onto-a-body)),
  and its datums refit where they were.
- The model built on the datums is checked against the scan it came from
  by `compare_scan` and the Compare to scan tool: a signed distance from
  every scan vertex, the share within the scan's noise, and the places past
  it on the body's faces
  ([how far a body is from a scan](../inspect/README.md#how-far-a-body-is-from-a-scan)).
- A datum that cannot fit -- its body gone, the seed off the surface, a
  curved kind on a flat -- fails with the reason, and its output is the
  default, never the last good one ([the datum
  contract](#regeneration)). `get_state` and the editor show what the
  last regeneration fitted (`FitReport`).
- Datums execute on a baked open too ([baked
  geometry](../versioning/README.md#baked-geometry)), so a from_fit datum
  refits there: one grow and fit over the triangles round its point.

Through them: a **sketch** on a fitted plane (`plane_ref` the datum, as
on any datum plane); a **mate** anchored to one (`add_mate` connector
`{occurrence, frame: <datum id or name>}`, `src/core/DatumFrame.{h,cpp}`:
a DatumPlane's frame is its origin, X and normal as Z; a DatumAxis's its
origin and direction as Z with X the world's X laid square to it -- an
axis fixes no turn about itself, so a mate that needs one takes the
world's); the **`frame`** query, which reports the same frame; and
**`measure`** with a `{datum}` side ([measuring a
datum](../inspect/README.md#datums)). The Fit tool (`###tb_fit_primitive`,
`src/ui/FitTool.{h,cpp}`) picks the point, previews the fit in its window
with its kind (Auto by default; Torus among them) and tolerance (the scan's noise unless
"Own tolerance"), shows what the used points read (sigma, form, the
diameters, a cylinder's length and arc, a plane's spans) and the
partial-arc warning, and Accept adds the datum as one undo step; a sphere
is shown and Accept stays disabled, saying why. Its folded "Hints and
clip" section takes the clip, the side and a radius range (seeded a tenth
either side of the fitted radius), which the datum keeps; the axis and
the box are the RPC's.

How it is checked: `tests/test_datum_from_fit.cpp` through a real
regeneration of an imported scan -- the axis and the top within 0.1° and
0.05 mm of the generated ones, following a re-scan of other triangles and
noise half a millimetre over, the same to the bit after a cold
regeneration, read back as written with every bad kind refused, failing
by name off the scan and on a flat, a sketch standing on the fitted top,
and a part mated to the fitted axis standing on it; the golden
`v215-datum-from-fit` (a shaft's axis and top fitted to its own B-Rep);
hints and a clip kept in the datum's `fit` and refitted by, every bad one
refused on load; the golden `v230-datum-fit-hints`; the GUI tests
`fit/a_plane_picked_on_a_body_is_one_undo_step`,
`fit/a_side_hint_picks_a_cups_wall` and `defaults/fit_primitive`;
`headless_smoke.py` (the new reply keys, and a hinted datum surviving save
and reopen); `refused_calls_smoke.py`.

### Reading a round off a scan

`read_round {feature_id, point_mm}` (`mesh::ReadRound`,
`src/core/mesh/ReadRound.{h,cpp}`) gives an edge of a scan its size. At
the point -- on the edge, or on a model's sharp edge drawn where the scan
is rounded, which stands off it by up to the round's size -- the triangles
about it are split by their normals into two faces, and the edge runs
along both (their normals' cross product). A section square to the edge
(`mesh::Slice`) through the point gives the run of points about it; the
faces in it are lines, each fitted to its end of the run and grown in while
five points in a row do not leave it, and what lies between is read three
ways with the faces held where they are:

- **sharp**: the two lines meeting;
- **a round** of one radius, tangent to both (one parameter);
- **a chamfer** of two distances, one along each face from where they meet
  (two parameters).

Each is scored by its AIC, the residuals over the faces' own noise
(widened by its correlation) squared plus twice its parameters; the lowest
is the `verdict`, and `also_fits` names any within 6 of it -- the readings
the scan does not tell from it. A round's `radius_mm` and `sigma_mm` are
its fit held tangent to both faces with the faces free
(`sketch::FitTangentRound`, as [the pieces
fit](../sketching/README.md#the-pieces-fit) holds a small round), so the
sigma carries where it touches them. The window starts at 40 mesh edges
and doubles while the corner takes more than a third of it, up to a
quarter of the scan's diagonal; the edge's direction is read in the first
window only, where no other face of the part is in it. Refused, naming
why: no mesh within the first window of the point (`no scan`), one face
there (`no edge`), faces too short to read.

Measured by `tests/test_read_round.cpp` on scanned prisms whose one corner
is generated round, chamfered or sharp, 0.02 mm of noise: rounds of 0.5
(sampled every 0.05 mm), 2 (0.1) and 6 mm (0.2) between faces at 90° and
60° read as rounds within three of their sigmas (0.553 ± 0.021 and
0.479 ± 0.008 for the 0.5 mm ones are the furthest, 2.5 sigmas; the
larger within one), the angle within 1.5°; a sharp corner reads sharp and
a 1.5 mm chamfer as one, its distances within 0.1 mm. A 1 mm round every
0.2 mm with 0.03 mm of noise read as a round in five draws of five, and in
three of them the chamfer was within 6 (`also_fits`): the scan carries
six points on it, and says so.

### Reading a thread off a scan

`read_thread {feature_id, point_mm}` (`mesh::ReadThread`,
`src/core/mesh/ReadThread.{h,cpp}`):

- **The cylinder**: a ball of triangles about the point, grown until it
  reaches round at least 150° of the fitted circle and two radii; the axis
  is the principal direction of the triangles' normals whose spread stands
  apart from the other two (a surface of revolution's normals lie on a cone
  about its axis: a thread's flanks tilt them along it, a plain bore's
  not at all), the centre and radius a circle through the triangles round
  it; then a band of four radii along the axis is fitted again.
- **The signal**: each vertex's radius against its axial position, in
  twelve sectors round the axis, binned a mesh edge long.
- **The pitch**: the first strong peak of the sectors' mean
  autocorrelation, then each sector's own in windows of four turns; the
  median of those, and refused as no thread when fewer than half agree
  within 5 % or the peak is under 0.5 (a plain bore). It is then refined to
  the pitch whose fold over every turn and sector leaves the sharpest
  profile; `pitch_sigma_mm` is the windows' spread.
- **The hand**: the shift between neighbouring sectors' signals (a
  right-hand thread advances with the angle about the axis), as a share of
  pitch / sectors (`phase_share`, ±1 for a single start read cleanly).
- **The profile**, folded over every turn: its highest and lowest radius
  are the major and minor diameters, its slope at mid depth the flank
  (`flank_deg`, from the radial plane). `internal` when the triangles face
  the axis.
- **The nearest standard**: ISO trapezoidal (ISO 2904's preferred pitch of
  each size) for a flank under 22.5°, else the metric and unified rows of
  the thread table, by the sum of the diameter's and the pitch's relative
  miss; `LH` for a left hand.

Measured (asserted) on scanned threads with 0.02 mm of noise: an
M8 × 1.25 bolt reads 1.2500 mm, 8.00 mm, right hand, 30° flanks, M8; a
Tr16 × 4 left-hand nut 3.9999 mm, 16.00 mm, left hand, internal, 15°,
`Tr16x4 LH`; a plain 10 mm bore is refused as no thread.

**As a default.** On a model drawn over a scan, the first edge picked into
a fresh Fillet takes the scan's round there (the reading put on the
0.5 mm step when that is within three sigmas), a Chamfer the scan's
chamfer; a cylindrical face picked into the Thread tool takes the thread
the scan carries on it, size, pitch and hand, before the face's own size
(`ui::BlendFromScan`, `ui::ThreadFromScan`;
[defaults](../ui/tool-sessions.md#defaults-and-refusals)). The tool window
says so under the number, "From the scan's round" ("chamfer"; "Size, pitch
and hand from the scan"), while the tool is open and the number is still
the one read (`ui::ScanSeedNote`, `AppState::scanSeed`), as Fold names the
rules its radius came from. Each is clicked through in a GUI test
(`defaults/fillet_takes_the_scans_round`,
`defaults/chamfer_takes_the_scans_size`,
`defaults/thread_takes_the_scans_size`).

## Sizes past the model space are refused

`kModelSpaceMm` (`src/core/ModelSpace.h`) is a kilometre: OpenCASCADE's
confusion tolerance is 1e-7 mm and a double carries about 16 digits, so past
about 1e9 mm a coordinate cannot tell two points apart and an algorithm loops
or crashes instead of failing. A Hole's diameter and depth, a linear
pattern's reach (spacing × (count − 1)), a Shell's thickness, an Offset
Face's distance and each component of a Move Face's translation are refused
past it, by name, and so are a sketch's plane origin and its entities'
coordinates, sizes and angles (naming the entity), a 3D curve's points,
axis, radius and pitch (and a helix of more than 10 000 turns), and a
stored Box's, Sphere's or Cylinder's position or centre, direction and
sizes: a file can hold any of them, and OpenCASCADE's loft crashes on a
sketch at 2⁶⁴ mm. A Shell is also refused at a wall of half the body's
thinnest extent or more, which leaves no cavity.

## Selecting by query

A Fillet's or Chamfer's `edges`, a Shell's `open_faces` and a Draft's
`faces` take either the element list, `[{feature_id, element}]`, or ONE
query object, so a blend needs no lookup turn before it:

```
{"type": "Fillet", "radius": 1,
 "edges": {"made_by": 7, "circular": true, "expected_count": 8}}
```

The keys are [query_geometry's](../inspect/README.md#query-geometry), from
one resolver (`src/remote/ElementQuery.{h,cpp}`): `body` (an index),
`made_by`, `role`, `entity`, `via`; `geometry_type`, `circular` (a circle
or an arc, for an edge); `radius` with `radius_tol`, `normal` or `axis`
with `angle_tol_deg`, `min_length`/`max_length`, `min_area`/`max_area`,
`near_point` or `on_point` with `max_distance`; `between: [a, b]` for edges,
each side a face name, a list of them or a face query; and
`expected_count`, which is REQUIRED. A query that matched twelve edges
where four were meant would build, look right and be wrong, so another
count is refused naming the count and the names it found (twelve of them,
then how many more), and the corrected call needs no lookup. A match with
no stable name is refused naming it (its body, index, kind and position):
the feature could not follow it. So is a match on two bodies (a blend
works on one: say `body`) and a key the query does not take, naming the
accepted ones. A Shell, or a Draft with `body_id`, looks only at that body.

`add_feature` resolves the query on the tip's bodies and `modify_feature`
on the bodies before the feature (`Document::CachedBodiesAfter`), and both
replace it with the names it matched before the spec is parsed, as a
Derived's named configuration becomes its id. The stored feature,
`get_state` and the file hold names; the format does not move, and the
file reader refuses a query object in those fields ("a stored feature names
its elements"). The answer says what was chosen: `resolved {field, count,
elements: [{feature_id, element}]}`.

A query resolved once is a snapshot: the fillet then follows its names, not
the predicate, so holes added later are not filleted -- the same contract
as picking in the GUI, and `resolved` says which were taken.

Inside a `batch` a feature carrying a query reads geometry when it is
added, so it flushes the pending regeneration first, as a primitive placed
`on` a face does (`readsGeometryNow`, `src/remote/RemoteDispatch.cpp`); a
count it misses fails its call and the batch rolls back.

## Refused on the bodies

`add_feature`, `modify_feature` and the GUI's Accept refuse, with the
document unchanged, a feature the bodies it would act on cannot take
(`Feature::WhyRefusedOn`, given the tip's bodies for an add and the cached
bodies before the feature for a modify; inside a `batch`, whose
regeneration is deferred, it is left to the feature's own Execute, which
runs the same checks and reports them as its error). The checks cost a
look at the bodies and nothing like a build, and each names what would be
accepted:

- **The body an element is on** (`topo::FindOwningBody`,
  `src/core/ElementHistory.h`). A pattern's copies and a split's pieces keep
  the `createdBy` of the feature that made them, so an id alone does not say
  which body: a reference lands on the one body with that id whose element
  map names it. A name two of them carry is refused, naming both; a name on
  none is the usual "no longer exists"; and a name given with the id of the
  feature that MADE the element (its `made_by`, a Fillet's) rather than the
  one that created its body is refused naming the id to use (a Shell's
  open face too, and a joint's face: `attach` in
  [assemblies](../assemblies/README.md#joints-and-attachment)). Every ref of
  one feature must land on one body. Fillet, Chamfer, Draft, Shell, Thread
  and Split's face knife find their body this way; Boolean, Refine, Rib and
  a plane Split name no element and take the first body with their id.
- **A blend edge that starts no blend**: degenerated, a face on one side
  only, or its two faces tangent by OpenCASCADE's own test
  (`ChFi3d::IsTangentFaces`), when every picked edge is one ("There are no
  suitable edges for chamfer or fillet" said it without saying which). One
  among others may be blended on another's tangent chain; an edge the blend
  builder then took into no contour fails the feature instead of being left
  out in silence.
- **A Draft face square to the pull.**
- **A Shell wall that breaks through an open face**: under each open face
  the body is as thick as a line from a point well inside it, along its
  inward normal, runs before it leaves the solid
  (`directedit::WallsUnder`), and the face it leaves through moves toward
  the opening by the wall. Only under the open faces: where two kept faces
  face each other across less than two walls the offset builder can still
  make a valid shell (a bore beside the outside merges into the cavity).
  The Shell tool's default wall is a tenth of the body's thinnest wall
  (`ThinnestWall`, the least of those lines over every face), rounded down
  to 1, 2 or 5 × 10ⁿ: a bounding box is not the wall of a body that is
  already thin-walled.
- **A Pattern or Mirror of a feature that made no body and swept no tool**
  (a Fillet, a Shell): refused naming the body it changed and that body's
  `created_by`, the source to give instead.

## The size that fits

A feature whose size does not build says the size that does: a Fillet's or
Chamfer's radius, a Shell's [wall](#a-shells-wall), a Draft's
[angle](#a-drafts-angle), an Offset Face's [distance](#an-offset-faces-distance),
an Extrude's [taper](#a-taper), a Rib's [thickness](#a-ribs-thickness), and the
least an Edge Flange's radius or length and a Jog's height take
([a rule's least](#a-rules-least)). "fillet radius 10 mm does not fit: face '1/face0' is 15
mm wide between edge '1/face0;U0' and edge '1/face0;U3', so the rounds meet
at 7.5 mm; the largest radius that fits is 7.49 mm", on an 80×15×20 box
with both vertical edges of one end picked. The caller, a person dragging the field or an agent
sending `add_feature` again, would otherwise bisect by hand, one build and
one round trip a guess.

**Measures at the picked edges** (`src/core/MeasureBlend.cpp`, declared in
`Measure.h`; `query_geometry` gives them with `blend_measures: true`): for
each picked edge and each of its two faces, the **dihedral angle** between
the faces at the edge's middle (`DihedralAngleAt`, the solid's interior
angle: over 180° at a concave edge); the face's **width across the edge**,
how far it runs from the edge, in the face and square to it, before its
boundary, the least over five stations along the edge, and the edge it
ends at (`WidthAcrossEdgeAt`; on a plane, or along the ruling of a cylinder
or cone, where that line is straight); and the **least radius of
curvature** of a face that curves toward the blend (`ConcaveRadiusAt`: into
the material at a convex edge, into the air at a concave one).

**Bounds** (`fit::BlendBounds`, `src/core/BlendFit.h`). A round of radius r
where the faces meet at θ takes r / tan(θ/2) of each face; a chamfer takes
its distance. So the setback is at most the face's width, and where the
face's far edge is picked too the two setbacks together are (two rounds on
a 15 mm end face meet at 7.5); r is at most a concave face's least radius
of curvature. Two more are taken from the faces' own geometry rather than
measured at stations ([bounds that refuse](#bounds-that-refuse)): at a
closed circle, the **axis** -- a face of revolution leaning toward it from
the rim reaches it, and no setback passes that (a cylinder's end rounded by
its own radius is a hemisphere) -- two blends that **meet** across a
planar face, picked or brought in by the builder's tangent propagation,
and an edge's tightest **bend** in a planar face beside a wall square to
it. Each reads as an upper bound -- nothing above it fits, something below it
may still fail -- and the least of them, with the face or edge it is about,
is the blend's bound. The axis, the meet and the bend hold in OpenCASCADE:
they refuse a size past them, and every other kind seeds the search.

**The search** (`fit::LargestThatBuilds`, `src/core/SizeFit.h`, which every
feature below shares with the blends). When the build at the asked size
fails -- the builder is not done, a faulty contour, a fault in its signal
scope, a result `Measure::InvalidReasons` calls invalid, or one whose volume
no blend of that size reaches; not the edges'
own objections, which no size cures -- the first candidate sits just under
the bound (a thousandth below it, so two rounds that would meet exactly
leave a sliver). Under a bound that refuses, where that builds it is the
answer; under any other the search goes on above it, and where nothing above it builds
the bound is named as the reason. Otherwise eight steps: down by a factor
of 0.4 while nothing has built, so the steps reach a thousandth of the size, then
halving the bracket between the largest that built and the least that
failed by ratio (its geometric mean), so the answer is as close in
proportion whatever its size. Nine builds at most, a fixed count, so the answer does not depend
on how busy the machine is. No candidate is under the least blend
(`fit::kLeastBlend`, 0.001 mm: ten times the 1e-4 mm the builder
approximates the faces it rebuilds to), where a round is mostly its
approximation and the builder walks it in steps of its size; a bound that
refuses under it is the answer with nothing built: "...; no radius of
0.001 mm or more fits". A Shell's search has no such floor. Every candidate is rounded down to three
significant digits, so the number reported is a number that was built. A
candidate builds when `topo::EdgeBlendUnnamed` returns a solid that
`InvalidReasons` passes and whose volume a blend of its size can reach
([below](#a-blend-moves-the-volume-it-can)): what `Execute` requires,
without naming the result. The candidates build on the body with the
splits the blend meets merged ([a blend beside a split](#a-blend-beside-a-split)), as the feature does. `BRepFilletAPI_MakeFillet::Build` ignores its progress range in
OpenCASCADE 7.9, so the search is bounded by its count; it asks
`heavy::Cancelled()` before each candidate, and a stopped search reports
the bracket it has.

**A builder that is not consistent** (`fit::ProbeOutside`). The search
assumes what fails above fails below, and OpenCASCADE does not always
oblige: on a wrench outline drawn with splines, whose ends meet the lines
at shallow angles, a fillet built at 0.09, 0.15 and 0.7 mm and failed at
0.04, 0.1 and 1.5 mm. So after a search with no bound, up to three sizes
the bracket ruled out are tried -- 1.5, 2 and 3 times the asked size when
nothing built, 0.8, 0.6 and 0.45 of it when something did -- and the one
nearest the asked size that builds is said ("no smaller radius builds on
these edges, down to 0.00102 mm, but 0.15 mm does: the builder fails at
some sizes on these edges and not at others ...") and is the size the
tool window's **Use** button and `fits_mm` offer. Nothing past a bound
that refuses is tried.

A feature that stays broken is regenerated again and again. Its answer is
kept on the feature (`FilletFeature::fitMemo`, restored by
`CopyDerivedState` with the rest of the executed state), keyed on the input
body, the edges and the operation, and reused for any asked size at or
above the least known to fail: a field dragged further past the limit
searches once. The build at the asked size still runs each time, unless it
is past a bound that refuses.

**What it says.** "radius" for a Fillet, "distance" for a Chamfer:

- converged: "fillet radius 25 mm does not fit: the largest radius that
  fits is 3.92 mm — near (40.000, 0.000, 20.000)", the faulty contours'
  places as before; where the bound's candidate built, the bound's fact in
  brackets instead: "chamfer distance 10.5 mm does not fit: the largest
  distance that fits is 9.99 mm (face '2/g2870764257' runs 10 mm from edge
  '2/g2870764257;U1', so a chamfer of 10 mm takes all of it)";
- stopped: "… does not fit: a radius of 5 mm builds and 7.5 mm does not
  (the search was stopped)";
- nothing built: "… does not fit: no radius builds on these edges, down to
  <the least size tried> mm (<what the build at the asked size said>);
  fewer edges in one fillet usually builds", and, with several edges, which
  of them stop it: each built alone at the least size tried, as the
  search builds the whole set (the merged copy first, kept only valid and
  of a volume its blends reach), "alone at 0.002 mm, edge 'E' does not
  build either: leave it out". Where every edge builds alone, the set is
  narrowed to a few that do not build together -- a chunk at a time left
  out while the rest still fails, the chunks halving when none can go, at
  most 48 builds -- and named: "each edge builds alone at 0.002 mm, but
  'B' and 'C' do not build together: round them in separate blends"
  (`fit::StoppingElements`, which names the faces of a Draft or an Offset
  Face the same way; `[fit]`, `A blend nothing builds on names the
  edges that stop it`, `A blend whose edges each build alone names the few
  that do not build together`).

The answer is also a `FitHint` on the feature (`Feature::GetFitHint`, set
and cleared with the error): `regen.failed[].fits`, the refusal's
`diagnostic` ([rpc](../scripting/rpc.md#structured-errors)) and the tool
window's "Use 7.49 mm" button ([tool
sessions](../ui/tool-sessions.md#the-tool-window)) read it.

`add_feature` and `modify_feature` build a Fillet or Chamfer on a copy
first, as they do a direct edit, and refuse one that does not build with
the document unchanged, unless asked to [reduce](#reducing-on-the-call) it;
a size an upstream edit broke is a broken feature in that edit's `regen`.
`tests/test_blend_fit.cpp` checks each answer by what it is for: the size
reported builds a valid solid of the closed-form volume, and 2 % above it
does not.

### A Shell's wall

`WallObjection` (`ShellFeature.cpp`) refuses a wall that breaks through an
open face before the offset builder runs, and says the wall that fits. A
wall it passes that the builder then refuses -- an inner round smaller than
the wall, a rib thinner than two walls -- is searched the same way, on
`thickness`, in at most three times the CPU the wall asked cost, and not at
all when that took more than 4 s (inside the Shell's whole budget,
`directedit::BuilderBudgetS`, a 200-face gear wheel's refusals took over a
minute each in the action matrix): the first guess half the body's thinnest wall (`ThinnestWall`), then four
steps (`fit::kShellSearchSteps`), since an offset costs seconds where a blend
costs milliseconds. The guess is not a bound: where it builds the search
goes on above it. A candidate builds when `ShellOnce` gives a solid every
one of its checks passes, the same as the wall asked. The builder's reason
keeps its words and gives up its "a thinner wall usually builds" for the
wall that does: a 40×30×10 box whose bottom edges are rounded 1.5, shelled
2 from the top, says "shell failed (wall too thick for the geometry?); the
largest wall that fits is 1.41 mm" (1.41 builds, 1.58 does not: four steps
leave a bracket a blend's eight would close). A candidate the deadline
stops part way is neither (`fit::Stopped`), and the search reports the
bracket it has: "... ; a wall of 0.5 mm builds and 1 mm does not (the
search ran out of time)"; where nothing builds, "... ; no wall builds, down
to 0.00128 mm". The answer is a `FitHint` with `param: "thickness"`, kept
on the feature (`ShellFeature::fitMemo`) like a blend's, so `regen`, the
refusal's diagnostic, `fit: "reduce"` and the tool window's button read it
as they read a blend's. `add_feature` and `modify_feature` build a Shell on
a copy first, as they do a blend, and refuse one that does not build
(`does_not_fit`) with the document unchanged.

### A Shell opened where its cavity ends

A face opened where the cavity's wall would end -- the flat floor of a
blind hole level with the inside of the far wall -- comes back from the
offset builder unopened: the floor kept on the outer shell, and the cavity
a closed shell of its own whose end lies on it, two faces on each other
with no wall between. BRepCheck passes it; the self-interference check
(`check_geometry {deep: true}`) and every boolean on the body refuse it,
`A n A'` of two exact copies as bad shell nesting (random design 139).
`ShellOnce` cuts every cavity that comes within the offset's own tolerance
of the outer shell from the solid of that shell (`OpenTouchingCavities`):
where the two lie on each other neither is left, the cavity opens into the
hole, and the volume is the offset's. The cut's history is merged into the
offset's, so the faces are named as before and the opened floor is gone. A
cut that fails, or leaves other than one solid, refuses the shell
(`tests/test_shell.cpp`, "A shell opened at the floor of a blind hole opens
into the cavity").

A cavity also touches the outer shell where the offset forgot a face it
should keep a wall behind, and runs out through it: opened at one wall of a
pocket, a 20 × 20 × 10 block with a 10 × 10 × 3 pocket came back with the
whole box's cavity, 451 mm³, crossing itself. Cut open, that is a valid
solid of 701 mm³ whose pocket has lost its floor and its other walls. So
the cut's volume is held to the offset's, to the offset's tolerance over the
opened faces: one that took less from the body than the cavity holds is
refused, "shell missed a wall it should keep" ("A shell whose cavity runs
out through a kept face is refused";
[known bug](../known-bugs.md#a-shell-opened-at-one-wall-of-a-pocket-is-refused)).

### What a search costs

A blend's search is its fixed nine builds, measured
([below](#bounds-that-refuse)). Every other search -- a Shell's, a Draft's,
an Offset Face's, a taper's, a Rib's -- spends at most three
times the CPU the failing build at the asked size cost, at least half a
second, and nothing at all when that build cost more than 4 s: a body that
slow to build once is refused with the size asked, unsearched (`fit::Budget`,
`kSearchShare`, `kSearchMaxDrawS`). The budget is asked before each
candidate, and says no once another build as costly as the failing one
would pass it; a builder that takes a progress range (Shell's offset) is
also handed one that stops it part way at the allowance. A search stopped
part way reports the bracket it has. The CPU is the calling thread's, so a
busy machine slows the answer without shrinking it; the build off the
frame's cancel stops it too. Every search runs where the feature builds:
a heavy feature off the frame, the rest on it under the same bound
(`tests/test_size_fit.cpp`, `The search spends at most three times the
failing build`).

Each searched feature keeps its answer on itself (`fitMemo`, keyed on the
input body, the elements and an op per feature: `kShellOp`, `kDraftOp`,
`kOffsetOp`), so a size dragged further past the limit searches once. A
taper keeps none: the prism it leans is built afresh by every evaluation,
and an extrude that does not change is not evaluated again. Nor does a Rib:
what builds depends on its profile sketch as much as on the body, and a
memo keyed on the body would answer for a profile since changed. A
signed field -- an inward offset, a draft or taper leaning out -- is
searched on its magnitude, and the size reported keeps the sign asked. A
failure no size cures -- an unresolved face, a face square to the pull, a
tangent neighbour, a freeform one, the edges' own objections, a builder
past its deadline -- runs no search and carries no hint.

Nothing is applied by itself ([refuse, don't
substitute](../conventions.md#refuse-dont-substitute)): regeneration never
changes a stored size, and the size that builds reaches the document only
through [`fit: "reduce"`](#reducing-on-the-call) on the call or the **Use**
button.

### A Draft's angle

A draft that is not done, a caught kernel fault, an invalid result or a
loose gap ([a reshaping feature keeps only a valid
solid](#a-reshaping-feature-keeps-only-a-valid-solid)) is searched on
`angle_deg`; "no effect" (an angle too small) and a face the builder will
not take are not. The first guess is the Draft tool's default for the body
([draft default](#draft-default)), which is not a bound: where it builds the
search goes on above it, four steps (`fit::kShellSearchSteps`). A candidate
is `DraftOnce` -- the same build `Execute` keeps, on a topology copy, held to
the same checks. A 30×20×10 block whose pocket leaves 2 mm walls, its outer
wall drafted 30° into the pocket, says "draft angle 30° does not build:
draft left a solid that crosses itself (…); the largest angle that builds
is …°", under atan(2/10). Where nothing builds on several faces, each is
built alone at the least angle tried, and those that do not are named.

### An Offset Face's distance

Inward, the thickness under a face (`directedit::ThicknessUnder`, the least
over the picked faces) is a bound that refuses: an offset through it
consumes the body and is not built, the first candidate sits just under it,
and the sentence keeps its fact -- "offsetting `F` by -25 mm consumes the
body: it is 20 mm thick there; the largest offset that builds is -19.9 mm".
A cells or builder failure, or the volume check's, is searched with no seed;
a tangent or freeform neighbour, or a builder past its deadline, is not
(`OffsetFaces`' `sizeCures`). The hint is `distance_mm`, its sign the one
asked.

### A taper

The angle at which a [tapered extrude](#tapered-extrudes)'s profile closes
up is a bound that refuses: a taper past it is not built, and its candidate
just under it is. Where the kernel fails under it (a cam lobe's nose
narrower than the taper's offset), or the leaned prism is not a valid
solid, the search goes on below. A 20 mm square over 10 mm asked 50° says
"…, so the taper must be under 45 degrees; the largest taper that builds is
44.9°". An extrude with a taper other than 0 is tried on a copy by
`add_feature` and `modify_feature`, as a Draft is, and refused with the
document unchanged.

### A Rib's thickness

A rib whose slab does not build -- the profile's offset fails, its slab is
not a valid solid, the trim or the fuse fails -- is searched on `thickness`
with no seed; a profile that does not reach the body, or a rib entirely
inside it, is not. A Rib is tried on a copy by `add_feature` and
`modify_feature`.

### A rule's least

An Edge Flange's `radius` under the material's least bend radius, its
`length` under what the bend alone takes (outside or inside lengths), and a
Jog's `height` under what its two bends alone climb are refused with that
least as the size that builds: side `at_least`, rounded up to three
significant digits (a flange's length a hair over the bend's, since a wall
of zero is refused), and built once on a copy of the bodies to confirm
(`fit::BuildsOnACopy`; a least that does not build carries no size). A
flange radius of 0 is the rules' own and gets no hint: the field is not
what was asked. The sentences print their sizes with `fit::Mm`
([sheet metal](../sheetmetal/README.md)).

### A mixed Fillet is tried in two passes

A Fillet whose edges include convex and concave ones goes to
`BRepFilletAPI_MakeFillet` in one build. Where that build at the asked
radius is not kept (it fails, or its result is refused), it is built again
in two passes, on copies as every blend build is: the convex edges, then
on that result the concave ones; where that is not kept either, the
concave first. The first order kept is the feature's result, and only
where neither is does the refusal and the size search run.

- **Which kind an edge is** is read from the solid
  (`Measure::BlendProbe::Dihedral`, under π convex, over it concave), per
  builder's contour (`topo::EdgeBlendContours`), since a pass cannot take
  half a tangent chain: a contour is convex when its edges are convex or
  tangent -- a round running on across a smooth seam, as the bore's in
  `solidcore/fillets/10876` does -- concave likewise, and one of both kinds
  or of tangent edges only goes in the first pass of each order. Where
  either pass would be empty no retry runs (`FilletPasses`).
- **The second pass finds its edges** on what the first left, by place
  (`PiecesOf`), as a Chamfer's stages do: one stage loop builds both.
- **It is the geometry asked for**: every picked edge, rounded at the
  stored radius, held to every check a single build is. What the order
  decides is the corner where a convex and a concave round meet: the round
  built first runs its full length and the other ends on it. So the order is
  fixed by the solid and said, in the feature's own regen: "built in two
  passes, the convex rounds first (one build of all of them fails); for the
  other corner make two Fillets, the concave first", which reaches
  `regen.warnings` on the mutating call and the feature row in the GUI. A
  later edit that lets the single build succeed again drops it. A set the
  single build keeps runs no retry.
- **Cost**: at most four builds, stopped early only by a cancel. It is not
  under [the search's budget](#what-a-search-costs): a search decides what a
  refusal says, this decides the body, and under a clock the same document
  built on one run and was refused on the next. The size search that follows builds in one pass,
  so the size it reports is one a single build keeps. A Chamfer is
  unchanged: its stages already put the odd edge of a corner after the two
  alike.
- The order logic is `TryTwoPasses`, tested apart from the builder
  (`tests/test_size_fit.cpp`). The action matrix's `body.fillet_all` (every
  sharp edge of a body in one Fillet, at the least of `edge.fillet`'s
  defaults over them, on a body of at most 64 such edges) marks a row only
  an order builds with the class `two_passes`. Over the corpus's 276
  designs it found one: the thread-flank golden's 42 edges at 0.236 mm,
  which build concave first and in no other way (`A fillet only two passes
  build keeps that and says the order`). The kernel case
  `solidcore/fillets/10876` (a convex and a concave round meeting at a
  ledge, the concave rolling over the convex's end) stays refused: the
  second pass fails there in either order.

### Bounds that refuse

A size past a bound that holds is not built: the builder's own failure far
past a limit is most of what a refusal costs, and nothing past the bound
can build. `fit::Refuses` says which kinds hold, from a sweep
(`tests/test_blend_fit_sweep.cpp`, hidden, `[.fit_sweep]`) that builds
every edge of a directory of bodies, alone and with the edge its face's
width ends at, filleted and chamfered at 1.001, 1.01, 1.1, 1.5, 2 and 4
times its least bound, and at those times the least bound that refuses
where something else measures less. The bodies are the action matrix's corpus
(`tools/action_matrix.py export-breps DIR`) and the kernel cases' bodies
before their first blend (`tools/kernel_cases.py export-breps BINARY DIR`):
over about 32 000 edge sets, OpenCASCADE built past a face's width in one
fillet in six and one chamfer in eleven, past the width between two picked
edges in about one in four, hundreds of them at four times it (a wedge
whose face narrows to a point at one of the five stations, a round that
runs off its face over a cliff), and past a face's curvature in one in
five. Past a circle's axis it built nothing, in about 580 edge sets where
the axis was the least bound and 600 where something else measured less;
nor past two blends that meet by a hundredth, in about 7 600 and 3 600. A
thousandth past where two meet it built twice, on one body: a round
meeting a concave cone's rim across 11 mm built at 1.002 times the bound
and failed at 1.005, the builder running the second blend a little onto
the first. So those two refuse: the axis a thousandth past it
(`fit::kRefuseMargin`: a blend as large as the bound is still the
builder's to answer), two blends that meet a hundredth past
(`fit::kMeetRefuseMargin`). Past an edge's bend, over the 82 edge sets of
the corpus's spline, ellipse and text pads it bounds, the builder built 74
rounds a thousandth past it and 66 a hundredth past (the fold in the
round's edge smaller than its tolerance), 8 chamfers a thousandth past,
and nothing a tenth past: the bend refuses a tenth past it
(`fit::kBendRefuseMargin`). `tests/test_blend_fit_rim.cpp` holds each
against the builder both ways -- the search's first candidate under the
bound builds, the refusal margin past it does not -- on shafts, blind
bores, frustums, tapered floors, drill points, pairs of bores, a bore
beside a side, a prism whose sides lean in and a tangent chain.

**The axis** (`fit::RimBounds`). At a closed circle whose two faces each
have a straight meridian about its axis -- a plane square to it, a coaxial
cylinder or cone -- each face leaves the rim along a direction u in the
meridian half-plane. One that leans toward the axis (u radially negative)
reaches it R / −u_radial from the rim, and no setback runs past that: a
chamfer's distance, a round's r / tan(φ/2), φ the angle between the two
directions. A cylinder's end gives R (rounded by its own radius it is a
hemisphere); a frustum leaning in by α, R tan(45° + α/2); a blind bore's
floor R, concave as it is; a 120° drill point's cone, 2R for a round and
R / sin 60° for a chamfer. It is not where the rolling ball's centre would
cross the axis: on the drill point that is R, and the builder builds 1.5R,
a round whose profile is centred across the axis and whose surface never
reaches it. A bore's rims and a boss's foot lean away from the axis and
have no such bound: one rim of a 1 mm bore through a 20 mm plate rounds at
r5. A disc to its own rim beside a face of another kind keeps the setback
across the disc.

**Two blends that meet** (`fit::MeetBound`). Two edges of the blend --
picked, or brought in by the builder's tangent propagation
(`topo::EdgeBlendContours`: the edges added to the builder and not built,
contour by contour) -- on one planar face, each a line or a circle whose
other face has a straight section (a plane beside a line; a coaxial
cylinder or cone beside a circle), so the setback k per mm is the same all
along it: r tan((π − ψ)/2), ψ the angle between the two faces' directions
into themselves, or a chamfer's 1. Where a segment square to both edges, at
points inside both, lies in the face -- its middle inside it, no boundary
crossing it -- the two setbacks along it add to at most its length g:
past g / (k1 + k2) the blends' edges on the face cross, and the builder
does not intersect two stripes. The candidates are the line of centres of
two circles, the square from a circle's centre to a line, and the middle of
two parallel lines' overlap; they are checked in the face from the least
up, 32 at most. Unlike the width between two picked edges, it takes the
segment square to both, not a line square to one edge at five stations,
and it sees the edges the builder adds. A picked edge the builder takes
into no contour (faces meeting at 179.6° on a sheet-metal relief) counts
for nothing: that is the edges' objection, not a size's. The contours cost
a copy of the body and the edges added (16 ms on the plate below, a tenth
of its build), so the last four inputs' are kept, and a size dragged on
one feature pays it once.

**An edge's bend** (`fit::BendBounds`). An edge of the blend's contours
that is neither a line nor a circle, on a planar face whose other face is
a wall extruded square to that plane (a pad's side, a pocket's), so the
setback on the plane is the blend's size all along it. The blend's edge on
the plane is the edge's parallel at that setback, and a parallel folds
back on itself (a swallowtail) where the edge bends toward the face with a
radius under the setback: the bound is the least such radius inside the
edge, found by sampling every span of its p-curve and refining each local
tightest by golden section. Not at an open edge's end: a half ellipse
closed by its axis bends tightest at its two ends, the fold runs off the
arc into the corner there, and the builder rounds it at 1.5 times that
radius. A circle's is the axis's or none (a bore's rim bends away from its
face), and a line has none. It is what a midpoint's
curvature misses: a pad on a closed spline whose pole a damaged file threw
back past its neighbours bends to 0.6 um at one place, its 0.5 mm round
measured no such curvature, and the search built nine candidates around
the bend at up to 7 s of CPU each -- a failing blend near where it stops
existing walks the builder's smallest steps -- 13 s in all. Past the bend
the one candidate, 0.000591 mm, built in 2 s and took 24 s to weigh (its
faces walked in steps of its size); under the least blend, it is not
built at all, and the read takes a tenth of a second
(`tests/test_spline.cpp`). `tests/test_blend_fit_rim.cpp` holds it against
the builder both ways on an ellipse's pad and pocket floor (b^2 / a), and
finds none on a half ellipse's arc or an elliptic bore's rim, which build
at 1.5 times it.

`FilletFeature::Execute` looks for these before it builds
(`fit::RefusingBounds`, under the size asked; a look at analytic geometry,
where measuring every bound costs more than a fitting blend, 0.35 s against
0.2 s on the plate below). Past one it builds only the search's candidates,
seeded at that bound, and the sentence leads with the bound's fact:
"fillet radius 12 mm does not fit: edge '1/face1;U0' is a circle of radius
10 mm; the largest radius that fits is 9.99 mm", `basis: "bound"` in
`fits`, or for a frustum "edge 'E' is a circle of radius 1 mm, and face 'F'
runs 1 mm from it to its axis, so a round of 1.61803 mm takes all of it". The
answer is still a size that built; `add_feature`, `modify_feature` and the
tool window read it as they read any other.

The plate of 100 bores (`tests/fixtures/step/plate_100_holes.step`, R3
bores at a 10 mm pitch in a 100×100×10 plate with R4 corners) with every
rim on its top and the outline's four corner arcs picked is the case this
was built for. Its limit is not the bores' radius: the corner arcs bring
the whole outline in by tangency, and the outer bores' rims meet the
outline's round across the 2 mm between them, at 1 mm (0.999 builds, 1
does not; the rims alone meet each other across 4 mm, at 2). "fillet radius
30 mm does not fit: face '1/b1/face109' is 2 mm wide between edge
'1/b1/face0;U2' (tangent to a picked edge, so blended with it) and edge
'1/b1/face8;U1', so the rounds meet at 1 mm; the largest radius that fits
is 0.999 mm", by one build: 0.26 s of CPU against 0.20 s for a round that
fits, where building 30 first cost 3.4 s against 0.17 s
(`tests/test_blend_fit.cpp` holds it under three times the fitting round).
A size past a bound that does not hold is built and searched as before.

### Reducing on the call

`add_feature` and `modify_feature` take `fit` beside `feature`: `"exact"`,
the default, builds the size asked and refuses one that does not fit;
`"reduce"` builds the size that fits instead and stores it. Any other value
is refused naming the two, and `fit` on a feature with no field a search
answers (`Feature::FitParams`) naming those that have one
(`fit::FitFeatureTypes`: Fillet, Chamfer, Shell, Draft, OffsetFace,
Extrude, Rib, EdgeFlange, Jog). The edit is tried on a copy at the size
asked; refused as `does_not_fit` with a size that builds, the field the hint
names (`Feature::FitField`) becomes that size and it is tried again, and
that is what the document holds: the radius is 7.49, and nothing remembers
10. The response says so beside `regen`, `reduced: {param, asked_mm,
built_mm, basis}`, or `asked_deg`/`built_deg` for an angle; a size that
builds is built as asked and answers no `reduced`. An Edge Flange or Jog is
not tried on a copy, so its least is not reached this way: it is a broken
feature whose `regen.failed[].fits` names it.

This is not the substitution "refuse, don't substitute" forbids: the caller asked for it on this call, the
answer names both numbers, and the document holds the number that was
built, so it never loads looking right and being wrong. So it is refused
where it could not keep that promise, before anything changes: a size given
as an expression (`radius_expr`, `thickness_expr`), which a number would
overwrite; inside a `batch`, whose regeneration is deferred and has no
built body to try the size on; while the part is still building; and where
nothing fits, as the same call without `fit` is. It is not stored, so the
format does not move, and regeneration never reduces anything: a later edit
that makes 7.49 too large breaks the feature, which then says the new
size. The GUI's form of it is the "Use" button. `fit_reduce_smoke` checks
it by what it is for: the stored radius is the size built, the body is the
closed-form round of it, a save and reopen gives the same body, and r5
answers no `reduced`; `refused_calls_smoke` that each refusal changes
nothing.

### A blend beside a split

An `add` keeps the faces its two solids share a surface on apart, with an
edge between them, until a Refine: an L joined from two blocks has a back
face in two pieces. OpenCASCADE's blend builder fails, or builds a patch
more, where a blend's end or its run meets that edge, and at every size, so
the search read the builder's failure as the size's ("no radius builds ...
down to 0.00257 mm" where the L from one profile rounds R2.5).

So a Fillet or Chamfer the builder fails on as the body is, or whose
result is invalid or of a volume no blend reaches
([below](#a-blend-moves-the-volume-it-can)), is built again on a copy with
the splits it meets merged
(`topo::MergeBesideBlend`, `src/core/ElementHistory.cpp`), and nothing
else. A **split** is an edge between two faces on one surface (a cheap test
of the analytic geometry -- coplanar planes, coaxial cylinders and cones of
one size, concentric spheres and tori -- then `ShapeUpgrade_UnifySameDomain`
decides). It is merged where it shares a vertex with an edge of the blend
(a picked one, or one its tangent chain brings in,
`topo::EdgeBlendContours`), or, between two planes, where one of them is a
face the blend touches: the end of a round on an L's two-piece end face
reaches the edge between the pieces at its setback, away from the round's
own vertex. Every other edge and vertex is kept (`KeepShapes`), so no other
face merges and no other edges join. A split between curved faces is not
merged for being on a face the blend touches: two halves of an earlier
round's torus merged under a later round's chain built an invalid solid.

That result is named from the input through the merge and the blend as
one step (`BRepTools_History::Merge`, as `BooleanNamed` composes a
clean-up): a merged face takes its first piece's name with the blend's
`;M<id>`, what that piece is called after any blend that modifies it, and
the other piece's name ends there, as a face a blend consumes does
([toponaming](toponaming.md#how-each-operation-names-its-output)). The
body as it is comes first because merging renames: a revolve's two
coplanar caps rounded together, merged, left a recorded session's next
feature on the other cap's name with nothing to find
(`tests/fuzz/cases/boolean_failed-779.jsonl`). So a blend that builds as
the body is builds what it always built, names and all, and only one that
did not build moves a name: no golden, and no name the action matrix keys
on, changed. The size that fits measures on the merged body
(`topo::BlendBody`, its faces named as the input's, a merged one by its
first piece), and a candidate builds when either does: a width runs to the
face's own boundary, so R5 on the L's 4 mm wall fits 3.99, where it
measured to the edge between the pieces. A blend that does build as the
body is but builds a patch more where it meets a split keeps it
([known bug](../known-bugs.md#a-blend-that-builds-beside-a-split-builds-a-patch-more)).

### A blend that runs on past a crease says so

The builder adds a picked edge's tangent chain, and its walk reads two
faces as tangent up to 0.1 rad (`ChFi3d::IsTangentFaces`), so a round runs
on across a crease of up to 5.7 degrees and rounds the edge past it, which
nobody picked; the builder cannot be told to stop there. So the blend
builds as the builder walks it, and says so. After the edges are added,
each contour is walked from the picked edges (`RunsOnPastCrease`), crossing
a vertex as one smooth run only where every other edge there joins faces
within the builder's own angular tolerance, 1e-2 rad (0.57 degrees:
`ChFi3d_Builder`'s `angular`, within which it makes a blend meet its
supports). An edge reached only across a sharper crease is blended all the
same, and the feature carries a warning (`Feature::SetWarning`: the tree
row's warning glyph, and the mutating call's own `regen.warnings`): "the
blend of edge 'E' runs on across a crease of 3 degrees at (0.800, 10.000,
0.000) to edge 'F', which is not picked: OpenCASCADE's blend builder takes
faces meeting within 5.7 degrees for tangent and blends it too. Pick that
edge as well to make it intended". Picked as well, both are blended and
nothing is said; at 0.5 degrees the two are one run, rounded together
without a word; at 6 degrees the builder stops there itself and the round
ends at the crease (`tests/test_fillet.cpp`; the call's answer in
`tests/regen_honesty_smoke.py`). A gear wheel's tooth outline (its flanks
meet their neighbours at 0.9 to 1.3 degrees), a flattened 60-degree fold's
strips (0.8 to 3 degrees) and a closed spline's two edges (0.6) are rounded
along the whole chain, as before, with the warning; the action matrix
counts a blend that warns only this as a pass. A round that should end at
such a crease cannot be built
([known bug](../known-bugs.md#a-round-runs-on-across-a-crease-of-a-few-degrees-and-says-so)).

### A chamfer across a shallow corner

The same 0.1 rad that runs a blend on past a crease makes the builder
walk the top edges of a polygon of 63 or more sides (each corner turning
by less than 5.7 degrees) as one smooth contour, and it puts each corner
of the chamfer where a tangent join would have it: d * tan(turn / 2) along
the edge from where the bevel planes meet, 0.049 mm at 64 corners and a
1 mm chamfer, with tolerances of 0.1 mm grown to cover the gap. The planes
are right; the corners are not, and the body came out 0.49 % heavy at 64
corners (heavier than the prism it was cut from: each corner added
0.69 mm3 where it should have taken 1.46) and was refused for the gap.
At 62 corners and below the builder meets the corners itself.

So every chamfer the builder makes is put on its planes
(`topo::TruePlanarCorners`, src/core/PlanarCorners.cpp, called on every
chamfer `EdgeBlendNamed` and `EdgeBlendUnnamed` build): a vertex whose faces
are all planes and that is further than the kernel's tolerance from the
point they meet in is moved onto it, every edge at it onto the line its two
planes meet in, and the far ends of those edges given their exact point too.
Surfaces and topology are untouched, so every face and edge keeps its
index and its name. A vertex at a curved face, or whose planes fix no
point, is left as the builder made it, and a result that would not be
valid is not used: the checks after it (the gap, the volume a blend
reaches) judge what is left. A chamfer whose corners the builder already
meets is returned as it was. Removed per corner, against the frustum's
closed form and the prism cut by each bevel's half-space, at r 30, h 10,
d 1: 5.786406 mm3 at 16 corners, 2.907684 at 32, 1.455655 at 64, 0.728054
at 128, to 1e-9 (`tests/test_fillet.cpp`, "A chamfer round a
many-cornered outline meets at its corners").

### A chamfer where a convex and a concave edge meet

A pocket's wall edge (concave) meets two rim edges (convex) at the rim, and
a boss's wall edge (convex) meets two foot edges (concave) at the foot: of
three edges one is the odd one. Given the odd edge and one or both of the
others in one build, `BRepFilletAPI_MakeChamfer` closes the corner with a
freeform patch that follows no bevel's plane, with a tolerance of 0.05 to
1.6 mm, and whose shape changes with the order the edges are added. On a
shell's open rim one order left the patch 0.296 mm below the floor
(`tests/fuzz/cases/order-7.jsonl`), and on other corners of this kind an
order builds an invalid solid.

The bevels' planes alone leave two solids, because a cut and a fill do not
commute: the bevel that is built first keeps its full length, and the other
ends on its plane. `ChamferStages` (`src/core/features/FilletFeature.cpp`)
builds the two edges alike first and the odd one after them. With all three
picked that mitres the two alike over the corner and ends the odd bevel on
both, so no length of a picked edge stays sharp; the other order leaves a
sharp piece of rim across the corner. With two picked it is the same rule,
so adding the third edge to the pick does not move the first bevel. Which
edge is odd is read from the solid (`Measure::BlendProbe::Dihedral`), so
neither the order of the picks nor the part's placement changes the result.
Where every corner waits on another round a ring, the convex edges go first.

To get the other solid, use two Chamfers, the odd edge's first.

For an odd edge of length c and a distance d the volumes are closed forms
(`tests/test_fillet.cpp`, "Chamfers of a convex and a concave edge keep to
their planes"). The odd bevel ends between d and 2 d up its edge where one
other is picked, so an odd edge shorter than 2 d is refused, with the
distance that fits. The size search builds in the same stages
(`BlendUnnamed`).

Not covered: a corner of four or more edges, and one where an edge is
tangent, are built as they were. A Fillet does not need this: the builder's
corner patch for it is the same in every order of the same corners, to 1e-6
mm3.

### A blend moves the volume it can

`Measure::InvalidReasons` passes solids the builder makes that are not
blends: on a tee of two tubes, R0.143 on the whole joint built a solid 773
mm3 over the union where a round of that size adds under one, and the size
search named it as the size that fits. A round or a chamfer removes
material at a convex edge and adds it at a concave one, and only near the
edge. So a result is held to what a blend of its size can move
(`fit::ReachOf`, `fit::ReachAt`, over the contours' edges, the tangent
chains included):

- along each edge, on its own side (convex: removed, concave: added), its
  length times the largest section at nine stations along it -- the wedge's,
  r^2 (cot(phi/2) - (pi - phi)/2) for a round and d^2 sin(phi)/2 for a
  chamfer, phi the angle across the material or the air, or the ball's disc
  pi r^2 where that is more (faces that curve away from the ball, two
  cylinders meeting nearly tangent, carry its contact past the wedge's
  setback) -- times 1 + setback x curvature along a curved edge;
- past each edge's ends, either way, a ball of its largest setback: a round
  meeting a slanted end face, or running out over a neighbour, changes what
  is there.

A result whose change is past `fit::kReachMargin` (2) times that, the wrong
way or too far, plus a millionth of the body, is refused as an invalid one
is (`fit::VolumeObjection`), at the size asked and at every candidate of the
search, so the size the search names builds a blend's volume. Every volume
goes through `cad::Integrate`: the result's first at its fixed rule and one
estimate of each suspect face, no halvings, their gap four times over as
slack (a blend's B-spline faces cost the halvings ten times over, and the
margin is a factor, not a digit); a result that would be refused is then
measured whole (`ComputeMassProps`, both bodies), and their uncertainties
four times over and the builder's approximation tolerance (1e-4 mm,
`ChFi3d_Builder`'s tolapp3d) over the body's area are the slack: a round of
a thousandth of a millimetre beside a modelled thread moves the volume by
up to 1e-3 mm3 that is neither. The reach is measured once a feature, at
its first result, from the faces' normals at the stations (the same angle
`Measure::DihedralAngleAt` reads, on all 13 404 edges of the sweep's
bodies). It costs 40 ms on the plate of 100 bores below (its 108 edges)
and 15 ms a result: the `[fillet]` tests' 54 that main also has took 5.0 s
of CPU where they took 4.5.

The evidence is the hidden sweep's second case (`tests/test_blend_fit_sweep.cpp`,
`[.fit_sweep]`): every edge of the kernel cases' bodies and the action
matrix's (less the gear train's), filleted and chamfered at a quarter, a
half and nine tenths of its least bound. Of 27 735 valid builds on the
kernel cases' bodies it refuses one, a chamfer of 1.425 mm on a 19 mm
concave edge that added 637 mm3 where its corner's triangle is 19; of
23 216 on the matrix's, three, one edge of fuzz/24 rounded at 0.19, 0.39
and 0.69 mm, which removed 101 and 70 mm3 and then added 135, where the
three rounds can remove 1.4, 5.7 and 19.
In the action matrix it refuses three blends that had passed, each a
wrong body built with the check off: fuzz/33's round of a 114 mm convex
arc removes 24.3 r^2 mm3 up to R1.86, as a round of it does, and adds 869
and 694 mm3 at R2.2 and R2.5; fuzz/38's 0.029 mm chamfer of a chain round
a 62.8 mm rim removes 0.654 mm3 where the chamfer's triangle is 0.027,
and what it removes grows as 22 d, not as d^2 (0.902, 0.654, 0.438, 0.320
mm3 at 0.04, 0.029, 0.02, 0.0147 mm), so it is not a section swept along
the edges; fuzz/24 is the sweep's.
`tests/test_blend_fit.cpp` plants wrong volumes against a box edge's reach
and holds the tee through the feature: R0.143 is refused (for the 30 mm
tolerance it leaves, [below](#a-blend-that-leaves-a-gap-is-refused), before its
volume is asked),
and nothing it builds at R2 or under is kept.

### A blend that leaves a gap is refused

A blend can pass BRepCheck and be a solid that crosses itself: where the
builder cannot make the blend's end, it closes it with a vertex whose
tolerance spans what it could not build, and the tolerance reaches faces
the vertex does not bound. `check_geometry` reports such a vertex as
`loose` ([inspect](../inspect/README.md#geometry-checks)); a Fillet or
Chamfer result with one the body did not already carry, of any width past
the watch's own floor (`Measure::kLooseWatchFloorMm`, 1.5e-5 mm), is not
kept, as an invalid one is not (`Measure::LooseGapLeft`), at the size asked
and at every size the [search](#the-size-that-fits) tries; nor is one that
leaves its end open by a gap its tolerances close
([below](#where-the-line-is-drawn)). The case is a picked edge that ends on
the seam between two faces meeting tangentially, which the edge crosses
rather than runs on into: a snap hook's flank edge on its root round
(golden `v238-snap-hook`, 1.77 mm at R0.61), a sheet-metal relief's edge on
a bend's tangent line (golden `v116-hem-inset`, 84.7 mm at R0.04). No size
builds there, and the error says which seam: "fillet of edge 'E' ends at
(x, y, z) on the seam where faces 'A' and 'B' meet tangentially, and
OpenCASCADE's blend builder cannot end a fillet there at any size ...;
make the fillet before the faces that meet there, or leave that edge
sharp" (`tests/test_fillet.cpp`).

The other case is a round over a chain of edges where one is far shorter
than the radius. A plate's opening cut as the convex hull of a ring of
discs has sides of a few micrometres where two discs' points nearly meet,
and its top edges rounded R3.2 in a 3.5 mm plate close that corner with a
vertex whose tolerance (0.32 mm) reaches the plate's other face. The
self-interference check (`check_geometry {deep: true}`) calls that result
self-intersecting. Before this check, the FS car's side panels and TS cover
were kept like that. The search then finds only a size small enough to fit
the short side (0.0365 mm). The fix is in the outline: merge each side
shorter than the round into its neighbours. The same opening rounds clean
then (`tests/fixtures/occ/fillet-hole-short-sides.brep` and
`fillet-hole-sides-merged.brep`, `tests/test_fillet.cpp`).

A size that fits so far below the one asked says nothing about why, so
when the build at the asked size was refused by this check, the refusal
goes on to name the place (`Measure::LooseGapAt`, the watch's first find
with its target). It gives the vertex or edge and its tolerance, the face
or edge of the result that the tolerance reaches, and any picked edges (or
edges of their contours) shorter than a tenth of the size within twice the
size of the place. The nearest four are named, with their lengths, and
then what to do:

> fillet radius 3.2 mm does not fit: the largest radius that fits is
> 0.0365 mm; at 3.2 mm the fillet left a vertex at (-75.090, -71.060, 3.500)
> whose tolerance of 0.325 mm reaches face '1/b1/face12;U2;G2', which it
> does not bound: a solid that crosses itself there; edges '1/b1/face11;U2'
> (0.00412 mm) and '1/b1/face13;U2' (0.0104 mm) lie beside it on the blend,
> far shorter than the radius: merge each into its neighbours in the outline
> that made them, or leave them out of the fillet

(`FilletFeature.cpp`'s `LooseGapClause`, "A round refused for a loose vertex
names it and the short sides"). A round or chamfer refused for a gap says
the gap at the size asked after the size that fits ("...; at 1.12 mm the
fillet left a body whose tolerances close a gap of 0.44 mm, ...").

#### Where the line is drawn

Two lines, both measured on the action matrix's results of `edge.fillet`,
`edge.chamfer`, `face.shell`, `face.offset_in`, `face.offset_out` and
`face.delete` (25,515 actions on the 273 designs, `--deep`). Each result
was rebuilt and its tolerances read vertex by vertex (the gap each closes,
`ShapeAnalysis_Edge`, and how far it lies from what it does not bound),
then put through what comes after it: a tilted box through the place,
subtracted and intersected (both valid, the two volumes summing to the
body's; the same box on the body before is the control), a STEP export
read back (valid, the same volume), a further round of the nearest edge,
and an STL.

**A loose tolerance, at any width, is refused.** Seventeen accepted results
left a `loose` vertex or edge, which `check_geometry` failed and the
blends' own watch, then at 1e-3 mm, passed under that width. None was the
builder's approximation, a tolerance grazing a neighbour it happened to be
near:

- ten Shells left a face lying on another (reach 0, the gap the tolerance
  closes 1e-7 mm): an opened floor between walls kept as a lid of no
  thickness, the hollow's ceiling on it (`reference/19-shell-box`, the L
  and the cup, `fuzz/9`, `fuzz/10`, five of `fuzz/21`). The builder's
  tolerance changes nothing: at 1e-7 mm it builds the same lid. Such a
  lid is now cut open before the watch looks
  ([A Shell opened where its cavity ends](#a-shell-opened-where-its-cavity-ends)),
  and `reference/19-shell-box`'s builds;
- four direct edits and two rounds made an edge 6e-7 to 2.7e-4 mm long
  (the shortest before was 0.15 mm or more), each within its tolerance of a
  face or edge it does not bound (Offset Face of `fuzz/19`, `fuzz/34` and
  `fuzz/37`, Delete Face of `fuzz/37`, two rounds of golden
  `v168-twist-extrude`);
- a Shell of golden `v198-cam-profile` reached a face 0.5 mm away with a
  tolerance of 0.525 mm closing a gap that wide.

The box through the place was invalid on 14 of them (13 where the same box
on the body before was valid), and the STEP round trip, whose reader
stamps 1e-7 mm, was still self-intersecting on 15: the defect is in the
geometry, not in the width of the tolerance. A passing result has no loose
entry, so a floor under 1e-3 mm costs none: the floor is the watch's own
(`kLooseWatchFloorMm`, 1.5e-5 mm), and a loose entry the body already
carried is not the feature's (`Measure::LooseGapLeft`).

**A blend or shell that opens a gap of 0.1 mm is refused**, and the size
search runs: `Measure::RealGapMm` of the result at least `kGrowthWarnMm`
and `kGrowthWarnFactor` times the input's largest tolerance
(`Measure::ToleranceGrowth`, which other features still only warn of).
Sixteen results did: rounds and chamfers of fuzz designs, a twisted
extrude and a modelled thread's flank, 0.143 to 0.44 mm, and the cam
profile's shell. Every one came back from the STEP round trip with
another volume (7e-6 to 57 % of it, where a sound body moves 1e-12) or
invalid, three broke or unbalanced the box through the gap, and the
twisted extrude's rounds lost 2.4 % in the mesh. `fuzz/31`'s R1.118 round
(0.44 mm) is refused, and no smaller round builds there while 3.35 mm
does; `fuzz/38`'s chamfer (0.159 mm) fits at 0.275. Two kernel cases move
with it: `cov-junction-tee-equal-round` (0.93 mm at R1, which its runner
did not grade; 0.101 fits) and `15437-fillet-round-ends-at-crease-beside-drafted-side`
(0.143 mm at R2.6, the wrong volume it was known for; 1.8 fits) are
refused ([not built](#not-built)).

Under 0.1 mm the two populations overlap, and no width separates them. Of
the passing blends that opened a gap of 0.01 to 0.1 mm (172: 129
edges of a gear wheel's teeth, and at most four per design and action
elsewhere), 36 broke the box
through it where the body before took it cleanly: 4 of 11 between 0.01 and
0.02 mm, 18 of 143 between 0.02 and 0.05, 14 of 18 between 0.05 and 0.1.
A gear wheel's identical teeth, each rounded or chamfered to leave 0.022 to
0.024 mm, broke it on 17 of 129; a sheet-metal chamfer that left 0.033 mm
of a 0.036 mm chamfer did not. A line under 0.1 mm would refuse more sound
results than defective ones at a width fitted to this corpus, so it stays
where every result measured was wrong; telling the two apart below it is
[not built](#not-built). The four that opened 1e-3 to 1e-2 mm broke
nothing.

The cases are `tests/test_builder_gap.cpp`, on the bodies the actions
acted on (`tests/fixtures/occ/shell-floor-between-walls.brep`,
`offset-face-sliver.brep`, `delete-face-sliver.brep`,
`fillet-twist-micro-edge.brep`, `fillet-open-end.brep`,
`chamfer-open-end.brep`): each is refused, and where a size fits its
result is valid, loose-free and opens no gap.

## The rolling-ball check

`blend::Check` (`src/core/blend/BlendCheck.{h,cpp}`) says whether a built
Fillet of radius r is where a ball of radius r, rolling on both faces of
each edge, puts it: `exact`, `off` with the worst departure and its place,
or `not_checked` with why. It reads the input solid, the edges (tangent
chains included), r and the result, so it judges any builder alike. No
feature runs it; [the blend scoreboard](#the-blend-scoreboard) does.

- **Which faces are the blend's**: those whose surface is no input face's.
  A flat spline patch that lies on an input plane or quadric is that face's
  piece (the builder closes a wall that way where a round's end uncovers a
  corner of it).
- **An analytic blend face** (cylinder, torus, sphere) is held by its
  parameters: its tube radius is r and its centres lie r from both
  supports, to 1e-9 of the coordinates' size. The closed-form cases of
  `tests/test_blend_check.cpp` measure under 1e-13 mm.
- **Any other blend face** is held at a 9 x 9 grid inside it and at points
  along its boundary: the centre, r along the face's normal, lies r from
  each support's surface, extended, to the larger of 1e-6 mm and 1e-6 r, and
  the curvature across the spine is 1/r to that tolerance over r. A sample
  whose centre has no square foot on a support is left out; a face with more
  left out than held is `not_checked`.
- **A contact edge** is tangent to 1e-4 rad at nine stations.
- **A corner patch** that is not the ball stopped on three faces has no one
  shape: it is held to tangency with each neighbour and to lying outside the
  ball, and the verdict carries `g1_only`.
- **A ball larger than the round, bore or hollow it would roll inside**
  touches nothing there, so a result over such an edge is `not_checked`
  where its faces fit no edge.

**What it finds in OpenCASCADE's results.** Along a straight edge, or a
circle square to its supports, a round is exact. Along any other curve it
is not a rolling ball's: see
[known bugs](../known-bugs.md#a-round-along-a-slanted-or-curved-edge-is-not-the-balls).

## The blend scoreboard

`tools/blend_scoreboard.py` builds Fillets on real bodies and counts how
many build, how many of those the [rolling-ball
check](#the-rolling-ball-check) calls exact, and how many fail where a blend
exists (**the target pool**). It is a configured suite,
`tools/ctest -C blend_scoreboard -L blend_scoreboard`; its self-test is in
the headless one.

**Three sources**, each exported as BREPs by the build under test:

- `kernel`: the [kernel cases'](#kernel-cases) bodies before their first
  blend, with the case's radius and edges (`export-breps` writes them beside
  each body as `.fillet`). Another kernel's answer says a blend exists, or
  that it is refused.
- `matrix`: the [action matrix's](#action-matrix) corpus, one of each
  byte-identical body. Every sharp edge alone at 0.1, 0.25, 0.5 and 0.9 of
  its least bound (`fit::BlendBounds`), and each ordered pair that shares a
  vertex as two Fillets, r and then 2r.
- `nist`: [NIST's STEP files](../interchange/README.md#the-step-corpus-as-a-test)
  from the cache of `tools/step-bakeoff.py`, one file for each of the eleven
  designs (the archive holds each in up to four). Every sharp edge as above, and all
  at once at nine sizes from 0.1 % to 2 % of the diagonal. Without the
  files the source is left out and said.

**A row** is one build by the Fillet feature itself, its size search
switched off, in a process of its own (`[.blend_score]` in
`tests/test_blend_fit_sweep.cpp`). Its outcome is `built` with the check's
verdict, or what stopped it (`FilletFeature::stoppedBy`): `bound`, `edges`
(refused as the builder collects them), `builder`, `fault`, `invalid`,
`gap`, `volume`, or `crash`. A build that uses 10 CPU seconds is ended and
is `stopped`, which is not a failure: it is in no pool. `no_first` and
`no_edge` are pairs whose first round failed or took the second edge.

**Whether a blend exists** is worked out without a blend builder
(`tests/blend_exists.{h,cpp}`), in closed form and only for planes and
cylinders: the ball is rolled along each edge; both its feet must stay
inside their faces, the ends must land on the end's face, and no other
edge, blend or part of the solid may stand in what the blend takes. `no` is
said only of an edge alone whose ball is larger than the cylinder it would
roll inside. Everything else is `unknown`, never counted in the pool. The
same walk names the **class**: supports, convexity, kind, and what stops
the closed form (`overflow`, `meet`, `end-crowded`, `unpicked-tangent`...).
Known answers both ways are in `tests/test_blend_exists.cpp`.

**So the pool of `matrix` and `nist` holds only what the closed form can
decide**, planes and cylinders that nothing overflows. What fails outside
it is counted as `unknown`, by class; only `kernel` has rows of other
classes known to exist.

**The rows are held.** `tests/blend_scoreboard/accepted.json` has one line a
row; a row that moves fails, and `bless` rewrites them, refusing a worse one
without `--because`. A default run takes a fixed sample of the edge sets, by
a hash of each one's key (`SAMPLE`), to stay within a few minutes; `--full`
takes them all (about an hour). One edge set
in three, with all its sizes, is `held_out` by another hash: a rule is
tuned on the `tune` rows and judged on those. `compare` sets two runs'
`--out` files side by side, `replay` builds one row again and keeps its
bodies. What a full run
found is in [the plan for a second blend
builder](../plans/blend-solver.md#the-gate-and-what-it-measured).

## Kernel calls build on a copy of the cached body

The body a feature acts on is the previous feature's cached result, which
undo serves back and every later feature builds on. OpenCASCADE's booleans,
splitter and blend, draft and offset builders write the p-curves and
tolerances they compute onto their arguments, so a call that ran on the
cached shape changed what every later call on it built: a split of random
design 33 lost 5.6 mm³ on a fresh body and none after a fillet had been
tried on it (plain OpenCASCADE does the same on the exported body). Booleans
(target and tool copied together, so what they share stays shared), fillets,
chamfers, drafts and shells therefore build on a topology copy
(`BRepBuilderAPI_Copy`, the geometry shared, the explorer order and so every
index-keyed name kept), and a split runs non-destructive (its pieces are
named fresh). A blend's copy also records which edges join faces that meet
tangentially (`BRepLib::EncodeRegularity`; nothing that makes a body
records it): `ChFi3d` reads that where its own geometric test does not
reach, and without it a round of the hinge box's knuckle rim, whose arc
runs on tangentially into the edge of the flat the knuckle is tangent to,
stopped at that vertex and left a solid crossing itself under a 1.08 mm
tolerance; with it the round runs on along the flat's edge, as a tangent
chain does (`tests/test_fillet.cpp`).

## One blend at a time

OpenCASCADE's blend builder is not reentrant. `BRepFilletAPI_MakeFillet`
and `_MakeChamfer` (ChFi3d underneath) keep scratch state in statics that
every thread shares: `BlendFunc_ConstRad::ComputeValues` keeps the guide
point, its derivatives and their inverse norm in function-local statics and
reuses them on the next call whose parameter has not moved;
`ChFi3d_Builder`'s check of an approximated section loads one static
`GeomAdaptor_Curve`; `BRepBlend_Walking` counts sections in file statics.
Two rounds building at once read each other's numbers. A project open
regenerates its parts side by side, one per core, so a front wing came up
with 142 faces in one session and 152 in the next, from the same file and
its volume a few hundred mm³ apart: a flap's R1.2 trailing-edge round built
in some sessions and in others failed as "no radius builds on these
edges", depending on what another part's rounds were doing on another
thread at the time. Inside one instance it never moved, because nothing
builds a part twice there (the regen cache), and the part opened on its own
always built the same. Plain OpenCASCADE does it too: four threads rounding
one body failed a third of the rounds and built some at a volume larger
than the body's.

So blends build one at a time, process-wide: every blend maker is declared
under `cad::LockBlendBuilder()` (`src/cad/KernelThreads.h`), held for the
maker's whole life (the tangent-chain walk of `Add`, the build, the history
read from it). `tests/test_conventions.cpp` fails a maker declared without
it on the line before. `tests/test_blend_threads.cpp` regenerates that
round, at 48 sizes, on fresh documents in six threads released together,
and asserts each matches its size built alone; every run of it failed
before the lock. The sizes differ because rounds computing the same thing
write the same numbers and do not disturb each other, and it empties the
heavy-build store between the two passes, or the second build of a chain
would be a lookup (`heavy::Find`). The lock costs a load the time its parts'
blends would have overlapped. Other kernel algorithms still run side by
side; the blend builder is the one measured to depend on it.

## A caught kernel fault

The few kernel calls known to fault rather than fail -- a blend, a draft, a
shell, an offset -- run in OpenCASCADE's signal scope
(`occsig::RunCatchingOccSignals`, `src/cad/OccSignals.h`), where a SIGSEGV
becomes that feature's error. The scope is re-armed whenever something
replaced its handlers (Catch2 does, around every test case). A caught fault
is a process event, not only the call's failure: the long jump skipped
destructors, and a wild address may have written somewhere first. So
`occsig::FaultCount()` counts them; the regeneration that saw one drops the
whole regen cache and does not cache the faulted evaluation; the feature's
`regen.failed` entry carries `kernel_fault: true`; `ping` reports
`kernel_faults`; and the GUI says once that the work should be saved and
Loböle restarted. The calls build on a copy of the body
([above](#kernel-calls-build-on-a-copy-of-the-cached-body)), so a fault
damages only throwaway topology.

The conversion is ours, not OpenCASCADE's handler: inside a scope
(`Standard_ErrorHandler::IsInTryBlock()`) the dispatcher in
`src/cad/OccSignals.cpp` raises the exception OCC's handler would, with the
same message, but holds it in a per-thread handle. OCC's way raised it
through handle temporaries the long jump skipped (`NewInstance(...)->Jump()`,
and `Jump` hands `this` to `Abort` as another), so every fault kept its
exception and message, 90 bytes, for the life of the process. The handle
gives back what the jump left counted once the catching scope is gone: at
the thread's next fault, when `CallCatchingSignals` catches it, and at the
thread's exit (`tests/test_occ_signals.cpp`, a thousand faults leave the
heap as it was). OCC's SIGFPE handler also turned floating-point traps on
for good; ours leaves them as `ArmOccSignalHandlers` set them, off.

The faults the [action matrix](#action-matrix) found are OpenCASCADE's, and
patched in every build we make but the Debian package, which links
Ubuntu's own (`nix/patches/`, written up for upstream with
their reproducers in `nix/patches/upstream/`, the bodies in
`tests/fixtures/occ/`): a draft past a sphere's pole dereferenced a missing
curve, a draft whose edge runs parallel to a face read an extremum's absent
point, a fillet through the old boolean's wire repair freed the list it was
walking, a fillet beside a bore's seam walked round its vertex for ever
inside `BRepFilletAPI_MakeFillet::Add`, and a very thin shell's arc join
read the sections of an intersection that had failed, which have no edge
(`BRepOffset_Tool::Inter3D`). Each is now an ordinary failed
feature (`tests/test_occ_patches.cpp`, skipped on a kernel without the patch
-- CI's apt OpenCASCADE).

One more never faulted but never returned: a fillet along a closed spline
whose pole a damaged file had thrown 83 m out searched for a point where the
blend's normal is not degenerate by a step that shrank towards the
approximation's 2D tolerance, minutes of probes inside
`ChFi3d_Builder::StoreData`. It now gives up after a thousand, and the
fillet fails on that contour, naming where; the reader
fuzz's damaged copies of the `v217` golden, which fillets that spline, read
inside its CPU allowance again.

## Draft default

A draft's faces tilt about the neutral plane at the body's base, so the
farthest moves by the body's extent along the pull times tan(angle): an
angle is a scale on a long body, not a constant, and a literal 5° moved a
100 mm bar's far face 8.7 mm through its 10 mm wall. The Draft tool opens
at `DefaultDraftAngleDeg` (`core/features/DraftFeature.h`) of the body it
will taper (a pre-selected face's, else the newest) about its XY neutral
plane: the angle that moves the farthest face a tenth of the body's
thinnest wall (`ThinnestWall`; its least extent where none measures),
rounded down to 1, 2 or 5 × 10ⁿ, and at most `kDraftDefaultMaxDeg`, 2°,
the draft a mould or a casting takes. `list_elements {walls: true}` gives
the same number about each world plane (`draft_angle_deg {xy, xz, yz}`),
which is what the [action matrix](#action-matrix)'s `face.draft` uses
(`tests/test_draft.cpp`, `draft/face_pick_names_the_body`).

## A reshaping feature keeps only a valid solid

A Fillet, Chamfer, Shell, Draft or direct edit
([`directedit::CheckResult`](#direct-edit)) whose builder reports success on
a solid that crosses itself is refused with `Measure::InvalidReasons` ("draft
produced an invalid solid (self-intersecting wire, unorientable shape)"),
and the body is left as it was; check_geometry would have called it invalid.
A Fillet or Chamfer refused so searches for the size that does build
([the size that fits](#the-size-that-fits)). `add_feature` and
`modify_feature` try a Draft on a copy of the part as they do a Fillet,
a Shell or a Pattern (`core/FeatureTrial.h`), so a taper the builder answers with an
invalid solid ("intersecting wires") is refused with the document
unchanged, where it was committed as a broken feature
(`tests/test_draft.cpp`, "add_feature refuses a Draft that leaves an
invalid solid"). A smaller angle is not always the cure: the rod end of
golden `v245-spherical-parts`, its neck cylinder tapered about a neutral
plane 22.7 mm short of it, is an invalid solid at 0.5° and under and
builds from 0.75°. The GUI's tool session refuses the same features at
Accept, in the same words: its preview is the trial, built off the undo
stack, and a Draft whose preview failed on its own build is not committed
whichever way Accept is reached (`draft/accept_refuses_a_draft_that_fails`).
Editing a committed Draft's angle in the Properties panel still applies
the edit in place, broken or not. A Draft that builds and changes the body
by more than a quarter warns, giving how far the farthest drafted face
moves: its reach from the neutral plane times tan(angle). A Draft, a Shell or a
direct edit (Delete, Offset, Move and Replace Face, through
`directedit::CheckResult`) that leaves a `loose` vertex or edge the body
did not carry is refused too, as a blend is
([above](#a-blend-that-leaves-a-gap-is-refused)); a Shell refused so
searches for the wall that does not. Before it
builds, a Draft refuses a drafted face that goes on, on its own plane or
cylinder, into a face it does not draft (the hem-inset golden's wall end
and the blank's end below it, split by the bend's tangent line): the edge
between them is where the tilted surface meets the untilted one, which is
at the neutral plane, and the builder put the edge's vertices there under
a tolerance of 1.3e154 mm. The error names the other face; drafting it as
well, or a Refine that makes them one face, is what to change. An edge
lying on the neutral plane is the tilt's hinge and is not refused
(`tests/test_draft.cpp`). A Shell that reaches past the body's own measured outside — the offset
builder moving a face outward — is refused too: a shell hollows inward.

Stock OpenCASCADE's offset builder answers by where its input lives in
memory, not only by what it is. A drilled box shelled through one bore's
floor (`tests/fuzz/cases/rebuild-139.jsonl`) came back an invalid solid of
several times the volume about one build in seven, in a copy, in another
process or a second time in the same one. `MakeShells` quilts the offset
faces in the order of a map hashed on shape addresses, the split of a cap
that the offset extends (a bore's floor) is oriented against them, and the
quilt keeps the orientation of whichever face comes first; and before
that, `BuildOffsetByArc` registers the offset faces in the order of another
such map, so the same shell of the toolmaker's clamp's M3 screw built on one
copy and not on the next. Every build here (nix, the Flatpak, the AppImage,
the Windows cross build; not the Debian package) carries
`nix/patches/occt-shell-cap-order.patch`, which quilts the caps last, and
`occt-offset-arc-bind-order.patch` (upstream's OCCT#1600, backported to
7.9), which registers the faces in the order they were made; the overlay in
`nix/occt-overlay.nix` applies them, and netgen is built against the same
patched library. With both, each of the screw's eight shells gave one answer
over 100 draws (ten fresh instances, ten copies each), where six had given
up to six -- but the order fixed is a failing one for two shells that used
to build on some copies, so those are now refused every time
([known-bugs](../known-bugs.md#two-shells-of-the-clamps-screw-are-refused-on-every-draw)).

The CI Ubuntu job links apt's OpenCASCADE, which is unpatched, so the Shell
also keeps its own guard (Offset Face, on the same builder, has one like it:
five draws whatever the kernel, under one deadline). Every such answer fails
one of the checks above, so a Shell that fails them is built again on a
`BRepBuilderAPI_Copy` of its input (the same solid at new addresses,
sub-shape for sub-shape, so its index-keyed names are the body's), and is
refused only when every draw failed: five draws on apt's kernel, two on one
with only the cap-order patch, and one on ours, where a copy answers as the
original does (`occpatch::Carries`, `src/cad/OccPatches.h`: the install
lists its patches). An honest refusal (a wall too thick for the geometry)
cost five draws for nothing, a fifth of a full sweep. The offset builder's
Intersection mode (offset faces intersected over the whole solid, not only
between neighbours) was measured as a further try: it built 106 of the
matrix's shells the arc joins refused, but the shell it built on random
design 33 left a body the next cut could not cut, so it is not used. Every
draw shares one budget, the direct edits' (`directedit::BuilderBudgetS` by
the body's faces): the builder stops at its progress checks. One edge/face
intersection of two offset faces asked no progress indicator, and a 0.02 mm
wall on the worm (`golden/v146-worm`) spent minutes there past the budget;
`occt-offset-inter3d-progress.patch` passes the indicator down to it
(nix/patches/upstream/offset-inter3d-progress.md), so that shell now gives
up within about a second of its budget (it took 96 s on a quiet machine
before, and three minutes on a busy one). That budget is 79.5 s since the
per-face allowance went to 1.5 s (30 s and 33 faces), and the matrix's
row for it took 80 s: the wall is the Shell default's, a tenth of the
body's thinnest wall (`thinnest_wall_mm` 0.25, so 0.02 mm), and the
worm's thread left faces of 0.0002 mm² and edges of 2e-5 mm where it ran
out through the end faces. The worm is now cut at its sweep's tolerance,
which leaves none ([worm-gears.md](worm-gears.md#the-worm)), and that
shell is refused in 11 s ("invalid parameter range", no wall down to
0.0026 mm); the matrix's rows for the worm were recorded again for its new
faces and edges (fewer, and more of their fillets and chamfers build). The
fixture `test_occ_patches` stops is the old worm's shell, kept as it was.
`test_shell`'s "A shell builds the same wherever its input lives in memory"
shells 60 copies of that box and requires one solid with one set of names.

`test_occ_patches`' "A shell of the clamp's screw answers alike on every
copy" shells 24 copies of the screw through each of its faces, a different
amount of heap held before each, and requires one answer per face; "A thin
shell of the worm stops when its deadline passes" requires the builder back
within 10 s of a deadline that lands in that intersection.

On a kernel with the cap-order patch alone (or none) a feature after a
Shell sees the same solid with its faces in another order, which mattered
to one check: a Draft that tilted the wall of a sealed cavity through the outer wall passed
or failed BRepCheck by face order, and is now refused every time
([inspect](../inspect/README.md#geometry-checks)). The determinism tests
compare bodies face by face, so on such a kernel (apt's, on both Ubuntu
versions) they leave out `v305-pick-counts`, whose Shell comes back in
another order each time.

Their builders can also fault outright on input they should refuse.
`ArmOccSignalHandlers` (`src/cad/CADKernel.h`, the one caller of
`OSD::SetSignal`) installs OpenCASCADE's handler without losing the crash
handler: OCC's turns a signal into an exception only inside an
`OCC_CATCH_SIGNALS` scope, and anywhere else prints "no catch was found" and
calls `exit(1)`, so the handler that was there before stays for every fault
outside one. That macro is empty in code not compiled with
`OCC_CONVERT_SIGNALS`, which is all of ours, so the blend, shell, draft and
direct-edit (`directedit::Guarded`) builders run inside `occsig::RunCatchingOccSignals` (`src/cad/OccSignals.h`),
set up where the macro is real: a SIGSEGV in `BRepOffsetAPI_DraftAngle`
becomes "draft failed inside OpenCASCADE (OSD_SIGSEGV …)" (on Windows
`OSD_Exception_ACCESS_VIOLATION …`, converted by our own vectored handler:
[architecture](../architecture.md#crashes-and-stalls)). The fault
long-jumps out of the algorithm's frames, so what they held may leak; it is
the last line of defence, not a substitute for refusing the input.

## A boolean is checked before it is kept

OpenCASCADE can return a boolean result that is not null, passes
`BRepCheck_Analyzer`, and is wrong. The case that found it: an intake flange's
paired-port slot whose round ends were the same cylinders as the two branch
bores (swept round elbows), drawn 1 mm on past the pad face. Drawn from one
face the cut "removed no material"; drawn from the other it kept the bores'
floors inside the slot and stood the slot's far end in the empty bores. That
is the bores turned inside out: a section is solid where the holes are, and
the part came out 13,800 mm3 lighter than any cut could have made it.

`BooleanRefusal` (`src/core/BodyMode.{h,cpp}`) runs on the result of every
`ApplyBodyMode` add and cut, every `Boolean` feature, and every union a
Pattern makes of a body with its copies or a Mirror of a seed with its
reflection, before anything is kept. A coil mirrored about a plane through
its axis crosses its reflection, and the kernel's fuse of the two came back
empty: the mirror kept a body of no volume as the seed's, with no word
(`tests/test_pattern.cpp`, "Mirror of a coil across its own crossing never
loses the coil"):

- **Volume.** Not negative; a cut no larger than its input; an intersection no
  larger than either operand; a union no smaller than its input (the old
  "add LOST material" refusal). Tolerances are relative to the volumes
  compared. These read volumes the callers compute anyway.
- **Shells.** Per solid, exactly one closed shell encloses positive volume and
  every other (a void) negative. A single-shell solid is covered by the
  total's sign; otherwise the shell with the most faces is inferred from the
  total, and the rest go through the volume cache, so a void the boolean did
  not touch costs nothing.
- **Faces.** A cut or a union keeps no face strictly inside its tool, and an
  intersection none outside it. Judged at one interior point
  (`BOPTools_AlgoTools3D::PointInFace`) for every face the boolean made and
  every face of the target it kept whole that has a vertex in the tool's box,
  against the TOOL — a sound solid, and for a feature a small one.
  Classifying against the target instead (hundreds of faces) cost 8% of the
  OM615's build; this costs about 2%. Each of those made faces, and each of
  the tool's it kept whole, must also pass `BRepCheck_Analyzer` on its own: a
  cut through a thin wall that left a self-intersecting wire passed every
  other test ("left body 'Base' with an INVALID face at …").

- **Solids.** A solid whose faces all lie ON the tool's boundary says nothing
  by its faces: it is the plug in a hollow tool's cavity, which a cut keeps,
  or matter the cut should have taken. So it is asked at points inside it
  (`InsideAndOn`). The faces above already place nearly every solid, one face
  outside the tool being enough, so an ordinary cut asks nothing more.
- **Overlap.** Solids whose surfaces coincide can come out of OpenCASCADE as
  if they were apart: a ball less the same ball with a hole beside its middle
  was the whole ball, their union weighed both, and their intersection was
  empty. So the solids of a union that lie near the tool must not overlap
  each other, a cut that took nothing is asked whether the operands share
  matter all the same, and an intersection smaller than its smaller operand
  whether it holds what they share: a ball standing on a block, intersected
  with a copy of the pair, was the block. Asked on a grid over the box the two
  solids share (`Overlap`), so solids that only touch cost nothing. The
  kernel's classifier takes a millisecond or more a point on a gear or a
  thread, so it is asked only where both solids' triangles do not prove the
  point outside (clear of them by twice their deflection, the winding number
  near 0): parts that stand side by side on a plate are settled without it,
  and nothing is called an overlap on triangles alone. Two solids the target
  already had, and the union left as they were, are not asked about each
  other.
- **What is gone.** A union cannot be smaller than its tool either (unless the
  tool is of solids that overlap). And a face of the target whose surface no
  face of the result has must lie in the tool or on it (for an intersection,
  outside it or on it), or on the result's boundary all the same; of a union
  and an intersection the tool's faces are asked the same against the target
  (`LostFace`). A cut the kernel could not do can come back empty, and an
  empty cut deletes its body.

These three sample, so they can miss, and what they measure must be wrong by
more than the operands' tolerances and the fuzzy value. Of 18000 booleans on
6000 random pairs (one to five primitives each on a 5 mm grid, most pairs
sharing surfaces, every result weighed against a Monte Carlo volume) 49 used
to be kept wrong, by up to the whole body, and 2 still were, both by a loose
vertex.

- **A loose vertex.** Reaching by the operands' tolerances, the checks above
  are blind within twice the loosest of them, and a vertex the kernel leaves
  at millimetres hides exactly the place it went wrong. Asking points there
  does not help: the classifier calls ON everything inside a 3.3 mm vertex's
  tolerance and IN or OUT round it as the fat geometry falls. So when a
  vertex of the result or of an operand is looser than 0.1 mm
  (`kLooseIdentityMm`, the width a regeneration warns at), the result is
  weighed against the other booleans of the same operands, built on copies,
  non-destructively (`LooseIdentity`): `V(A u B) = V(A) + V(B) - V(A n B) =
  V(B) + V(A - B)`, and the same for the other two, to 0.2 % of the larger
  operand. Either witness agreeing keeps it, since one can be the wrong one;
  neither, or neither built, refuses it. A cone's rim touching a ball from
  inside left a 3.3 mm vertex on their union, which is right (4406.2 mm3,
  4405.4 +- 1.5 sampled), while the cone's intersection with the ball came
  out 76 mm3 short: the union is kept through its second witness, and the
  intersection of the cone with that union, 65 mm3 short, is refused. A
  union of three cylinders whose fuzzy retry came out 75 mm3 short is
  refused the same way (`tests/test_boolean_volume.cpp`). An ordinary
  boolean has no such vertex and pays one look at its vertices.

The faces are judged on every core, each worker with its own classifier and
context; the first wrong face in the result's face order is the one
reported, and a face the kernel fails on ends the check where the serial
walk ended it.

A `Boolean` feature also checks that the result is well formed
(`Measure::CheckGeometry`: BRepCheck, free edges, a cavity reaching outside),
and the two checks run side by side (`CheckedBooleanNamed`), each only
reading the result: on a fused wing they were a third of a fuse each, one
after the other, and the car's two wings build in 42 s against 47 s. The
reason reported is the one the serial order gave, the well-formedness
check's before the refusal's. Since that check has run BRepCheck over the
whole result, the refusal skips its per-face BRepCheck there
(`extraChecksWhole`): a valid whole has only valid faces, and an invalid one
is refused by the well-formedness check first, so the answer is the same.

The refusal is the feature's error, so it reaches the `regen` block of the
call that made it. It names the feature, the operation, the body, both
volumes and a point, and says what usually causes it: a tool that shares a
surface with the body. Stop the tool at the face where the surfaces meet, or
make it clearly larger or smaller than what it coincides with.

The check is not a proof. It samples one point per face, and a target face the
kernel should have split but did not is judged only if a vertex of it lies in
the tool's box.

### A face on the tool's boundary

`BRepClass3d_SolidClassifier` takes a tolerance and does not keep to it: a
point 7e-7 mm under a cylinder, asked at 5.8e-5 mm, is IN, not ON. Two
bodies that nearly coincide therefore had sound results refused for a face
"INSIDE the tool": of 200 random designs each united with itself moved 1e-6
mm, the fuzzy retry built the right solid in 43 that were refused for it.

So a face the classifier puts on the wrong side is measured before it is
refused (`LiesOnTool`): at the same interior point, at its vertices and at
the middle of its edges, every point on the wrong side must be within the
check's tolerance (1e-6 of the operands' diagonal) of a face of the tool. It
is excused only where the boolean left no loose tolerance (`LeftLoose`,
below): an exact union of that kind had every face and its volume right and a
vertex with a tolerance of 6.2 mm, and the classifier's answer was the one
sign of it. Only a result about to be refused pays for this.

### A refused boolean gets one fuzzy retry

Most refusals are coincident geometry, which OpenCASCADE's exact booleans
handle badly, and the model is usually reasonable: a slot exactly as wide as
the seat it opens, with its floor on the seat's axis (the cut came back
uncut), or two equal spokes whose axes cross 8 µm apart (the union counted
their overlap twice). So a refused result is not the last word.
`CheckedBooleanNamed` (`src/core/BodyMode.{h,cpp}`) runs the boolean, checks
it, and on a refusal runs it ONCE more with OCC's fuzzy option
(`SetFuzzyValue`), then checks that result the same way. It serves every path
the check runs on: `ApplyBodyMode` add and cut, and the `Boolean` feature
(union, subtract and intersect), where the retry must also pass the feature's
BRepCheck, and a result that fails BRepCheck is retried too.

There is no other answer to fall back on. A cut's solid that lies inside the
tool at the points asked is not dropped from the result: in the ball's case
above that solid is the whole ball, and the part of it the cut should keep
would go with it.

- **Kept:** the feature carries a warning, so it reaches the `regen` block of
  the call that made it: the operation "needed OpenCASCADE's fuzzy option at
  0.0029 mm", followed by what the exact result got wrong.
- **Refused again:** the refusal is the exact result's, followed by
  "Retried with OpenCASCADE's fuzzy option at X mm (1e-05 of the smaller
  operand's size), and that was refused too:" and the retry's own finding.

**The tolerance** is 1e-5 of the smaller operand's bounding-box diagonal
(`FuzzyTolerance`), so it scales with the feature and stays far below any
dimension of it (0.0029 mm for a 290 mm spoke). The box is the tight one:
the conservative box bounds a B-spline face by every pole of its surface,
and a 10 mm face cut from a 2000 mm surface read 2828 mm across, putting the
retry at 0.028 mm, past where the window below starts merging geometry
(`[fuzzy]`). The fraction was measured,
because both ways of getting it wrong produce a result that PASSES the check:

- too small, and the kernel still misreads the near-coincidence. The jig slot
  came out 50-70 mm3 heavy at a fuzzy value of 1e-5 to 1e-4 mm, and right
  from 1e-3 mm up;
- too large, and it merges geometry it should keep. The flange and two spokes
  came out right up to 0.01 mm and 14 mm3 light at 0.029 mm (1e-4 of their
  size).

Both operands in those cases are about 290 mm across, so 1e-5 sits inside the
window with room either way. `tests/test_boolean_volume.cpp` pins both volumes
against an independent answer: the jig's section, and the wheel with the spoke
moved 0.01 mm off the crossing, built exactly.

**The retry is non-destructive.** It goes through `cad::BuildNonDestructive`
(`src/cad/NonDestructiveBoolean.h`), which sets the fuzzy value and
`SetNonDestructive` before the build. A refused retry leaves the operands in
the document, and a destructive fuzzy build would have written what it
computed at the fuzzy tolerance onto their edges for every later feature to
inherit.
A test counts the curve representations on the operands' edges across a
retry, and checks the same count sees the exact build's writes.

A full revolve's cut or add has one more: its seam is its profile, which
lies in the sketch plane, and a sketch drawn on a face of the body puts the
seam IN that face. A d2.5 sphere cut centred on a half revolve's cap beside
a fillet left the cap inside the sphere, exact and fuzzy alike. A solid of a
full turn is the same point set turned about its axis, so a refused one is
tried once more turned a quarter (`RevolveFeature::Execute`), which takes
the seam out of the plane; its names are the solid's. If that is refused
too, the first refusal is what the feature reports.

**Also retried**, because the exact result is already known to be wrong:

- a boolean the kernel does not complete (`BOPAlgo_AlertBuilderFailed`): the
  retry must also leave no loose tolerance, and if it fails the kernel's own
  failure is what is reported;
- a result that passes and is loose where its operands were not
  (`LeftLoose`): a tolerance that reaches a face it does not bound, which
  `check_geometry` calls invalid, or that closes a wide gap
  (`Measure::ToleranceGrowth`). The retry is kept only if it passes, is not
  loose and has as many solids; otherwise the exact result stays, as before.
  A union of two near-coincident bodies came out 5.9 mm3 heavy this way.

**What a retry may not do.** Its fuzzy value can be wider than a gap the
model was given, and a designed gap of 0.0002 mm between two parts is then
closed without a word. So a retried union that has fewer solids than its
operands is refused when solids that stand apart, measured, were joined
(`ClosedGap`: "it closed a gap of 0.0002 mm between solids that stand
apart"). Its volume must lie between the larger operand's and the sum of
both, and a retried cut takes no more than the tool (`OutOfBounds`). A slit
that narrow inside ONE solid is not seen by either; the warning says the
tolerance it was closed at.

A retry runs only after a result is found wrong, so a document that builds
cleanly pays a read of the result's tolerances for it.

### Two shells that touch keep nothing of each other

A box less a cylinder lying inside it against a wall is one solid with a
void, and a ball standing on a block is two solids of one body; the
boolean gives each its own shell, but leaves the line or the point of
touch in the face it lies on as an INTERNAL edge or vertex. Against the
cavity, the wall's triangles ended on the line as the cavity's did, so the
exported mesh was one piece and a consumer that counts shells (a print
check, the kernel cases) saw no void. Under the ball's pole, every boolean
of the pair with an exact copy of it lost the ball or kept both copies, and
was refused. `topo::BooleanNamed` rebuilds every face that carries an
internal edge or vertex bounding a face of ANOTHER shell without it, before
the result is named (`DropTouchesOfOtherShells`, `ElementHistory.cpp`; its
history is merged into the boolean's, so the face keeps its name). The
volume and the B-Rep's validity are unchanged (`tests/test_boolean_volume.cpp`,
"A cavity touching the outer skin along a line meshes apart from it" and
"A ball standing on a block is cut by its own copy";
`solidcore/booleans/17439-cylinder-cavity-*`).

## Bounding boxes are memoized on the shape

`CADShape::GetBoundingBox` is memoized on the `CADShape` itself, one slot per
flavour (conservative, tight). A slot is filled lazily and dropped by
`CADShape::SetShape`, the only thing that replaces `m_shape` (gated by
`tests/test_conventions.cpp`), so an in-place transform cannot bypass it. A
regeneration builds new shapes, which start cold.

A copy made by `Transformed` through quarter turns and a translation (every
basis entry 0 or +-1) carries the tight box, permuted: the permutation is exact,
and CAM frames every body of a job through such moves (laid on a face, flipped,
a placement turned). Any other angle starts cold. The conservative box is not
carried: it is bounded in the frame it was taken in. A job's bodies are warmed
on their SOURCE documents' bodies (`ui::JobBodies`), which outlive the job's
copies, so returning to a job tab framed by quarter turns pays nothing; the
stock and machine boxes a job tab draws every frame are memoized in
`CamTool.cpp` on the job's geometry and the setup less its operations.

A copy at any other angle (a rotary index of 30 degrees) is a new object each
time a job tab frames it, so the TIGHT box is also remembered beside the
object, keyed on its TShape and its location's transformation (an unlocated
shape's too: a regeneration that hits its cache hands back the cache's copy
of each body, which never saw the box the live copy paid for, so a batch of
`set_material` and `set_appearance` on a part of seven swept pipes measured
every body's box again for every call, 4.3 s a batch, and now none): the same TShape at the same placement is the same point set,
so a framing done again reads the box the first one paid for, and returning to
such a job costs what a quarter-turned one does
(docs/cam/gui.md#job-tab-frame-cost). `CADShape::RememberTightBox` puts a box
computed elsewhere -- by the worker that pays a project's job tabs off the
frame, on detached copies -- under a framing's identity.
`frametime/job_tab_idle_and_switch` bounds both costs
(docs/rendering/frame-pacing.md#tests).

A caller about to read many cold tight boxes warms them first with
`CADShape::WarmTightBoxes`: the surfaces are bounded on `parallel::For`
workers, shapes sharing a TShape by one worker, and every memo (and the
located-box entry) is written on the calling thread. The workers only read
the geometry, never the triangulation, so no worker writes to a shape.
`ui::VisibleSceneBounds` warms a tab's bodies this way before a tight fit
([opening a big assembly](../assemblies/README.md#opening-a-big-assembly));
`tests/test_cadkernel.cpp` holds the warmed boxes to the one-thread ones.

**A body's curved faces are bounded side by side.** `AddOptimal` searches a
torus, a B-spline or a surface of revolution for its extremes, which is most
of a cold tight box's time, and a body turned into a frame nothing has asked
about pays it for every such face: `mass_properties`' own-axes box
([the oriented box](../inspect/README.md#the-oriented-box)) turns each part
into its principal axes, and that was 20 s of the Formula Student car's 30 s
of `mass_properties` after an open, one face after another on the calling
thread. The faces the memo does not hold are bounded on `parallel::For`
workers, each into a box of its own, and the boxes joined afterwards; a
union is a minimum and a maximum per coordinate, so the order changes no bit
of it. The own-axes box warms its pieces together (`WarmTightBoxes`) before
it reads them. `test_cadkernel.cpp` holds the box of a body of many tori to
the one-thread one, turned and not.

`mass_properties` reads its boxes from the same memos: each body's tight box,
and the total's grown from them (an assembly's occurrences through the
located-box cache), so a repeat call on an unchanged part costs a millisecond
where bounding the total afresh cost five seconds on a worm wheel.
`measure_smoke` holds the repeat to a tenth of a second of the app's CPU.

The per-shape memo lives inside the object: a shape's address-based id is
recycled by the allocator, so an outside cache keyed on the address alone
could hand a freed shape's box to whatever lands at that address next. The
located-box memo beside it holds a handle to each TShape it keys on, as the
volume cache does, so an address it keys on is never reused while the entry
lives; it is a bounded ring (1024), and opening a project empties it.

The conservative box uses `BRepBndLib::Add` with `useTriangulation = false` and
the tight one `AddOptimal`, face by face. `AddOptimal` bounds a face's surface
over its UV rectangle, which on a trimmed sphere holds more of the sphere than
the face keeps (a sphere cut patterned about Z read 4.5 mm past the body), so a
face on a plane, cylinder, cone or sphere is bounded by its edges and vertices
instead: a coordinate has no extreme inside such a face that its boundary does
not reach, except a sphere's six points centre ± r along an axis, which count
when they lie on the face. Any other surface is `AddOptimal`'s, except where
`AddOptimal` throws: an offset wall whose normal is undefined somewhere has no
second derivative there, and that face is bounded as `Add` bounds it, looser
but never smaller than the face (a shelled random design's box along its own
axes, `[measure][mass]`). Neither is mesh-derived: a box from the
tessellation is inflated by the deflection, so a part's size would change the
first time anything drew it.

A curved face's own box (the `AddOptimal` branch) is remembered too, by the
face's TShape and location (`FaceBoxCache`, a ring of 16384 holding each
face's handle; `ForgetSharedTightBoxes` and `ForgetUnheldShapes` empty it
as they do the located-box memo). A boolean keeps every face it does not
cut, so the new body after a hole holds its argument's own face TShapes and
only the faces the hole made are bounded again: `AddOptimal` samples each
B-spline and torus surface with a particle swarm, and a mounting hole in the
rear wing (a few hundred such faces) spent three quarters of its cut
re-bounding faces it never touched. The memo keeps the `Bnd_Box`
`AddOptimal` made and adds it as computed, so a box is the same bits from
the memo as from a cold ask (`ExactBoxUnmemoized`, which reads and writes
no memo); `test_cadkernel`'s "a cut bounds only the curved faces it made"
holds both.

Per-frame callers (preview handles, the section tool's anchor and hit test,
`ui::VisibleSceneBounds`) ask for the same bounds several times a frame;
without the memo each call walks the whole B-Rep. Filling a slot writes to the
shape, so it follows the OCC lazy-cache rule: the parallel sweeps warm bounds
single-threaded before workers start.

### Body measures off the frame

A worker may measure a body for the memos without writing them: on a deep
copy (`DetachedUnlocated`), `ExactBoxUnmemoized` gives the exact box and
`OwnIntegralUnmemoized` the volume integral the volume cache keeps (the
shape unlocated and forward); the main thread then files them under the
document's shape (`RememberTightBox`, `RememberOwnIntegral`), and `HasVolume`
says whether a volume is a memo read. The copy's numbers are the original's
bits. The `body-measures` job is built on them
([long operations](../ui/long-operations.md#body-measures)).

## Face lookups are indexed

Faces and edges are named by index -- a face by its place in
`TopExp_Explorer` order, an edge in `TopExp::MapShapes` order -- so every
question about "face i" (`FacePlane`, `FaceAxis`, `FaceIsCylinder`,
`FaceExtent`, `FaceSnapPoints`, `FaceCorners`) has to find face i first. Each
used to walk the shape to it, and the snap and corner queries mapped every
edge of the body besides. On a machined part that is nothing; on an import it
is the cost: a hole-seat search beside a 71,000-face vendor assembly asked
`FacePlane` of each face in turn, each walk half the shape, and one screw did
not answer in five minutes.

A shape's **face table** (`FaceTable` in `CADKernel.cpp`) holds its faces in
explorer order, its edge map (built the first time an edge index is asked
for) and each face's box (`BRepBndLib::Add` on the triangulation where there
is one; filled the first time a box is asked for). It is keyed like the face
frame memo, on the TShape, its location and its orientation, all three of
which steer the explorer; a short ring (16 shapes) holds them, each holding
its TShape, and `ForgetUnheldShapes` lets them go with the other memos.

`CADShape::FacesNearLine(point, direction, tolerance)` reads the boxes: the
indices of the faces whose boxes the line passes within the tolerance of. A
search for something ON a line asks it before it asks any face what it is:
a screw's hole seat and bore are faces with a circle centred on the screw's
axis, so only faces the axis passes can be either
(`assembly::FindHoleSeat`, [attached and
mated](../parts/README.md#attached-and-mated)), and a ray down a screw's axis
can only cross faces its line passes, so `parts::TraverseAxis` casts at those
alone (`cad::FacesAt`, `cad/LineFaces.h`; [what the axis
crosses](../parts/README.md#fitting-a-fastener-what-the-axis-crosses)). The
boxes are a filter, never tight, so the caller still checks every face it is
handed. A box built from a triangulation is grown by its deflection, so it
holds the face, not just the mesh.

## Hole cutters: compound when disjoint

`HoleFeature` combines its cutters into one compound when no two holes overlap
(checked on each hole's outer radius, counterbore and countersink included);
fusing them one at a time is O(n²) in the accumulated tool. If any pair
overlaps it fuses all the cutters, because a boolean against a compound whose
pieces interfere fails outright.

## Importing parts

`import_parts {path, parts: [name]}` (`ui::ImportParts`,
`src/ui/ProjectImport.cpp`; the row in `src/remote/RemoteProject.cpp`,
`NotInBatch` because it reads a file) copies part documents from a saved
project into the open one: a bracket drawn once, taken into every project
that needs it. An assembly, with its parts and the variables they read, is
[`import_assembly`](../assemblies/README.md#importing-an-assembly)'s. Each part comes whole -- its features with their parameters
and expressions, its own variables and configurations, its baked bodies,
materials and appearances, mass overrides, part mass and source -- under its
name, and the tab in front stays in front. A source of one document (a lone
`.lob` or `.json`) holds one part, named after its file; its variables come
along as the part's own.

**It reads, it does not build.** Each part is loaded as an open loads it,
in its own project's scope, from its baked geometry where that still
matches its features, then pointed at the open project's scope, where
every feature is found cached. Its input hash
([input hashes](../scripting/rpc.md#input-hashes)) is the one it had where
it came from, so a requirement checked on it reads current, and still does
after a save and a reopen. The reply's `rebuilt` says when a part was built
instead: its saved geometry was not usable, or a copy in it was renumbered
(below), which re-keys that feature.

**Ids.** A part keeps its document id when the open project never handed
that id out (it is at or above the project's allocator); otherwise it
takes the next free one. An id below the allocator may still be named by a
requirement or a simulation of a deleted document, which would then
resolve to the import. A copy inside the imported parts -- a
[Derived](derived.md), a hole pattern's copy -- names its source part by
id, and follows it to its new one.

**Refused, changing nothing** -- every check runs before the open project
changes ([a refused call changes nothing](../scripting/rpc.md#a-refused-call-changes-nothing)):

- a path that is not a project, a name the file does not hold (naming the
  parts it holds), an assembly or other document named as a part;
- a name the open project already has, or a name listed twice: names
  address tabs, and two are never merged;
- a copy whose source part `parts` does not list, naming it, a part that is
  a route's or a spring's output (its assembly writes it), and one with an
  Opening feature or a swept volume, which an assembly writes or feeds;
- a project variable the part reads that the open project lacks or gives
  another value, and a table it reads that is missing here or holds other
  cells: the part would build as another part under the same name;
- a generated component whose namespace and key a part here already has;
- a part that does not read whole (a lossy load, [a lossy
  load](../versioning/README.md#a-lossy-load)).

Its drawings, simulations, assemblies and requirements stay in the project
it came from. The read runs off the frame
([long operations](../ui/long-operations.md#importing-from-a-project)), and
the import is one undo step
([undoing an import](../assemblies/README.md#undoing-an-import)). `tests/test_import_parts.cpp` and `tests/import_parts_smoke.py`
hold it to this, and `refused_calls_smoke` to its refusals.

## Code map

| where | what |
|---|---|
| `src/core/Document.{h,cpp}` | feature list, parameters, `Regenerate`, cache, rollback |
| `src/core/Feature.h` | `Feature`, `Body`, `RegenContext`, the stored (legacy) primitives |
| `src/core/Primitives.{h,cpp}` | the Box/Cylinder/Sphere tool: `on`, defaults, the sketch and solid it expands to |
| `src/core/features/` | one file pair per feature type |
| `src/core/DirectEdit.{h,cpp}` | what the direct edits share: resolving and fingerprinting faces, the checks, naming, Add the feature |
| `src/core/BodyMode.{h,cpp}` | new-body/add/cut, pattern instance fusing |
| `src/core/ElementMap.h`, `src/core/ElementHistory.{h,cpp}` | toponaming |
| `src/core/PlanarCorners.{h,cpp}` | a chamfer's corners put where its planes meet |
| `src/core/sketch/SketchProfile.{h,cpp}` | loops, profile faces, named prism/revolve builders |
| `src/core/AxisRef.h` | the shared axis reference |
| `src/core/features/CradleFeature.{h,cpp}`, `src/core/mesh/Field.{h,cpp}`, `src/core/MeshOperand.{h,cpp}` | the Cradle, its pocket, a body as triangles for a mesh operation |
| `src/core/MeshFit.{h,cpp}`, `src/core/mesh/Grow.cpp`, `src/core/mesh/Fit.cpp` (`FitRobust`), `src/core/DatumFrame.{h,cpp}`, `src/ui/FitTool.{h,cpp}` | a primitive fitted from a point, the datums that keep it, a datum as a mate's frame, the Fit tool |
| `src/core/io/SerializeFeatures.cpp` | feature JSON, `kFeatureTypes` |
| `src/cad/CADKernel.{h,cpp}`, `src/cad/FaceSelector.cpp` | OCC wrapper, face/edge picking |
| `src/remote/RemoteModeling.cpp` | modeling RPCs |
| `src/ui/FeatureEditor.cpp`, `src/ui/FeatureTreePanel.cpp`, `src/ui/PreviewFeature.cpp`, `src/ui/Toolbar.cpp` | editors, tree, create-with-preview, toolbar |

## RPCs

`add_feature` (JSON dialect = `feature_types`), `modify_feature` (replaces the
whole spec, keeps the id, the name and what set_material, set_mass_override
and set_appearance put on it unless the spec names them:
[modify keeps what it does not name](../scripting/rpc.md#modify-keeps-what-it-does-not-name)), `delete_feature`, `suppress_feature {feature_id,
suppressed}`, `set_rollback {feature_id | index}`, `set_material` and
`set_appearance` (`{feature_id | body | body_name}`, on the body's creating
feature; `set_material` naming none sets every body of the part in one undo
step; a Boolean, pattern or Split's body continues its source's material:
[the feature that holds a material](../rendering/materials.md#the-feature-that-holds-a-material)),
`project_geometry`, `update_derived`, `set_derived_follow`, `derive_occurrence`
(`src/remote/RemoteModeling.cpp`), and there too `check_literals` and
`extract_variables`
([../variables/README.md](../variables/README.md#literals-that-should-be-expressions));
`list_elements`, `curve_points`,
`tube_schedule`, `grow_faces` ([Delete Face](#delete-face)) and
`fit_primitive` ([fitting a primitive to a mesh](#fitting-a-primitive-to-a-mesh)),
`read_round` and `read_thread` ([reading a round](#reading-a-round-off-a-scan)
and [a thread](#reading-a-thread-off-a-scan) off a scan)
(`src/remote/RemoteMeasure.cpp`). A direct edit that would not build is
refused by `add_feature` and `modify_feature` ([Direct edit](#direct-edit)); an element
query in a blend's, Shell's or Draft's field is resolved by both
([selecting by query](#selecting-by-query)). `get_state` lists each
feature with its error, warning, `suppressed` and, for a Derived, `stale`.

## GUI

The part toolbar (`DrawModelToolbar`, `src/ui/Toolbar.cpp`) has one
`###tb_*` button per creation tool; each opens a preview with a tool window
and Accept. The feature tree's context menu has Edit, Rename,
Suppress/Unsuppress, Rollback to here / Roll to end, and, where they apply,
Reattach face… (a face-attached sketch), Pick edges… (a fillet or chamfer
with a dangling edge) and Pick faces… (a direct edit), and on a feature
whose pick covers more or less than it did the re-pick its error names
("Use the whole edge", `###feat_repick`,
[pick counts](toponaming.md#pick-counts)). The four direct
edits share one toolbar flyout, `direct` (`###tb_delete_face`,
`###tb_offset_face`, `###tb_move_face`, `###tb_replace_face`). An errored feature is red with its message as the
tooltip. View > Show Element Names labels the hovered face with its name.

## Random designs

`tools/fuzz.py` (the command line) and `tools/fuzz_design.py` (the generator,
the checks and the minimiser) build random designs against headless
instances and check every one from outside.

A **design** is a seeded sequence of steps chosen by `random.Random(seed)`
against the state the steps before it left (list_elements, sorted by name):
a base — a Box on Top, a sketched profile (a rectangle, a polygon, a
rectangle closed by an arc, a notched one) extruded, or a section revolved
part or all the way round, sometimes touching the axis — then up to eight of
an extrude add, cut or new body on one of the body's own planar faces, a
Box, Cylinder or Sphere on a face, a Fillet or Chamfer of one to three
edges, a Shell with one open face, a Hole (through, blind or drilled), a
Pattern of the last step (linear, circular or mirror), a Draft and a
Boolean. Placements snap to a 2.5 mm grid and sizes are fractions of the
body's own extents, so coincident faces, tangencies and seams come up as
they do in real parts. Every feature's id is pinned from its step's index,
a step names an earlier one as `{"$step": k}` and a face, an edge or a body
by where it is (`$face`, `$edge`, `$body`), resolved at run time — so a
replay, a reopen and a minimised design all name the same features.

**After every step**, from the call's own answer and one `check_geometry`:
the answer is well formed with no `nonfinite`; every failed feature states
its measured condition; every body has a finite positive volume and a solid;
the geometry is valid; the volume moves the right way (a cut, a Hole or a
Shell never adds, an add never removes, a new body adds exactly one body and
leaves the rest alone, to 1e-6 of the part's volume); and a cut stays inside
the MEASURED box (`mass_properties`) of what it cut. **At the end**: the
accepted steps replayed as one `batch` into a new part tab equal the
incremental part (every body's volume, bbox and solid count to 1e-9
relative, and the replay's own regeneration clean); undo to the start leaves
no bodies and redo to the end gives the same bodies; and a save and reopen
gives them again. Before those, the finished bodies' `check_geometry {deep:
true}` goes into the seed's file as its `geometry`
([the record](../inspect/README.md#the-record-of-real-parts)), which no
outcome reads. **Three Boolean identities** per seed, from two primitives
made as new bodies on the grid: `V(A∪B) + V(A∩B) = V(A) + V(B)` and
`V(A−B) = V(A) − V(A∩B)` to 0.2 % (an empty intersect or subtract counts as
0).

A seed comes out `clean`; `limit` (a Fillet, Chamfer, Shell, Draft or Hole,
or an intersect or subtract whose result is empty, refused with a message:
undone, counted by its gist, and the design goes on — not a failure);
`generator` (the RPC refused a call the generator made: the generator's
bug); or a finding: `boolean_failed`, `invalid`, `wrong_way`, `identity`,
`rebuild`, `reopen`, `undo`, `message`, `internal`, `nonfinite`, `crash`,
`hang`, `leak` (failed in a reused instance, clean in a fresh one: state
the previous seed left behind, or a kernel answer that follows shape
addresses, for which the fresh instance was only a luckier draw), or one
of the seven `--metamorphic` classes:

- `moved`: replay every accepted step translated `(1000, -700, 300)` mm and
  turned `37°` about `(1, 2, 3)` (world planes mapped to a `DatumPlane` where
  supported): refusal/acceptance, volume within the two builds' slack
  (below), solid count and face count must match. A primitive placed `on` a
  face gets a datum through the moved face's centroid, the origin its
  `offset` is measured from, with the original face's axes carried through
  the motion; one through the selector's `near` point, which only finds the
  face and can lie off it, put a sphere 2.5 mm from where the first build
  had it (`tests/fuzz/cases/moved-38.jsonl`, `moved-3.jsonl`).
- `mirror`: a mirror `Pattern` of the final body must leave a valid copy with
  `2 * V(a)` within the slack and matching face counts by surface kind.
- `order`: each `Fillet` or `Chamfer` of two or more edges rebuilt with its
  edges reversed must match outcome, volume within the slack, bbox, and
  element names.
- `self`: `A - A'` empty, `A u A'` and `A n A'` valid, of `V(A)` within A's
  slack and of A's solid count, and `A u A''` (`A''` translated `1e-6` mm
  along a seeded unit direction) valid within `area * 1e-6` of `V(A)`: each
  face of that union is one copy's or the other's. `A'` is the design run
  again in the same part, and in a part of its own when the second run did
  not give A (an add of it can land in the first body).
- `split`: a `Split` at the mid-plane of the largest extent produces valid
  pieces whose volumes sum to `V(A)` within the slack.
- `step`: `export_step` + `import_step(keep_origin: true)` preserves validity,
  body count, volumes within the slack, solid and face counts, and the last
  `Fillet`/`Chamfer` replayed onto the pre-blend STEP import matches the
  built result.
- `scan`: stepping the base height and first sized later feature across 50
  values `0.01 mm` apart checks the base against its closed-form volume to
  `1e-9` relative, and checks later steps for mid-range refusals or volume
  jumps.

**The slack.** Each of these builds one solid twice, by another path, and
two valid B-Reps of one solid are not one number: OpenCASCADE holds each to
its tolerance (approximated intersections and blends, edges known to within
their tolerance, never less than Confusion, 1e-7 mm), and each volume is
integrated with the uncertainty `cad::Integrate` reports. So two volumes
agree when they differ by no more than the sum of each body's `area *
max(tolerance, 1e-7 mm) + volume_uncertainty` (`mass_properties`'
`surface_area_mm2` and `volume_uncertainty_mm3`, `check_geometry`'s
`max_tolerance_mm`; `_volume_slack` in `tools/fuzz_design.py`). A fixed
`1e-9` relative held a sphere cut or a fillet tighter than its own B-Rep is
defined; doubles at a metre (2e-13 mm) and STEP's 12-digit reals (5e-10 mm
at a metre) sit far under it. A face count, a solid count and a refusal are
still held exactly.

`--metamorphic` draws any randomness from a second `random.Random(seed)`, so no
seed builds another design and `GENERATOR_VERSION` stays untouched.
A message's **gist** is its class and first
60 characters less digits, and the report groups seeds by it.

`run --mesh-body` makes every design's second step a closed
[mesh body](../interchange/README.md#mesh-bodies) (a sphere of radius 10,
across, beside or clear of the base), so every feature that reads a B-Rep
meets one it must refuse by name.

    tools/fuzz.py run --from 0 --count 1000 [--jobs N] [--timeout 90] [--out DIR] [--metamorphic]
    tools/fuzz.py one SEED [--design] [--minimise] [--metamorphic] [--asan] [--keep]
    tools/fuzz.py replay CASE.jsonl [--metamorphic]
    tools/fuzz.py self-test

`run` gives each worker one headless instance (`smoke_app`'s isolation),
`new_project` between seeds, a fresh one every 50 seeds and after any
failure; a failing seed is run again fresh before it is reported. `--jobs`
comes from free memory, never the core count. It writes one JSON per seed,
the crash handler's report beside a seed that crashed, and `report.md` (the
outcome table, the gists by count, the slowest seeds) under untracked
`scratch/fuzz/`. It holds the build directory's lock shared, as
`tools/ctest` does, so a build waits for it instead of relinking the binary
under it. A seed the run itself could not run is `launch` (no instance
would start) or `harness` (the script raised), and one with no file is
`missing`; the report names all three by seed as NOT RUN, and the run exits
non-zero. A worker used to die on the first instance that would not start,
and the seeds it had left read as seeds that had stopped failing. A run longer than the 600 s tool cap goes in the
background. `one --minimise` drops steps (with the steps that name them)
while the failure keeps its class and gist, then rounds the numbers, queries
`query_geometry` on the failing step's picks (`dihedral_deg`, `tolerance_mm`,
the signed and unsigned `min_curvature_radius_mm`, and for each face beside
a picked edge the `width_mm` and `concave_radius_mm` a round there meets;
`fuzz_conditions_smoke` holds them to a real blend), and writes the case: a
header `{"fuzz": {seed,
class, gist, generator, design, conditions?}}` (`conditions` is `{error}`
when the replay that asks for them crashed or hung the instance), then the
minimised design's
`--record` session, which
`python/lobole/replay.py` plays by hand (it skips the header). A failure
that depends on timing is replayed under `tools/with-cpu-load.sh`.

A fixed case lands in `tests/fuzz/cases/<class>-<seed>.jsonl`, which
`fuzz_corpus_smoke` replays (both as recorded and with every check, the
metamorphic ones too for a case one of them found); one not
fixed goes to [known-bugs.md](../known-bugs.md) with its case in
`tests/fuzz/open/`, which nothing runs until it moves. `tools/fuzz.py case
RUN/<seed>.json` writes a case cut at its failing step, for a failure fixed
before it was minimised.
`fuzz_seeds_smoke` (headless suite) runs a fixed list of seeds (`0..39`,
kept fixed so [the action matrix](#action-matrix) stays aligned), four at a
time and each in an instance of its own, running `--metamorphic` on every seed outside
`OPEN_METAMORPHIC` and baseline checks + boolean identities on all 40; seeds
that fail `--metamorphic` are in [known-bugs.md](../known-bugs.md) until
fixed. It then
runs one seed (`DETERMINISM_SEED`) with every check in two fresh instances
and fails on any answer that differs between them, less what names the
instance (its session, scratch paths, temp files, a document's instance
number): a seed builds the same design and gets the same answers every time.
`fuzz_design.py`'s self-test, run first, plants one failure per check (including
every `--metamorphic` class) and verifies that a failure planted at step 5 of
8 that needs step 2 minimises to `[2, 5]`; `fuzz_selftest` runs it with
`tools/fuzz.py self-test`, which also plants an instance that will not start
under a worker and expects its seed reported as not run.

## Kernel cases

`tests/kernel_cases/` holds small cases whose answers were worked out by
hand, most of them at a coincidence, a tangency or a geometric limit: a cut
tangent to a face along a line, a tool 1e-6 mm into or out of the stock,
holes touching at one point, a round as wide as its face.
`tools/kernel_cases.py` builds each over the RPC and holds it to its answer;
[kernel-cases.md](kernel-cases.md), generated from the same rows, says how
many pass, which fail and under which entry, and what is not translated.

**The cases are copied, never edited.** `solidcraft/<area>/<id>/` is
SolidCraft's kernel rig (`recipe.json`, a command script, and
`expected.json`, its answer: `source: analytic` with the derivation in
`method`, or `source: invariants`), byte for byte, with a graded ladder on
one 60 x 40 x 20 stock. `tools/kernel_cases.py vendor --from CHECKOUT`
copies them and writes `SOURCE` (the repository, the commit, every file's
SHA-256); the runner refuses a tree that differs. `solidcore/<area>/<id>/`
holds the `expected` block of a case solidcore added later, beside a recipe
written here from the entry's description (solidcore's entries are kernel
calls on recorded bodies, not scripts), the body rebuilt from the
description and the recorded vertices; where it needs a command with no
translation (a fit-point spline, a surface loft, a coil of a sketch, a
face split) the recipe still says it in SolidCraft's words and the case is
untranslated. `lobole/<area>/<id>/` holds cases written here from the
start: the [hull recipes](#hull-recipes). `LICENSES.txt` says what was
taken and under which licence. The answer never comes from a kernel,
theirs or ours.

**A recipe is translated at run time** (`tools/kernel_cases_translate.py`)
into the steps [the reference parts](reference-parts.md) run, with its
`base` chain's commands first; nothing translated is committed.

| recipe command | becomes |
|---|---|
| `solid.box`, `solid.cylinder` | a Sketch on a plane `{origin, normal, uAxis}` at the corner or base, and an Extrude |
| `solid.sphere`, `solid.cone`, `solid.torus` | a section Sketch and a Revolve about a `custom` axis |
| `sketch.create` with lines, rectangles, circles, arcs, slots, rounded rectangles, polygons, an ellipse, a control-point spline | one Sketch, sent when a feature first uses it; SolidCraft's named planes are written out as frames (its XZ faces +Y), never left to `Top`/`Front`/`Right`, and a sketch on a face takes SolidCraft's frame for that face |
| `solid.extrude` | Extrude: `distance`, `direction`, `taper` as `taper_deg` with its sign turned, `through_all`, a `profiles` pick by a point as `regions` |
| `operation` `new` / `join` / `cut` | `mode` `new_body` / `add` / `cut`; a target named in a part of several bodies is a new body and a Boolean against it |
| `solid.combine` | a Boolean per tool, chained on the result |
| `solid.fillet`, `solid.chamfer` | Fillet, Chamfer, each edge a `$pick` at its point |
| `solid.shell`, `solid.offset_face`, `face.delete`, `solid.draft` | Shell, OffsetFace, DeleteFace, Draft, faces by `$pick` |
| `solid.hole` | a point Sketch on the face at `position` and a Hole; a `thread` is a tapped fit |
| `solid.revolve`, `solid.loft`, `solid.sweep`, `solid.thread` | Revolve (its axis pointed so a part turn goes toward the sketch's normal, as SolidCraft's does), Loft, Sweep, Thread |
| `solid.pattern.*`, `solid.mirror`, `solid.split_body` | Pattern (a total `angle` divided into the step between copies), Split |
| `parameters.add`, `construct.plane.offset` | nothing sent: an expression is evaluated, a plane kept as a frame |
| `solid.convex_hull` (Loböle's own: the [hull recipes](#hull-recipes)) | a ConvexHull of the named `bodies` (every body, when none are), `deflection` as `deflection_mm`; the hull is the one body the case is graded on |
| `file.insert_step`, `file.export` (STEP), `file.export_step`, `file.new` | `import_step` with `keep_origin` (a STEP or an IGES), `export_step`, `new_project`; `$CASE/` is the case's directory and `$OUT/` the run's scratch, and a body named before a `file.new` is the re-import's when it brings one body |

A command or a parameter with no counterpart is not approximated: the case
is `untranslated`, naming it (a second radius or a setback on a fillet, a
two-distance chamfer, an outward shell, a pattern in two directions, a cut
with several targets, regions that come from crossing curves, every command
outside the table). A `$pick` that finds no element, or more than one, makes
the case `untranslated: ambiguous pick`, never the nearest one; the one
exception is SolidCraft's own rule, that a seam or a tangent join passing
through the point gives way to the real edge there. A body a later command
names that has no `created_by` of its own (a split's piece, a pattern's
copy, a lump) is untranslated too. `inspect.measure` and `document.inspect`
build nothing and are skipped. A mesh's import and conversion (`file.insert_mesh`, `mesh.convert`) and
the exports to other formats are not translated.

**What a case is held to.**

- `body_count` (solids: two lumps one feature left in one body are two,
  unless the case states its `shells`, which is how it says one body has
  several),
  `volume_mm3`, and `area_mm2`, `center_of_mass` and `bbox` where given, from
  `mass_properties`; every body valid and closed by `check_geometry`. A
  volume or an area is held to half a unit in the last digit the case
  states, never tighter than 1e-9 relative, or to the case's own
  `tolerance`; a `[min, max]` is inclusive. A figure whose uncertainty
  (`volume_uncertainty_mm3`, `area_uncertainty_mm2`) is wider than that
  room is a `volume` failure even where the figure itself lands inside it
  ([the integrator](../inspect/README.md#the-face-by-face-integrator)).
  A coordinate is held the same
  way, and a box's side stated as a whole number to 1e-4 mm. SolidCraft's blanket
  1e-3 is not used: the near-tangent ladder's answers differ from the
  stock's by 2e-7 of it.
- `faces` where given, as their own class (`topology`), so a right volume
  on the wrong faces is told apart from a wrong volume. The cases count a
  whole analytic surface once, so faces that share a smooth edge and lie on
  one plane, cylinder or sphere are counted as one (`list_elements`): the
  coplanar faces an `add` leaves unmerged until a Refine do not fail a
  case. `edges` and `vertices` are not graded: SolidCraft counts a chain of
  edges once, and no RPC lists the vertices a chain joins at. `shells` and `watertight` are read off an STL exported at the
  case's `mesh_mm` (0.01 mm), its vertices welded at `weld_mm` (1e-4 mm):
  every edge used by exactly two triangles, and the connected pieces
  counted.
- `outcome: refused`: a call is refused, or adds a feature that fails to
  build, with a message that states a condition (`fuzz_design.measured`),
  and the bodies are as they were. The wording is ours, so `refusal` is not
  matched as text, with one exception: where it states "the largest radius
  (or distance) that fits is N" and our refusal names a size too (`fits`
  on the diagnostic or the failed row: [the size that
  fits](#the-size-that-fits)), the two agree to 2 % (`fits_mismatch`;
  ours is a size that built, rounded down to three digits). A refusal that
  found no size at all is not compared. `solid_or_refused` takes either.
- Never a crash, a hang (120 s a case, or its `timeout_s`; the instance is
  killed by pid), an `internal` error or a non-finite number.

A built case's outcome also carries the
[geometry record](../inspect/README.md#the-record-of-real-parts) of its
bodies (`--results`, and every shard of the configuration run under
`build/records/`), which grades nothing; `run --deep` adds the deep check
to it.

**A failure stays visible, and fails when it stops.**
`tests/kernel_cases/status.json` holds one sorted line per case: `pass`,
`untranslated: <what>`, or `known: <class> (<entry>)`. The classes are
`volume` (a measure or the body count), `topology`, `invalid`, `accepted`
(a case that must be refused and built), `crash`, `hang`, `internal`, each
naming its [known-bugs](../known-bugs.md) entry, one per defect; and
`refused`, a clean refusal of a case that has an answer, which is not a bug
but something [not built](#not-built), and names its line there. A run fails
on a `pass` that no longer passes, a `known` case that passes ("remove the
row and its entry") or fails with another class, an `untranslated` case that
now translates, a failing case with no row and a vendored case missing from
the file. `bless` writes every row but the `known` ones, which are edited by
hand, and refuses while a failing case has none; it also writes `slow.json`,
the cases that took over 3 s.

`tests/kernel_cases/accepted.json` holds what each passing case measured
when it was last blessed: body count, volume, area, and the whole faces and
centre of mass where the case states them. A passing case that moves more
than 1e-9 relative (1e-6 mm for a coordinate) fails as `DRIFT`, naming the
number, because an `expected.json` that gives a `[min, max]` or three digits
passes anything inside them. The cases run single-threaded through one
integrator, so they reproduce to that; one that does not is investigated,
not given a band. `bless` prints what moved and writes it, leaving the lines
that did not move as they were, and the commit says why the others did. A
case that passes by being refused has no line.

### Hull recipes

`lobole/hull/` hulls each class of shape the ladder builds: primitives,
booleans, analytic and spline profiles, holes, threads, fillets, chamfers,
shells, patterns and the cumulative parts. A recipe is the ladder case
as its `base` and one `solid.convex_hull`; the hull is graded alone
(`mass_properties`, `list_elements` and `check_geometry` of that body),
the shape it hulls left as it is. They run with `--ladder` (and so in the
headless suite's `kernel_cases_ladder`), after its tiers, and are the area
`hull`. Each `expected.json`'s `method` works the hull out from how the
feature builds it, which is the rule below; where the nodes are not a
structure to work by hand (a sphere's staggered grid, a torus, a spline
face, a thread's crest) the volume is a range and the faces are not
stated.

**The rule.** ConvexHull hulls a body's B-Rep vertices and, where it has a
curved face or edge, every node of `BRepMesh_IncrementalMesh` at the
deflection d (0.002 of the sources' bounding-box diagonal, unless given)
and 0.2 rad:

- An edge is split at half of each (`BRepMesh_CurveTessellator`): a circle
  or an arc of radius r and span D is ceil(D / min(0.1, 2 acos(1 - d/2r)))
  equal chords from its start (`GCPnts_TangentialDeflection::PerformCircular`).
  On every ladder radius the 0.1 rad bound governs: 63 chords for a circle,
  32 for a half, 16 for a quarter, so a cylinder's hull is the prism on
  its inscribed 63-gon, (63/2) r^2 sin(2 pi/63) h.
- A cylinder face gets no node inside its edges
  (`BRepMesh_CylinderRangeSplitter`'s rows are empty).
- A cone face gets int(2 pi/Du) columns at u = 2 pi m/(columns + 1),
  Du = min(2 acos(1 - d/R), 0.2) at its largest radius R, in rows along the
  slant (`BRepMesh_ConeRangeSplitter`); a column between two vertices of the
  63-gon stands out of the face they make, so a cone's hull has 31 more
  facets in pairs or threes, each worked out (recipes 03 and 27).
- Every node is on the surface, so the hull is inside the true one, and
  within d of every point of it: a range is [the true hull less its area
  times d, or the hull of the polygons the edges guarantee; the true hull].

**What they found.** A modelled thread's hull was refused ("solid failed
B-Rep validity check") on every thread of the ladder: the crest's nodes lie
in columns along its rulings a hair either side of one line, which made
(1) a hull vertex 1e-7 mm off a long edge, dropped from the face it is
straight in but kept by the faces it is a corner of -- a T-junction -- and
(2) sliver triangles whose normals were noise, folding a merged face's
loop back over itself. `hull::Compute3D` now drops a straight vertex only
where both faces at it do, gives a sliver to the face across its longest
edge where its apex is on that face's plane, holds a merged face to 3e-8
mm of its first triangle's plane, and takes the next tolerance where a
face still folds or the solid still fails
(`test_hull.cpp`, "closes its faces over columns of points" and "a
modelled thread"). No other ladder shape's hull moved by more than 1e-9 of
its volume or by a face. The car's rollover and surface envelopes are
hulls of round tubes and tire points, so no envelope row was ever built on
a wrong hull: a failure of this class refuses the envelope, which every
`contained_in` row in it reads (EV 4.4.1, EV 4.7.1, EV 4.8.1, EV 4.10.7,
T 11.7.2 and T 2.8.9 in the rollover envelope, T 6.1.9 and T 11.12.3 in
the surface envelope;
[lines of sight and envelopes](../../generators/fs_ev/README.md#lines-of-sight-and-envelopes)).

### Known rows that are not kernel defects

Some rows are `known: volume` or `known: topology` and name this section
instead of a known-bugs entry, because the difference is not a defect that
can be shown:

- **Right to 1e-6, not to the digits stated.** The answer agrees to
  between 1e-9 and 1e-6 relative (a box by a micron), past the floor above.
  Three things are that size and are not told apart here: OpenCASCADE's
  1e-7 mm confusion on a 30 mm part, a swept, lofted or blended surface
  approximated to its own tolerance (a square swept along a Bezier is 2e-6
  off), and the case's own quadrature, whose value is printed to sixteen
  digits whatever it is good to. The modelled M10 thread to a shoulder
  (`06-threads/004`) is one: its groove is SMLib's screw sweep, 6.7e-8 of
  the volume over the ideal one along the threaded length, which lifts the
  centre of mass 6.5e-7 mm, past the last digit the case states; the
  measured centre is the one that volume implies to 2e-9 mm. The top edge
  of a concave R21 wall that runs out tangent, rounded R9.5 (`851`), is
  1.7e-5 mm3 under the case's 9065.809611, 2e-9 of it.
- **The case's formula is approximate.** A rectangle extruded with a taper
  is a prismatoid, V = h (A0 + 4 Am + A1) / 6; two cases state the
  pyramid's h (A0 + A1 + sqrt(A0 A1)) / 3, which is 7e-5 and 7e-4 off, and
  one of them says so.
- **The answer follows SolidCraft's own construction or table.** A loft
  from a square to a circle depends on how the sections are paired, and a
  loft through five or ten circles of an elbow is not the torus (2e-6 to
  1e-3); a 1/4-28 UNF tapped hole takes the tap drill of SolidCraft's
  table. A chamfer on a curved face is placed by SolidCraft where a ball
  touching both faces touches them, ours at an equal chord from the edge
  on each (a half cylinder's root, 0.7127 mm³ where the case's 0.5231 is
  its ball's). solidcore's chamfer along a tangent chain keeps its offsets,
  taken at the wedge of the chain's plane-plane edge, where ours keeps equal
  setbacks: a slot wall's chamfer running into a groove's round removes
  0.274 mm³ where the case's 0.444 is solidcore's, and an independent
  section integration gives 0.273 for equal setbacks. Two of its windows
  are `known: accepted` for the same reason: under equal setbacks the
  wall's chamfer and the window's stay apart (by 0.002 and 0.007 mm), so
  the pair builds where solidcore's offsets overlap and refuse.
- **The case counts pieces of one surface apart.** Two chamfers ending on
  a cylinder's wall (`15505`) state the operand's faces as 14 and 12 where
  the grader, counting a whole surface once, finds 12 and 10 on ours: the
  wall's two pieces at a line, and the revolve's inner face with the
  cylinder it continues, lie on one cylinder. The chamfer adds its one face
  to that, 13 and 11.
- **A face thinner than the confusion.** Two rounded boxes 1e-4 mm apart
  leave a sliver whose ends, where both outlines run tangent into the same
  side, are 1e-4 long and under 1e-9 thick: the case counts each a face,
  and a kernel at 1e-7 mm makes each an edge (8 faces of the case's 10, the
  volume right to 2e-6).

Every other failing row names a [known-bugs](../known-bugs.md) entry or a
line under [Not built](#not-built).

    tools/kernel_cases.py run build/lobole [--ladder [--quick] | --area A] [-k TEXT] [--jobs N] [--write-page]
    tools/kernel_cases.py replay build/lobole CASE [--keep]
    tools/kernel_cases.py bless build/lobole
    tools/kernel_cases.py vendor --from SOLIDCRAFT [--solidcore SOLIDCORE]
    tools/kernel_cases.py self-test

`replay` prints one case's calls, its expected values against what was
measured, and the volume's and area's uncertainty; `--keep` leaves the instance running with the part open.
`kernel_cases_ladder` (headless suite) runs the ladder's tiers less the
slow list on one instance, checks the vendored files against `SOURCE`,
every case for a row, and the generated page against the rows;
`kernel_cases_selftest` feeds the translator a planted recipe per table row
(`tests/kernel_cases/selftest.json`: the calls are written beside it) and
the grader, the ratchet and the drift check planted answers. The whole corpus is
`tools/ctest -C kernel_cases -L kernel_cases -j4`: run it before a release
and after a change to the kernel layer; `tools/merge-branch.sh` does not.

## Action matrix

Every test above builds the part it was written for, on the edges its
author chose. `tools/action_matrix.py` asks what a user asks on every part
they open — does a fillet, a chamfer, a shell, a hole, a sketch, an extrude,
a draft, a thread, a frame, a pattern, a mirror or a split work HERE, on this
face or edge — for every face, edge and body of a fixed corpus, over the
RPC, and holds each answer to a committed baseline.

**The corpus** is `tests/action_matrix/corpus.json`, one row per design
(`kind`, `source`, the `parts` a generator's design contributes), built from
what is committed and never from `scratch/`:

- `reference/<case>`: every [reference part](reference-parts.md), built with
  `reference_parts.build`; a case marked `known_failure` is skipped.
- `fuzz/<seed>`: the seeds of `fuzz_seeds_smoke`, generated as they build
  (the generator's loop without its end checks, which that smoke runs); the
  corpus names the `fuzz_generator` version, and another version is refused
  until the corpus and the baseline follow it.
- `golden/<file>`: every part document in `tests/golden/v*.json`; one that
  does not open with a clean regeneration and a body is in the baseline's
  `skipped` table with the reason, so one that stops opening shows in the
  diff.
- `generator/<name>`: `gear.py`, `gear_train.py`, `slider_crank.py`,
  `toolmakers_clamp.py` and `hinge_box/build.py`, each into a new project and
  a private `--out` directory, visiting only the part tabs that own their
  geometry (not a Derived print plate or a negative control).

The loader refuses a corpus that lacks a reference case, a seed or a golden,
or lists one that is gone. **Entities** come from `list_elements`: each face
and edge is addressed as `{feature_id: the body's created_by, element}` (an
element's `made_by` would name a feature that does not own the body). A face
the element map never named, and an edge `query_geometry` counts but
`list_elements` does not name, cannot be referenced; the baseline's
`unreferenceable` table counts them per design. A body past 400 faces or
1200 edges is not tried. Vertices are not elements, so there is no vertex
row. Bodies that share a `created_by` (a pattern's copies, a split's pieces)
cannot be named apart: they get no body actions, an element name two of them
carry is not tried, and the rest of their elements are, keyed
`<kind>@<body index>:<name>` where a name occurs twice in the part. A
feature naming an element of one of them binds to the body whose map names
it ([refused on the bodies](#refused-on-the-bodies)). A mirror's seed is
its own feature's and the reflection the mirror's ([mirror](#mirror)), so
each has body rows: fuzz/11's seed and reflection gained theirs when the
mirror came to keep its seed, with the part three bodies before and after
(`tests/test_pattern.cpp`).

**The actions**, each default derived from what it acts on (`size` the
body's largest bbox extent, `least` its smallest, `a` a face's √area, `r0`
its `inset_mm`); an action whose default would be zero or would not apply
is not tried and not recorded:

| entity | action | feature and default |
|---|---|---|
| edge, not `smooth` | `edge.fillet`, `edge.chamfer` | the edge alone, 10 % of the least of its length, each adjacent face's `a` and its radius if circular |
| circular edge | `edge.frame` | Frame `from_element` |
| planar face | `face.sketch` | Sketch with `face_ref`, a circle at `inside_point` of radius ½ `r0`; it passes when the sketch's plane after regeneration is the face's frame (`CADShape::FacePlane`: the centroid, the outward normal, world Y projected as u, or X near Y) |
| | `face.extrude_add`, `face.extrude_cut` | that sketch, Extrude `add` / blind `cut` (reversed, into the body), 5 % of `size`, in one `batch` |
| | `face.hole` | a point sketch at `inside_point`, Hole `simple`, `through`, diameter `r0` |
| | (a Derived ghost's face) | `face.extrude_cut` and `face.hole` act on the part's matter, not the ghost's: where none lies along the tool (`measure` at points along it, a through Hole's over the whole part) they are not tried. A reference part's bodies are its own matter, and are tried |
| | `face.shell` | Shell opening that face, the Shell tool's default: a tenth of the body's thinnest wall (`list_elements {walls: true}`'s `thinnest_wall_mm`; its least extent where none measures), rounded down to 1, 2 or 5 × 10ⁿ; on a body past 100 faces only the four planar faces whose names hash lowest (a shell offsets the whole body: on the 195-face gear one takes 9-36 s) |
| | `face.draft` | Draft of the adjacent faces square to it (planes, and cylinders along its normal), neutral plane the world plane square to the face (a face whose normal is not a world axis has none), at the Draft tool's own default about that plane ([draft default](#draft-default), read off `list_elements {walls: true}`'s `draft_angle_deg`): 2°, or less so that the farthest drafted face moves at most a tenth of the body's thinnest wall. At a literal 2° a 100 mm bar 10 mm thick lost half its volume, and the Draft said so |
| | `face.frame` | Frame `from_element` |
| cylindrical face | `curved.thread` | cosmetic Thread with the ISO coarse designation whose major diameter is within 5 % of the face's (none: not tried) |
| | `curved.frame` | Frame `from_element` |
| any face | `face.delete` | DeleteFace of that face alone |
| planar or cylindrical face | `face.offset_out`, `face.offset_in` | OffsetFace by ± a tenth of the smaller of `r0` (a cylinder's radius) and `least`, rounded down to 1, 2 or 5 × 10ⁿ as the GUI's default is |
| planar face | `face.replace` | a `through_points` DatumPlane parallel to the face, a twentieth of `size` past the body's farthest corner along the face's normal, and ReplaceFace onto it, in one `batch` |
| a feature's faces | `face.delete_feature`, `face.move` | the face grown by `grow_faces` (Add the feature) to its hole or boss, one row per feature on its first face by name: DeleteFace of the set, and MoveFace of it a tenth of the body's largest extent (rounded) along that axis in the plane of `host_normal`. A face that does not grow plans `grow_faces` alone, which refuses |
| body | `body.pattern_linear` | Pattern of the body's newest feature (the latest that made one of its faces), 2 along X, spacing 1.5 × its X extent. A newest feature that CUT the body (a Hole, a mode `cut`) is repeated by its tool, which belongs on the body: it steps ¼, ⅛ or ⅜ of the X extent, towards the body's middle first, the first step that moves a point of what the cut took away into the body's matter (`measure`'s snapped point; `pattern_spacing`). A cut along X through the body (a cross bore, a screwdriver slot) has none, its copies staying in its own hole, and is not tried |
| | `body.pattern_circular` | 3 at 120° about Z through the origin. A newest feature that cut or added to the body is repeated by its tool, and about the origin of a part drawn off it a cut's copies fell clear of the body and removed nothing, or an add's fell inside it and merged nothing: that one takes the first of Z through the origin and the body's middle along Z, Y and X about which both copies move a point of the tool where it does something (`pattern_axis`: a cut's point into the body's matter, an add's out of it, by `measure`), as a `custom` axis. None does (a bore on every such axis turns into itself): not tried |
| | `body.mirror` | Mirror about world YZ. A newest feature that cut or added is mirrored by its tool, as above: the first of world YZ and the body's middle square to X, Y and Z (a `through_points` DatumPlane and the Mirror, in one `batch`) that reflects the tool where it does something (`mirror_plane`); none: not tried |
| | `body.split` | Split at the mid-plane square to its largest extent |

An action with no meaningful choice is not tried, never a pass: the
run's `report.md` counts each under *Not tried* with its reason, and a
pass that becomes one fails the ratchet as an action no longer offered.

The matrix copies no GUI default: the GUI's are derived from the part
([tool-sessions.md](../ui/tool-sessions.md#defaults-and-refusals)). On a body past 100 faces the direct edits,
like the shell, take only the four planar faces whose names hash lowest. A
direct edit passes or is refused, except where it takes away a painted face
(golden `v164-face-appearance`): the document then warns that the face
appearance names no face any more, and a new warning is a fail. A Shell that
opens the painted face warns the same.

**An outcome.** Each action is one `add_feature`, or one `batch` for a
sketch and its feature, then `undo`:

- **pass**: the regeneration is clean with no warning (a cut that removed
  nothing warns; a blend whose only warning is that it ran on past a
  crease nobody picked passes, [a blend that runs on past a crease says
  so](#a-blend-that-runs-on-past-a-crease-says-so)), `check_geometry` is valid, `fuzz_design.check_step` holds
  (finite positive volumes; a cut, Hole, Shell or inward Offset Face never
  adds and stays in the part's box as measured before the action, an add or
  outward Offset Face never removes), and a sketch, Frame, cosmetic Thread,
  Split or Move Face leaves the part's volume as it was, to 1e-5 of it (a split's
  pieces are integrated over new faces); a warning the part already carried
  is not the action's;
- **refuse**: a structured error whose message states a condition
  (`fuzz_design.measured`), and nothing changed: the same revision, the
  same features and bodies. A call that edited and then refused -- a batch,
  or a single call saying "The call was rolled back" (an edit to a route's
  output part) -- is held to the same rule: its rollback leaves the part
  reading the revision it had
  ([rpc](../scripting/rpc.md#a-refused-call-changes-nothing));
- **fail**: accepted, and the feature is broken, warns or fails a check, or
  a refusal changed the part. A broken feature is never a refusal;
- **finding**: a crash or a hang (60 s an action; the instance is killed by
  its pid, restarted, the design rebuilt, and the run goes on), an
  `internal` error, `nonfinite` numbers, a message naming a signal the
  kernel caught (`OSD_SIGSEGV`, `SIGBUS`...) reported as an ordinary error,
  a failure message that states nothing, or an `undo` that does not give back
  the bodies (volume and bbox to 1e-9) and the feature count from before.

**The ratchet.** `tests/action_matrix/baseline.json` holds, per design (and
part, as `design#part`) and entity, its actions on one sorted line:
`edge.fillet` a pass, `!edge.fillet` a fail, `-edge.fillet` a refusal. A run
fails on a pass that became a fail or a refusal, a refusal that became a
fail, an action that passed and is no longer offered, a design that no
longer builds, and any finding the `known` table does not list — each `known`
row names its unit, entity, action and class, its
[known-bugs](../known-bugs.md) entry and its reproduction in
`tests/action_matrix/open/`; one that no longer reproduces fails the run too,
saying to remove it, its reproduction and its entry. Improvements, new
entities and entities gone are listed, not judged. A name by position can
swap with a sibling between runs, so siblings form a family, judged by how
many pass (`edge.fillet*3 !edge.fillet*1`): a piece whose `ordinal` is all
that tells it from its siblings (`<kind>:<of>[*]`), a `positional` role, and
any name holding a fallback-numbered boundary edge `;U<k>`. The number is
the edge's place in its face's geometric order, but which of an edge's two
faces names it is the first in the result's face order, which a builder may
hand back in shape-address order
([toponaming](toponaming.md#how-each-operation-names-its-output)), so one
edge can carry either face's name from one process to the next. Every such
name of one feature is therefore one family, `edge:<feature>/*;U*`.
The baseline is one OpenCASCADE series' (`occ`); on another the run judges
only crashes and hangs. An action that took more than 5 s is in its `slow`
table with its seconds: the sample and the determinism check skip it, and
the whole sweep gives it ten times those seconds (never under 60) before it
is a hang, so a loaded machine does not turn a 22 s extrude into one. Those
are one build's seconds on the baseline's kernel; a Shell on a kernel
without its patches (`ping`'s `occ_patches`) builds up to five draws before
it refuses, and gets that many times the deadline (`shell_draws`): a
gear's refused shell on stock Ubuntu's kernel passed 60 s in a loaded
suite.

**Determinism.** `--determinism` takes the sample's designs at one action in
eight, builds each in two fresh instances and runs every action twice in
each (add, undo, add), the second instance in the reverse order: the entity
names, each family's outcomes and each result's bodies (volume and bbox to
1e-9) must agree. The reverse order is for an action whose answer hangs on
what ran on the part before it: a kernel call that writes the p-curves and
tolerances it computes onto the cached body it was handed changes what every
later call on that body builds. A split of random design 33 lost 5.6 mm³ on
a fresh body and none after a fillet had been tried on it, so the full sweep
recorded a pass that a replay could not repeat. Booleans, splits, blends,
drafts and shells therefore build on a copy of the body (topology only) or
non-destructively, never on the cached shape itself.

    tools/action_matrix.py run [--sample] [--shard K/N] [--design PAT]
                               [--actions a,b] [--jobs N] [--out DIR]
                               [--determinism] [--bless] [--profile]
    tools/action_matrix.py bless --from DIR
    tools/action_matrix.py replay CASE.json [--timeout S]
    tools/action_matrix.py self-test

Each worker owns one headless instance (`smoke_app`'s isolation,
`--autosave 0`), replaced every 25 designs; `--jobs` comes from free memory.
A run writes one JSONL per design (entity, action, outcome, class, message,
the calls sent, seconds, and the
[geometry record](../inspect/README.md#the-record-of-real-parts) of each
body an accepted action made or changed; the design's meta line holds each
unit's as built) and `report.md` (rates by action and by design, messages
by gist) under untracked `scratch/action_matrix/`; a configuration shard
keeps its own under `build/records/`. The record is read off the check
the action is judged by; `run --deep` adds a deep check of each changed
body, which doubles the run. It moves no outcome and no baseline row. Sampling is by a
stable hash of (design, action, family or entity): one in 32 for `--sample`,
which takes the reference parts, the first eight seeds and the gear. Designs
are sharded by a stable hash of their name, except a generator's: its parts
hold half the corpus's actions (the gear train's wheel alone is ten minutes
of them), so every shard builds it and takes the actions whose (part, family
or entity) hashes to it. `replay CASE` builds a reproduction's design in a
fresh instance, sends its one action and judges it (a JSONL row of a run is
a case too).

**Where the time goes.** `--profile` writes `profile.md` (and `.json`) beside
the report: seconds per action, per RPC and per design's build, and the
slowest single actions, so the next slow class is found from a measurement.
An action is its call, the checks on its answer and an `undo`, whose answer
carries the bodies' digest, the feature count and the revision: the check
after the undo is held to that, with no `get_state` (a full one per action
was a large share of the matrix's own time). A design is built in every
shard that holds its units: the builds are about 1 % of a sweep (40 s of
2,994 in the run that measured it), so they are not shared between shards.

**Blessing.** `run --bless` rewrites the baseline from a whole run and
refuses a partial one (`--sample`, `--design`, `--actions`, `--shard`);
`bless --from DIR` merges the outputs of `run --shard K/N --out DIR` for
every K. Both refuse while a finding is not in the `known` table: it wants a
fix, or a bug entry, a reproduction and a `known` row first. The `known`
table and the corpus are edited by hand; everything else in the baseline is
written by `bless`, in one shape, one line per entity, so a diff names the
entity that moved. `action_matrix_selftest` fails on a baseline in any
other shape (a formatter once reflowed it), and `reformat-baseline`
rewrites it in the tool's own, its content unchanged; `.clang-format`
leaves JSON alone.

The tests (`tests/action_matrix_smoke.py`): `action_matrix_sample` (the
headless suite and `test-fast.sh`), `action_matrix_full_0`..`7` and
`action_matrix_determinism` (labelled `slow;action_matrix`, and registered
only for the ctest configuration `action_matrix`, as the big generators are
for theirs, so that no plain ctest runs some two CPU-hours: `tools/ctest
-C action_matrix -L action_matrix -j4`; `tools/merge-branch.sh --release`
ends with it, `--full` when the branch reaches what it covers
([what a merge runs](../ui/testing.md#what-a-merge-runs)), and so does the
release checklist,
[packaging](../packaging/README.md#releasing)), `action_matrix_body` (the
four body actions on every design, under the same configuration with the
label `body_actions`: a plain merge's share of the matrix,
[what a merge runs](../ui/testing.md#the-action-matrixs-body-actions-of-a-plain-merge)),
and `action_matrix_selftest`, which
feeds the classifier and the ratchet planted answers — a pass, a refusal, a
refusal that moved the revision, one that rolled its edit back and one whose
rollback left a feature, a broken feature, a caught `OSD_SIGSEGV`, a
silent message, a hole that added, an undo that did not restore (asked
with `get_state`, and as its own digest says), two ordinal
pieces that swapped, a family that lost its pass and an unknown finding — and
must judge each.

## Tests

Headless, one file per feature (`tests/test_extrude.cpp`,
`test_twist_extrude`, `test_revolve`,
`test_datum`, `test_primitives`, `test_boolean`, `test_pattern`, `test_fillet`, `test_shell`,
`test_draft`, `test_split`, `test_refine`, `test_rib`, `test_thread`,
`test_hole`, `test_worm`, `test_cam_profile`, `test_curve3d`, `test_sweep`, `test_loft`, `test_pipe`,
`test_derived`, `test_toponaming`, `test_read_round` ([reading a
round](#reading-a-round-off-a-scan) and [a thread](#reading-a-thread-off-a-scan)
off a scan, and the defaults they give), and `test_direct_edit` for the four
[direct edits](#direct-edit), on a 40×30×20 block and on real STEP files in
`tests/fixtures/step/`, each pair equal to the file with the edit made at its
source, with `tests/direct_edit_step_smoke.py` deleting and offsetting every
face of them); the boolean check in
`tests/test_boolean_volume.cpp`, with the intake flange reduced to a block,
two swept bores and the slot, and the same case over the RPC in
`tests/regen_honesty_smoke.py`; regeneration semantics (cache stats,
suppression, rollback) in `tests/test_document.cpp`. The cache is checked
against a from-scratch rebuild in `tests/test_regen_cache.cpp`
(`cached_evaluation_matches_from_scratch`: edits, set backs, undo and redo,
removal and moves over the golden corpus, comparing bodies, element names
and every feature's derived state and error after each step) and over
generator output in `tests/regen_cache_smoke.py`. `tests/test_golden.cpp`
loads the golden corpus (`tests/golden/`), and `tests/test_determinism.cpp`
checks that every golden regenerates to the same volumes and the same element
names. GUI coverage is in `src/app/guitests/GuiTestsModeling.cpp` and the
`defaults/*` suite, which asserts every creation tool either changes the
document or refuses visibly. Random designs (above) check the same
invariants from outside, over designs nobody chose, and the action matrix
(above) every ordinary action on every face, edge and body of a fixed
corpus.

Small cases at a coincidence, a tangency or a limit, with answers worked
out by hand, are the [kernel cases](#kernel-cases)
(`tools/kernel_cases.py`, `kernel_cases_ladder` in the headless suite and
`tools/ctest -C kernel_cases -L kernel_cases` for all of them).

The [blend scoreboard](#the-blend-scoreboard)
(`tools/ctest -C blend_scoreboard -L blend_scoreboard`) counts what Fillets
build, how exactly, and what they miss.

Whole parts are checked by the [reference parts](reference-parts.md)
(`tests/reference_parts.py`, `tools/ctest -L reference`): each built over
the RPC, picked by points, compared tightly against closed-form volume,
area, centroid, box and counts, and again after a STEP round trip, with a
known-failure ratchet. A feature whose result has a closed form lands with a
reference case.

## Not built

- A datum (or a Frame) as a mate's anchor in the GUI mate tool, which
  picks faces: a scan is mated through its datums by `add_mate` only
  ([datums on a scan](#datums-on-a-scan)).
- A seed that moves with its scan: a from_fit datum's point is a world
  point, so re-aligning the scan after fitting leaves it behind (the datum
  then fails by name).
- Splitting by a sketch (sketch as knife).
- A body sub-ordinal: split pieces and pattern copies share one `createdBy`,
  and a reference finds its body by the name it carries
  ([refused on the bodies](#refused-on-the-bodies)); a name two of them
  carry is refused, not told apart.
- Telling a sound blend from a defective one by the gap it opens under
  0.1 mm: between 0.01 and 0.1 mm both occur at every width
  ([where the line is drawn](#where-the-line-is-drawn)), and what decides
  it is not known.
- A thin extrude of an OPEN profile: `thin` walls every closed loop, and an
  open polyline is refused as "sketch has no closed profile", naming its
  [open ends](../sketching/README.md#open-ends).

- What the [kernel cases](#kernel-cases) hold as built and Loböle refuses
  cleanly (their rows are `known: refused`):
  - a round or a chamfer at its limit: as wide as the face beside it, as
    tall as its wall or as deep as its pocket, past either, or ending
    against a boss, an opening or another blend ("the blend could not be
    built", "the fillet failed on N contour(s)", or a result the validity
    check refuses);
  - a round whose rail runs on past the rim's end across a neighbour's top
    face (a drum's rim beside a boss flush with its top), one as large as
    the ledge it runs under (a branch tube's joint under a flange 1 mm
    proud, at R1 exactly: 0.999 builds), one that shrinks to nothing where
    two equal tubes touch, a mixed-convexity corner whose concave round
    has to roll over the convex one's end, a joint round whose joint a
    tube's seam vertex cuts 0.37 mm short of a chamfer's crease (with the
    seam elsewhere it builds);
  - a round that leaves its end open by a gap of 0.1 mm or more its
    tolerances cover ([where the line is drawn](#where-the-line-is-drawn)):
    two equal tubes' tee at R1 (0.93 mm where the rounds meet at the
    saddle; 0.101 fits) and a round ending at a crease beside a drafted
    side at R2.6 (0.143 mm, run on across the crease; 1.8 fits);
  - a Shell whose wall is thicker than a round inside it, that opens the
    side of a thin rib, or whose floor falls away to a drain, and a Shell
    with no open face (a sealed void);
  - an Offset Face of two adjacent faces at once, and of a face with a
    tangent neighbour without it ([Offset Face](#offset-face));
  - a Sweep along a closed path, a Pattern of a Loft or a Sweep that adds
    to a body, and a Loft to a section the first cannot see whole (a comb);
  - a measure of an imported lone surface (a trimmed patch, a face with a
    hole): it comes in, as an open body
    ([interchange](../interchange/README.md#importing-into-a-part)), and
    `mass_properties` refuses one, so the case has no solid to count and no
    area to read;
  - a thread outside the tables: a metric size with a pitch of its own
    (M44x1), trapezoidal (Tr20x4) and pipe threads (Rp, Rc, NPT), on a
    Thread and on a tapped Hole; a modelled thread in a hole as wide as
    the thread, which SolidCraft narrows to the minor diameter first; and
    a modelled thread whose groove cut the boolean check refuses.

- A thread runout (DIN 76) or a faded end on a modelled thread, and a
  blind tapped hole's thread trimmed by its drill point: the ends are square.
- Draft angle on a rib (an extrude has one: `taper_deg`); per-side rib
  thickness; multi-profile
  rib networks.
- Up-to-face against a curved face (only planar targets).
- A tapered (conical) helix; more than one loft guide; a scaling
  (`BRepFill_Contact`) guide on a sweep.
- Picking 3D points in the viewport for a fit or control curve (points are
  typed or dragged in the panel).
- Dependency-graph cache invalidation for general solid features: an edit
  re-runs downstream non-selective features after it (`Extrude`, `Fillet`,
  `Boolean`, body-bound datums), whereas `DatumFree` datums, `Curve3D`,
  `NewBody` `Pipe`, and `Cope` features cache selectively by input.
- Inserting a feature at the rollback marker. `add_feature` appends at the
  end even with the bar set, so an import cannot be edited ahead of a
  sketch that projects it.
- A direct edit that extends a freeform neighbour: one beside a B-spline is
  refused (`directedit::FreeformNeighbour`), which on an Autodesk STEP is
  most faces ([editing a downloaded part](../interchange/README.md#editing-a-downloaded-part)).
