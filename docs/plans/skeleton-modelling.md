# Skeleton modelling

## Problem

`generators/fs_ev/` computes nearly every placement in Python. Parts are
modelled in place in car coordinates, sub-assemblies sit at the identity
(generators/fs_ev/README.md:200), and the positions come from Python
searches whose answers are literals in the features
(`fs_hardpoints.json`, the frame's `Graph` in `fs_frame.py:387`, the pack
layout). `scratch/fs_ev/car.lob` is therefore a baked result: a hardpoint
moved in the app moves nothing, and only a generator rerun (minutes to an
hour) carries it through.

The car should be a top-down model: Python still searches and optimises,
but writes its answer as variables and reference geometry that the parts
read live, so a hardpoint changed in the GUI or over RPC regenerates what
depends on it and the app says what no longer holds.

## What the app already does

- **Reference geometry on variables.** A `Frame` (explicit origin, or an
  offset from another Frame), a `DatumAxis` through two points, a
  `DatumPlane` through three and every `Curve3D` point take expressions
  (src/core/features/FrameFeature.h:71, DatumAxisFeature.h:55,
  DatumPlaneFeature.h:54, CurveFeature.cpp:314). They are evaluated before
  the regeneration cache hashes the feature, so a variable edit invalidates
  exactly its users (docs/variables/README.md:263).
- **Variables across documents.** Project variables are one table every
  part, assembly, drawing and job resolves against
  (docs/variables/README.md:12, docs/assemblies/README.md:554).
  `ui::SyncProjectScope` (src/ui/VariableActions.cpp:114) regenerates every
  part, re-solves every assembly whose values moved and re-syncs its
  routes. An unmated occurrence's position and a mate's offsets take
  expressions.
- **Geometry across documents.** A `Derived` feature copies another part's
  bodies and sketches, and with `follow` is retaken at fixed gates, in
  dependency order, with a content key that ignores source changes it does
  not copy (docs/modeling/derived.md#copies-that-keep-up). A copied sketch
  can be stood on and projected. A mate connector anchors to a Frame by
  feature id (`ConnectorAnchor::frameId`, src/core/Occurrence.h:234), a
  route stop is a Frame on an occurrence (docs/assemblies/routing.md:31),
  and a sketch or primitive stands on a Frame.
- **Reference bodies.** `Body::reference` (src/core/Feature.h:343) is read
  by mass, BOM, export, FEM, booleans, holes, the assembly's placed bodies,
  drawings and the renderers (docs/modeling/derived.md#reference-bodies-ghosts).
- **Tubes.** A member's bent path is corner points with expressions; the
  joint graph is found on the paths and the Copes (src/core/tube/Frame.h:57),
  so it follows a moved corner.
- **Holding mates** (docs/assemblies/solver.md#holding-mates): a joint mate places a part nothing
  else places, and with both sides placed is a check that answers
  `held_apart`.

## What is missing

1. **A datum cannot stand on another datum's point.** A Frame's axes are
   plain directions (FrameFeature.h:103) and the expression language has no
   inverse trig or vectors (docs/variables/README.md:172), so "a frame at
   pickup A looking at pickup B" cannot be written; a bent-path corner is
   three numbers, never "that Frame".
2. **Derived copies no datums.** Only bodies and sketches cross
   (DerivedFeature.h); a part cannot take the skeleton's Frames, axes or
   planes, and "referencing assembly geometry from the part is not
   supported" (docs/assemblies/README.md:1308).
3. **Only a Derived can make a reference body** (DerivedFeature.cpp:175).
   An Import cannot (the Öhlins open-shell body), and a part's own bodies
   cannot (an envelope in a skeleton). The assembly renderer hides
   reference bodies (src/ui/RendererSync.cpp:1627), and a part of nothing
   but ghosts still has an occurrence to keep out of the BOM by hand
   (`in_bom`).
4. **Capping is Python arithmetic.** A through member is drawn past its
   node by the largest radius ending there (docs/tube/README.md:163), a
   literal that goes wrong when a size or a node moves.
5. **Regeneration is linear and whole-project.** `SyncProjectScope` calls
   `Regenerate` on every part, serially. A part's chain hash invalidates
   everything after the first changed feature
   (docs/modeling/README.md:67), so one moved node rebuilds the rest of the
   frame part; and a baked open holds no evaluations, so the first edit of a
   part rebuilds it whole (docs/modeling/README.md:108).
6. **A design sweep does not follow a variable through a link**
   (docs/modeling/derived.md#not-built).
7. **The generator replaces projects.** Feature ids are what mates, routes
   and Derived filters name; a rebuilt skeleton would dangle every one.

## Shape of the fix

### The model

- **Project variables are the design.** One per coordinate of each
  hardpoint and frame node (`hp_f_lca_if_x`), each size and each layout
  number. Python's searches write them (`set_variable`, in a `batch`) and
  read them back before a check, so a GUI edit is the generator's input the
  next time it runs.
- **The skeleton is a part document**, `Skeleton`, in the car's project: a
  Frame per hardpoint and node on those variables, axes and planes on the
  Frames (pivot axes, axle planes, the ground), layout sketches (side view,
  the rules' template sections), and envelope bodies (driver, wheel
  envelopes, keep-outs). It is a reference part (below), placed fixed at
  the identity in `Car` and in each sub-assembly that mates to it.
- **A part takes its shape from the skeleton through a Derived** that
  copies the datums it needs, and builds on them: a wishbone's legs between
  its three copied Frames, a tube's path through copied node Frames. It
  names points, not three variables each, and the Derived's content key
  means only parts whose copied datums moved regenerate.
- **A part takes its place from the skeleton through a mate** to a
  skeleton Frame: a tab on a pickup's point and axis, a component on its
  mount frame. What hangs on it follows by holding mates. A weld between a
  tab placed by the skeleton and a tube shaped by the skeleton has both
  sides placed, so it is the check: a hardpoint moved off its tube answers
  `held_apart`.
- **What stays computed in Python is marked.** Geometry no app relation
  yet expresses (a hull plate, a searched damper twist, a roll centre) is
  written as before, and the skeleton builder records for each such part
  the variables it was built from, with their values
  (`scratch/fs_ev/skeleton.json`). `fs_skeleton.py --stale` lists the parts
  whose recorded values no longer match the project: the "did not follow"
  list, without an app feature.

### Stage 0: pre-study, one front corner

Built with the app as it is, in a copy of `corner_on_suspension.lob`, by
`generators/fs_ev/prestudy_skeleton.py`:

- a `Skeleton` part with the front-left corner's hardpoints as project
  variables and explicit Frames; the lower wishbone rebuilt on variable
  expressions (leg paths, housings on Frames); its two tabs placed by mates
  to skeleton Frames; everything else left baked;
- one inboard pickup moved 5 mm by `set_variable`, and again through the
  Variables panel in a windowed instance (`ui_action`);
- at car scale, in `car.lob`: a project variable nothing reads set (the
  floor `SyncProjectScope` costs over 490 parts), and one the frame's first
  path reads (the ceiling).

It writes `scratch/fs_ev/prestudy-skeleton.md`: per part a digest before
and after (what followed), the parts Python knows depend on the point that
did not move (what did not), the feature or missing relation that blocked
each, and the wall and CPU time of each edit, split by `tools/rpc-times.py`
and, for the slow one, `tools/profile.sh --app`. Stages 1-5 are re-cut
from it: a gap it does not hit is dropped, one it adds is planned.

### Stage 1: datums on datums

- `Frame` kind `through`: `origin`, `toward` (Z) and `beside?` (the XZ
  half-plane), each a point: a Frame (local, or a Derived's copy) or three
  numbers with expressions. Collinear or coincident points are refused,
  naming them.
- A point where a datum takes one: a `Curve3D` point, a `DatumAxis`'s two,
  a `DatumPlane`'s three accept `{frame: id}` in place of coordinates.
  `VisitFeatureRefs` names them, so order and deletion are checked as any
  reference is.
- `Pipe {cap: [bool, bool]}`: the end runs past its node by the largest
  outer radius of the members whose Copes land on it, read at
  regeneration.

Format: vNEXT (`Frame.kind: through`, point references, `Pipe.cap`).

### Stage 2: Derived copies datums

`add_feature {type: Derived, frames?, frame_names?, axes?, planes?}`
copies the source's Frames, datum axes and planes as solved (a Frame's
matrix and route block, an axis's origin and direction, a plane), moved by
the placement, into `snapshot.datums`. Each is addressed
`<derived id>/<source feature id>` and accepted wherever a local datum is:
a point reference (stage 1), a Frame's parent, a sketch's or primitive's
plane, a revolve or pattern axis. The filters narrow as the body and sketch
filters do; a datum the source lacks, or one that failed there, is refused
naming what it has. They enter the content key, so staleness, the gates,
`links_updated` and the audit cover them unchanged. The copy is drawn in
the part as a linked sketch is (violet, not editable).

`design_sweep` passes each sample through the gates, so a swept project
variable reaches the parts that derive from its users.

Format: vNEXT (`Derived.frames`, `frame_names`, `axes`, `planes`,
`snapshot.datums`).

### Stage 3: reference parts and reference imports

One concept, `Body::reference`, with two more ways to set it:

- `Import {reference: true}`: the imported bodies are ghosts in a real
  part (an open-shell vendor body beside the weighed envelope).
- A part document's `reference: true` (`set_part_reference`, a checkbox in
  the Variables panel beside Source): every body of the part is stamped
  reference at the end of regeneration, and a part with no body counts as
  one. Its occurrences are no BOM row and need no source (`check_sources`
  skips them); mass, clash, contact, attachment, FEM, export and drawing
  views already skip its bodies.

In an assembly a reference body is drawn as a part tab draws one
(translucent, no outline, pickable for a mate) when the view's
**Reference geometry** option is on, the default in the viewport; a
`render_still` and `export_visual` never draw it. A reference part's Frames
are drawn as triads under the same option, so the skeleton is visible in
the car.

Format: vNEXT (`Import.reference`, the part's `reference`).

### Stage 4: moving a point in the viewport

A skeleton Frame whose origin coordinates are each a bare variable name
gets a translate gizmo in the part tab and, for a reference part's Frame,
in the assembly: dragging writes the three variables as one undo step and
syncs the project once on release (a preview moves the triad only). A
coordinate that is a longer expression is locked on that axis, saying why.
The Variables panel folds names by their prefix up to the last `_x/_y/_z`,
so 400 coordinates read as 130 points.

### Stage 5: regeneration at car scale

What stage 0 measures decides which of these is built:

- `SyncProjectScope` regenerates only the parts that read a variable whose
  value changed (each part's set of project names, collected by
  `VisitExprs` and its parameter table, kept per document version) and the
  parts downstream of them through following links.
- A part opened from baked geometry keeps its bodies when a regeneration
  changes nothing before feature k: the rebuild runs from the first changed
  feature if the bake carries per-feature body lists for datum-only
  prefixes, else whole, and the RPC's `regen` says which and how long.
- The frame part: a feature's key becomes its own JSON plus the keys of
  the features and bodies it reads (`VisitFeatureRefs`, its target bodies)
  rather than everything before it, for features that declare what they
  read (`Curve3D`, `Pipe`, `Cope`, datums); the rest keep the chain. A moved
  node then rebuilds its members and the copes on them.

### Stage 6: the generator writes into a project

`generators/fs_ev/fs_skeleton.py`: the names (`hp_<axle>_<point>`,
`node_<name>`), `sync(d, solution)` that sets variables and adds a missing
Frame but never deletes or recreates one (ids are what everything names),
`read(d)` that returns the project's values to the searches and checks,
the per-part record and `--stale`. A stage that used to start from
`new_project` opens the car's project and updates it; `--force` still
rebuilds an area from nothing, re-binding by Frame name.

### Stage 7: the car, by area

Each area lands by itself and leaves the others baked.

1. **Suspension.** Pickups, rocker pivots, damper eyes and the ARB's
   points as skeleton Frames; wishbones, links and pushrods shaped on
   Derived Frames; tabs and clevises mated to skeleton Frames and welded by
   joint mates; uprights' clevis positions from the outboard Frames. The
   `motion_value` requirements (camber, bump steer, motion ratio) answer the
   new geometry by themselves; the roll centres and anti numbers stay
   Python's and read stale.
2. **Frame and tabs.** Nodes as skeleton Frames, member paths through
   them, `cap` ends; the rules' templates and Percy as skeleton envelopes
   and layout sketches; the weld-on tabs of every system mated to skeleton
   Frames and held by joint mates to their tubes.
3. **Systems and routes.** Each component on a skeleton mount Frame;
   routes already re-solve after the placements; keep-outs as skeleton
   envelopes the clearance requirements name.
4. **The rest.** The accumulator on a pack frame and its mount points,
   the wings' and bodywork's mounting points and section sketches, pedals
   and steering on their axes, the driver on the seat's Frames.

## Files

- Stage 0: `generators/fs_ev/prestudy_skeleton.py`; output in `scratch/`.
- Stage 1: src/core/features/FrameFeature.{h,cpp}, CurveFeature.{h,cpp},
  DatumAxisFeature.{h,cpp}, DatumPlaneFeature.{h,cpp}, PipeFeature.{h,cpp},
  src/core/Feature.h (the point reference beside `AxisRef`),
  src/core/io/SerializeFeatures.cpp, SerializationInternal.h,
  src/remote/RemoteModeling.cpp (`describe` rows), src/ui/FeatureEditor.cpp,
  generators/chassis/chassis_frame.py; tests/test_frame.cpp,
  test_curve3d.cpp, test_datum.cpp, test_tube.cpp, tests/frame_smoke.py;
  docs/modeling/README.md, docs/tube/README.md, docs/versioning/format.md.
- Stage 2: src/core/features/DerivedFeature.{h,cpp}, the datum resolvers
  stage 1 added, src/core/features/SketchFeature.cpp (plane on a copied
  datum), src/ui/DerivedActions.{h,cpp}, src/core/DesignSweep.cpp,
  src/ui/FeatureEditor.cpp, src/ui/RendererSync.cpp, SerializeFeatures.cpp;
  tests/test_derived.cpp, test_links.cpp, tests/derived_smoke.py;
  docs/modeling/derived.md, format.md.
- Stage 3: src/core/Feature.h (Import), src/core/Document.{h,cpp},
  src/core/io/Serialization.cpp, src/ui/Bom.cpp, src/ui/PartSources.cpp,
  src/ui/RendererSync.cpp, src/ui/SourcePanel.cpp, src/ui/ViewActions.cpp,
  src/remote/RemoteModeling.cpp, RemoteSources.cpp; tests/bom_smoke.py,
  test_derived.cpp, a GUI test; docs/modeling/derived.md,
  docs/assemblies/README.md, docs/interchange/README.md, format.md.
- Stage 4: src/ui/GizmoInput.cpp, src/ui/Overlays.cpp,
  src/ui/VariableActions.cpp, VariablesPanel.cpp; GUI tests;
  docs/variables/README.md.
- Stage 5: src/ui/VariableActions.cpp, src/core/Document.{h,cpp},
  src/core/io/GeometryCache.{h,cpp}; tests/test_variables.cpp, a cost check
  in tests/open_big_assembly_smoke.py's shape; docs/modeling/README.md,
  docs/performance/README.md (a `tools/bench.py` workload: one variable
  edit on a generated many-part project).
- Stages 6-7: generators/fs_ev/fs_skeleton.py, fs_hardpoints.py,
  fs_suspension.py, susp_hardware.py, stage_suspension.py, fs_frame.py,
  stage_frame.py, fs_mount.py, stage_systems.py, fs_systems.py,
  stage_accumulator.py, fs_aero.py, fs_bodywork.py, stage_controls.py,
  stage_car.py, build.py, README.md.

## Verification

- **Follow a hardpoint** (`generators/fs_ev/skeleton_follow.py`, from
  stage 0 on, run after every area): move each of a fixed set of points
  5 mm by `set_variable`; every part the record says depends on it has a
  new digest or is on `--stale`'s list, no other part changed, the call's
  own `regen` names anything it broke, joint mates off their tubes answer
  `held_apart`; set it back and every digest returns. The GUI path once per
  area: the same point dragged in a windowed instance.
- **Receipts unchanged.** With no variable moved, each converted area's
  receipts (`suspension.json`'s requirements and motion values, the frame's
  rule checks and `check_frame`, the car's clash list, BOM and mass, the
  route clearances) equal the ones from before its conversion; the
  skeleton adds no BOM row, no mass and no clash.
- **Regeneration bounded.** The follow script records wall and CPU time
  per edit. Stage 0's numbers are the baseline; after stage 5 a suspension
  hardpoint answers in seconds on the car, and an edit no part reads costs
  no regeneration. The `bench.py` workload holds it against its own
  history.
- **App features.** Stage 1: a Frame through two Frames follows either; a
  bent path through Frames re-bends; a capped end stays flush when a
  neighbour's size changes; collinear points refused. Stage 2: a copied
  Frame follows its source through a gate, with the source absent the part
  still regenerates, an unchanged datum is no update, a missing one is
  named; a sweep reaches a deriving part. Stage 3: a reference part and a
  reference Import weigh nothing, are no BOM row, clash with nothing, are
  absent from a still and present in the viewport. vNEXT goldens for each
  format change (`tests/golden/vNEXT-frame-through`,
  `vNEXT-derived-datums`, `vNEXT-reference-part`, `vNEXT-pipe-cap`) with
  their rows in format.md's pending table.
- `tools/test-fast.sh`, `tools/ctest -L 'sketch|solver|assembly|tube'`,
  the GUI suite, `tools/ctest -L pygui -j1`, the action matrix, and the
  fs_ev generator.
