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

Measured by the pre-study (`generators/fs_ev/prestudy_skeleton.py`, which
rebuilds the front-left lower wishbone of `corner_on_suspension.lob` on a
skeleton and moves its front inboard pickup 5 mm, over RPC and in the
Variables panel, then times two edits on a copy of `car.lob`; it writes
`scratch/fs_ev/prestudy-skeleton.md`):

- **A part reads the skeleton's numbers directly.** Project variables are
  one table every part, assembly, drawing and job resolves against
  (docs/variables/README.md:12). A Frame's origin, a `Curve3D` point
  (`points_expr`) and a mate's offsets take expressions; a sketch stands on
  a Frame (`plane_ref`), so a housing on a Frame whose origin is
  `hp_f_lca_f_* + offset` moves with the pickup, and a leg's path written
  with a part variable `lca_f_len = sqrt(...)` follows both ends. In the
  pre-study the moved pickup changed exactly the two lca_FL bodies that
  touch it, broke no feature, and every digest returned when the value
  went back.
- **A mate to a Frame carries a part along.** The tab, unfixed and
  fastened to the skeleton's Frame, moved 5 mm with the variable, and the
  bolt, washer, nut and bearing inner ring fastened to it followed.
- **The app says what no longer holds, through loops.** The bearing's outer
  ring, fastened to lca_FL by literal offsets, stayed; the joint's loop
  answered `Swivel: loop does not close (off by 4.938 mm)`. Bound to the
  variables, the loop closed.
- **A variable nothing reads costs nothing.** On the car (450 parts, 23
  assemblies, 178 drawings) `set_variable` of an unread variable answers in
  0.06-0.19 s: `SyncProjectScope` regenerates every part, but a part
  opened from baked geometry with nothing changed resumes from the bake.
- **Reference geometry on variables, cross-part copies, reference bodies,
  tubes, holding mates** are as before: a `Frame` (explicit or offset), a
  `DatumAxis` and `DatumPlane` take expressions
  (src/core/features/FrameFeature.h:71, DatumAxisFeature.h:55,
  DatumPlaneFeature.h:54); a `Derived` copies bodies and sketches
  (docs/modeling/derived.md#copies-that-keep-up); `Body::reference` is
  read by mass, BOM, export, FEM and the renderers
  (docs/modeling/derived.md#reference-bodies-ghosts); a joint mate with
  both sides placed answers `held_apart`
  (docs/assemblies/solver.md#holding-mates).

## What is missing

Each item is one the pre-study hit; the numbers are its.

1. **A datum cannot stand on another datum's point.** A Frame's axes are
   plain directions and the expression language has no inverse trig or
   vectors (docs/variables/README.md#the-expression-language), so "Z from
   pickup A toward pickup B" cannot be written. 5 mm up at the front
   pickup tilts the wishbone's pivot axis 1.22°; its housings, bolt rooms
   and blades, and both sides of the revolute, keep the old axis.
2. **An assembly does not follow a connector that moved.**
   `SyncProjectScope` re-solves an assembly only when its own expressions
   changed (`assembly::EvaluateExprs`, src/ui/VariableActions.cpp:114). A
   variable that moves a Frame a mate names leaves the occurrence where it
   was until the next `solve_assembly`, tab activation or assembly edit, in
   the window and offscreen. Reproduction: a variable `px`, part A with a
   Frame at `[px, 0, 0]`, part B fastened to it in an assembly; `px = 25`
   leaves B at 0 until `solve_assembly` puts it at 25.
3. **A mate's connectors cannot be changed in place.** `set_mate` edits
   numbers only; re-anchoring is remove and add, a new id. The wishbone's
   revolute is named by two relations, three motion studies and five
   configurations, so it could not be moved onto the skeleton (the
   pre-study put the chassis-side Frame on the variables instead). Every
   mate the generator made with literal offsets from a part's origin (the
   bearings, the clevis hardware) is the same case.
4. **A part of nothing but datums is a BOM row.** The body-less `Skeleton`
   placed in the assembly is listed: quantity 1, unsourced, 0 g. Its
   Frames are not drawn in the assembly.
5. **One moved node rebuilds the whole frame part.** Binding the first path
   of the car's `Frame` part (97 paths, 97 pipes, 92 copes) to a variable
   and moving it costs 12-20 s wall, 14-22 s CPU per edit. Under
   `tools/profile.sh --app` 87% of the main thread is `CopeFeature::Execute`
   (13% of it the volume check, `CADShape::Volume`): the chain hash
   (docs/modeling/README.md:67) re-runs every cope after feature 1.
6. **The window pays for every part on a variable edit.** `SyncProjectScope`
   ends by forcing a full renderer resync (`syncedDocumentVersion =
   UINT64_MAX`): an edit that changed two bodies re-meshed all 92 parts of
   the corner (1.8 s wall, 7.9 s CPU), and an edit of a variable nothing
   reads re-meshed all 500 parts (2192 bodies) of the car, 4.5-5.5 s on 8
   threads. The same edit marks every part dirty, and autosave rewrites
   all 450.
7. **The generator replaces projects.** Feature ids are what mates, routes
   and Derived filters name; a rebuilt skeleton would dangle every one.

Two observations to settle in stage 4 rather than gaps of their own: a
part opened from baked geometry changes its input hash on its first
regeneration even when only a datum moved (results keyed on it read stale
after the first edit of an opened project), and a part's input hash does
not cover its Frames, so the `Skeleton`'s hash never changes.

Not hit, so not planned here: a Derived that copies datums (a part reads
the variables itself; it returns if stage 6 finds three names per point
unworkable), a design sweep through a link, a reference Import, and
capped tube ends (the frame area, stage 6.2, plans it if its conversion
needs it).

## Shape of the fix

### The model

- **Project variables are the design.** One per coordinate of each
  hardpoint and frame node (`hp_f_lca_f_x`), each size and each layout
  number. Python's searches write them (`set_variable`, in a `batch`) and
  read them back before a check, so a GUI edit is the generator's input the
  next time it runs.
- **The skeleton is a part document**, `Skeleton`, in the car's project: a
  Frame per hardpoint and node on those variables, axes and planes on the
  Frames (pivot axes, axle planes, the ground), layout sketches and
  envelope bodies. It is a reference part (stage 3), placed fixed at the
  identity in `Car` and in each sub-assembly that mates to it.
- **A part takes its shape from the variables**: its own Frames on the
  point's variables, a datum through two of them (stage 1) for an axis, its
  paths' points on expressions. What reads a point is found by
  `VisitExprs`, as today.
- **A part takes its place from the skeleton through a mate** to a
  skeleton Frame: a tab on a pickup's point and axis, a component on its
  mount frame. What hangs on it follows by fastened and holding mates to
  its own Frames, never by offsets from its origin. A weld between a tab
  placed by the skeleton and a tube shaped by the variables has both sides
  placed, so it is the check: a hardpoint moved off its tube answers
  `held_apart`.
- **What stays computed in Python is marked.** Geometry no app relation
  yet expresses (a hull plate, a searched damper twist, a roll centre) is
  written as before, and the skeleton builder records for each such part
  the variables it was built from, with their values
  (`scratch/fs_ev/skeleton.json`). `fs_skeleton.py --stale` lists the parts
  whose recorded values no longer match the project: the "did not follow"
  list, without an app feature.

The order below puts first what makes the pre-study's own run honest
(stage 2) and what makes each edit cheap enough to iterate on (stage 4).

### Stage 1: datums on datums

- `Frame` kind `through`: `origin`, `toward` (Z) and `beside?` (the XZ
  half-plane), each a point: a Frame of the part or three numbers with
  expressions. Collinear or coincident points are refused, naming them.
- A point where a datum takes one: a `Curve3D` point, a `DatumAxis`'s two,
  a `DatumPlane`'s three accept `{frame: id}` in place of coordinates.
  `VisitFeatureRefs` names them, so order and deletion are checked as any
  reference is.

Format: vNEXT (`Frame.kind: through`, point references).

### Stage 2: assemblies follow their parts

- `SyncProjectScope` re-solves every assembly that places, directly or
  through a sub-assembly (`assembly::Flatten`'s parts), a part whose
  document version moved in that sync, beside the ones whose own values
  moved; its routes re-sync as they do now. The answer's `regen` names an
  assembly the solve left with errored or held-apart mates, as a part's
  broken features are named (CLAUDE.md, "Refuse, don't substitute").
- `set_mate {a?, b?}` replaces a mate's connectors in place, keeping its
  id, so relations, motion studies and configurations that name it keep
  resolving; a connector that does not resolve is refused naming what the
  occurrence's part has, and nothing changes. One undo step.

### Stage 3: reference parts

A part document's `reference: true` (`set_part_reference`, a checkbox in
the Variables panel beside Source): every body of the part is stamped
reference at the end of regeneration, and a part with no body counts as
one. Its occurrences are no BOM row and need no source (`check_sources`
skips them); mass, clash, contact, attachment, FEM, export and drawing
views already skip its bodies. In an assembly a reference body is drawn as
a part tab draws one (translucent, no outline, pickable for a mate) when
the view's **Reference geometry** option is on, the default in the
viewport; a `render_still` and `export_visual` never draw it. A reference
part's Frames are drawn as triads under the same option, so the skeleton
is visible in the car.

Format: vNEXT (the part's `reference`).

### Stage 4: an edit costs what it changes

- **Dependency keys for the tube features.** A feature that declares what
  it reads (`Curve3D`, `Pipe`, `Cope`, the datums) keys on its own JSON
  plus the keys of the features and bodies it reads (`VisitFeatureRefs`,
  its target bodies) instead of everything before it; the rest keep the
  chain. A moved node then rebuilds its members and the copes on them, not
  the frame's 92 copes. The cope's volume check is reused when its inputs'
  keys are.
- **The renderer re-syncs what changed.** `SyncProjectScope` stops forcing
  a full resync; the assembly renderer keeps every part whose document
  version did not move, as an edit in a part tab does.
- **A variable edit dirties what it changed.** A part whose regeneration
  changed nothing is not marked edited, so autosave writes only the parts
  the edit reached.
- The two hash observations above: a regenerated part whose bodies equal
  its baked ones keeps its hash, and the assembly's hash already covers
  connectors through placements, which is enough for results keyed on it;
  a test pins both.

### Stage 5: moving a point in the viewport

A skeleton Frame whose origin coordinates are each a bare variable name
gets a translate gizmo in the part tab and, for a reference part's Frame,
in the assembly: dragging writes the three variables as one undo step and
syncs the project once on release (a preview moves the triad only). A
coordinate that is a longer expression is locked on that axis, saying why.
The Variables panel folds names by their prefix up to the last `_x/_y/_z`,
so 400 coordinates read as 130 points. It needs stage 4: a release that
re-meshes the car is 5 s.

### Stage 6: the generator writes into a project

`generators/fs_ev/fs_skeleton.py`: the names (`hp_<axle>_<point>`,
`node_<name>`), `sync(d, solution)` that sets variables and adds a missing
Frame but never deletes or recreates one (ids are what everything names),
`read(d)` that returns the project's values to the searches and checks,
the per-part record and `--stale`. A stage that used to start from
`new_project` opens the car's project and updates it; `--force` still
rebuilds an area from nothing, re-binding by Frame name. Existing mates
move onto skeleton Frames with stage 2's `set_mate`, so the relations,
motion studies and configurations that name them survive.

Each area then lands by itself and leaves the others baked:

1. **Suspension.** Pickups, rocker pivots, damper eyes and the ARB's
   points as skeleton Frames; wishbones, links and pushrods on the
   variables with `through` Frames for their axes; tabs and clevises mated
   to skeleton Frames and welded by joint mates; bearings and hardware
   fastened to the housings' Frames; uprights' clevis positions from the
   outboard Frames. The `motion_value` requirements (camber, bump steer,
   motion ratio) answer the new geometry by themselves; the roll centres
   and anti numbers stay Python's and read stale.
2. **Frame and tabs.** Nodes as skeleton Frames, member paths through
   them; the rules' templates and Percy as skeleton envelopes and layout
   sketches; the weld-on tabs of every system mated to skeleton Frames and
   held by joint mates to their tubes. A through member's end past its
   node is planned here if the conversion needs it.
3. **Systems and routes.** Each component on a skeleton mount Frame;
   routes already re-solve after the placements; keep-outs as skeleton
   envelopes the clearance requirements name.
4. **The rest.** The accumulator on a pack frame and its mount points,
   the wings' and bodywork's mounting points and section sketches, pedals
   and steering on their axes, the driver on the seat's Frames.

## Files

- Pre-study: `generators/fs_ev/prestudy_skeleton.py`; output in
  `scratch/fs_ev/prestudy/` and `scratch/fs_ev/prestudy-skeleton.md`.
- Stage 1: src/core/features/FrameFeature.{h,cpp}, CurveFeature.{h,cpp},
  DatumAxisFeature.{h,cpp}, DatumPlaneFeature.{h,cpp}, src/core/Feature.h
  (the point reference beside `AxisRef`), src/core/io/SerializeFeatures.cpp,
  SerializationInternal.h, src/remote/RemoteModeling.cpp (`describe`
  rows), src/ui/FeatureEditor.cpp; tests/test_frame.cpp, test_curve3d.cpp,
  test_datum.cpp, tests/frame_smoke.py; docs/modeling/README.md,
  docs/versioning/format.md.
- Stage 2: src/ui/VariableActions.cpp, src/core/AssemblySolve.{h,cpp}
  (`Flatten`'s parts), src/remote/RemoteAssembly.cpp (`set_mate` and its
  row), src/ui/AssemblyActions.cpp; tests/test_variables.cpp,
  tests/test_assembly.cpp, an assembly smoke; docs/variables/README.md,
  docs/assemblies/README.md.
- Stage 3: src/core/Document.{h,cpp}, src/core/io/Serialization.cpp,
  src/ui/Bom.cpp, src/ui/PartSources.cpp, src/ui/RendererSync.cpp,
  src/ui/SourcePanel.cpp, src/ui/ViewActions.cpp,
  src/remote/RemoteModeling.cpp, RemoteSources.cpp; tests/bom_smoke.py,
  test_derived.cpp, a GUI test; docs/modeling/derived.md,
  docs/assemblies/README.md, format.md.
- Stage 4: src/core/Document.{h,cpp} (the key), src/core/features/
  CopeFeature.cpp, PipeFeature.cpp, CurveFeature.cpp, src/ui/VariableActions.cpp,
  src/ui/RendererSync.cpp, src/core/io/GeometryCache.{h,cpp}, the autosave
  dirty flag; tests/test_document.cpp, test_tube.cpp, test_variables.cpp,
  a cost check in tests/open_big_assembly_smoke.py's shape;
  docs/modeling/README.md, docs/performance/README.md (a `tools/bench.py`
  workload: the pre-study's two car edits).
- Stage 5: src/ui/GizmoInput.cpp, src/ui/Overlays.cpp,
  src/ui/VariableActions.cpp, VariablesPanel.cpp; GUI tests;
  docs/variables/README.md.
- Stage 6: generators/fs_ev/fs_skeleton.py, fs_hardpoints.py,
  fs_suspension.py, susp_hardware.py, stage_suspension.py, fs_frame.py,
  stage_frame.py, fs_mount.py, stage_systems.py, fs_systems.py,
  stage_accumulator.py, fs_aero.py, fs_bodywork.py, stage_controls.py,
  stage_car.py, build.py, README.md.

## Verification

- **Follow a hardpoint** (`generators/fs_ev/skeleton_follow.py`, grown
  from the pre-study's corner mode, run after every area): move each of a
  fixed set of points 5 mm by `set_variable`; every part the record says
  depends on it has a new digest or is on `--stale`'s list, no other part
  changed, every occurrence mated to a moved Frame moved without a
  `solve_assembly` (stage 2), the call's own `regen` names anything it
  broke, joint mates off their tubes answer `held_apart`; set it back and
  every digest returns. The GUI path once per area: the same point through
  the Variables panel and, after stage 5, dragged.
- **Receipts unchanged.** With no variable moved, each converted area's
  receipts (`suspension.json`'s requirements and motion values, the frame's
  rule checks and `check_frame`, the car's clash list, BOM and mass, the
  route clearances) equal the ones from before its conversion; the
  skeleton adds no BOM row, no mass and no clash.
- **Regeneration bounded.** The pre-study's numbers are the baseline: an
  unread variable 0.06-0.19 s, the frame's first node 12-20 s, a window
  re-meshing the car 4.5-5.5 s. After stage 4 the frame node answers in
  the time of its members and their copes, an unread variable re-meshes
  nothing, and the `bench.py` workload holds both against its own history.
- **App features.** Stage 1: a Frame through two Frames follows either; a
  bent path through Frames re-bends; collinear points refused. Stage 2: the
  two-part reproduction above moves B on the `set_variable`; `set_mate`
  re-anchors a mate a relation names and the relation still drives it; a
  connector that does not resolve is refused with nothing changed. Stage 3:
  a reference part weighs nothing, is no BOM row, clashes with nothing, is
  absent from a still and present in the viewport. vNEXT goldens for each
  format change (`tests/golden/vNEXT-frame-through`,
  `vNEXT-reference-part`) with their rows in format.md's pending table.
- `tools/test-fast.sh`, `tools/ctest -L 'sketch|solver|assembly|tube'`,
  the GUI suite, `tools/ctest -L pygui -j1`, the action matrix, and the
  fs_ev generator.
