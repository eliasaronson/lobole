# Joint patterns: holes through several parts

Builds on [Derived](../modeling/derived.md), [holes](../modeling/holes-and-threads.md#hole),
[mates](../assemblies/README.md#mates-and-the-solve),
[fasteners](../assemblies/README.md#fasteners) and
[assemblies follow their parts](../assemblies/README.md#assemblies-follow-their-parts).
Related plans: [skeleton modelling](skeleton-modelling.md) (a Frame per joint
on variables is where a joint's position lives) and
[auto-attachment](auto-attachment.md) (its scope changes, [below](#auto-attachment)).

## Problem

A real assembly is located by its holes: the layout is drawn once, every part
at the joint is drilled to it, and the fasteners in the holes put the parts
where they belong. The app works the other way round. Parts are placed first
and each part's holes are drawn separately, at coordinates someone computed.

- **Nothing says two parts share a layout.** A `Hole` takes its centres from
  a sketch of its own part. The one cross-part path, a `Derived` copy of the
  other part's sketch or body with a hole on a projected edge
  (docs/modeling/derived.md#sketches), copies in the SOURCE part's
  coordinates (`placement` is identity unless taken once from an in-context
  neighbour). It lines up only while both parts are modelled in one common
  frame.
- **A mate cannot place a part by its holes.** `fit_fastener`'s `Bolted`
  mates read their pose off where the parts already stand
  (`JoinAcrossInterface`, src/ui/FastenerActions.cpp), so they hold whatever
  is there, aligned or not. Nothing checks that the holes of one part meet
  the holes of the other.
- **`fit_fastener` needs a rim, and a part with no hole has none.** In
  `generators/fs_ev/` the car's receipt (`scratch/fs_ev/car.json`,
  `build.fit_fastener`, written by `fs_fit.summary()`) records 433 bolted
  joints. 129 went through `fit_fastener`; 304 fell back to `add_fastener`
  at coordinates. Of those, 187 are "no hole rim at the head": mostly body
  panels with no holes, where only the tab behind has one. Others are
  "there is no hole on this axis in ... Its hole is not lined up with this
  one". The panels sit fixed in car coordinates; nothing holds a panel's
  screws to its tabs' holes but the generator's arithmetic.

## Shape of the fix

Three objects. Each part's holes stay features of that part, fixed in its
own frame as on its drawing, and no part reads assembly geometry
(docs/assemblies/README.md#in-context-editing).

1. A **hole pattern** in the part that owns the joint's layout, anchored to
   the face where the parts touch or to a Frame.
2. A **copy** of that pattern in the mating part, anchored to ITS meeting
   face or Frame, kept up like a Derived copy.
3. A **pattern mate** in the assembly: the two patterns' frames brought
   together, which places the part by its holes and checks that they line
   up. `fit_fastener` then fills the holes and adds only hardware.

### The pattern (`HolePattern`, a part feature)

Reference geometry, like a Frame: it cuts nothing.

- `anchor`: `{face: {feature_id, element}}` (a planar face; any other is
  refused naming what the face is) or `{frame: id}` (a Frame, DatumPlane or
  DatumAxis through `datumframe::Find`, refused with the part's anchors
  listed). `origin_mm: [u, v]` and `rotation_deg` move and turn the pattern
  on the anchor; both take expressions.
- **The joint frame** is what everything else reads. Its origin is the
  pattern's origin and its Z points out of this part toward the mating
  part.
  - A face anchor uses the frame a joint mate's connector stands on
    (docs/assemblies/solver.md#connector-frames): the part origin projected
    onto the plane, X from `CADShape::FacePlane`, the face followed through
    later modifications by `assembly::FollowedFace`. Drilling the pattern's
    own holes through the face therefore does not move it.
  - A Frame anchor uses the Frame's own axes.
- **The layout**, exactly one of:
  - `sketch_id`: a sketch on the anchor; its points and the centres of its
    circles and arcs, as a Hole reads them.
  - `points_mm: [[u, v], ...]`: in the joint frame, each coordinate an
    expression.
  Each hole has a stable id (the sketch entity's id, or its index in
  `points_mm`), which is how the two sides of a joint name the same hole.
  Two centres closer than 1e-6 mm, or none, is refused.
- `thread` (optional, "M5"): the fastener the joint is for, refused when the
  vendored tables do not carry it. A pattern without one (dowels) leaves its
  holes to state diameters.
- **A `Hole` stands on a pattern.** `Hole` takes `pattern: <feature id>` in
  place of `sketch_id`; both or neither is refused. It drills each centre
  along the joint frame's -Z, into this part, through every body below as
  today. So one pattern spans several coplanar bodies, such as the car's
  tabs, which are one part with a body per tab.
  - With a pattern that has a `thread`, `fit: {kind}` takes that thread; a
    different `fit.thread` is refused naming the pattern's.
  - Each part chooses its own hole on the shared layout: clearance class,
    tapped, counterbore, printed.
  - The hole's faces are named by the pattern's hole ids.
  - The existing empty-space warning reports a centre that meets no
    material.
- `VisitFeatureRefs` names the anchor and the sketch; `VisitExprs` names
  `origin_mm`, `rotation_deg` and the points. Order, deletion and variables
  work as for any feature. A Pattern or Mirror feature of a `HolePattern` is
  refused: the layout is the pattern's own points.
- `get_state`'s feature row carries `holes: [{id, position, axis}]` in part
  coordinates, and `thread`.

### The copy

The same feature with a `source` instead of a layout:

- `source: {part, pattern}`, with `source_name`, and `follow` (default
  true). `sketch_id`, `points_mm` and `thread` are refused beside it.
- Its own `anchor`, `origin_mm` and `rotation_deg`, in THIS part.
  - On a face anchor `origin_mm` and `rotation_deg` are required, refused by
    name when absent. Where the layout lands on a large face is the design
    decision, and no default derives from the part alone.
  - `facing` says how this part's anchor meets the source's: `opposed` (two
    faces touching, normals against each other) or `same` (both parts carry
    the same joint Frame, as skeleton modelling gives them). A face anchor
    is `opposed`. On a Frame anchor `facing` is required, and an unknown
    value is refused naming the two.
- `snapshot`: the source's holes as `{id, u_mm, v_mm}` in the SOURCE's joint
  frame, its `thread`, and `source_key`.
- **Execute reads the snapshot and never the source.** It lays the points
  into this part's joint frame, with v negated because the two frames face
  each other. A fastened, flipped mate of the two joint frames with zero
  offsets then puts every hole of the copy on its hole of the source. The
  copy is in the meeting face's frame by construction and no placement is
  read.
- **It crosses parts the way a Derived copy does**, through the project and
  never through an assembly. The snapshot is taken by `ui::RefreshLinks` at
  the gates (docs/modeling/derived.md#copies-that-keep-up).
  - `derived::` gains the pattern link beside the body and sketch links: one
    content key (`inputhash` over ids, points and thread), one stale rule
    (transitive, `null` when the source is not loaded), one cycle walk
    (`derived::WouldCycle` counts a pattern link as an edge), one update
    order.
  - Moving the source's `origin_mm` moves its joint frame and not the
    points in it, so it is not a change to the copy. The panel's holes stay
    where its drawing has them and the mate moves the panel.
  - Moving a point, adding a hole or changing the thread makes the copy
    stale. A following copy is retaken at the next gate, its Holes
    regenerate, and the answer of the call that passed the gate carries
    `links_updated` with any feature it broke.
  - A copy with `follow: false`, or a broken link, stays as taken and reads
    `stale` with `stale_reason` in `get_state`, `check_geometry`'s
    `stale_derived` and the tree.
- **Made from where the parts stand, once.** During `edit_in_context`,
  `derive_pattern {occurrence, pattern, face, name?}` adds a copy of a
  neighbour's pattern on a face of the edited part. It reads `origin_mm` and
  `rotation_deg` off the current placement and stores them as numbers, as
  `derive_occurrence` stores its placement.
  - Refused when the face is not within `attach::kJointTouchMm` of the
    source's anchor plane and parallel to it, naming the gap or the angle.
  - Refused outside an in-context edit, and on an occurrence that is not a
    neighbour.
  - After that the copy is the part's own numbers; the assembly is never
    read again.
- A copy of a copy is allowed (a spacer between tab and panel); stale is
  transitive as for Derived.

### The pattern mate

A connector anchor takes `pattern: <feature id>`
(`ConnectorAnchor::patternId`); its frame is the pattern's joint frame,
resolved from the part at solve time like `frame: <id>`
(`assembly::ConnectorLocalFrame`). An errored or suppressed pattern errors
the mate naming it. A mate whose two anchors are patterns is a pattern mate.
It is an ordinary **fastened** mate, `flipped`, rotation 0: face contact and
every hole axis concentric in one alignment. `offset` stays available for a
gasket or shim.

**Adding one.** `add_mate {patterns: [{a: {occurrence, inner_path?, pattern},
b: {...}}, ...], offset?}` makes one mate per pair, in one undo step and one
solve. A list because a part is often located by holes in several parts (a
panel on two brackets). All of the following are read and checked before the
first mate is made:

- **Layouts must match.** A pair is refused when the two layouts, compared
  in their joint frames, differ: another hole count, or a hole more than
  `assembly::kPatternAlignMm` (0.05 mm) from its partner. The refusal names
  the hole and the distance, and says so when one side is a stale copy.
- **Linked or not.** Two patterns need not be linked: a pattern drawn to
  match a bought part's holes mates if it matches. Holes pair by id when one
  pattern is a copy of the other, by nearest position otherwise.
- **Two holes.** Refused when the part would be located by ONE hole in all
  (the pairs named plus the pattern mates it already has): one hole fixes a
  point and not the turn about it. The refusal says to name a second pair or
  use a revolute mate on the hole.
- **Existing fastener mates.** Refused when `Bolted` mates already hold the
  same two leaves somewhere the patterns would not put them, naming the
  mates and the distance. `replace_fastener_mates: true` removes those in
  the same undo step. Consistent ones stay.
- The other numbers a mate takes (`rotation_deg`, `dx`, `dy`, limits,
  `derive`, `joint`) are refused with `patterns`. A pair within one
  top-level placement is refused naming the document it belongs to, as for
  a joint mate.

**In the solve** (`assembly::Solve`) nothing is new in the placement pass:

- A pattern mate places a side and joins the rigid cluster like any fastened
  mate.
- A second pattern mate into the same cluster, or a `Bolted` mate on the
  same interface, is judged in closed form
  (docs/assemblies/solver.md#rigid-clusters): `redundant`, or `loop does not
  close (off by N mm)` when the second bracket is not where the panel's
  second pattern is.
- One check is added after write-back: each pattern mate's layouts are
  compared again (closed form, independent of placement). A mismatch stamps
  the mate's `error`: `holes do not line up: hole 3 is 1.20 mm off
  ('Panel/Tab holes' is behind 'Tabs/Panel L')`. The placement stands, as
  for a loop that does not close.
- A mirrored occurrence compares its layout as placed.

**Following.** A gate that updated a part re-solves the assemblies placing
it. `ui::RefreshLinks` calls the function `ui::SyncProjectScope` uses for a
variable edit, factored out of src/ui/VariableActions.cpp. A mate the solve
left errored is named in the `regen` of the call that caused it. That is
skeleton-modelling's stage 2 item, done here for this path if that stage has
not landed.

**Reading.** `list_mates` reports `pattern` on each connector, `holes` (the
count) and `misaligned_mm` when it does not line up. `list_patterns
{occurrences?}` lists, for the active assembly, each placed pattern (path,
part, feature, holes in the assembly's frame, thread), its source or copies,
the pattern mate on it, and for each hole whether a fastener is in it. The
tools below and a generator both read it.

A pattern mate PLACES; it does not hold. `check_attachment` still credits
the screws, so a panel placed by its pattern with no screws reads floating.

### Fasteners in aligned patterns

- `fit_fastener {pattern: {occurrence, inner_path?, feature_id}, standard,
  nut?, washer_under_head?, washer_under_nut?, far_end?, dry_run?}` fills
  every hole of a pattern with the joint the rim path derives.
  - The head goes on the named part. Each hole's rim is the mouth of its
    `Hole` on the side away from the joint frame (found from the body's
    `HoleMark`s for that pattern, `ui::RimOfPatternHole`).
  - The size is the pattern's `thread`, passed as `size` and checked against
    the hole as today.
  - Every hole is derived dry first; one refusal refuses the call, naming
    the hole, and nothing is placed.
  - Refused when the pattern has no Hole on it in that part ("'Panel L
    holes' has no Hole: the part is not drilled"), and for a hole that
    already has a fastener.
  - The answer is `fits: [...]`, each the rim path's answer, plus
    `located_by` (the pattern mate's id).
- **Only hardware.** On either path (`pattern` or `rim`), an interface whose
  two leaves are joined by a pattern mate containing this axis gets no
  `Bolted` mate. `mates` is empty for it and the answer names the pattern
  mate under `located_by`. Interfaces no pattern mate covers are mated as
  today. Seats and attachments are unchanged.
- **`check_fasteners` gains two findings**:
  - `no_hole`: a placed screw whose shank passes through material with no
    hole, naming the layer and the overlap.
  - `misaligned`: a hole on the axis whose own axis is off the screw's by
    more than its radial clearance, naming the layer and the distance.

### Auto-attachment

[auto-attachment.md](auto-attachment.md) stays the plan for attaching parts
where they stand; this plan takes over its designed joints. Its text changes
with this plan:

- **Problem, "A bolt needs its holes first"**: add that a designed joint
  gets its holes from a joint pattern (this plan). What remains there is the
  bolt through parts with no shared layout.
- **Piece 3** (`fit_fastener {through}`): `holes` defaults to `"require"`.
  `"drill"` is match-drilling, the exception, and must be stated. It is
  refused on a layer that carries a pattern for a mate across that
  interface, saying to add the hole to the pattern, and its Holes are plain
  ones at coordinates with no link. `check_fasteners`' `no_hole` finding
  moves out of piece 3 into this plan's stage 4.
- **Piece 4** (rows along an edge): the row's sites become the `points_mm`
  of a `HolePattern` on the part that owns the edge, copied into the other
  layers and filled with `fit_fastener {pattern}`, instead of drilled once
  per screw. It lands after this plan's stage 2.
- **Stage 6 and Files item 6**: removing `fs_mount.drill`,
  `fs_systems._sheet_bolt_holes` and the hand-laid panel holes is this
  plan's stage 5; that plan's stage 6 keeps the welds and the point
  resolver.

### RPC surface

Rows in `MethodDoc` (src/remote/RemoteModeling.cpp, RemoteAssembly.cpp).
Every refusal above is made before the first edit
(docs/scripting/rpc.md#a-refused-call-changes-nothing).

- `add_feature` / `modify_feature {type: HolePattern, anchor, origin_mm?,
  rotation_deg?, sketch_id | points_mm, thread?}`, or with `source: {part,
  pattern}, facing?, follow?` (the handler takes the snapshot through the
  project). `Hole` takes `pattern`. `describe feature_types` lists both.
- `update_derived` and `set_derived_follow` take a pattern copy; `all`
  includes them.
- `derive_pattern` (NeedsPart, during `edit_in_context`).
- `add_mate {patterns, offset?, replace_fastener_mates?}`.
- `set_mate {a?, b?}` with a `pattern` anchor once skeleton-modelling's
  stage 2 lands.
- `list_mates` and `list_patterns` as above.
- `fit_fastener {pattern}` (stays `NotInBatch`); `check_fasteners` findings.
- SDK (python/lobole/sdk.py): `part.hole_pattern(...)`,
  `part.copy_pattern(source, anchor=...)`, `asm.fasten_by_pattern(pairs)`,
  `asm.fill_pattern(...)`. `rpc.py` and `api/rpc-surface.json` are
  regenerated.
- Units: `origin_mm`, `points_mm`, `rotation_deg`, `misaligned_mm`;
  `offset` is `add_mate`'s existing mm parameter. `tests/rpc_units_gate.py`
  covers the new rows.

### GUI

- **Hole pattern** (`###tb_hole_pattern`, beside Hole, in the part tab).
  - Pick a flat face or a Frame and click the centres, as the Hole tool
    does; it makes the sketch.
  - Choose the thread from the clearance table's sizes.
  - Accept adds the pattern and a Hole on it, whose fit comes from the
    thread.
  - With no flat face and no Frame it refuses visibly (`defaults/hole_pattern`).
  - The pattern is drawn as a centre mark and axis per hole, with its joint
    frame's triad.
- **From another part** (the tool's second mode).
  - Lists the project's patterns by part; choose one.
  - Pick this part's face and click where the pattern's origin lands. A
    handle turns it. On a Frame, choose the facing.
  - The preview shows the holes on this part.
  - In an in-context edit the list is the neighbours' patterns, and
    choosing one on a touching face places it from where the neighbour
    stands (`derive_pattern`), with no click.
- **The tree and editor.** A copy's row is tinted, amber when stale, with
  Update from source, Follow source and Break link, as a Derived's. The
  editor shows the source, the anchor, the origin and turn, and the Holes
  standing on it.
- **Fasten by pattern** (`###tb_mate_pattern`, with the mate buttons).
  - Pattern marks are drawn on every placed part while the tool is open.
  - Click a pattern on each part; add further pairs.
  - The window lists the pairs, the hole count and what is wrong (the
    layouts differ and by how much, one hole in all, a stale copy).
  - Add is disabled with the reason until the pairs are valid.
  - When the second part has no pattern and the two parts stand in contact,
    **Copy the pattern into <part>** makes the copy from the placement and
    then the mate. That is two undo steps: one on the part, one on the
    assembly.
- **Fastener tool.** A click on a hole of a pattern offers **Fill the
  pattern**, with the ghost stack in every hole.
- **Model panel.** A pattern mate has its own glyph and the hole count in
  the row's tail; a broken-link glyph and the distance in the tooltip when
  it does not line up.

### Format

Each stage that adds data raises `kVersionPending`
(src/core/io/SerializationInternal.h) and adds a row to format.md's
*Pending changes*.

| stage | what is written | golden |
|---|---|---|
| 1 | `HolePattern`, `Hole.pattern` | `tests/golden/vNEXT-hole-pattern` |
| 2 | `source`, `facing`, `follow`, `snapshot` | `tests/golden/vNEXT-hole-pattern-copy` (loads and regenerates with the source absent) |
| 3 | connector `pattern` | `tests/golden/assembly/vNEXT-pattern-mate` |

A reader refuses an unknown `facing`, and a `HolePattern` with both a layout
and a source, naming what is accepted.

## Stages

Each lands on its own and leaves the app whole.

1. **The pattern and a Hole on it.** The feature, its joint frame, `Hole
   {pattern}`, the Hole pattern tool, `get_state` rows, vNEXT.
2. **The copy.** `source` / `facing` / `follow` / snapshot, the link in
   `derived::` and `ui::RefreshLinks`, stale and `links_updated`,
   `update_derived` / `set_derived_follow`, `derive_pattern`, the From
   another part mode, the tree verbs, vNEXT.
3. **The pattern mate.** The connector anchor, `add_mate {patterns}`, the
   alignment check in the solve, assemblies re-solved after a gate,
   `list_mates`, `list_patterns`, the Fasten by pattern tool, vNEXT.
4. **Fasteners.** `fit_fastener {pattern}`, no `Bolted` mate under a pattern
   mate, `check_fasteners` `no_hole` and `misaligned`, Fill the pattern, the
   SDK verbs, and the edits to auto-attachment.md.
5. **The car adopts it.** In `generators/fs_ev/`:
   - **Bodywork.** The tabs part owns one pattern per panel, on a Frame in
     that panel's plane (on the skeleton's variables where that area is
     converted), with the tab screws' points as `points_mm`. Each panel
     copies its pattern onto its own Frame (`facing: same`), drills it with
     a normal M5 clearance, is no longer fixed, and is placed by `add_mate
     {patterns}` in the lowest document that holds both. Its screws and weld
     nuts go in with `fit_fastener {pattern}`.
   - **The other joints**, by the receipt's reasons:
     - "no hole rim at the head": the part without holes takes a copy of
       its partner's pattern.
     - "not lined up", "the stack in this document is not the joint's", and
       a hole of the wrong clearance: one pattern at the joint, copied.
   - **Removed.** `fs_bodywork.place_fasteners`' coordinates,
     `fs_mount.drill`, `fs_systems._sheet_bolt_holes`, and `fs_fit.find_rim`
     for the joints that have a pattern.
   - Suspension pivot bolts stay as they are (`fs_fit.py`'s note: a fixed
     mate through a rod end would lock the mechanism).

## Files

- **Stage 1.**
  - Core: src/core/features/HolePatternFeature.{h,cpp} (new),
    HoleFeature.{h,cpp}, PatternFeature.cpp (the refusal),
    src/core/DatumFrame.{h,cpp} and src/core/AssemblySolve.{h,cpp} (the
    joint-face frame shared with the joint mate's connector),
    src/core/io/SerializeFeatures.cpp, SerializationInternal.h.
  - RPC and GUI: src/remote/RemoteModeling.cpp, src/ui/CreateActions.cpp,
    FeatureEditor.cpp, Toolbar.cpp, SceneOverlays.cpp,
    src/core/drawing/DrawingCallout.cpp (`FindHoleForRef` for a hole on a
    pattern).
  - Tests: tests/test_hole.cpp, tests/test_hole_pattern.cpp (new), the
    `defaults/*` GUI suite, the golden.
- **Stage 2.** src/core/features/DerivedFeature.{h,cpp} (`derived::` over
  both link kinds), HolePatternFeature.cpp, src/core/InputHash.h,
  src/ui/DerivedActions.{h,cpp}, src/remote/RemoteModeling.cpp
  (`derive_pattern`, `update_derived`, `set_derived_follow`, `get_state`,
  `check_geometry`), src/ui/FeatureTreePanel.cpp, FeatureEditor.cpp,
  tools/rpc_contract.py; tests/test_links.cpp, tests/test_derived.cpp,
  tests/derived_smoke.py, the golden.
- **Stage 3.** src/core/Occurrence.h (`ConnectorAnchor::patternId`),
  src/core/AssemblySolve.{h,cpp} (`ConnectorLocalFrame`, the alignment
  check, `kPatternAlignMm`), src/core/io/SerializeAssembly.cpp,
  src/ui/MateActions.cpp, AssemblyActions.{h,cpp} (`PlacedPatterns`, the
  plan the RPC and the tool share), src/ui/VariableActions.cpp and
  DerivedActions.cpp (assemblies follow a gate),
  src/remote/RemoteAssembly.cpp, src/remote/results/AssemblyResults.h,
  src/ui/Toolbar.cpp, OccurrencePanel.cpp, SceneOverlays.cpp;
  tests/test_assembly_solve.cpp, test_solver_clusters.cpp,
  tests/test_assembly_exprs.cpp, tests/joint_pattern_smoke.py (new),
  tests/refused_calls_smoke.py, tests/regen_honesty_smoke.py,
  src/app/guitests/GuiTestsAssembly.cpp, the golden.
- **Stage 4.** src/ui/FastenerActions.cpp, AssemblyActions.h
  (`FastenerRequest`, `FastenerFit`, `RimOfPatternHole`),
  src/core/parts/AxisStack.{h,cpp} (a layer's hole axis against the
  screw's), src/ui/FastenerTool.{h,cpp}, src/remote/RemoteAssembly.cpp,
  python/lobole/sdk.py, rpc.py, api/rpc-surface.json; tests/test_actions.cpp
  `[parts]`, tests/fastener_stack_smoke.py; docs/plans/auto-attachment.md.
- **Stage 5.** generators/fs_ev/fs_bodywork.py, fs_fit.py, fs_mount.py,
  fs_systems.py, fs_car_mount.py, stage_systems.py, stage_car.py, README.md.
- **Docs, as each stage lands.** docs/modeling/holes-and-threads.md (the
  pattern, `Hole {pattern}`), docs/modeling/derived.md (the pattern link;
  its "Not built: a hole through three parts at once" line),
  docs/assemblies/README.md (mates, fasteners, in-context editing, RPCs,
  tests), docs/assemblies/solver.md (the connector table, the check),
  docs/parts/README.md, docs/versioning/format.md, docs/roadmap.md. This
  plan is deleted when stage 5 lands.

## Verification

Every test drives the real pipeline (features regenerated, links taken at a
gate, the assembly solved, the answer read back). None compares a formula
with itself.

- **A pattern and its holes** (`test_hole_pattern.cpp`).
  - A Hole on a pattern cuts where `measure` finds the bores.
  - `origin_mm` on a variable moves them.
  - A pattern on a face its own holes pierce regenerates to the same holes.
  - A non-planar face, both `sketch_id` and `points_mm`, and a `fit.thread`
    against the pattern's are each refused.
- **The copy lines up by construction.** Two plates, each modelled at its
  own origin and orientation. B copies A's pattern onto its face and both
  are drilled. After `add_mate {patterns}`, every bore axis of B is
  collinear with its bore of A as placed (measured), for `opposed` on faces
  and for `same` on Frames, and for a mirrored occurrence.
- **Move the pattern and both follow** (`joint_pattern_smoke.py`, a tab and
  a panel).
  - `set_variable` on a hole's coordinate in the tab. With no other call,
    the answer carries `links_updated` naming the panel, the panel's bore
    has moved in the panel's frame by the same amount, the assembly's
    placement is unchanged, the axes still coincide and `check_fasteners`
    is clean.
  - Move the tab's `origin_mm` instead. The panel's holes do not move in
    the panel, its occurrence moves by that amount, and the screws ride
    with it.
  - Undo returns every digest.
- **A misaligned pattern is refused or reported.**
  - `add_mate {patterns}` between layouts 1.2 mm apart is refused naming
    the hole and the distance, and `list_mates` is unchanged.
  - With `follow: false`, moving the source's hole leaves the copy `stale`.
    The solve's answer and the moving call's own `regen` name the mate with
    `holes do not line up ... 1.20 mm`, the placement stands, and
    `update_derived` clears it.
  - Two brackets and a panel with a pattern on each: moving one bracket
    0.5 mm answers `loop does not close (off by 0.500 mm)` on its mate.
  - One hole in all is refused.
- **Fasteners.**
  - `fit_fastener {pattern}` on the aligned pair places one joint per hole,
    with `mates` empty and `located_by` set. Length, seats and hardware
    equal the `rim` path's on the same holes.
  - A refusal in one hole places nothing.
  - On an interface that already had `Bolted` mates, the solve lists them
    `redundant`. Ones that disagree are refused, then replaced with
    `replace_fastener_mates`.
  - A screw placed by `add_fastener` through an undrilled plate reads
    `no_hole`; through a hole 1 mm off, `misaligned`.
  - Dragging the tab carries panel and screws.
- **In context.** `derive_pattern` on a touching face gives a copy whose
  holes are under the neighbour's as ghosted. A face 1 mm off is refused
  with the gap. After moving the neighbour in the assembly, the part's
  holes have not moved.
- **Format.** The three vNEXT goldens round-trip (`test_golden.cpp`,
  `format_version_gate`); the copy's golden regenerates with no source
  part. `rpc_units_gate.py`, `refused_calls_smoke.py` and the link audit
  (`LOBOLE_LINK_AUDIT=1`) pass.
- **GUI suite.** `defaults/hole_pattern`,
  `pattern/tool_makes_a_pattern_and_its_holes`,
  `pattern/copy_from_a_neighbour_lands_under_it`,
  `assembly/fasten_by_pattern_places_the_part`,
  `parts/fill_the_pattern_places_every_screw`.
- **The car.**
  - `build.fit_fastener` in `scratch/fs_ev/car.json`: "no hole rim at the
    head" and the not-lined-up reasons at zero for the joints given
    patterns, and every fallback left named with a reason this plan does
    not cover.
  - `check_fasteners` has no `no_hole` or `misaligned` finding.
  - Moving one panel's tab point by `set_variable` moves that panel's hole
    and leaves its screw seated.
  - `check_attachment`, the clash list, BOM and mass are as before, less
    the screw-through-panel clashes.
- **Suites.** `tools/test-fast.sh`, `tools/ctest -L 'solver|assembly'`, the
  GUI suite, `tools/ctest -L pygui -j1`, the action matrix (a new feature
  type), and the fs_ev generator.

## Risks

- **Two frames that must agree.** The joint frame of a face anchor and a
  joint mate's connector frame have to be one function. If they drift, a
  panel placed by pattern and welded by a joint reads `held_apart`. Stage 1
  factors the frame out of `ConnectorLocalFrame` rather than writing it
  twice, and a test mates one face both ways.
- **A face anchor that splits.** A later feature that splits the meeting
  face leaves no one face to follow. The pattern errors naming the feature,
  as a joint does; a Frame anchor is the way through and the message says
  so.
- **Curved panels.** The pattern needs a plane. On a curved skin it stands
  on a Frame, the holes are drilled along the Frame's Z, and the mate's
  face contact is the Frames' and is not checked against the skin.
- **Cost at the gates.** Every pattern copy is one more link to check
  before each geometry-reading RPC. The check is cached by the source's
  stamp as Derived's is. The car's few hundred copies must leave an unread
  `set_variable` in the pre-study's 0.06-0.19 s, checked with
  `tools/bench.py` after stage 5.
- **Loops through the car.** A panel on tabs that are not yet one rigid
  cluster (tabs placed by moving mates) puts its extra pattern mates into
  the loop pass instead of the closed-form judgement. The car stage welds
  or fastens the tabs first, and `test_solver_clusters.cpp` holds the
  bolted-frame measure with pattern mates in it.
- **Configurations.** A copy takes its source in the source's active
  configuration. A pattern that differs per configuration needs the
  `configuration` field Derived has, and is added when a model needs it.
