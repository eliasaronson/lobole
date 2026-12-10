# Attaching parts where they stand

Builds on [joints and attachment](../assemblies/README.md#joints-and-attachment): a joint is a mate
carrying `joint: {kind, weld?}`, and `add_mate {joint}` with no face on a
side joins the two parts where they touch (`ui::PlanJointWhereTouching`).

## Problem

A model placed part by part still has to be held together, and today the
caller does the geometry of that itself. `generators/fs_ev/` carries a
module for it (`fs_mount.py`, and its callers in `fs_car_mount.py`,
`stage_systems.py`, `fs_bodywork.py`, `susp_hardware.py`):

- **Joining many parts is a loop of calls.** "Weld every tab to the tube it
  lies on" is one `measure {mode: mesh, within_mm}` and one exact `measure`
  per candidate pair, then a face search on each side, then the joint
  (`weld_to_frame`, `weld_touching_pairs`, `weld_part_bodies`, `weld_tabs`,
  `make_joints`). The app has the rule for ONE pair; nothing takes a set.
- **A face cannot be named by where it is.** A caller that knows a world
  point on a placed part moves the point into the part's frame, asks
  `query_geometry {on_point}`, ranks the matches by normal and retries on
  refusal (`face_at`, `stage_systems.face_candidates`).
- **A part with several bodies passes on one of them.** A two-ear tab whose
  second ear stands 9 mm off its tube is joined, and reads attached.
- **A bolt needs its holes first.** `fit_fastener` derives a screw from a
  rim, so a bolt through a tube, a deck or a bracket that has no hole yet
  is placed by `add_fastener` at coordinates with a length computed outside
  (`bolt`, `screw_length`, `bolt_stack`, `bolt_length`), and the holes are
  cut by a second helper (`drill`, `_sheet_bolt_holes`) or not at all: the
  clash sweep then reports every screw. A designed joint gets its holes from
  a joint pattern: one [hole pattern](../modeling/holes-and-threads.md#hole-patterns)
  copied into each part, placed by a
  [pattern mate](../assemblies/README.md#pattern-mates) and filled by
  [`fit_fastener {pattern}`](../assemblies/README.md#fasteners-in-a-pattern).
  What remains here is the bolt through parts with no shared layout.
- **A row of fasteners along a panel's edge is laid out by hand**
  (`fs_bodywork.fasteners`: sample the edge, keep sites inside the outline
  and off the openings, farthest-point picks at a pitch).
- **Nothing says whether a bolt carries its load.** `check_fasteners` checks
  length and engagement. A screw has no property class, no preload, and no
  load to compare them with.

## Shape of the fix

Five pieces, each usable without the next.

### 1. A connector takes a point

A mate connector side takes `at_mm: [x, y, z]` in place of `face`: a point
in the frame of the assembly the call is made in. It is resolved once, at
the call, to the named face of that occurrence's part (through
`inner_path`) that passes through the point, and stored as that face, with
its print where the part is an import. The mate holds a face like any
other; nothing new is saved.

- The reach is `attach::kJointTouchMm`. No named face there is refused,
  naming the nearest named face and its distance.
- Several faces through the point (an edge, a corner): on a joint mate the
  one facing the other side's point or face; otherwise refused naming them.
  `toward: [x, y, z]` states the direction when the caller knows it.
- A face that is only addressable through a body's creating feature is
  stored under that id, so the answer of `at_mm` is always a name the mate
  takes.

`ui::FaceAtPoint` (beside `PlanJointWhereTouching`) is the one resolver;
`add_mate`, `set_mate` and the calls below read it.

### 2. Joining sets

`add_mate {joint}` takes a LIST of occurrence paths on a side:

```
add_mate {joint: {kind: "weld"}, a: ["Systems (car)/Clip tabs"],
          b: ["Frame (car)/Frame"], all: true, per_body?: true,
          dry_run?: true}
```

- Every leaf under `a` is paired with every leaf under `b` (a path to a
  sub-assembly is everything in it); `b` left out pairs the leaves of `a`
  with each other. Pairs are pruned as `attach::Check` prunes them: leaf
  boxes, then the collision meshes' `within`, then `attach::TouchingFaces`
  on the pairs left. One job, off the frame, the bodies copied once.
- Each touching pair becomes joint mates as the single call makes them:
  `all` joins every face pair; without it a pair with several alike is
  listed under `alike` and not joined.
- `per_body: true` requires every BODY of each leaf of `a` to touch
  something in `b`; a body that touches nothing is listed.
- The answer: `mates` (ids, with both paths and the faces found), `apart`
  (each leaf or body of `a` that touched nothing, with its nearest
  neighbour in `b` and the gap), `alike`, and the job's `work`.
- A pair whose two leaves lie in one top-level placement cannot be joined
  from this document (docs/assemblies/README.md, "Where a joint lives"). The call is
  refused before anything is made, naming the document those pairs belong
  to; `dry_run` gives the whole plan, including those.
- One undo step.

The Joint tool's **Where they touch** mode takes a multi-selection on each
side and shows the same plan: the pairs it will join, and what is apart.

### 3. A bolt through whatever is there

`fit_fastener` takes an axis in place of a rim:

```
fit_fastener {through: {occurrence, at_mm, direction?}, size, standard?,
              nut?, washer_under_head?, washer_under_nut?, far_end?,
              holes?: "require" | "drill", fit?: "close"|"normal"|"loose",
              dry_run?}
```

- `at_mm` is where the head bears, on a face of `occurrence` (resolved as
  in 1); `direction` defaults to that face's inward normal.
- **The stack** is `parts::TraverseAxis` with the on-axis ray as its probe:
  the layers are the material intervals the axis crosses, body by body,
  ended by `parts::JointEnd` as today (a nut's far face, a gap longer than
  the longest screw of the size, `far_end`). A round tube is two intervals
  of one body. An existing hole on the axis is found as `check_fasteners`
  finds one and used as it is; one too small for `size` is refused naming
  it.
- **Length** by the existing rule: grip, washers and the nut, snapped up to
  a stocked length; without a nut the last layer is tapped and the length
  snapped down, with the engagement rule `fit_fastener` has.
- **Holes.** `holes` defaults to `"require"`: a layer without a hole is
  refused, naming the layer. `"drill"` is match-drilling, the exception,
  and must be stated. It is refused on a layer that carries a hole pattern
  for a pattern mate across that interface, saying to add the hole to the
  pattern, and the Holes it adds are plain ones at coordinates, with no
  link. With `holes: "drill"` each layer without a hole gets a `Hole`
  feature in its part, named after the fastener: a clearance fit (`fit`,
  default `normal`) from the vendored table, a `tapped` fit in the last
  layer of a joint without a nut, centred on the axis in the part's frame,
  from the layer's entry face to its exit and no further (a multi-body part
  is drilled only where this axis crossed it). On a sheet-metal body the
  hole is cut square to the panel, and a bend is refused.
- **What is not drilled**: a standard part, a route part, a part whose
  source is bought. Refused, naming the layer; a `dry_run` lists every
  layer with `drill`, `has_hole` or the refusal.
- **A part placed more than once** is drilled once and every placement
  shows the hole; the answer lists the other placements (`shared_by`).
- Placement, seats and the `Bolted` fastened mates are the rim path's,
  entered with the rim the first hole now has. Every layer is read and
  every refusal made before the first Hole is added; the call stays
  `NotInBatch`.
- The summary reads as today's with what was cut: `M6x45, grip 41: Deck 3
  (drilled 6.6), Tube 25.4 (drilled 6.6 twice), nut`.

`check_fasteners`' `no_hole` finding (a placed screw whose shank passes
through material with no hole) has landed
([checking placed fasteners](../parts/README.md#checking-placed-fasteners)).

The Fastener tool gains **Through a point**: a click on a face shows the
ghost stack and the holes it would cut.

### 4. A row of fasteners

`fit_fastener {along: {...}}` places a row of the bolts of 3:

```
along: {occurrence, edge | face, pitch_mm? | count?, edge_distance_mm?,
        end_distance_mm?}
```

- `edge`: a named edge of a panel; the sites lie on the panel's face,
  `edge_distance_mm` inside the edge. `face`: a flange face; the sites lie
  on its centreline along its longer direction.
- A site is kept only where the axis crosses at least two parts and its
  hole, with its washer's footprint, clears every edge and opening of each
  layer; the rest are listed under `skipped` with the reason.
- The row's sites become the `points_mm` of a `HolePattern` on the part
  that owns the edge, copied into the other layers and filled with
  `fit_fastener {pattern}`, instead of drilled once per screw.
- `pitch_mm` or `count` is required: the app does not choose how many
  screws hold a panel. `edge_distance_mm` and `end_distance_mm` default to
  twice the nominal diameter of `size`, and to the centre of the overlap
  where the overlap is narrower than that allows.
- The row is one answer: each screw's fit, the holes cut, `skipped`.

### 5. What a bolt carries

- **Property class.** `add_fastener` and `fit_fastener` take `class`
  (`8.8`, `10.9`, `12.9`, `A2-70`, `A4-80`); it is part of the spec, so of
  the part and its BOM designation. The classes' proof, yield and tensile
  stresses are a vendored table (ISO 898-1, ISO 3506-1) beside the
  fastener tables; the stress areas come from ISO 898-1's table. An
  unknown class is refused naming the ones the standard and size have. A
  screw without a class is `unchecked` below, never assumed.
- **Preload.** A screw's occurrence may state `preload_n` or `torque_nm`
  with `friction` (the thread and under-head coefficient, stated, since no
  table knows a joint's lubrication). Neither stated: 0.7 of the class's
  proof load, and the answer says so.
- **Loads.** `check_fasteners {loads}` takes, per screw or per group, an
  axial and a shear force (`axial_n`, `shear_n`), or `study`: a solved
  assembly study, from which each bolted interface's force and moment are
  read off the bonded pair the screws' `Bolted` mates span and shared among
  that interface's screws by the elastic bolt-group rule (direct load by
  count, moment by distance from the group's centroid).
- **Rows**, each `pass | fail | unchecked` with value and limit: tension
  against the proof load; shear on the section the shear plane meets
  (thread or plain shank: the stack and ISO 4014's thread region say
  which); the two combined; slip (preload times friction times the
  interfaces against the shear); bearing in each layer (shear over d x t
  against the layer material's yield) and the hole's edge distance in
  each layer over the diameter; a tapped layer's thread stripping against
  its engagement. A layer with no material is `unchecked` naming it.
- A `fasteners` requirement kind holds the verdict for a set of screws
  under named loads, as `attached` holds the attachment check's.

FEM preload as a load on a study stays on the roadmap; this check reads a
study's interface forces and does not change one.

## Files

1. Point resolver and sets: src/ui/JointTool.{h,cpp} (`FaceAtPoint`, the
   set plan), src/core/Attachment.{h,cpp} (pair pruning shared with
   `Check`, per-body touching), src/remote/RemoteAssembly.cpp (`add_mate`
   and `set_mate` rows: `at_mm`, `toward`, list sides, `per_body`,
   `dry_run`), src/ui/LongOperations (the join as a job),
   python/lobole (SDK: `occ.at(...)` as a mate side, `Asm.join`).
2. Bolt through: src/core/parts/AxisStack.{h,cpp} (the solid stack and its
   layers), src/ui/FastenerActions.cpp and src/ui/AssemblyActions.h
   (`FitFastenerThrough`, the drill plan),
   src/core/features/HoleFeature.{h,cpp} (a hole bounded to a layer; a
   centre given as a point in the part's frame),
   src/ui/FastenerTool.{h,cpp}, src/remote/RemoteAssembly.cpp.
3. Rows: src/ui/FastenerActions.cpp (sites along an edge or a flange),
   src/core/Measure (edge and opening distances of a layer).
4. Loads: src/core/parts/FastenerTable.{h,cpp} and the vendored class and
   stress-area tables, src/core/parts/FastenerProfile (class in the spec),
   src/core/Occurrence.{h,cpp} and src/core/io/SerializeAssembly.cpp
   (preload on a fastener occurrence: vNEXT, a row in format.md's Pending
   changes, goldens `assembly/vNEXT-fastener-preload` and
   `vNEXT-fastener-class`), src/core/fem/AssemblyStudy (interface
   resultants), src/remote/RemoteRequirements.cpp.
5. Docs: docs/assemblies/README.md (joints and attachment, fasteners),
   docs/parts/README.md, docs/modeling/holes-and-threads.md,
   docs/requirements/README.md, docs/roadmap.md (the fasteners line),
   docs/scripting; api/rpc-surface.json and python/lobole/rpc.py
   regenerated.
6. The generator: generators/fs_ev/fs_mount.py shrinks to the calls above;
   fs_car_mount.py, stage_systems.py (`make_joints`, `weld_tabs`),
   fs_bodywork.py (`fasteners`), susp_hardware.py (`bolt_stack`,
   `bolt_length`). Removing `fs_mount.drill`, `fs_systems._sheet_bolt_holes`
   and the hand-laid panel holes is the joint-patterns plan's stage 5
   ([joint-patterns.md](joint-patterns.md#stages)); this stage keeps the
   welds and the point resolver.

## Stages

| stage | what | agent-days |
|---|---|---|
| 1 | a connector takes a point | 2 |
| 2 | joining sets, per body, the tool's multi-selection | 3 |
| 3 | bolt through a stack with drilled holes | 5 |
| 4 | rows along an edge or flange, as hole patterns | 3 |
| 5a | property class, preload, stated loads, the rows | 3 |
| 5b | loads from an assembly study; the requirement | 3 |
| 6 | fs_ev adopts 1-4: the welds and the point resolver | 2 |

## Verification

- `test_attachment.cpp`: a point on a face, on an edge (the facing face
  chosen for a joint, refused otherwise), off the part (refused with the
  nearest face); a point on a cope-split tube face resolves to a name
  `add_mate` takes. A set joined: tabs on tubes each to its tube, one off
  by 0.2 mm listed `apart` with its gap; a two-body tab with one ear off
  fails `per_body`; pairs inside one placement refuse the call naming the
  document, and nothing is made; `dry_run` changes nothing.
- `test_actions.cpp [parts]`: a bolt through two plain plates drills both
  and matches `fit_fastener` on the same plates drilled by hand (length,
  seats, mates); through a round tube (two walls, one feature, bounded);
  into a last layer without a nut (tapped, snapped down); an existing hole
  too small refused; a bought layer refused with nothing drilled; a part
  placed twice reports `shared_by`; moving the plate's thickness leaves
  `check_fasteners` clean. A row along an edge: sites at the pitch, one
  over an opening skipped with its reason; no pitch and no count refused.
- `fastener_stack_smoke.py`: `through` and `rim` agree on a joint;
  `refused_calls_smoke`: a refused `through` leaves every part unchanged.
- Bolt loads against hand numbers: an M8 8.8 in single shear through the
  thread and through the shank, a four-bolt group under a moment, a slip
  joint at a stated friction, a thin layer failing bearing; a screw with
  no class `unchecked`. The study path on two plates bolted and pulled:
  the interface force is the applied load, shared equally.
- `rpc_units_gate.py` passes on the new parameters; the vNEXT goldens
  round-trip.
- The GUI suite: `joint/where_they_touch_joins_a_selection`,
  `parts/a_bolt_through_a_point_drills_its_stack`.
- fs_ev's `check_attachment` and clash sweep answer as before the
  adoption, with `fs_mount.py`'s face search, `drill` and length tables
  gone.
