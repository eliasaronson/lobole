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

Landed: [hole patterns](../modeling/holes-and-threads.md#hole-patterns) and
[a Hole on a pattern](../modeling/holes-and-threads.md#a-hole-on-a-pattern).
The joint frame of a face anchor is `datumframe::JointFaceFrame`, the
function a joint mate's connector uses; the copy and the pattern mate below
read `HolePatternFeature::JointFrame` and `Holes()`.

### The copy

Landed: [a copy from another part](../modeling/holes-and-threads.md#a-copy-from-another-part),
a link like a Derived's ([derived.md](../modeling/derived.md)), with
`derive_pattern` in an in-context edit. The pattern mate pairs a copy's
holes with its source's by id (`HolePatternFeature::Holes()`), and its
joint frame is the source's turned over about X when the two stand as the
mate puts them.

### The pattern mate

Landed: [pattern mates](../assemblies/README.md#pattern-mates) --
`add_mate {patterns}` and its refusals, the check after write-back
([solver.md](../assemblies/solver.md#pattern-mates)), assemblies following
a gate, `list_mates`' and `list_patterns`' keys, the Fasten by pattern tool.
Stage 4 reads `list_patterns` (each hole's `fastener`) and the pattern mate
on a pattern.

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

- Landed: `HolePattern` and its copy over `add_feature` /
  `modify_feature`, `Hole {pattern}`, `update_derived` and
  `set_derived_follow` on a copy, `derive_pattern`; `add_mate {patterns}`,
  `list_mates`' pattern keys, `list_patterns`.
- `set_mate {a?, b?}` with a `pattern` anchor once skeleton-modelling's
  stage 2 lands.
- `fit_fastener {pattern}` (stays `NotInBatch`); `check_fasteners` findings.
- SDK (python/lobole/sdk.py): `part.hole_pattern(...)`,
  `part.copy_pattern(source, anchor=...)`, `asm.fasten_by_pattern(pairs)`,
  `asm.fill_pattern(...)`. `rpc.py` and `api/rpc-surface.json` are
  regenerated.
- `tests/rpc_units_gate.py` covers the new rows.

### GUI

- **Hole pattern** (`###tb_hole_pattern`) landed
  ([in the GUI](../modeling/holes-and-threads.md#in-the-gui)).
- **From another part**, the tool's second mode, and a copy's tree row
  and editor landed ([in the GUI](../modeling/holes-and-threads.md#in-the-gui)).
- **Fasten by pattern** (`###tb_mate_pattern`) landed
  ([pattern mates](../assemblies/README.md#pattern-mates)).
- **Fastener tool.** A click on a hole of a pattern offers **Fill the
  pattern**, with the ghost stack in every hole.
## Stages

Each lands on its own and leaves the app whole. Stage 1, the pattern and a
Hole on it, stage 2, the copy, and stage 3, the pattern mate, have landed.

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

- **Placement by holes** landed with stage 3
  (`tests/test_pattern_mate.cpp`, `tests/joint_pattern_smoke.py`). Stage 4
  adds to the smoke: the screws ride with the panel when the tab's
  `origin_mm` moves, and `check_fasteners` is clean after a hole moves.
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
- **RPC gates.** `rpc_units_gate.py`, `refused_calls_smoke.py` and the
  link audit (`LOBOLE_LINK_AUDIT=1`) pass.
- **GUI suite.** `parts/fill_the_pattern_places_every_screw`.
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
