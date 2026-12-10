# Joint patterns: holes through several parts

Builds on [Derived](../modeling/derived.md), [holes](../modeling/holes-and-threads.md#hole),
[mates](../assemblies/README.md#mates-and-the-solve),
[fasteners](../assemblies/README.md#fasteners) and
[assemblies follow their parts](../assemblies/README.md#assemblies-follow-their-parts).
Related plans: [skeleton modelling](skeleton-modelling.md) (a Frame per joint
on variables is where a joint's position lives) and
[auto-attachment](auto-attachment.md) (attaching parts with no shared
layout).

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

### Fasteners in aligned patterns

Landed: [fasteners in a pattern](../assemblies/README.md#fasteners-in-a-pattern)
-- `fit_fastener {pattern}`, hardware only under a pattern mate on both
paths, the fastener mate's `bolted` mark, the Fastener tool's Fill the
pattern -- and `check_fasteners`' `no_hole` and `misaligned`
([checking placed fasteners](../parts/README.md#checking-placed-fasteners)).
[auto-attachment.md](auto-attachment.md) took the edits this plan made to
it: designed joints are this plan's, `holes` defaults to `"require"`, and
its rows become patterns.

### RPC surface

Landed, but for one row: `set_mate {a?, b?}` with a `pattern` anchor, once
skeleton-modelling's stage 2 lands.

### GUI

Landed: Hole pattern, From another part, Fasten by pattern, and the Fastener
tool's Fill the pattern.

## Stages

Stages 1-4 -- the pattern and a Hole on it, the copy, the pattern mate, and
the fasteners -- have landed.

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
