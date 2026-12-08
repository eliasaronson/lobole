# Clearance over a motion, through flexible placements

## Problem

A motion study records where every part is at every sample, inside a
flexible placement too (`motion::Sample::worlds` and `leaves`), and its
own clash check keys a flexible placement's bodies per inner occurrence.
What READS a run does not go that far:

- A `clearance` or `seal` requirement over a study refuses a side inside a
  flexible placement (`StudyPoses`, src/remote/RemoteRequirements.cpp:
  "names it by its top-level placement or a rigid one"), and a side that IS
  a flexible placement is moved as one block.
- `motion_value` follows top-level placements only
  (src/core/MotionValue.h), though a study's `trace` already takes a
  `path`.
- Nothing answers "what comes nearest to these parts over the motion". A
  clearance requirement names one pair; a study's clash check says clash
  or clear, never a gap.
- A study drives one mate. A second one held at a value (a rack at lock
  while the wheel heaves) needs a configuration made for the purpose, and
  a check over several such studies is a loop in the caller.
- A part that belongs on a moving occurrence inside a flexible placement,
  but lives outside that sub-assembly, stays where it was built: an
  attachment names an occurrence of the same assembly
  (`Occurrence::attachedTo`), and `ExpandFlexible` moves only what the
  sub-assembly's own mates reach.

generators/fs_ev pays for each. `corner_motion.car_wheels_over_motion`
(:309) makes a configuration per rack position and a study per
configuration, reads the inner poses, screens pairs by boxes in Python,
leaves the car at the worst sample and asks `interference` pair by pair;
`corner_motion.run` (:167) picks the pairs for the app's clearance
requirements by its own box screen; `riders` (:518) finds the parts that
should have moved with the corner and drops them from the answer;
`stage_systems.routes_over_motion` (:1564) re-anchors each hose end on a
Frame of the upright because the fitting it ends on does not move, and
takes the worst of three studies itself.

## Shape of the fix

### 1. A side by path

One resolver, `motion::LeafPosesAt(result, sample)`: every leaf body's
world placement at a sample, from `route::PosedAt` and `assembly::Flatten`
(what `route_report {study}` already does), keyed by its id chain.

- `clearance` and `seal` over a study take a chain into a flexible
  placement. `ClearanceInputs::Pose` carries a transform per BODY rather
  than one per side, so a side that is a whole flexible placement moves as
  its parts do. The refusal in `StudyPoses` goes.
- `motion_value`'s points and directions take `path` as `trace` does
  (`motionvalue::Point` and `Direction` gain the path; `WhyNot` refuses a
  path into a rigid placement, naming the flexible ones).
- `contained_in` takes `motion_study`: the worst reach outside the volume
  over the samples.

The input hash is the study's, which already covers inner poses.

### 2. A study holds other mates, and a check takes several studies

`MotionStudy::holds [{mate, path?, value}]` (`set_motion_study {holds:
[{mate, path?, value_deg | value_mm}]}`): each held mate's DOF is written
and held for the run, as a configuration's hold is, on the run's copy. A
hold on the driver, on a mate that does not move, or on one the study's
configuration already holds is refused. Format vNEXT.

Wherever a requirement or report takes `motion_study` / `study` it also
takes `studies: [...]`: `clearance`, `seal`, `contained_in`, `route`,
`route_report`, and the two below. The answer is the worst over them, and
says which study, sample and driver value it is at. One or the other, not
both.

### 3. The nearest pairs over a motion

`motion_clearance {study | studies, of?, against?, except?, within_mm,
mode?, limit?}` (src/remote/RemoteMotion.cpp), core in
`src/core/MotionClearance.{h,cpp}`:

- `of`: occurrence chains (default: every leaf that moves in the run);
  `against`: chains (default: every visible leaf); `except`: pairs to
  leave out. Ids only, as a requirement's sides.
- Pairs rigid to each other over the run are dropped by the rule the
  study's clash check uses (their relative transform never changes).
- Broad phase: each leaf's box at each sample; a pair is kept when the
  boxes come within `within_mm` at some sample.
- Narrow phase: `collide::Distance` with `below` at the pair's best so
  far, the samples in order of their box distance; `mode: exact` measures
  the samples whose mesh floor can still hold the minimum, as
  `SmallestGap` does. A pair that overlaps is a clash with its volume,
  never a negative gap.
- Answer: `pairs [{a, b, a_name, b_name, gap_mm | clash, study, sample,
  driver_deg | driver_mm}]` nearest first, up to `limit`, with
  `pairs_screened`, `pairs_measured` and the mode. It runs the study
  first when its result is not current, and is a job (`async`).

A requirement kind `motion_clearance` holds the same measure with a bound
(`at_least`): its value is the least gap, its detail the nearest pairs.
A design sweep lists it as not swept.

### 4. Parts that ride on a moving inner occurrence

Two ways a part outside a flexible placement follows a part inside it:

- **An attachment by path.** A rider (a placed fastener, a retaining
  ring: docs/parts/README.md#attached-and-mated) may ride on an occurrence
  inside a flexible placement: `Occurrence::attachedPath` beside
  `attachedTo`, set by `fit_fastener` and the ring fit when the seat they
  are given is on such a part. `ApplyAttachments` composes from the inner
  occurrence's pose, and a motion sample moves the rider with it. Inside
  a rigid placement the rider rides on the placement, as today.
- **A mate from the parent that places a free inner occurrence.** An
  occurrence of a flexible sub-assembly that is neither fixed there nor
  placed by a mate of that sub-assembly, and that a parent mate names by
  `inner_path`, is lifted by `ExpandFlexible` as a moving occurrence. With
  a joint mate (docs/assemblies/solver.md#holding-mates) it joins the rigid cluster of the part
  it is held on, so a fitting in one sub-assembly bolted to an upright in
  another goes where the upright goes. Both sub-assemblies must be
  flexible; one that is not is refused, naming it.

Format vNEXT (`attached_path`). `solve_assembly`'s `flexible[]` lists the
occurrences a parent mate lifted.

### 5. The car

fs_ev: `car_wheels_over_motion` becomes `motion_clearance` requirements
over studies with `holds` (no per-rack configurations, no box screen, no
`leave_at` + `interference` loop, no `riders`); `corner_motion.run`'s pair
screen goes; `routes_over_motion` asks `route_report {studies}` on routes
whose ends are on the fittings, attached to the upright by path.

Not here: a via that moves with a part over a motion
(docs/assemblies/routing.md#known-limits), more than one level of
flexibility, and a study with two drivers swept as a grid.

## Files

1. src/core/MotionStudy.{h,cpp} (`LeafPosesAt`, holds),
   src/core/Occurrence.{h,cpp}, src/core/MotionValue.{h,cpp},
   src/core/MotionClearance.{h,cpp} (new), src/core/RouteMotion.{h,cpp}.
2. src/core/AssemblyFlexible.cpp, src/core/AssemblySolve.{h,cpp}
   (attachments by path, lifted occurrences).
3. src/remote/RemoteRequirements.cpp, RemoteMotion.cpp, RemoteRouting.cpp,
   RemoteAssembly.cpp; src/core/Requirements.{h,cpp}; the `MethodDoc`
   rows; api/rpc-surface.json and python/lobole/rpc.py regenerated;
   python/lobole/sdk.py.
4. src/core/io/SerializeAssembly.cpp, SerializationInternal.h
   (`kVersionPending`), docs/versioning/format.md, vNEXT goldens.
5. src/ui/MotionActions.cpp, OccurrencePanel.cpp (holds in the Motion
   window; the rider's row), FastenerActions.cpp, RetainingRingActions.cpp.
6. generators/fs_ev/corner_motion.py, stage_systems.py, stage_suspension.py.
7. docs/requirements/README.md, docs/assemblies/README.md, routing.md,
   docs/roadmap.md.

## Verification

- `tests/test_motion.cpp`: a slider inside a flexible placement against a
  wall of the parent; the clearance requirement reads the closed-form gap
  at the far sample, and the same assembly built flat reads the same.
- `motion_clearance` on a crank-slider beside a post: the nearest pair,
  its gap and its sample against the closed form; rigid pairs absent; mesh
  and exact agree within the deflection; a clash reports a volume.
- A study with a hold reads the same samples as the study under a
  configuration that holds the same mate; each refusal.
- `studies`: the worst of three equals the worst of the three asked
  separately, and names its study.
- A screw fitted from the parent onto a moving inner part, and a free
  inner occurrence held by a parent joint mate, each move with the inner occurrence at every sample
  (`trace`), and collapse back where they started.
- `motion_value` with a `path` equals the reading on the flat assembly.
- vNEXT goldens round-trip; `refused_calls_smoke` for the new parameters.
- fs_ev: the car's wheel and route rows match the Python ones within the
  mesh deflection before the Python is deleted.
- `tools/test-fast.sh`, `tools/ctest -L 'motion|assembly|solver'`,
  `tools/ctest -L pygui -j1`, the GUI suite.
