# A flexible route keeps clear of what is around it

## The problem

A hose, cable or loom places its length blind
(docs/assemblies/routing.md#known-limits, first item). Each span is one cubic
between two nodes; taut it minimises L x integral(kappa^2 ds), and under
slack or a fixed length the extra goes to the spans and via directions that
keep the tightest radius largest (`SolveChain`, src/core/RouteSolve.cpp).
Nothing in that reads a neighbour. On the car a front coolant supply with 3 %
slack bowed 27 mm into the sidepod wall, a loom branch with a 42 mm soft via
swung 3 mm into a frame tube, and the generator answers with taut runs through
hand-placed vias and clips (generators/fs_ev, `slack_pct=0.0`;
scratch/fs_ev/friction-routing.md items 2 and "loom").

A route's `clearance_mm` is measured (`route::Neighbours::Clearance`,
src/core/RouteMotion.cpp) but only by `route_report`, after the fact. The
solve should hold it: a route that states a clearance is built clear of its
neighbours by that much, or says in its own answer that it could not be.

Two facts shape the fix:

- **A span has no freedom to dodge with.** Ends, end directions and length
  fix a cubic up to its ratio of magnitudes, which is held at the taut one.
  What can move is which span takes the length, a via's direction, and a soft
  via's place in its ball. A run between two ports with nothing between them
  can avoid nothing until it is given a point to move.
- **The distance machinery exists and is thread-safe once built.** A
  `collide::Mesh` (src/core/MeshCollide.h) is an immutable triangle soup with
  its tree; `DistanceTo` and `Contains` are const. Building one meshes a
  TShape and must stay on one thread; asking one does not.

## The shape of the fix

### One measure, for the check and for the solve

`route::Field` (new, src/core/RouteField.{h,cpp}) is what `Neighbours` holds
today, made a value a solve can be handed: the leaves near one route, each
`{path, root, inner, world, inverse, box, shared_ptr<const collide::Mesh>,
identity}`, no `CADShape` in it. It answers
`Gap(point, radius, below) -> {gapMm, leaf, away}` (`away`: the unit direction
out of the body at that point, from a new `Mesh::ClosestTo` beside
`DistanceTo`; inside a body, toward its nearest surface) and
`Worst(samples, radius, skip) -> Neighbours::Gap`, which is today's
`Clearance` loop moved: 2 mm samples, tube radius and mesh deflection
subtracted, a stop's own part and its stub (and a diameter) skipped.
`Neighbours::Clearance` calls it. So the run the solve calls clear is clear by
exactly what `route_report` measures; there is no second definition to drift.

Route parts stay out of the field, as now: a route steered by another's run
would make the answer depend on solve order.

### The solve

`route::Build(r, section, res, why, const Field* around)`. For a rigid line,
a route without `clearance_mm`, or `around == nullptr`, nothing changes. With
both:

1. **Blind first.** Today's solve runs unchanged and is measured against the
   field. Clear: that run is the answer, bit for bit what it is now. Every
   route that already clears its neighbours keeps its geometry, its goldens
   and its cost plus one measurement.
2. **Place what there is where it clears.** The three choices the solve
   already makes are scored by violation first, radius second, where
   violation is `max(0, clearance - gap)` at the worst sample of the spans
   the choice shapes:
   - the 24 length steps: each goes to the span whose taking it leaves the
     least violation, ties by the tightest radius as now;
   - a hard via's direction under slack (two angles, golden section): the
     same order;
   - a soft via in its ball (`RelaxSoftVias`): a move is taken when it lowers
     the violation, or keeps it and raises the radius. The loom's 42 mm ball
     then stays 3 mm inside itself rather than in the tube.
3. **Steer.** While a span still violates: a **steering point** is added at
   the worst sample, moved along `away` by the shortfall plus a tenth of the
   diameter, and the chain is solved again through it as through a soft via
   (ball: its displacement), step 2 applying to it like any other. At most
   three a span and eight a route. A point is kept only if the route's worst
   violation fell; one that did not is removed and its span is finished.
   Steering points are transient: they are in `Solved` (`steered:
   [{at, from, body}]`), never in `Route::nodes`, never saved, and the node
   ids, `nodeS`, `clip_spacing` and `insert_route_node` see the declared
   nodes only.
4. **The length grows to go round.** A steered run is longer taut. Under
   `slack_pct` the length is the *steered* taut run's times 1 + slack, as a
   fitter cuts a hose for the way it actually goes; under `fixed_mm` it is
   the cut length, and a steering point whose chain no longer fits it
   (below its reach) is not kept. The cut length, `taut_mm` and `reach_mm` a
   route answers are the steered run's; a motion check holds the static
   cut length over the motion. Because the length now follows the field,
   the field key is an input to the length as well as the shape.
5. **No clear run.** When the loop ends with violation left, the run built is
   the least-violating one found and its `clearance` row **fails in the
   solve's own answer**, naming the body, the place, the gap, and what was
   tried ("3 steering points within 66 mm; give it a via beyond, more
   length, or a smaller clearance"). It is a finding, as `bend_radius` is:
   the line is built and `add_route` is not refused. It is never built
   through the body and called clear, and never returned blind without the
   row.

**Reach.** A steering point moves at most `steer reach` from the blind run:
twice the section's minimum bend radius (a dodge shorter than that cannot be
bent into). The bound is what makes the key below finite, and it is derived
from the run, not a constant.

**Termination and determinism.** Every loop is bounded (24 steps, 3 sweeps,
8 points) and every acceptance is a strict improvement of (violation,
radius). No random start, no thread inside one solve, leaves ordered by path,
searches on the fixed lattices they use now from a start that is pure math.
Equal `key` and equal field key give an equal run.

**Every solve answers the row.** With a field, `Solved::checks` carries
`clearance` (pass, fail, or `unchecked` when no field was given), so
`add_route`, `set_route` and every answer with `errored_routes` say it
without a `route_report` (tests/regen_honesty_smoke.py gains the case:
moving a part into a hose fails the row in the move's response).

### The key, and an unchanged route doing no work

A steered run reads neighbours, so they are an input. Which ones is bounded
by construction: the blind run is a pure function of today's `key`, and the
solve never looks further from it than `steer reach + clearance + radius +
kClearanceHorizonMm`. That box (`Solved::reads`, transient, cached with
`solvedKey`) is the whole region whose content can change the answer.

- **Field key**: a hash over the leaves whose world box meets `reads`,
  ordered by path, of `{part InstanceId, part Version, mirrored, body index,
  world}`. No mesh is touched to form it.
- `SyncRoutes` (src/ui/RouteActions.cpp) skips a route when `res.key ==
  solvedKey`, the field key equals `solvedFieldKey`, and the part stamp
  matches. A route without `clearance_mm` never forms a field key.
- The leaf list is one `assembly::Flatten` per `SyncRoutes`, made only when
  some route states a clearance, shared by every route of the pass. Measured
  in step 1; if it is over ~10 ms on the car it is cached on the stamp
  `AssemblyPartsStale` already compares plus the placements' hash.
- Meshes are fetched (`collide::WarmAll` over the leaves in `reads`, main
  thread) only for a route that is about to solve. Most are the renderer's
  triangulation already; the tree over it is the new cost.
- A neighbour re-versioned to the same shape re-solves the route to the same
  run, and a write of what the part already holds writes nothing, as now.

### Over a motion

`route::OverMotion` already builds a `Neighbours` per sample when a route
states a clearance; it now passes each sample's field to `Build`, so the run
judged at a pose is the run the solve would build there. A hose does not jump
to the other side of a tube between two samples, so each sample's steering
starts from the previous sample's points (carried in the frame of the
nearest declared node) before adding its own; the `builds` row gains the case
"passes X on the other side at sample k" when a point must be dropped and
re-found across a body. Rigid lines and routes without a clearance are
untouched.

### Live in the GUI

`RouteLiveSolver::Job` gains `shared_ptr<const Field>`. The tool
(src/ui/RouteTool.cpp) builds the leaf list once per drag session, re-poses
the moved occurrences each frame, and warms meshes on the main thread only
for leaves entering a `reads` box; a worker only asks immutable meshes. The
submit is skipped on equal (`key`, field key), as on equal `key` now. The
live line draws its violating stretch in the error colour and its steering
points as dots; the panel (src/ui/RoutePanel.cpp) gains the `clearance_mm`
field (its default the tube's radius: derived, and refused visibly when the
route's ports already sit closer than that to a third body) and the row with
its nearest body.

## API

- **No new route field and no format change.** `clearance_mm` changes from
  "measured by route_report" to "kept by the solve, and measured"; its doc
  row, `add_route`/`set_route` describe rows and the SDK docstring say so.
- `RouteJson` gains `steered: [{at_mm, from_mm, body}]` when there are any,
  and its `checks` gain `clearance`.
- `route_report`: unchanged parameters. `clearance_to` narrows what is
  *measured* in that report; it does not re-steer (the run is the document's).
- `Solved`: `steered`, `reads`; `Route`: transient `solvedFieldKey`.

## Files

- New: src/core/RouteField.{h,cpp}; tests/test_route_field.cpp.
- src/core/MeshCollide.{h,cpp}: `Mesh::ClosestTo`.
- src/core/RouteSolve.{h,cpp}: `Build`'s field, the scored choices, the
  steering loop, the row. src/core/Route.h: `Solved` additions.
- src/core/RouteMotion.{h,cpp}: `Neighbours` over `Field`; `OverMotion`.
- src/core/Occurrence.h: `solvedFieldKey`.
- src/ui/RouteActions.cpp (`SyncRoutes`, the probe solves of add/set),
  RouteLive.{h,cpp}, RouteTool.cpp, RoutePanel.cpp.
- src/remote/RemoteRouting.cpp (rows, `RouteJson`), python/lobole/sdk.py.
- generators/fs_ev/fs_systems.py, stage_systems.py, fs_loom.py (step 5).
- docs/assemblies/routing.md (#flexible-routes, #clearance, #over-a-motion,
  #where-the-solve-runs, #known-limits), docs/plans/routing.md's limit.
- tools/bench.py: the car's routes workload.

## Steps

Each lands on its own, tests tagged `[route]`.

1. **The field, the key, the row at every solve** (1 round). `Field`,
   `ClosestTo`, `Neighbours` over it, field key in `SyncRoutes`, `clearance`
   in `Solved::checks`. No run changes shape. Measures `Flatten` and the
   field key on the car and settles whether the leaf list is cached.
2. **Length, via directions and soft vias placed clear** (1 round). Step 2
   of the solve. Changes only runs that violate today.
3. **Steering points** (1-2 rounds). Step 3-5 of the solve, `steered`,
   the failing row's wording. The risk of the plan sits here.
4. **Over a motion** (1 round). Fields per sample, the carried points, the
   side-change row.
5. **Live GUI and panel** (1 round). The job's field, session leaf list,
   drawing, the panel field, GUI tests.
6. **The car** (1 round, after 3; can run beside 4 and 5). Coolant hoses and
   loom state `clearance_mm`; vias and clips that exist only to hold a run
   off a neighbour are removed where the run clears without them; before and
   after renders and `route_report` numbers into generators/fs_ev/README.md;
   the bench workload.

## Verification

- **Unit** (tests/test_route_field.cpp, test_route_path.cpp, test_route.cpp):
  - a hose with 5 % slack between two ports beside a block it bows into
    blind: built clear by `clearance_mm`, same length, radius above its
    minimum, and `Field::Worst` on the result agrees with the row;
  - the same hose with the block away: byte-equal to the blind run, zero
    steering points;
  - a block across the whole reach: the row fails, names it, and the gap is
    no worse than the blind run's;
  - a fixed length too short to go round: fails the row, still builds, length
    held;
  - a soft via beside a tube stays clear inside its ball;
  - determinism: the same inputs built 50 times, on 1 and on 4 threads, give
    one hash of `hermitePoints`/`hermiteTangents`; leaves given in shuffled
    order give the same;
  - the key: `BuildCount` unchanged after a solve with a far part moved and
    after a mate edit elsewhere; one more after a part is moved into `reads`;
    a route without a clearance never forms a field (counted);
  - `Mesh::ClosestTo` against `DistanceTo` on a sphere and a box, inside and
    out.
- **Through the pipeline**: `add_route` beside a body, then `move` the body
  into the run: the move's own response carries the failing or re-steered
  row (regen_honesty_smoke); open, solve, the project reads clean.
- **Motion** (test_route_motion.cpp): the slider-crank hose past a post: clear
  at every sample, the run continuous between samples (no two consecutive
  centrelines further apart than their nodes moved plus the steer reach).
- **GUI** (`routes/*`): a clip dragged so the run would cross a block shows
  the line passing it clear mid-drag, the part untouched until release, and
  the solve held on a worker across a tab switch still ends
  (`--tsan` once on this suite: workers share meshes).
- **The car**: each coolant hose and loom branch before and after, as a
  render from the same camera and its `route_report` row (clearance, nearest,
  min radius, length); none worse on radius than its limit allows; the count
  of generator vias and clips removed.
- **Cost, on the car** (`bench.py`, measured not assumed): an unchanged
  route's field key under 0.2 ms; the route solve of a full build within
  +5 s of its current time; one suspension mate edit re-solves only routes
  whose `reads` the moved parts touch; a steered solve on a live worker under
  100 ms at the 95th percentile, the frame time unchanged.

## Limits it leaves

Routes do not avoid each other. A dodge larger than the steer reach wants a
via. No sag still. A span still cannot be told to take the length
(friction 2's second half): the car's split tails stay.
