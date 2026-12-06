# A flexible route keeps clear of what is around it

Steps 1-3 landed: a route that states `clearance_mm` is built clear of
its neighbours where its parts stand, or its `clearance` row fails in the
solve's own answer. The field, the field key, the scored choices, the
steering points and the failing row are described in
[../assemblies/routing.md#clearance](../assemblies/routing.md#clearance).
Steps 4-6 remain: the same over a motion, live in the GUI, and on the car.

## The problem left

- **Over a motion** (`route::OverMotion`, src/core/RouteMotion.cpp) each
  sample's run is built blind at the cut length and only measured, so a
  hose the solve steered round a body where its parts stand can run
  through it again at the samples, and its `clearance` row over the study
  judges a run the solve would not build.
- **Live in the GUI** the dragged run is solved without a field
  (`RouteLiveSolver`, src/ui/RouteLive.cpp): the line drawn mid-drag is
  the blind one, its row `unchecked`, and the run written on release can
  be another shape.
- **The car** (generators/fs_ev) holds its hoses off their neighbours
  with taut runs through hand-placed vias and clips (`slack_pct=0.0`),
  and states no clearance on them in the saved project.
- **Cost.** Set to 10 mm on every hose and cable of the car's saved
  systems project, one `set_route` each, the 33 solves took 15 s against
  0.26 s blind; the loom alone 6.8 s, nearly all of it its soft vias
  relaxed again with the field asked at every move, for every steering
  point tried. The car's full build allows +5 s.

## The shape of the fix

### Over a motion

`OverMotion` already builds a `Neighbours` per sample when a route states
a clearance; it passes each sample's field to `BuildAround`, so the run
judged at a pose is the run the solve would build there. A hose does not
jump to the other side of a tube between two samples, so each sample's
steering starts from the previous sample's points (carried in the frame of
the nearest declared node) before adding its own; the `builds` row gains
the case "passes X on the other side at sample k" when a point must be
dropped and re-found across a body. Rigid lines and routes without a
clearance are untouched. The length held is the steered run's cut length.

### Live in the GUI

`RouteLiveSolver::Job` gains `shared_ptr<const Field>`. The tool
(src/ui/RouteTool.cpp) makes the `route::Leaves` once per drag session,
re-poses the moved occurrences each frame, and takes the field
(`Leaves::Take`: meshes fetched on the main thread) only for leaves
entering a route's `reads` box; a worker only asks immutable meshes. The
submit is skipped on equal (`key`, field key), as on equal `key` now. The
live line draws its violating stretch in the error colour and its
steering points as dots; the panel (src/ui/RoutePanel.cpp) gains the
`clearance_mm` field (its default the tube's radius: derived, and refused
visibly when the route's ports already sit closer than that to a third
body) and the row with its nearest body.

### The cost of a steered loom

A steering point tried re-solves its branch from the declared nodes, so a
branch's soft vias relax again, field and all, for every point. They
start instead from where the last kept run left them (the run is still a
pure function of its inputs: the order of the tries is fixed), and a
branch whose worst place is within a stop's stub of the run's end is not
steered at all.

### The car

Coolant hoses and the loom state `clearance_mm`; vias and clips that exist
only to hold a run off a neighbour are removed where the run clears
without them. At 10 mm everywhere the solve steered 7 of the 33 flexible
routes (6 to a pass, the loom part way) and left 25 failing rows, most
against the fitting, plate or panel a hose ends at or is clipped beside:
where a smaller clearance near an end, a via, or a clearance only as wide
as the run must keep is the generator's call.

## Files

- src/core/RouteMotion.{h,cpp}: fields per sample, the carried points,
  the side-change row.
- src/core/RouteSolve.cpp: the relaxation's warm start.
- src/ui/RouteLive.{h,cpp}, RouteTool.cpp, RoutePanel.cpp.
- generators/fs_ev/fs_systems.py, stage_systems.py, fs_loom.py.
- docs/assemblies/routing.md (#over-a-motion, #in-the-gui,
  #known-limits); tools/bench.py: the car's routes workload.

## Steps

4. **Over a motion** (1 round). Fields per sample, the carried points,
   the side-change row.
5. **Live GUI and panel** (1 round). The job's field, the session's
   leaves, drawing, the panel field, GUI tests.
6. **The car** (1 round; can run beside 4 and 5). The loom's cost first,
   then clearances stated, vias and clips that only held a run off
   removed, before and after renders and `route_report` numbers into
   generators/fs_ev/README.md, the bench workload.

## Verification

- **Motion** (test_route_motion.cpp): the slider-crank hose past a post:
  clear at every sample, the run continuous between samples (no two
  consecutive centrelines further apart than their nodes moved plus the
  steer reach).
- **GUI** (`routes/*`): a clip dragged so the run would cross a block
  shows the line passing it clear mid-drag, the part untouched until
  release, and the solve held on a worker across a tab switch still ends
  (`--tsan` once on this suite: workers share meshes).
- **The car**: each coolant hose and loom branch before and after, as a
  render from the same camera and its `route_report` row (clearance,
  nearest, min radius, length); none worse on radius than its limit
  allows; the count of generator vias and clips removed.
- **Cost, on the car** (`bench.py`, measured not assumed): the route
  solve of a full build within +5 s of its current time; one suspension
  mate edit re-solves only routes whose `reads` the moved parts touch; a
  steered solve on a live worker under 100 ms at the 95th percentile, the
  frame time unchanged.

## Limits it leaves

Routes do not avoid each other. A dodge larger than the steer reach wants
a via. No sag still. A span still cannot be told to take the length
(friction 2's second half): the car's split tails stay.
