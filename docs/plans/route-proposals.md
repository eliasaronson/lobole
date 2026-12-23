# A clear path for a route, proposed

## The problem

A hose or cable that states `clearance_mm` is steered locally
([clearance](../assemblies/routing.md#clearance)): a few points a span,
within twice its bend radius. Where the straight way is blocked a person
places via points by hand, by trial. Nothing in the app looks further than
the steer reach.

Nor can a route's solve be repeated without its project, so a run that
comes out wrong on a large assembly is studied, and timed, only there.

## The shape

**1. A routing problem as a file** (`src/core/RouteProblem.h`,
`src/core/io/SerializeRouteProblem.cpp`): the routes to solve, each with
its section and its nodes as resolved; the bodies in a stated region, as
the triangles the solve asks; the other routes' runs. A folder:
`problem.json` and `problem.bin`. `export_route_problem` writes it,
`solve_route_problem` answers the run from the folder alone, the same to
the last digit. `tools/bench.py` times small synthetic ones.

**2. A proposal** (`src/core/RoutePropose.h`), over the same struct, so it
reads nothing the file does not hold:

- a lazily measured cell graph between consecutive stops; a path is a
  state of cell and heading, so a turn costs and a port is left along its
  axis;
- the path cut down to a few via points, several candidate sets, each
  judged by the real solve (`route::BuildAround`); the best kept: clear and
  round first, then fewest vias, then shortest;
- where the best is still tight, the cells there are priced and the path
  is searched again, a few rounds; several routes price the cells they
  contend for the same way;
- it answers nodes to pass to `set_route`, which stays the one edit.

It ships only if it clearly beats the local solve on real routes whose
hand-placed vias have been taken out.

## Files

RouteProblem, RoutePropose, SerializeRouteProblem in core; MeshCollide (a
mesh to and from its triangles); RemoteRouting (the verbs);
tools/bench_workloads.py; tests/test_route_problem.cpp,
tests/test_route_propose.cpp.

## Verification

A problem written and read solves bit for bit as the project does. Closed
cases: a wall with one hole, a U round a block, no way at all, two routes
wanting one gap. The same proposal from equal inputs on any thread count;
cancel; the refusals.
