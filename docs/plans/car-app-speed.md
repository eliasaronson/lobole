# The car's systems and joints stages, the app's share

Two stages of the Formula Student car's generator wait on the app for most
of their time: `systems` (683 s in calls, 2800 CPU s) and `car_joints`
(1056 s in calls, 2940 CPU s). Every answer stays what it is, to the bit:
each step below skips work whose result is known, never an accuracy.

## Where the time goes

Per call, wall and the app's CPU, both stages recorded through a proxy on
a loaded machine:

| call | stage | calls | wall s | CPU s |
| --- | --- | --- | --- | --- |
| `check_requirements` (54 line-of-sight rows of 136) | systems | 1 | 219 | 2097 |
| `route_report` over a study | systems | 33 | 267 | 290 |
| `set_route`, `set_occurrence_configuration`, `_flexible` | systems | 24 | 83 | 103 |
| `clip_route` | car_joints | 41 | 191 | 179 |
| `route_clip_sites` | car_joints | 33 | 132 | 545 |
| `add_route`, `set_route`, `add_opening` | car_joints | 61 | 93 | 126 |
| `interference`, one pair | both | 1360 | 69 | 89 |

- Line of sight: 36 million lines. `Mesh::SegmentNearFaces` is half of it,
  nearly all the exact distance of a line to triangles whose box it enters
  and which it misses by far more than the deflection asked about. A fifth
  is `BRepTopAdaptor_FClass2d`, the classifier of a grazed face, built
  again by each of eight workers in each of 54 evaluations. `Mesh::Segment`
  is a sixth.
- The route solves: a pass over the car's 39 routes solves 5 to 21 again
  and most write nothing. A route is solved again when any body or run in
  the box it *could* read changed, a box about its blind run grown by twice
  its bend radius, its clearance and 50 mm.
- `route_report`: the routes a reported one yields to are solved again for
  every report of the same study, at every sample.
- `route_clip_sites`: every candidate place measures the clip against every
  body within the horizon to its full distance, though only the least of
  them is answered.

## What to build, largest first

1. **A near-face test that rejects first** (`Mesh::SegmentNearFaces`). Seen
   along the line, a triangle whose projection an edge's line separates
   from the line by more than the radius cannot be within it; one whose
   face is already listed adds nothing. Only the rest are measured, by the
   test there is now. A triangle seen nearly edge on is always measured.
2. **One classifier a face, kept for the check** (`core/MeasureSight`). The
   intersectors are lent one face at a time instead of one cache a worker,
   keyed by the face itself (which is held, so its address names nothing
   else), and the store lives as long as the requirement check that asks.
3. **A solve says what it asked** (`core/RouteField`, `RouteSolve`,
   `ui/RouteActions`). Each field query records the cells its probes were
   in and how far from them a body could have changed its answer: the least
   gap found, or the horizon when nothing was near. A route whose own key
   holds and whose field key moved is solved again only when a leaf within
   that reach changed. In memory only: a project opened has no record and
   solves as today.
4. **Runs solved once a study** (`core/RouteMotion`). A bounded store of
   builds by everything the build reads, to the bit: the held route and its
   resolved nodes, the steering it starts from, the bodies and runs in its
   region. `route_report` asks it before building; so does a pass, which
   makes an undo and a rolled back try free.
5. **The least clearance bounds the next** (`core/RouteSites` `Judge`): a
   body is looked for only nearer than the nearest so far.
6. **`interference {pairs: [...]}`**: one flatten and one answer for a list
   of named pairs, checked side by side.
7. Solving routes side by side where the steps above leave enough to gain.

## Files

`core/MeshCollide`, `core/MeasureSight`, `remote/RemoteContact`,
`remote/RemoteRequirements`, `core/RouteField`, `core/RouteSolve`,
`core/RouteMotion`, `core/RouteSites`, `ui/RouteActions`,
`remote/RemoteRouting`; `core/Occurrence.h` for the record beside a solved
run (not saved).

## Verification

- The two stages run through the recording proxy from the same inputs with
  the build before and the build after; every answer compared, volatile
  fields (times, versions) aside.
- Each step guarded by a count: triangles measured, classifiers built,
  routes built, bodies measured. Each test fails with its step taken out.
- Randomised comparisons of each shortcut against the full computation.
- CPU time and per-call totals, old and new alternating.
- `--tsan` once over the parts that share data between threads.
