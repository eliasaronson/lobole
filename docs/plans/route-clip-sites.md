# Clip sites and slack per span

## Problem

A route knows how far apart its supports may be (`max_unsupported_mm`, the
`clip_spacing` check) and how much longer than taut it is, and that is all
it can do about either ([routing](../assemblies/routing.md),
[roadmap](../roadmap.md): "slack per span; a search for clip sites").

- **Where a clip can go is searched outside the app.**
  `generators/fs_ev/fs_loom._candidates` walks a run in 10 mm steps and, at
  each, tries every frame tube: near enough for a tab or a fin, the clip's
  bore along the run, off a corner, clear of the TS wiring, not through
  the firewall. `fs_systems.clips`, `wall_clip` and `plate_clip` check
  that a hose stands exactly a clip's reach off a wall and place the ear's
  hole; `fs_brakes.line_plan`, `straight_point` and `line_clip` put a hard
  line's clips on its straights, between its bends' tangent lengths. All
  of it runs on the generator's copy of the frame and the walls, before
  the route exists.
- **Slack goes where the solve puts it.** A hose's extra length is given
  to the span that bends least taking it, blind to which span the designer
  meant. A hose from its last clip to a moving upright needs the length in
  that tail; the car splits such hoses into two routes at the clip so the
  tail alone carries a cut length.
- **An end's direction decides whether slack fits, and nothing says which
  direction would.** Two stops pointing along their chord can only fold. A
  few degrees of a port's turn moved a lead between refused, 13 mm and
  44 mm bends; the passing layout was found by trying directions in
  15 degree steps.

## Shape of the fix

Three additions to the route, none changing a route that uses none of
them.

### 1. Length per span

A **span** is the run between two consecutive stops (ports and clips; via
points lie inside a span, as `clip_spacing` already counts). A route
states lengths for some of them:

```
spans: [{from: <node>, to: <node>, slack_pct? | length_mm?}]
```

- `from` and `to` are stops with no stop between them; anything else is
  refused naming the stops that are.
- A stated span is solved alone at its length: its taut length times
  1 + `slack_pct`, or `length_mm` (which stays when its ends move, so the
  span is the cut tail). The route's own `slack_pct` is shared among the
  spans that state nothing, by the existing rule; a route `fixed_length_mm`
  less the stated spans is what the rest share, and a remainder under
  their reach is `does_not_reach` naming them.
- A stated span shorter than its reach is refused at the call and errored
  after a move, as a fixed length is. One that can only fold is refused
  where it folds, as today.
- On a tree a span lies within one branch.
- `route_report`'s `segments` rows gain `span`, and its motion rows
  (`length_change`, `does_not_reach`) are answered per span that states a
  length, so "this tail must cover 170 to 330 mm" is one row.
- vNEXT: a route may write `spans`. The route key reads them.

In the GUI a span's row in the Route panel takes a slack or a length; the
route's own field is "the rest".

### 2. Which way an end should point

A stop may be free to turn: `swivel_deg` on a route node that is a stop,
the half-angle of a cone about the frame's Z (a banjo, a swivel fitting, a
P-clip that can be turned on its screw; 180 with `about` an axis of the
frame for a fitting that turns about one axis only).

- The solve turns the stop's direction inside the cone to the one whose
  spans bend least tightly, scored as a via's direction is (violation
  first with a clearance, then radius), by the same two-angle search. The
  node answers `z` as turned and `turned_deg`.
- Over a motion the direction is chosen once, for the worst sample, and
  held: a fitting is tightened once.
- Without `swivel_deg` nothing turns, and the report advises instead:
  `route_report {directions: true}` gives, per stop that ends a span whose
  `bend_radius` or `builds` row fails or which folded, the direction
  within 90 degrees of its Z that would raise the tightest radius most,
  the radius it would give and the angle from where it points now. A
  fold's error says the same in words ("turned 40 degrees toward +Y this
  span takes its length on a 34 mm radius").
- vNEXT: a stop node may write `swivel_deg` and `about`.

### 3. Clip sites

`route_clip_sites` answers where clips can hold a run; `clip_route` puts
them there.

```
route_clip_sites {route, on: [occurrence paths], spacing_mm?, from?, to?,
                  reach_mm?, clip?: {part, frame}, keep_clear?: [paths],
                  study?}
```

- **Where along the run.** The supports wanted are the fewest that leave
  no stretch between stops longer than `spacing_mm` (unset: the route's
  `max_unsupported_mm`; neither stated is refused). Each has a window
  along the centreline in which it may sit without breaking the spacing on
  either side.
- **Where a clip may sit at all.** Not within the stub of a stop; on a
  rigid line only on a straight, its bends' tangent lengths and the clip's
  own width away from each end (`clip_off_straight`'s rule made a
  constraint); on a hose or cable only where the run's direction turns
  less than the clip's bore allows over its width.
- **What it is fixed to.** Within each window the centreline is walked
  and the bodies under `on` are asked through the route's field
  (`route::Field`, the meshes the clearance check already has): the
  nearest point of each body, the surface normal there, and the offset
  from the run. A candidate is a point of the run with a surface within
  reach whose normal is square to the run within the clip's tolerance.
  `reach_mm` is how far the clip's seat stands from its bore's axis: with
  `clip`, read off that part (the distance from its route point to its
  mounting face, a frame of the part); without, required.
- **Each candidate answers** `{at_mm, s_mm, direction, on: <path>, face?,
  foot_mm, normal, offset_mm, stand_off_mm, clearance_mm, spans_mm:
  [before, after]}`: `stand_off_mm` is what a spacer or a tab must make up
  when the surface is further than the clip reaches (0 when it seats), and
  `clearance_mm` the clip's own gap to every body under `keep_clear` (the
  route's `clearance_to` paths, meaning the same). Candidates that break a
  rule are left out; `rejected: true` lists them with the rule.
- **The answer** is per support: its window and its candidates, best first
  (seated before stood off, then nearest the window's middle), and
  `chosen`, one per support such that the spacing holds. A window with no
  candidate is listed under `unsupported` with the nearest surface and why
  it was not taken, and the longest stretch that leaves.
- **With `study`**, a candidate on a part that moves relative to the run's
  stops is scored over the samples; one whose span would fold or go under
  its radius at a sample is rejected naming the sample.
- The search reads the model and changes nothing.

`clip_route {route, sites | spacing_mm + on, clip: {part, frame}}` is the
mutation: for each site it places one occurrence of the clip part with its
bore on the run and its seat toward the surface, inserts the route point
as a stop where it falls (`insert_route_node`), and joins the clip to the
surface where it seats (a `clip` joint mate where they touch,
[auto-attachment.md](auto-attachment.md)) or bolts it through
(`fit_fastener {through}`) when `fasten: {size}` is given. A site with a
stand-off is refused unless `spacer: {part}` names what fills it. One undo
step; refused whole when any site fails, with `dry_run` for the plan. A
hose's run then passes through the new clips: the answer is the route as
`list_routes` gives it, with its checks.

In the GUI the Route panel's `clip_spacing` row, when it fails, offers
**Find clip sites**: the candidates are drawn on the run as ghost clips,
the chosen ones solid; a click toggles one, and Place runs `clip_route`.

## Files

1. Spans and swivel: src/core/Occurrence.h (`Route::spans`, a stop's
   `swivelDeg`), src/core/RouteSolve.{h,cpp} and RouteHermite.{h,cpp} (a
   stated span's length, the cone search), src/core/RouteMotion.{h,cpp}
   (per-span rows, the direction held), src/core/Route.cpp (the key),
   src/core/io/SerializeAssembly.cpp and SerializeRouteSolutions.cpp,
   SerializationInternal.h (`kVersionPending`, `route::kSolverRevision`),
   docs/versioning/format.md (Pending changes), goldens
   `assembly/vNEXT-route-spans.json`, `vNEXT-route-swivel.json`.
2. Sites: src/core/RouteSites.{h,cpp} (windows, the rules, candidates:
   pure, reading a `route::Field`), src/core/RouteField.{h,cpp} (nearest
   point with its normal and face), src/ui/RouteActions.{h,cpp}
   (`ClipRoute`), src/remote/RemoteRouting.cpp (`route_clip_sites`,
   `clip_route`, `route_report {directions}`, `set_route {spans}`).
3. GUI: src/ui/RoutePanel.cpp, src/ui/RouteTool.cpp, src/ui/RouteLive.cpp.
4. Docs: docs/assemblies/routing.md (flexible routes, checks, known
   limits, not built), docs/roadmap.md (the routes line),
   docs/requirements/README.md (the route kind's rows);
   api/rpc-surface.json and python/lobole regenerated (`Route.sites()`,
   `Route.clip()`).
5. The generator: fs_loom.py (`_candidates` and its callers),
   fs_systems.py (`clips`, `route_clip`, `wall_clip`, `plate_clip`),
   fs_brakes.py (`line_plan`'s clips, `straight_point`, `line_clip`),
   stage_systems.py (the hoses split at their last clip become one route
   with a stated tail).

## Stages

| stage | what | agent-days |
|---|---|---|
| 1 | length per span, its report and motion rows, format | 4 |
| 2 | `directions` advice in the report and the fold's error | 2 |
| 3 | `swivel_deg`, held over a motion | 3 |
| 4 | `route_clip_sites`: windows, rules, candidates on surfaces | 5 |
| 5 | `clip_route`, stand-offs, the joint or bolt | 3 |
| 6 | sites over a motion study | 2 |
| 7 | the GUI: span rows, Find clip sites | 3 |
| 8 | fs_ev adopts it | 3 |

## Verification

- `tests/test_route.cpp`: a hose through two clips with 40 mm stated on
  its tail puts the 40 mm there and leaves the other spans taut; the same
  length as route slack lands where it did before (a route without
  `spans` solves bit for bit as it does now, on the car's runs too). A
  span between two non-consecutive stops refused naming the stops; a
  stated span under its reach refused; `fixed_length_mm` less the stated
  spans under the rest's reach is `does_not_reach`.
- `tests/test_route_motion.cpp`: `length_change` per stated span; a
  swivel's direction chosen at the worst sample and the same at every
  sample.
- Directions: two facing coaxial ports with slack report the turn that
  takes it, and turning the port by that angle builds at the radius
  reported, within 5 %. A stop with `swivel_deg` builds where the fixed
  one folds, and never turns past its cone.
- `tests/test_route_sites.cpp`: a hose running 20 mm beside a 1 m plate
  with `spacing_mm` 250 gets three supports, each seated, spans within the
  spacing; a gap in the plate moves a site to its window's edge; a window
  with no surface is `unsupported` with the stretch it leaves; a rigid
  line's sites avoid its bends by the tangent length; a surface along the
  run but square-on to the clip's seat is rejected with that rule; no
  spacing on either refused. The search leaves the document's version
  where it was.
- `clip_route`: the clips placed pass `fit` and `clip_spacing`, each is
  held in `check_attachment`, one undo removes clips, stops and joints
  together; a site needing a spacer refused with nothing placed
  (`refused_calls_smoke`).
- The vNEXT goldens round-trip; a saved solution from before the revision
  is read as none.
- GUI: `route/clip_sites_are_found_and_placed`,
  `route/a_span_takes_its_own_slack`.
- fs_ev: the loom's and hoses' clips come from `route_clip_sites` on the
  built frame, each coolant hose to a hub motor is one route with a stated
  tail, and `route_report` over the corner studies answers as it did.
